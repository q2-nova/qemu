"""Read Q2 model energy counters over a virtual-time window.

`power-json` and `radio` on the machine's control socket return cumulative
counters. window() subtracts two snapshots and checks that every residency
covers the window exactly. Any inconsistency raises ValueError.
"""
import json
import math
import socket

CPU_STATES = ('active', 'wait', 'off')
DAC_FIELDS = (
    'activity', 'full_scale_code', 'class_h_code', 'hv_en', 'plus_1db_en',
    'attenuation_left_centidb', 'attenuation_right_centidb', 'pcm_mute_code',
    'hpin_en',
)


def control(path, command):
    # Four 256-bucket endpoint ledgers fit in one power-json reply.
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(5)
        s.connect(str(path))
        s.sendall(command.encode() + b'\n')
        with s.makefile('rb') as f:
            line = f.readline(1 << 20)
    if line == b'ok\n':
        return None
    if not line.startswith(b'ok ') or not line.endswith(b'\n'):
        raise ValueError(f'incomplete {command} reply')
    return json.loads(line[3:])


def snapshot(path):
    return dict(power=control(path, 'power-json'), radio=control(path, 'radio'))


def components_window(a, b, elapsed):
    if a['components'].keys() != b['components'].keys():
        raise ValueError('component sets differ')
    result = {}
    for name, before in a['components'].items():
        after = b['components'][name]
        mj = after['energy_mj'] - before['energy_mj']
        states = {s: after['state_ns'].get(s, 0) - before['state_ns'].get(s, 0)
                  for s in before['state_ns'].keys() | after['state_ns'].keys()}
        if not math.isfinite(mj) or mj < 0 or min(states.values()) < 0 or sum(states.values()) != elapsed:
            raise ValueError(f'inconsistent {name} accounting')
        result[name] = dict(energy_mj=mj, state_ns=states)
    return result


def cpu_rate_points(raw):
    overflow, points = raw['overflow_ns'], raw['points']
    if type(overflow) is not int or overflow < 0 or len(points) > 64:
        raise ValueError('invalid CPU rate residency counters')
    parsed = {}
    for point in points:
        rate = (point['cpu_hz'], point['l2_hz'])
        cells = point['joint_ns']
        if (rate in parsed or len(cells) != 3 or any(len(row) != 3 for row in cells)
                or any(type(ns) is not int or ns < 0 for row in cells for ns in row)):
            raise ValueError('invalid or duplicate CPU rate residency point')
        parsed[rate] = cells
    return overflow, parsed


def cpu_rate_window(a, b, elapsed, components, active_count):
    old_overflow, old = cpu_rate_points(a)
    new_overflow, new = cpu_rate_points(b)
    if not old.keys() <= new.keys() or new_overflow < old_overflow:
        raise ValueError('regressing CPU rate residency')
    if new_overflow != old_overflow:
        raise ValueError('CPU rate residency overflow in window')
    marginals = [[0] * 3 for _ in range(2)]
    overlap = [0] * 3
    points = []
    for (cpu, l2), after in sorted(new.items()):
        before = old.get((cpu, l2), [[0] * 3] * 3)
        matrix = [[after[i][j] - before[i][j] for j in range(3)] for i in range(3)]
        if any(ns < 0 for row in matrix for ns in row):
            raise ValueError('regressing CPU rate residency')
        if not any(ns for row in matrix for ns in row):
            continue
        for i in range(3):
            for j in range(3):
                marginals[0][i] += matrix[i][j]
                marginals[1][j] += matrix[i][j]
                overlap[int(i == 0) + int(j == 0)] += matrix[i][j]
        points.append(dict(cpu_hz=cpu, l2_hz=l2, joint_ns=matrix))
    expected = [[components[f'cpu{c}']['state_ns'].get(state, 0) for state in CPU_STATES]
                for c in range(2)]
    if marginals != expected or overlap != active_count or sum(overlap) != elapsed:
        raise ValueError('CPU rate residency disagrees with core states or overlap')
    return points


def dac_endpoints(power):
    endpoints = {}
    for row in power['headphone_settings']:
        audit = row['headphone_settings']
        start, end, overflow, reset = (audit[key] for key in (
            'residency_start_ns', 'residency_end_ns', 'residency_overflow_ns', 'reset_generation'))
        if not 0 <= start <= end == power['time_ns'] or row['address'] in endpoints:
            raise ValueError('invalid endpoint counters')
        if overflow:
            raise ValueError('endpoint residency overflow')
        buckets = {}
        for bucket in audit['residency']:
            key = tuple(bucket[field] for field in DAC_FIELDS)
            if bucket['ns'] <= 0 or key in buckets:
                raise ValueError('invalid or duplicate endpoint residency bucket')
            buckets[key] = bucket['ns']
        if sum(buckets.values()) != end - start:
            raise ValueError('incomplete endpoint residency')
        endpoints[row['address']] = (start, reset, buckets)
    if endpoints.keys() != set(range(0x30, 0x34)):
        raise ValueError('four headphone endpoints required')
    return endpoints


def headphone_window(a, b, elapsed):
    before, after = dac_endpoints(a), dac_endpoints(b)
    result = []
    for address in sorted(before):
        start, reset, old = before[address]
        new_start, new_reset, new = after[address]
        if (start, reset) != (new_start, new_reset):
            raise ValueError('endpoint reset crosses window')
        deltas = {key: new.get(key, 0) - old.get(key, 0) for key in old.keys() | new.keys()}
        if any(ns < 0 for ns in deltas.values()) or sum(deltas.values()) != elapsed:
            raise ValueError('inconsistent endpoint window residency')
        result.append(dict(address=address, residency=[
            dict(zip(DAC_FIELDS, key), ns=ns) for key, ns in sorted(deltas.items()) if ns]))
    return result


def window(start, end):
    """Return the window's per-component, CPU and headphone residency."""
    a, b = start['power'], end['power']
    if any(a[k] != b[k] for k in ('schema', 'domain', 'profile_sha256', 'run_id')):
        raise ValueError('snapshots must come from the same run and model')
    elapsed = b['time_ns'] - a['time_ns']
    if elapsed <= 0:
        raise ValueError('empty virtual-time window')
    components = components_window(a, b, elapsed)
    active = [after - before for before, after in zip(a['cpu_active_count_ns'], b['cpu_active_count_ns'])]
    marginal = sum(components[f'cpu{c}']['state_ns'].get('active', 0) for c in range(2))
    if min(active) < 0 or sum(active) != elapsed or active[1] + 2 * active[2] != marginal:
        raise ValueError('inconsistent CPU overlap accounting')
    report = dict(elapsed_ns=elapsed, components=components, cpu_active_count_ns=active,
                  joules=sum(c['energy_mj'] for c in components.values()) / 1000)
    report['cpu_rate_residency'] = cpu_rate_window(
        a['cpu_rate_residency'], b['cpu_rate_residency'], elapsed, components, active)
    report['headphone_settings'] = headphone_window(a, b, elapsed)
    return report
