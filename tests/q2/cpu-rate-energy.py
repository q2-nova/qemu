#!/usr/bin/env python3
"""Exercise joint CPM rate and core power state residency."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import time

import energy_qtest
import energy_window as energy

CPM = 0x10000000
CCU_CSRR = 0x12200040
CPCCR = 0x9A094410
TICK = 50_000_000
KEY = 'cpu_rate_residency'


def workload(qt, ctl, checks, out):
    ctl.close()

    def qtest(command):
        qt.write(command.encode() + b'\n')
        reply = qt.readline().decode()
        assert reply.startswith('OK'), (command, reply)

    def write(address, value):
        qtest(f'writel {address:#x} {value:#x}')

    def set_cores(mask, states):
        write(CCU_CSRR, mask)
        for _ in range(100):
            snap = energy.control(out / 'c.sock', 'power-json')
            if [snap['components'][c]['state'] for c in ('cpu0', 'cpu1')] == states:
                return
        raise AssertionError((mask, snap['components']))

    def window(distribute):
        baseline = energy.snapshot(out / 'c.sock')
        clock_before = energy.control(out / 'c.sock', 'clock-json')
        for divider, off in distribute:
            write(CPM, divider)
            set_cores(3 if off else 2, ['off' if off else 'active', 'off'])
            qtest(f'clock_step {TICK}')
        final = energy.snapshot(out / 'c.sock')
        clock_after = energy.control(out / 'c.sock', 'clock-json')
        summary = energy.window(baseline, final)
        cycles = [clock_after['clocks'][name]['cycles'] - clock_before['clocks'][name]['cycles']
                  for name in ('cpu', 'l2cache')]
        return baseline, final, summary, cycles

    divider = CPCCR | 1
    ce_cpu = 1 << 22
    for value in (CPCCR, divider, divider | ce_cpu, divider):
        write(CPM, value)
        qt.write(f'readl {CPM:#x}\n'.encode())
        status, got = qt.readline().decode().split()
        assert status == 'OK' and int(got, 0) == value
        qt.write(f'readl {CPM + 0xd4:#x}\n'.encode())
        status, got = qt.readline().decode().split()
        assert status == 'OK' and int(got, 0) & 7 == 0
    checks.append('Linux CPU divider commit reads CE_CPU set after CPCSR busy clears')
    write(0x12200F00, 0x80001000)
    before, end, high, high_cycles = window([(CPCCR, False), (CPCCR | 1, True)])
    _, _, low, low_cycles = window([(CPCCR | 1, False), (CPCCR, True)])
    assert high_cycles == low_cycles == [90_000_000, 60_000_000]
    assert high['cpu_active_count_ns'] == low['cpu_active_count_ns'] == [TICK, TICK, 0]
    assert high['components']['cpu0']['state_ns'] == low['components']['cpu0']['state_ns']
    assert [p['cpu_hz'] for p in high[KEY]] == [600_000_000, 1_200_000_000]
    for row, expect in ((high, (0, TICK)), (low, (TICK, 0))):
        assert all(point['l2_hz'] == 600_000_000 for point in row[KEY])
        assert tuple(p['joint_ns'][0][2] for p in row[KEY]) == expect
        assert tuple(p['joint_ns'][2][2] for p in row[KEY]) == expect[::-1]
    checks.append('Same mean CPU/L2 rates and active time preserve different joint exposure')

    write(CPM, (CPCCR & ~0xff) | 0x33)
    set_cores(0, ['active', 'active'])
    both_start = energy.snapshot(out / 'c.sock')
    qtest(f'clock_step {TICK}')
    both_end = energy.snapshot(out / 'c.sock')
    both = energy.window(both_start, both_end)
    point, = both[KEY]
    assert point['cpu_hz'] == point['l2_hz'] == 300_000_000
    assert point['joint_ns'] == [[TICK, 0, 0], [0, 0, 0], [0, 0, 0]]
    checks.append('300 MHz CPU/L2 accounts two active cores with one board time')

    for cd in range(16):
        for l2 in range(5):
            write(CPM, (CPCCR & ~0xff) | (l2 << 4) | cd)
    assert len(energy.control(out / 'c.sock', 'power-json')[KEY]['points']) == 3
    checks.append('Instant rate changes consume no observation buckets')

    overflow_start = energy.snapshot(out / 'c.sock')
    for cd in range(16):
        for l2 in range(5):
            write(CPM, (CPCCR & ~0xff) | (l2 << 4) | cd)
            qtest('clock_step 1000')
    overflow_end = energy.snapshot(out / 'c.sock')
    assert overflow_end['power'][KEY]['overflow_ns'] > overflow_start['power'][KEY]['overflow_ns']
    assert len(overflow_end['power'][KEY]['points']) == 64
    try:
        energy.window(overflow_start, overflow_end)
    except ValueError as exc:
        assert 'overflow' in str(exc), exc
    else:
        raise AssertionError('overflowed CPU rate residency read as complete')
    checks.append('Over-cap CPM points keep the old bins and count overflow time')
    return dict(active_at_1200=high[KEY], active_at_600=low[KEY], both_at_300=both[KEY])


def run_wait(binary, out):
    out.mkdir()
    payload = struct.pack('<I', 0x42000020)  # MIPS WAIT
    kernel = out / 'wait.uImage'
    energy_qtest.boot_fixture(kernel, payload)
    command = [str(binary.resolve()), '-M', 'q2', '-kernel', kernel.name, '-nic', 'none',
               '-display', 'none', '-serial', 'null', '-serial', 'null', '-monitor', 'none',
               '-chardev', 'socket,id=q2ctl,path=c.sock,server=on,wait=off']
    record = dict(passed=False, hardware=False, command=command,
                  binary_sha256=energy_qtest.digest(binary), image_sha256=energy_qtest.digest(kernel))
    try:
        with (out / 'qemu.log').open('xb') as log, subprocess.Popen(
                command, cwd=out, stdout=log, stderr=subprocess.STDOUT) as process:
            try:
                with energy_qtest.attach(process, out / 'c.sock'):
                    pass
                for _ in range(100):
                    start = energy.snapshot(out / 'c.sock')
                    if start['power']['components']['cpu0']['state'] == 'wait':
                        break
                    time.sleep(.02)
                else:
                    raise AssertionError('TCG guest did not execute WAIT')
                time.sleep(.05)
                end = energy.snapshot(out / 'c.sock')
                window = energy.window(start, end)
                row, = window[KEY]
                expected = window['components']['cpu0']['state_ns']['wait']
                assert row['joint_ns'] == [[0, 0, 0], [0, 0, expected], [0, 0, 0]]
                assert expected > 0 and row['cpu_hz'] == 1_200_000_000
                record.update(passed=True, result=window[KEY])
            finally:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)
    finally:
        record['log_sha256'] = energy_qtest.digest(out / 'qemu.log')
        (out / 'result.json').write_text(json.dumps(record, indent=2) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    qtest_out = out / 'qtest'
    qtest_out.mkdir()
    energy_qtest.run(args.binary, qtest_out, __file__,
                     lambda qt, ctl, checks: workload(qt, ctl, checks, qtest_out),
                     inputs=[Path(energy.__file__)])
    run_wait(args.binary, out / 'wait')


if __name__ == '__main__':
    main()
