#!/usr/bin/env python3
"""Check RTL8733BS replay through linked QEMU's real control socket."""

import argparse
import json
from pathlib import Path

import energy_qtest


SECOND = 1_000_000_000


def send(connection, command, prefix):
    connection.write(command.encode() + b'\n')
    reply = connection.readline().decode().strip()
    assert reply == prefix or reply.startswith(prefix + ' '), (command, reply)
    return reply[len(prefix):].strip()


def workout(qt, ctl, checks, enabled):
    def control(command, prefix='ok'):
        return send(ctl, command, prefix)

    def step(ns):
        send(qt, f'clock_step {ns}', 'OK')

    def wifi():
        return json.loads(control('power-json'))['components']['wifi']

    def radio():
        return json.loads(control('radio'))

    control('radio wifi lps')
    assert radio()['wifi_watchdog_enabled'] is enabled
    start = wifi()['state_ns']
    if not enabled:
        control('radio wifi-frame rx-unicast 54', 'error:')
        step(14 * SECOND)
        end = wifi()
        assert end['state'] == 'lps' and end['state_ns']['lps'] - start['lps'] == 14 * SECOND
        assert radio()['wifi_watchdog_ticks'] == 0
        checks.append('Default rejects frame replay and preserves LPS residency')
        return dict(default=end, radio=radio())

    assert radio()['wifi_source'] == 'rtl8733bs-frame-replay'
    step(4 * SECOND)
    assert wifi()['state_ns']['lps'] - start['lps'] == 4 * SECOND
    assert radio()['wifi_watchdog_ticks'] == 2
    checks.append('Opt-in no-frame sham stays LPS for two watchdog ticks')

    control('radio wifi lps')
    start = wifi()['state_ns']
    for direction in ('rx-unicast', 'tx', 'rx-unicast', 'tx', 'rx-unicast'):
        control(f'radio wifi-frame {direction} 54')
        step(SECOND // 10)
    step(3 * SECOND // 2 - 1)
    assert wifi()['state'] == 'lps'
    step(1)
    assert wifi()['state'] == 'cam'
    step(2 * SECOND - 1)
    assert wifi()['state'] == 'cam'
    step(1)
    after = wifi()
    assert after['state'] == 'lps'
    small = {name: ns - start.get(name, 0) for name, ns in after['state_ns'].items()}
    assert small['cam'] == 2 * SECOND and small['rx'] > 0 and small['tx'] > 0
    assert sum(small.values()) == 4 * SECOND
    checks.append('Small frames trigger precisely one 2-second CAM interval with exclusive airtime')

    heavy = {}
    for direction, state in (('rx-unicast', 'rx'), ('tx', 'tx')):
        control('radio wifi lps')
        start = wifi()['state_ns']
        before = radio()
        for _ in range(40):
            for size in (*([1460] * 11), 324):
                control(f'radio wifi-frame {direction} {size}')
            step(SECOND // 8)
        assert wifi()['state'] == 'cam'
        for _ in range(4):
            step(2 * SECOND)
            assert wifi()['state'] == 'cam'
        step(SECOND - 1)
        assert wifi()['state'] == 'cam'
        step(1)
        after = wifi()
        counts = radio()
        assert after['state'] == 'lps'
        key = f'wifi_watchdog_{state}_frames'
        assert counts[key] - before[key] == 480
        delta = {name: ns - start.get(name, 0) for name, ns in after['state_ns'].items()}
        assert sum(delta.values()) == 14 * SECOND
        assert delta[state] > 0 and delta.get("tail", 0) == 0
        heavy[state] = delta
    checks.append('Heavy RX and TX each return to LPS at 14 seconds without overlapping tail power')
    return dict(small_state_ns=small, heavy_state_ns=heavy, radio=radio())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--watchdog', action='store_true')
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    machine = 'q2'
    inputs = []
    if args.watchdog:
        profile = out / 'model.txt'
        profile.write_text('wifi_lps_watchdog 1\n')
        machine += ',power-model=model.txt'
        inputs.append(profile)
    energy_qtest.run(
        args.binary, out, __file__,
        lambda qt, ctl, checks: workout(qt, ctl, checks, args.watchdog),
        machine=machine, inputs=inputs,
    )


if __name__ == '__main__':
    main()
