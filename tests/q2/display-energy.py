#!/usr/bin/env python3
"""Run display and input energy controls on the actual Q2 qtest model."""

import argparse
import json

import energy_qtest
from panel_bus import set_panel_normal, set_panel_supply
import math
from pathlib import Path
import struct

DPU = 0x13050000
PWM = 0x134C0000
DSI_PACKET = 0x1007506C
LCD_GATE = 0x10000020
GPIO = 0x10010000
PERIOD = 19_440_000  # 384 * 405 pixels at 8 MHz
BURST = 1_000_000


def workload(qt, ctl, checks):
    def send(stream, command):
        stream.write(command.encode() + b'\n')
        return stream.readline().decode().strip()

    def qtest(command):
        reply = send(qt, command)
        assert reply.startswith('OK'), (command, reply)
        return reply

    def control(command, expected='ok'):
        reply = send(ctl, command)
        assert reply == expected, (command, reply)

    def read_model(command):
        reply = send(ctl, command)
        assert reply.startswith('ok '), reply
        return json.loads(reply[3:])

    def report():
        result = read_model('power-json')
        assert result['domain'] == 'modeled-battery', result
        return result['components']

    def snapshot():
        return dict(power=read_model('power-json'), radio=read_model('radio'))

    def write(addr, value):
        qtest(f'writel {addr:#x} {value:#x}')

    def step(ns):
        qtest(f'clock_step {ns}')

    def dcs(command):
        write(DSI_PACKET, command << 8 | 5)

    def pin(port, number, high):
        base = GPIO + port * 0x100
        bit = 1 << number
        write(base + (0x44 if high else 0x48), bit)
        write(base + 0x18, bit)  # disable IRQ
        write(base + 0x24, bit)  # GPIO mode
        write(base + 0x38, bit)  # output

    def route_pwm0():
        write(GPIO + 0x200 + 0x18, 1)  # no IRQ
        write(GPIO + 0x200 + 0x38, 1)  # function selector bit 1 clear
        write(GPIO + 0x200 + 0x48, 1)  # function selector bit 0 clear
        write(GPIO + 0x200 + 0x28, 1)  # alternate function

    def check(label, condition):
        assert condition, label
        checks.append(label)

    def used(before, after, component, state):
        return (after[component]['state_ns'].get(state, 0)
                - before[component]['state_ns'].get(state, 0))

    start = report()
    check('independent sources begin in expected states',
          all(start[name]['state'] == state for name, state in {
              'panel': 'off', 'backlight': 'off', 'display-update': 'idle',
              'display-scanout': 'idle', 'touchscreen': 'reset', 'wheel': 'scan',
          }.items()))
    dcs(0x11)
    check('DCS sleep exit leaves an awake blank panel', report()['panel']['state'] == 'blank')
    dcs(0x29)
    step(PERIOD)
    panel_only = report()
    check('DCS panel-on uses panel energy without backlight or frames',
          panel_only['panel']['energy_mj'] > 0
          and all(panel_only[name]['energy_mj'] == 0
                  for name in ('backlight', 'display-update', 'display-scanout')))

    route_pwm0()
    write(PWM + 0xB0, (9374 << 16) | 1)
    write(PWM + 0x20, 1)
    write(PWM + 0x300, 1)
    write(PWM + 0x10, 1)
    check('adjacent PWM endpoint preserves fractional modeled current',
          math.isclose(report()['backlight']['ma'], 30 * 9374 / 9375, abs_tol=1e-9))
    write(PWM + 0xB0, 9375 << 16)
    write(PWM + 0x20, 1)
    check('unrepresentable PWM phase falls back to dark programmed level',
          report()['backlight']['state'] == 'off')
    pin(2, 0, True)
    check('PC00 GPIO high overrides invalid PWM', report()['backlight']['ma'] == 30)
    pin(2, 0, False)

    before_duty = report()
    step(BURST)
    route_pwm0()
    write(PWM + 0xB0, (5 << 16) | 5)
    write(PWM + 0x20, 1)
    step(BURST)
    write(PWM + 0xB0, (3 << 16) | 1)   # staged, still 50% until UP
    step(2 * BURST)
    write(PWM + 0x20, 1)
    step(4 * BURST)
    write(GPIO + 0x200 + 0x44, 1)  # alternate function 1 (not PWM0)
    step(8 * BURST)
    pin(2, 0, True)
    step(16 * BURST)
    pin(2, 0, False)
    step(32 * BURST)
    after_duty = report()
    check('effective duty integrates GPIO endpoints, mux and only latched PWM state',
          math.isclose(after_duty['backlight']['duty_ns'] - before_duty['backlight']['duty_ns'],
                       20.5 * BURST, abs_tol=1e-6)
          and used(before_duty, after_duty, 'backlight', 'on') == 23 * BURST)

    route_pwm0()
    disabled = report()
    write(PWM + 0x300, 0)
    step(2 * BURST)
    check('output disable excludes duty despite a configured period',
          report()['backlight']['duty_ns'] == disabled['backlight']['duty_ns'])
    pin(2, 0, False)

    write(0x10000064, (2 << 30) | 2)  # EXCLK / 3
    write(DPU + 0x9000, (20 << 16) | 384)
    write(DPU + 0x9004, (2 << 16) | 405)
    frame = [0x100000, (375 << 16) | 320, 4, 0, 320, 0x101000, 0, 0, 0, 0x10, 0]
    layer = [(375 << 16) | 320, 0x400FF, 0x200000, 0, 0, 0, 0, 0, 0, 320, 0, 0]
    for address, words in ((0x100000, frame), (0x101000, layer)):
        data = struct.pack('<' + 'I' * len(words), *words)
        qtest(f'write {address:#x} {len(data)} 0x{data.hex()}')
    qtest('memset 0x200000 480000 0x23')
    write(DPU, 0x100000)
    write(DPU + 4, 1)
    step(PERIOD - 1)
    before = report()
    check('uncompleted frame has no scanout charge', before['display-scanout']['energy_mj'] == 0)
    step(1 + BURST)
    first = report()
    check('first frame charges scanout and update with the backlight dark',
          first['backlight']['state'] == 'off'
          and used(before, first, 'display-scanout', 'refresh') == BURST
          and used(before, first, 'display-update', 'changed') == BURST)
    step(PERIOD)
    static = report()
    check('static refresh charges scanout without a second changed frame',
          used(first, static, 'display-scanout', 'refresh') == BURST
          and static['display-update']['energy_mj'] == first['display-update']['energy_mj'])
    write(0x200000, 0x35353535)
    step(PERIOD)
    changed = report()
    check('in-place guest pixel writes count without a page flip',
          used(static, changed, 'display-update', 'changed') == BURST
          and changed['display-update']['energy_mj'] > static['display-update']['energy_mj'])
    write(LCD_GATE, 1 << 23)
    step(PERIOD * 2)
    gated = report()
    check('LCD clock gate prevents further frame charges',
          gated['display-scanout']['energy_mj'] == changed['display-scanout']['energy_mj'])
    write(DPU + 0x2000, 1)
    write(LCD_GATE, 0)
    step(PERIOD * 2)
    stopped = report()
    check('stopped DPU remains idle while the panel stays on',
          stopped['display-scanout']['energy_mj'] == gated['display-scanout']['energy_mj']
          and stopped['panel']['state'] == 'on')
    write(0x100008, 5)  # direct output with descriptor stop
    write(0x200000, 0x46464646)
    write(DPU + 4, 1)
    step(PERIOD)
    one_shot = report()
    check('a completed one-shot frame starts both attributed bursts',
          one_shot['display-scanout']['state'] == 'refresh'
          and one_shot['display-update']['state'] == 'changed')
    step(BURST)
    settled = report()
    check('both one-shot bursts settle with no additional frame',
          used(stopped, settled, 'display-scanout', 'refresh') == BURST
          and used(stopped, settled, 'display-update', 'changed') == BURST
          and settled['display-scanout']['state'] == settled['display-update']['state'] == 'idle')
    write(0x100008, 4)
    write(0x200000, 0x57575757)
    write(DPU + 4, 1)
    step(PERIOD)
    write(DPU + 0x2000, 1)
    check('quick stop cancels outstanding display pulses',
          all(report()[name]['state'] == 'idle' for name in ('display-scanout', 'display-update')))
    dcs(0x28)
    check('DCS display-off blanks the panel', report()['panel']['state'] == 'blank')
    dcs(0x10)
    check('DCS sleep removes panel current', report()['panel']['ma'] == 0)
    dcs(0x11)
    dcs(0x29)
    pin(0, 13, False)
    dcs(0x29)
    check('panel reset clears display and suppresses DCS wake', report()['panel']['state'] == 'off')
    pin(0, 13, True)

    set_panel_supply(write, True)
    set_panel_normal(write, step)
    before = report()
    control('touchscreen down')
    step(PERIOD)
    contact = report()
    check('separate touchscreen contact accrues touch residency and energy',
          used(before, contact, 'touchscreen', 'touch') == PERIOD
          and contact['touchscreen']['energy_mj'] > before['touchscreen']['energy_mj']
          and contact['wheel']['state'] == 'scan')
    control('touchscreen up')
    check('touchscreen up resumes scanning', report()['touchscreen']['state'] == 'scan')
    control('touchscreen down')
    pin(0, 14, False)
    control('touchscreen down', 'error: touchscreen unavailable during reset or boot')
    check('PA14 assertion removes touch current, with wheel unaffected',
          report()['touchscreen']['state'] == 'reset' and report()['wheel']['state'] == 'scan')
    pin(0, 14, True)
    set_panel_normal(write, step)
    check('PA14 deassertion leaves no stale touch', report()['touchscreen']['state'] == 'scan')

    control('wheel spin 1 200 100')
    step(60_000_000)
    spinning = report()
    check('real wheel spin holds contact without changing touchscreen state',
          spinning['wheel']['state'] == 'touch'
          and used(contact, spinning, 'wheel', 'touch') == 60_000_000
          and spinning['touchscreen']['state'] == 'scan')
    control('wheel up')
    step(100_000_000)
    check('wheel release cancels remaining spin and restores scan', report()['wheel']['state'] == 'scan')
    control('wheel 70')
    pin(1, 20, False)
    control('wheel spin 1 200 100')
    step(120_000_000)
    check('wheel reset cuts touch current and suppresses new spins', report()['wheel']['state'] == 'reset')
    pin(1, 20, True)
    finish = report()
    check('wheel reset release returns to scanning with no stale touch',
          finish['wheel']['state'] == 'scan' and finish['wheel']['energy_mj'] > 0)
    # Later projection uses the actual zero-duty and mid-duty static scanout.
    # A 350 * 381 timing envelope at 8 MHz produces approximately 60 Hz.
    control('radio wifi off')
    control('radio bt off')
    write(DPU + 0x9000, (20 << 16) | 350)
    write(DPU + 0x9004, (2 << 16) | 381)
    dcs(0x11)
    dcs(0x29)
    write(DPU + 4, 1)
    step(50 * BURST)
    zero_start = snapshot()
    step(1000 * BURST)
    zero_end = snapshot()
    route_pwm0()
    write(PWM + 0xB0, (52544 << 16) | 47456)
    write(PWM + 0x20, 1)
    write(PWM + 0x300, 1)
    step(50 * BURST)
    mid_start = snapshot()
    step(1000 * BURST)
    mid_end = snapshot()
    for name, a, b, duty in (('zero', zero_start, zero_end, 0),
                             ('mid', mid_start, mid_end, 0.52544)):
        check(f'RF-off static {name} qtest exposes actual duty and approximately 60 Hz scanout',
              math.isclose(b['power']['components']['backlight']['duty_ns'] -
                           a['power']['components']['backlight']['duty_ns'], duty * 1e9, abs_tol=1e-5)
              and 55 * BURST <= used(a['power']['components'], b['power']['components'],
                                      'display-scanout', 'refresh') <= 65 * BURST)
    return dict(initial=start, final=finish,
                static_rf_off=dict(zero=dict(start=zero_start, end=zero_end),
                                   mid=dict(start=mid_start, end=mid_end)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    energy_qtest.run(args.binary, out, __file__, workload)


if __name__ == '__main__':
    main()
