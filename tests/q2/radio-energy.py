#!/usr/bin/env python3
"""Exercise Q2 GPIO and external UART0 energy on the integrated qtest machine."""

import argparse
import json

import energy_qtest
from pathlib import Path
import struct


GPIO_D = 0x10010300
UART0 = 0x10030000
CLKGR0 = 0x10000020
CHARACTER_NS = 100_000
TAIL_MS = 8650


def send(connection, command, prefix):
    connection.write(command.encode() + b'\n')
    reply = connection.readline().decode().strip()
    assert reply == prefix or reply.startswith(prefix + ' '), (command, reply)
    return reply[len(prefix):].strip()


def workload(qt, ctl, checks):
    def write(address, value):
        send(qt, f'writel {address:#x} {value:#x}', 'OK')

    def read(address):
        return int(send(qt, f'readl {address:#x}', 'OK'), 0)

    def step(ns):
        send(qt, f'clock_step {ns}', 'OK')

    def control(command):
        return send(ctl, command, 'ok')

    def radio():
        return json.loads(control('radio'))

    def power():
        return json.loads(control('power-json'))['components']

    def check(label, condition):
        assert condition, label
        checks.append(label)

    initial = radio()
    initial_power = power()
    check('unmodeled radios are present before any fixture overrides',
          initial['wl_enable'] == initial['bt_enable'] == -1 and
          all(initial_power[c]['state'] == 'unmodeled' for c in ('wifi', 'bluetooth')))
    both = (1 << 1) | (1 << 20)
    write(GPIO_D + 0x48, both)  # raw output low
    write(GPIO_D + 0x18, both)  # disable IRQ
    write(GPIO_D + 0x24, both)  # GPIO mask
    write(GPIO_D + 0x38, both)  # GPIO outputs
    disabled = radio()
    check('actively driving both disable pins low selects off',
          disabled['wl_enable'] == disabled['bt_enable'] == 0 and
          disabled['wifi_mode'] == disabled['bt_mode'] == 'off')
    off = power()
    step(1_000_000)
    check('disabled radios have zero incremental energy',
          all(power()[c]['energy_mj'] == off[c]['energy_mj'] for c in ('wifi', 'bluetooth')))
    write(GPIO_D + 0x44, both)
    enabled = radio()
    step(1_000_000)
    on = power()
    check('guest drives both high and both enabled estimates draw current',
          enabled['wl_enable'] == enabled['bt_enable'] == 1 and
          enabled['wifi_mode'] == enabled['bt_mode'] == 'enabled' and
          all(on[c]['energy_mj'] > off[c]['energy_mj'] for c in ('wifi', 'bluetooth')))
    control('radio wifi lps')
    control('radio bt scan')
    step(1_000_000)
    control('radio bt connect')
    step(1_000_000)
    control('radio bt a2dp')
    modes = power()
    check('BT scan/connect dwell and declared RNDIS baseline reach power report',
          modes['wifi']['state'] == 'lps' and modes['bluetooth']['state'] == 'a2dp'
          and modes['bluetooth']['state_ns']['scan'] == 1_000_000
          and modes['bluetooth']['state_ns']['connect'] == 1_000_000)

    # 24 MHz / 16 / divisor 15 = 100 kbaud, 8N1.
    write(UART0 + 12, 0x83)
    write(UART0, 15)
    write(UART0 + 4, 0)
    write(UART0 + 12, 3)
    start_radio = radio()
    before = power()
    step(CHARACTER_NS)
    silent = power()
    check('equal A2DP dwell with zero UART bytes has zero incremental charge',
          silent['bluetooth']['state'] == before['bluetooth']['state'] == 'a2dp'
          and silent['bt-uart']['energy_mj'] == before['bt-uart']['energy_mj']
          and radio()['bt_uart_tx_bytes'] == start_radio['bt_uart_tx_bytes'])

    write(UART0, 0x53)
    half = CHARACTER_NS // 2
    step(half)
    in_flight = radio()
    check('external shift charges current before it completes a byte',
          power()['bt-uart']['state'] == 'tx'
          and in_flight['bt_uart_tx_bytes'] == start_radio['bt_uart_tx_bytes'])
    gate = read(CLKGR0)
    write(CLKGR0, gate | (1 << 14))
    gated = power()
    step(2 * CHARACTER_NS)
    check('clock gating pauses energy and completion',
          power()['bt-uart']['state'] == 'idle'
          and power()['bt-uart']['energy_mj'] == gated['bt-uart']['energy_mj']
          and radio()['bt_uart_tx_bytes'] == start_radio['bt_uart_tx_bytes'])
    write(CLKGR0, gate)
    step(half)
    tx = power()
    completed = radio()
    check('resuming completes exactly one byte and only charges shift time',
          completed['bt_uart_tx_bytes'] - start_radio['bt_uart_tx_bytes'] == 1
          and completed['bt_uart_tx_nominal_ns'] -
          start_radio['bt_uart_tx_nominal_ns'] == CHARACTER_NS
          and tx['bt-uart']['state_ns']['tx'] == CHARACTER_NS
          and tx['bt-uart']['energy_mj'] > silent['bt-uart']['energy_mj']
          and tx['bluetooth']['state'] == silent['bluetooth']['state'])

    write(UART0 + 16, 0x10)
    write(UART0, 0x31)
    step(CHARACTER_NS)
    check('internal loopback reaches guest RX without external radio attribution',
          read(UART0) == 0x31 and
          radio()['bt_uart_tx_bytes'] == completed['bt_uart_tx_bytes'] and
          power()['bt-uart']['energy_mj'] == tx['bt-uart']['energy_mj'])
    return {'initial': initial, 'final': radio(), 'final_power': power()}


def rndis_workload(qt, ctl, checks, *, tail=False):
    """Minimal buffer-DMA gadget with ARP against SLIRP's local gateway."""
    cpm, usb = 0x10000000, 0x13500000
    setup, data, incoming = 0x100000, 0x101000, 0x102000
    direction_in, direction_out = 0x900, 0xB00

    def q(command):
        return send(qt, command, 'OK')

    def control(command):
        return send(ctl, command, 'ok')

    def write(address, value):
        q(f'writel {address:#x} {value:#x}')

    def read(address):
        return int(q(f'readl {address:#x}'), 0)

    def put(address, payload):
        q(f'write {address:#x} {len(payload)} 0x{payload.hex()}')

    def get(address, length):
        return bytes.fromhex(q(f'read {address:#x} {length}').removeprefix('0x'))

    def step(ms=1):
        q(f'clock_step {ms * 1_000_000}')

    def arm(direction, ep, address, length):
        base = usb + direction + 32 * ep
        write(base + 0x08, 0xFFFFFFFF)
        write(base + 0x10, (1 << 19) | length)
        write(base + 0x14, address)
        write(base, (1 << 31) | (1 << 26) | ((2 << 18 | 512) if ep else 0))

    def wait_endpoint(direction, ep, bit):
        status = usb + direction + 32 * ep + 8
        for _ in range(70):
            if read(status) & bit:
                return
            step()
        raise AssertionError((direction, ep, bit, control('usb')))

    def response(request, payload=None):
        arm(direction_out, 0, setup, 8)
        wait_endpoint(direction_out, 0, 1 << 3)
        packet = get(setup, 8)
        assert (packet[0], packet[1]) == request, packet.hex()
        length = int.from_bytes(packet[6:], 'little')
        if packet[0] & 0x80:
            assert payload and len(payload) <= length
            put(data, payload)
            arm(direction_in, 0, data, len(payload))
            wait_endpoint(direction_in, 0, 1)
            arm(direction_out, 0, data, 0)
            wait_endpoint(direction_out, 0, 1)
        else:
            if length:
                arm(direction_out, 0, data, length)
                wait_endpoint(direction_out, 0, 1)
            arm(direction_in, 0, data, 0)
            wait_endpoint(direction_in, 0, 1)

    for offset, clear, set_ in ((0x20, 1 << 3, 0), (0x24, 1 << 23, 1 << 7),
                                (0x3C, 1 << 22, 0), (0x48, 1 << 21, 0),
                                (0xC4, 1 << 12, 0)):
        write(cpm + offset, (read(cpm + offset) & ~clear) | set_)
    write(usb + 0x804, 0)
    config = bytes([
        9, 2, 32, 0, 1, 1, 0, 0x80, 25,
        9, 4, 0, 0, 2, 0x0A, 0, 0, 0,
        7, 5, 0x81, 2, 0, 2, 0,
        7, 5, 0x01, 2, 0, 2, 0,
    ])
    mac = b'\x52\x54\x00\x12\x34\x56'
    response((0x80, 6), b'\x12\x01' + bytes(16))
    response((0, 5))
    response((0x80, 6), config[:9])
    response((0x80, 6), config)
    response((0, 9))
    for operation in (2, 4, 5):
        response((0x21, 0))
        reply = (struct.pack('<6I', 0x80000004, 30, 2, 0, 6, 16) + mac
                 if operation == 4 else struct.pack('<4I', 0x80000000 | operation,
                                                      16, 1, 0))
        response((0xA1, 1), reply)
    step(4)
    assert 'rndis=1' in control('usb')
    checks.append('Q2 USB host enumerates generated RNDIS gadget')

    def arp(local):
        frame = (b'\xff' * 6 + mac + b'\x08\x06' +
                 bytes.fromhex('0001080006040001') + mac + bytes([10, 0, 2, local])
                 + bytes(6) + bytes([10, 0, 2, 2]))
        packet = struct.pack('<11I', 1, 44 + len(frame), 36, len(frame),
                             0, 0, 0, 0, 0, 0, 0) + frame
        put(data, packet)
        arm(direction_out, 1, incoming, 512)
        arm(direction_in, 1, data, len(packet))
        wait_endpoint(direction_in, 1, 1)
        wait_endpoint(direction_out, 1, 1)
        ethernet_size = int.from_bytes(get(incoming + 12, 4), 'little')
        ethernet = get(incoming + 44, ethernet_size)
        assert ethernet[:6] == mac and ethernet[12:14] == b'\x08\x06'
        assert ethernet[20:22] == b'\x00\x02'  # ARP reply
        step()
        return len(frame), ethernet_size

    first_sizes = arp(15)
    before = json.loads(control('radio'))
    assert before['tx_excluded'] == before['rx_excluded'] == 1
    assert (before['tx_bytes'], before['rx_bytes']) == first_sizes
    checks.append('bridged ARP traffic is observed but excluded by default')
    control('radio wifi lps')
    sizes = arp(16)
    after = json.loads(control('radio'))
    modeled = json.loads(control('power-json'))['components']['wifi']
    assert after['tx_modeled'] == after['rx_modeled'] == 1
    assert after['tx_bytes'] - before['tx_bytes'] == sizes[0]
    assert after['rx_bytes'] - before['rx_bytes'] == sizes[1]
    assert not (after['pending_ns'] or after['overflow_frames'] or after['interrupted_ns'])
    assert modeled['state'] == 'lps' and modeled['energy_mj'] > 0
    assert all(modeled['state_ns'][state] == size * 8000 // 24
               for state, size in zip(('tx', 'rx'), sizes))
    checks.append('one ARP exchange charges exact modeled TX and RX link residency')
    result = {'before': before, 'after': after, 'wifi_power': modeled}
    assert after['wifi_tail_activity_triggers'] == 0
    assert after['wifi_tail_remaining_ns'] == 0
    if not tail:
        send(ctl, 'radio wifi tail', 'error: tail requires wifi lps and an enabled bounded tail profile')
        return result

    # One ARP exchange (84 bytes) is below the artificial 120-byte threshold.
    # Separate exchanges lose credit; consecutive exchanges cross it.
    step(1010)
    arp(17)
    assert json.loads(control('radio'))['wifi_tail_activity_triggers'] == 0
    arp(18)
    started = json.loads(control('radio'))
    assert started['wifi_tail_activity_triggers'] == 1
    left = started['wifi_tail_remaining_ns']
    planned_ns = TAIL_MS * 1_000_000
    assert planned_ns - 20_000_000 < left <= planned_ns

    def output():
        return json.loads(control('power-json'))['components']['wifi']
    active = output()
    assert active['state'] == 'tail' and active['ma'] == modeled['ma']
    q(f'clock_step {left - 1}')
    assert output()['state'] == 'tail'
    q('clock_step 1')
    expired = output()
    assert expired['state'] == 'lps'
    assert expired['state_ns']['tail'] - active['state_ns']['tail'] == left
    checks.append('Real isolated RNDIS traffic stays LPS; burst reaches a timed nonoverlapping tail')

    control('radio wifi lps')
    control('radio wifi tail')
    step(60)
    control('radio wifi tail')
    before_arp = output()
    assert json.loads(control('radio'))['wifi_tail_remaining_ns'] == planned_ns
    arp(19)
    paused = output()
    after_arp = json.loads(control('radio'))
    assert after_arp['wifi_tail_activity_triggers'] == 1
    assert after_arp['wifi_tail_explicit_triggers'] == 2
    assert paused['state'] == 'tail'
    busy_ns = sum(paused['state_ns'][state] - before_arp['state_ns'][state] for state in ('tx', 'rx'))
    hold = paused['state_ns']['tail'] - before_arp['state_ns']['tail']
    assert busy_ns + hold == planned_ns - after_arp['wifi_tail_remaining_ns']
    assert busy_ns > 0
    control('radio wifi cam')
    assert output()['state'] == 'cam' and json.loads(control('radio'))['wifi_tail_remaining_ns'] == 0
    step(200)
    assert output()['state'] == 'cam'
    checks.append('Explicit retrigger extends the hold; real RX/TX replaces tail; CAM cancels timer')
    result['tail'] = dict(started=started, expired=expired, before_arp=before_arp,
                          after_arp=after_arp, busy_exposure_ns=busy_ns)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--rndis', action='store_true')
    parser.add_argument('--tail', action='store_true', help='use the opt-in WLAN tail test profile')
    args = parser.parse_args()
    out = args.out.resolve()
    if args.tail and not args.rndis:
        parser.error('--tail requires --rndis')
    out.mkdir(parents=True)
    inputs = []
    machine = 'q2'
    if args.tail:
        profile = out / 'model.txt'
        profile.write_text(f'wifi_tail_ms {TAIL_MS}\nwifi_tail_trigger_bytes 120\nwifi_tail_window_ms 1000\n')
        inputs.append(profile)
        machine += ',power-model=model.txt'

    def run_rndis(qt, ctl, checks):
        return rndis_workload(qt, ctl, checks, tail=args.tail)

    energy_qtest.run(args.binary, out, __file__, run_rndis if args.rndis else workload,
                     machine=machine, nic='user,restrict=on' if args.rndis else 'none', inputs=inputs)


if __name__ == '__main__':
    main()
