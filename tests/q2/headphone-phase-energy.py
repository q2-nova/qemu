#!/usr/bin/env python3
"""Exercise four real QEMU codec endpoints and their settings residency."""
import argparse
from pathlib import Path
import struct

import energy_qtest
import energy_window as energy

CPM = 0x10000000
GPIO = 0x10010100
I2C = 0x10055000
AUDIO = 0x134D0000
ADDRESSES = range(0x30, 0x34)
STREAM_NS = 100_000_000


def workload(qt, ctl, checks, out):
    ctl.close()

    def command(text):
        qt.write(text.encode() + b'\n')
        reply = qt.readline().decode().strip()
        assert reply.startswith('OK'), (text, reply)
        return reply[2:].strip()

    def write(addr, value):
        command(f'writel {addr:#x} {value:#x}')

    def read(addr):
        return int(command(f'readl {addr:#x}'), 0)

    def step(ns=None):
        command('clock_step' if ns is None else f'clock_step {ns}')

    def pin(number, high):
        for offset in (0x44 if high else 0x48, 0x18, 0x24, 0x38):
            write(GPIO + offset, 1 << number)

    def codec(address, reg, value):
        for offset, data in ((0x6c, 0), (4, address), (0x6c, 1)):
            write(I2C + offset, data)
        for byte in [*reg.to_bytes(3, 'big'), 0, value | 0x200]:
            write(I2C + 0x10, byte)
            for _ in range(30):
                if not read(I2C + 0x74):
                    break
                step()
            else:
                raise AssertionError('I2C TX FIFO did not drain')
        assert not read(I2C + 0x80)

    def snap():
        return energy.snapshot(out / 'c.sock')

    def streamed(report):
        return report['components']['dac']['state_ns'].get('streaming', 0)

    def streaming_rows(report):
        """Each endpoint's streaming buckets, without the activity field."""
        return [{tuple(v for k, v in row.items() if k not in ('activity', 'ns')): row['ns']
                 for row in endpoint['residency'] if row['activity'] == 'streaming'}
                for endpoint in report['headphone_settings']]

    def stream_window():
        start = snap()
        step(STREAM_NS)
        return energy.window(start, snap())

    pin(1, True)
    pin(14, False)
    pin(10, False)
    step(2_000_000)
    for address in ADDRESSES:
        codec(address, 0x020000, 0xae)
        codec(address, 0x090003, 0)
    before = snap()
    step(1_000_000)
    idle = energy.window(before, snap())
    assert streamed(idle) == 0 and streaming_rows(idle) == [{}] * 4
    checks.append('Held endpoints accrue no streaming residency')

    write(CPM + 0x7c, (1 << 29) | (32 << 20) | 12500)
    for offset, value in (
        (0x6014, 0x20311), (0x6018, (1 << 16) | 3), (0x6024, 8),
        (0x4020, 9 << 10), (0x4028, 9 << 5), (0x4000, 1 << 9),
        (0x1000, 1), (0x1008, 1 << 16), (0x1004, 1), (0x2000, 0x1301),
        (0x14, 0x100000),
    ):
        write(AUDIO + offset, value)
    descriptor = struct.pack('<4I', 0x100, 0x200000, 0x100000, 4096)
    command(f'write 0x100000 16 0x{descriptor.hex()}')
    write(AUDIO + 8, 1)

    currents = []
    settings = {}
    # (label, class H register, HP_OUT register, attenuation steps,
    #  expected full_scale_code, class_h_code, hv_en, plus_1db_en)
    for name, class_h, hp_out, attenuation, expect in (
        ('0.5 Vrms fixed VCP', 0x08, 0x00, 28, (0, 2, False, False)),
        ('1 Vrms adaptive', 0x1c, 0x10, 40, (1, 7, False, False)),
        ('1.73 Vrms HV', 0x1e, 0x30, 40, (3, 7, True, False)),
        ('2 Vrms HV +1 dB', 0x1e, 0x31, 40, (3, 7, True, True)),
    ):
        for address in ADDRESSES:
            for reg, value in ((0x0b0000, class_h), (0x080000, hp_out),
                               (0x090001, attenuation), (0x090002, attenuation)):
                codec(address, reg, value)
        start = snap()
        step(STREAM_NS)
        end = snap()
        report = energy.window(start, end)
        assert streamed(report) == STREAM_NS
        for endpoint, address in zip(report['headphone_settings'], ADDRESSES, strict=True):
            row, = endpoint['residency']
            assert endpoint['address'] == address
            assert row['activity'] == 'streaming' and row['ns'] == STREAM_NS
            assert (row['full_scale_code'], row['class_h_code'], row['hv_en'], row['plus_1db_en']) == expect
            assert row['attenuation_left_centidb'] == row['attenuation_right_centidb'] == attenuation * 50
            assert row['pcm_mute_code'] == 0 and not row['hpin_en']
        settings[name] = report['headphone_settings']
        currents.append(end['power']['components']['dac']['ma'])
        checks.append(f'{name}: four endpoints hold one setting for the board streaming interval')
    assert currents == [31] * 4

    # HP_OUT_CTL_1 bit 3 controls HPIN independently of the internal
    # converter's power-down bit.
    for address in ADDRESSES:
        codec(address, 0x080000, 0x39)
    report = stream_window()
    assert all(key[-1] for rows in streaming_rows(report) for key in rows)
    checks.append('HPIN enable is recorded in streaming residency')
    for address in ADDRESSES:
        codec(address, 0x020000, 0xbe)
    step(2_000_000)
    bypass = stream_window()
    assert streaming_rows(bypass) == [{}] * 4
    for endpoint in bypass['headphone_settings']:
        row, = endpoint['residency']
        assert row['hpin_en'] and row['ns'] == STREAM_NS
    checks.append('HPIN has independent residency with the internal DAC off')
    for address in ADDRESSES:
        codec(address, 0x080000, 0x31)
        codec(address, 0x020000, 0xae)

    codec(0x30, 0x080000, 0x30)
    rows = streaming_rows(stream_window())
    assert all(len(r) == 1 for r in rows) and rows[0] != rows[1] and rows[1] == rows[2] == rows[3]
    checks.append('One endpoint with a different setting has its own residency')
    codec(0x30, 0x080000, 0x31)
    codec(0x30, 0x020000, 0xbe)
    step(2_000_000)
    report = stream_window()
    rows = streaming_rows(report)
    assert streamed(report) == STREAM_NS and rows[0] == {} and all(sum(r.values()) == STREAM_NS for r in rows[1:])
    checks.append('A powered-down endpoint does not stream while the board does')
    codec(0x30, 0x020000, 0xae)
    for address in ADDRESSES:
        codec(address, 0x090001, 41)
    for endpoint in stream_window()['headphone_settings']:
        row, = endpoint['residency']
        assert (row['attenuation_left_centidb'], row['attenuation_right_centidb']) == (2000, 2050)
    checks.append('Left and right PCM attenuation are recorded separately')
    for address in ADDRESSES:
        codec(address, 0x090001, 40)
        codec(address, 0x090003, 1)
    for endpoint in stream_window()['headphone_settings']:
        row, = endpoint['residency']
        assert row['pcm_mute_code'] == 1
    checks.append('PCM mute is recorded in residency')

    start = snap()
    pin(14, True)
    step(2_000_000)
    try:
        energy.window(start, snap())
    except ValueError as exc:
        assert 'reset' in str(exc), exc
    else:
        raise AssertionError('codec reset inside a window was not detected')
    checks.append('Codec reset starts a new residency generation')

    pin(14, False)
    step(2_000_000)
    codec(0x30, 0x020000, 0xae)
    start = snap()
    for attenuation in range(256):
        codec(0x30, 0x090001, attenuation)
        step(1000)
    end = snap()
    audit = next(e['headphone_settings'] for e in end['power']['headphone_settings'] if e['address'] == 0x30)
    assert len(audit['residency']) == 256 and audit['residency_overflow_ns'] > 0
    try:
        energy.window(start, end)
    except ValueError as exc:
        assert 'overflow' in str(exc), exc
    else:
        raise AssertionError('endpoint residency overflow was not detected')
    checks.append('Over-cap endpoint settings count overflow time')
    return dict(settings=settings)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    energy_qtest.run(args.binary, out, __file__,
                     lambda qt, ctl, checks: workload(qt, ctl, checks, out),
                     inputs=[Path(energy.__file__)])


if __name__ == '__main__':
    main()
