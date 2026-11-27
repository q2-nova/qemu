#!/usr/bin/env python3
"""Exercise storage and codec power attribution through Q2 qtest MMIO."""

import argparse
import json

import energy_qtest
from pathlib import Path
import socket
import struct

CPM = 0x10000000
GPIO = 0x10010000
I2C = 0x10055000
SFC = 0x13440000
MSC = 0x13490000
AUDIO = 0x134D0000


def run(qt, ctl, checks, qmp_path):
    def send(stream, command):
        stream.write(command.encode() + b'\n')
        return stream.readline().decode().strip()

    def qtest(command):
        reply = send(qt, command)
        assert reply.startswith('OK'), (command, reply)
        return reply[2:].strip()

    def write(addr, value, size='l'):
        qtest(f'write{size} {addr:#x} {value:#x}')

    def read(addr, size='l'):
        return int(qtest(f'read{size} {addr:#x}'), 0)

    def step(ns=None):
        qtest('clock_step' if ns is None else f'clock_step {ns}')

    def model(command):
        reply = send(ctl, command)
        assert reply.startswith('ok '), reply
        return json.loads(reply[3:])

    def power():
        return model('power-json')['components']

    def snapshot():
        return dict(power=model('power-json'), radio=model('radio'))

    def state(label, **expected):
        components = power()
        actual = {name: components[name]['state'] for name in expected}
        assert actual == expected, (label, expected, actual)
        checks.append(label)

    def current(label, name, ma):
        actual = power()[name]['ma']
        assert actual == ma, (label, ma, actual)
        checks.append(label)

    def pin(port, number, high):
        base = GPIO + port * 0x100
        bit = 1 << number
        write(base + (0x44 if high else 0x48), bit)
        write(base + 0x18, bit)
        write(base + 0x24, bit)
        write(base + 0x38, bit)

    state('Unconfigured rails have no SD or DAC draw', sd='off', dac='off', nand='idle')
    for command in ('radio wifi off', 'radio bt off'):
        assert send(ctl, command) == 'ok'
    write(0x12200F00, 0x80001000)

    def wait_active(count):
        for _ in range(250):
            states = power()
            if sum(states[name]['state'] == 'active' for name in ('cpu0', 'cpu1')) == count:
                return
        raise AssertionError(f'CCU did not settle to {count} active modeled cores')

    single_start = snapshot()
    step(1_000_000)
    single_end = snapshot()
    write(0x12200040, 0)
    wait_active(2)
    dual_start = snapshot()
    step(2_000_000)
    dual_end = snapshot()
    write(0x12200040, 3)
    wait_active(0)
    off_start = snapshot()
    step(3_000_000)
    off_end = snapshot()
    write(0x12200040, 2)
    wait_active(1)
    for label, earlier, later, expected in (
            ('single', single_start, single_end, [0, 1_000_000, 0]),
            ('dual', dual_start, dual_end, [0, 0, 2_000_000]),
            ('off', off_start, off_end, [3_000_000, 0, 0])):
        actual = [b-a for a,b in zip(earlier['power']['cpu_active_count_ns'],
                                    later['power']['cpu_active_count_ns'])]
        assert actual == expected, (label, actual, expected)
        checks.append(f'CCU {label} residency integrates on the exact virtual clock')

    pin(0, 12, True)
    state('Driving PA12 high powers the installed SD card', sd='idle')
    write(CPM, (read(CPM) & 0x3fffffff) | (1 << 30))  # SCLKA from external oscillator
    write(CPM + 0x28, 0)  # ungate MSC2
    write(CPM + 0xa8, 0)  # MSC2 source SCLKA, divided by four
    write(MSC + 0x2c, 5, 'w')  # SD clock and internal clock enabled
    write(MSC + 0x34, 0xffffffff)  # all normal and error status bits

    def start_sd(index, arg=0, flags=0):
        write(MSC + 0x30, 0xffffffff)
        write(MSC + 8, arg)
        write(MSC + 0xe, index << 8 | flags, 'w')

    def sd_cmd(index, arg=0, flags=0):
        start_sd(index, arg, flags)
        step(50_000)
        status = read(MSC + 0x30)
        assert status & 1 and not status & 0x8000, (index, hex(status))
        return read(MSC + 0x10)

    sd_cmd(0)
    assert sd_cmd(8, 0x1aa, 0x1a) & 0xfff == 0x1aa
    sd_cmd(55, flags=0x1a)
    ocr = sd_cmd(41, 0x40ff8000, 2)
    assert ocr & 0x80000000, hex(ocr)
    sd_cmd(2, flags=9)
    rca = sd_cmd(3, flags=0x1a) & 0xffff0000
    assert rca
    sd_cmd(7, rca, 0x1b)
    write(MSC + 4, 512, 'w')
    write(MSC + 0xc, 1 << 4, 'w')  # PIO read
    start_sd(17, flags=0x3a)
    state('SD data request starts with command clocks', sd='command')
    current('SD command inherits the configured aggregate current', 'sd', 40)
    slow = model('sd clock')
    assert (slow['input_hz'], slow['wire_hz'], slow['modeled_width']) == (6_000_000, 6_000_000, 1)
    step(15_999)
    state('96 command cycles remain pending just before the 6 MHz deadline', sd='command')
    step(1)
    state('Accepted SD data request enters transfer before its IRQ', sd='transfer')
    current('SD data transfer uses its current override', 'sd', 41)
    write(CPM + 0x28, 1 << 25)
    state('Gating the MSC2 wire clock pauses transfer draw', sd='idle')
    write(CPM + 0x28, 0)
    state('Resuming the MSC2 clock resumes transfer draw', sd='transfer')
    step(685_666)
    state('One-bit SD block remains pending just before its 4,114-cycle deadline', sd='transfer')
    step(1)
    state('SD wire completion ends active draw', sd='idle')
    assert read(MSC + 0x20) == 0x39393939
    for _ in range(127):
        read(MSC + 0x20)
    write(MSC + 0x28, 2, 'b')  # four-bit SDHCI host width
    write(CPM + 0xa8, (1 << 30) | 7)  # MPLL / 4 / (7 + 1)
    card_hs = model('sd clock')
    assert (card_hs['input_hz'], card_hs['wire_hz'], card_hs['modeled_width']) == (
        46_875_000, 46_875_000, 4)
    write(MSC + 0x2c, 0x105, 'w')  # exercise the independent SDHCI /2
    divided = model('sd clock')
    assert divided['wire_hz'] == 23_437_500, divided
    write(MSC + 0x2c, 5, 'w')
    checks.append('Production MSC2 CDR and independent SDHCI divider set the wire clock')
    assert send(ctl, 'sd fault command-timeout once') == 'ok'
    start_sd(17, flags=0x3a)
    state('SD timed-out requests still send the command', sd='command')
    step(500_000)
    state('Command timeout does not start a data transfer', sd='idle')
    assert read(MSC + 0x32, 'w') & 1
    write(GPIO + 0x34, 1 << 12)  # release high output to input
    state('Releasing PA12 removes modeled card supply', sd='off')

    write(CPM + 0x20, 0)
    write(CPM + 0x74, 0)  # SFC from SCLKA / 4

    def nand_cmd(opcode, length, col=0):
        for offset, value in (
            (0, 1 << 14), (0x2c, length), (0x80, col),
            (0x800, 0), (0x804, (3 << 26) | (1 << 24) |
                        (bool(length) << 16) | opcode),
            (0x7c, bool(length) << 31), (0x64, 1),
        ):
            write(SFC + offset, value)

    nand_cmd(0x13, 0)
    state('NAND page read drives wire command clocks', nand='command')
    current('NAND wire command inherits configured aggregate current', 'nand', 21)
    step(10_000)
    state('NAND charges the real internal page operation', nand='array_read')
    current('NAND internal page read uses its own current override', 'nand', 22)
    write(SFC + 0x64, 2)
    state('SFC STOP does not cancel a device-side page read', nand='array_read')
    step(100_000)
    state('NAND page read stops drawing busy current when done', nand='idle')
    nand_cmd(0x03, 512)
    state('NAND cache read charges the data wire phase', nand='transfer')
    current('NAND wire transfer inherits configured aggregate current', 'nand', 21)
    write(CPM + 0x20, 1 << 2)
    state('Gating the SFC clock pauses NAND wire transfer', nand='idle')
    write(CPM + 0x20, 0)
    state('Restoring the SFC clock resumes NAND wire transfer', nand='transfer')
    write(SFC + 0x64, 2)
    state('SFC STOP ends an in-flight NAND wire transfer', nand='idle')

    read_start = snapshot()
    assert read_start['power']['components']['nand']['read_bytes'] == 0
    nand_cmd(0x03, 2112)
    step(4_000_000)
    assert power()['nand']['read_bytes'] == 2048
    nand_cmd(0x03, 16, col=2048)
    step(1_000_000)
    read_end = snapshot()
    assert read_end['power']['components']['nand']['read_bytes'] == 2048
    checks.append('NAND observer counts completed main-area bytes and excludes stopped and OOB reads')

    write(CPM, (read(CPM) & 0x3fffffff) | (2 << 30))  # restore APLL for audio
    pin(1, 1, True)
    state('DAC rail on with reset asserted is standby', dac='standby')
    pin(1, 14, False)
    pin(1, 10, False)
    step(2_000_000)

    def codec(reg, value, address=0x31):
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

    def settings():
        reply = send(ctl, 'dac')
        assert reply.startswith('ok '), reply
        result = {row['address']: row['headphone_settings'] for row in json.loads(reply[3:])}
        assert set(result) == set(range(0x30, 0x34))
        for row in result.values():
            covered = sum(bucket['ns'] for bucket in row['residency'])
            assert covered + row['residency_overflow_ns'] == (
                row['residency_end_ns'] - row['residency_start_ns'])
        return result

    def setting_time(row, **wanted):
        return sum(bucket['ns'] for bucket in row['residency']
                   if all(bucket[key] == value for key, value in wanted.items()))

    reset_values = settings()
    assert all(row['full_scale_nominal_mv_rms'] == 1730
               and row['hv_en'] and not row['plus_1db_en']
               and row['attenuation_left_centidb'] == row['attenuation_right_centidb'] == 6000
               and not row['active'] for row in reset_values.values())

    # Stock firmware initializes all four to class H 0x1e and HP_OUT 0x31.
    # 0x1c/0x10 selects adaptive class H at 1 Vrms. Program distinct
    # endpoints to ensure an active pair cannot inherit the other pair's settings.
    codec(0x0b0000, 0x1e, 0x30)
    codec(0x080000, 0x31, 0x30)
    codec(0x090002, 0x12, 0x30)
    codec(0x090001, 0x22, 0x30)
    codec(0x0b0000, 0x1c)
    codec(0x080000, 0x10)
    codec(0x090002, 0x24)
    partial = settings()
    assert partial[0x30]['full_scale_nominal_mv_rms'] == 2000
    assert partial[0x30]['attenuation_left_centidb'] == 900
    assert partial[0x30]['attenuation_right_centidb'] == 1700
    assert partial[0x31]['full_scale_nominal_mv_rms'] == 1000
    assert not partial[0x31]['hv_en'] and not partial[0x31]['plus_1db_en']
    assert partial[0x31]['attenuation_left_centidb'] == 1800
    assert partial[0x31]['attenuation_right_centidb'] == 6000
    assert not partial[0x31]['active']
    step(2_000_000)
    codec(0x090001, 0x28)
    assert setting_time(settings()[0x31], attenuation_left_centidb=1800,
                        attenuation_right_centidb=6000) >= 2_000_000
    # A +1 dB setting without HV must not decode as the nominal 2 Vrms
    # combination. Non-operating-point bits must have no effect here.
    codec(0x0b0000, 0x09, 0x32)
    codec(0x080000, 0xf1, 0x32)
    incomplete = settings()[0x32]
    assert incomplete['class_h'] == 'fixed_vcp'
    assert incomplete['plus_1db_en'] and not incomplete['hv_en']
    assert incomplete['full_scale_code'] == 3
    assert incomplete['full_scale_nominal_mv_rms'] == 1730
    codec(0x0b0000, 0x04, 0x33)
    codec(0x080000, 0x20, 0x33)
    assert settings()[0x33]['class_h'] == 'fixed_vp_ldo'
    assert settings()[0x33]['full_scale_nominal_mv_rms'] == 1410

    # Fixed VCP at 0.5 Vrms, with twelve fewer half-dB attenuation steps
    # than the 1 Vrms endpoint. The model reports the register writes.
    # Leave unrelated bits set in both HP registers.
    codec(0x080000, 0x88, 0x33)
    codec(0x0b0000, 0x89, 0x33)
    codec(0x090002, 0x24 - 12, 0x33)
    codec(0x090001, 0x28 - 12, 0x33)
    nominal = settings()
    low, adaptive = nominal[0x33], nominal[0x31]
    assert low['full_scale_nominal_mv_rms'] == 500
    assert low['class_h'] == 'fixed_vcp' and low['class_h_code'] == 2
    assert adaptive['class_h'] == 'adapt_signal' and adaptive['class_h_code'] == 7
    assert not low['plus_1db_en'] and not low['hv_en']
    for channel in ('left', 'right'):
        key = f'attenuation_{channel}_centidb'
        assert adaptive[key] - low[key] == 600

    # 1.73 and 2 Vrms share class H and HV. The +1 dB bit is the difference.
    codec(0x0b0000, 0x1e, 0x32)
    codec(0x080000, 0x30, 0x32)
    assert settings()[0x32]['full_scale_nominal_mv_rms'] == 1730
    codec(0x080000, 0x31, 0x32)
    assert settings()[0x32]['full_scale_nominal_mv_rms'] == 2000
    checks.append('Per-address register masks decode the reset and operating-point settings and independent L/R writes')

    codec(0x20000, 0xbe)  # ASP enabled, headphone output down
    state('Codec register enables digital without analog draw', dac='digital', i2s='idle')
    codec(0x20000, 0xae)  # ASP and headphone output enabled
    state('Codec can hold analog power without I2S', dac='held', i2s='idle')

    def one_second_dac(state_name):
        before = power()['dac']
        step(1_000_000_000)
        after = power()['dac']
        assert after['state_ns'][state_name] - before['state_ns'][state_name] == 1_000_000_000
        return after['energy_mj'] - before['energy_mj']

    stock_active = settings()
    codec(0x20000, 0xae, 0x30)
    pair = settings()
    assert pair[0x30]['active'] and pair[0x31]['active']
    assert not pair[0x32]['active'] and not pair[0x33]['active']
    assert pair[0x30]['full_scale_nominal_mv_rms'] != pair[0x31]['full_scale_nominal_mv_rms']
    assert settings() == pair
    held_mj = one_second_dac('held')
    for address, nominal in ((0x30, 2000), (0x31, 1000)):
        after = settings()[address]
        assert after['activity'] == 'held'
        assert setting_time(after, active=True, full_scale_nominal_mv_rms=nominal) - (
            setting_time(pair[address], active=True, full_scale_nominal_mv_rms=nominal)
        ) == 1_000_000_000
    assert not stock_active[0x30]['active']
    codec(0x20000, 0xfe, 0x30)
    assert settings()[0x30]['activity'] == 'stopping'
    step(1_000_000)
    parked_stock = settings()[0x30]
    assert parked_stock['activity'] == 'standby'
    assert setting_time(parked_stock, activity='stopping') == 1_000_000
    checks.append('Two active endpoints accrue separate residency without duplicating the board load')
    write(CPM + 0x7c, (1 << 29) | (32 << 20) | 12500)
    for offset, value in (
        (0x6014, 0x20311), (0x6018, (1 << 16) | 3), (0x6024, 8),
        (0x4020, 9 << 10), (0x4028, 9 << 5), (0x4000, 1 << 9),
        (0x1000, 1), (0x1008, 1 << 16), (0x1004, 1), (0x2000, 0x1301),
        (0x14, 0x100000),
    ):
        write(AUDIO + offset, value)
    descriptor = struct.pack('<4I', 0x100, 0x200000, 0x100000, 4096)
    qtest(f'write 0x100000 16 0x{descriptor.hex()}')
    write(AUDIO + 8, 1)
    state('Real descriptor starts I2S and the unmuted DAC stream', dac='streaming', i2s='play')
    assert settings()[0x31]['activity'] == 'streaming'
    assert settings()[0x30]['activity'] == 'standby'
    pin(1, 10, True)
    state('Board mute retains analog power without stopping DMA', dac='held', i2s='play')
    assert settings()[0x31]['activity'] == 'held'
    pin(1, 10, False)
    write(AUDIO + 0x1004, 0)
    write(AUDIO + 8, 0)
    state('Stopping DMA leaves the enabled codec analog path held', dac='held', i2s='idle')
    codec(0x20000, 0xfe)
    state('DAC retains analog power until its shutdown completes', dac='held')
    step(1_100_000)
    state('DAC power-down deadline restores standby', dac='standby')
    time_before_reset = setting_time(settings()[0x31], active=True)
    pin(1, 14, True)
    step(200_000)
    after_reset = settings()[0x31]
    assert after_reset['activity'] == 'reset' and not after_reset['active']
    assert after_reset['full_scale_nominal_mv_rms'] == 1730
    assert after_reset['attenuation_left_centidb'] == after_reset['attenuation_right_centidb'] == 6000
    assert setting_time(after_reset, activity='reset') >= 200_000
    assert setting_time(after_reset, active=True) == time_before_reset
    write(GPIO + 0x134, 1 << 1)
    state('Releasing PB1 turns off the DAC rail', dac='off')
    assert all(row['activity'] == 'off' for row in settings().values())
    checks.append('Codec GPIO reset restores current register defaults without discarding prior active residency')
    parked_mj = one_second_dac('off')
    assert 0 == parked_mj < held_mj
    checks.append('A missed DAC shutdown increases energy with DMA idle for equal durations')

    # More distinct settings than the bounded table can hold must show
    # explicit unclassified time, without stopping current-state observation.
    pin(1, 14, False)
    pin(1, 1, True)
    step(2_000_000)
    for volume in range(256):
        codec(0x090002, volume, 0x33)
        step(1_000)
    over = settings()[0x33]
    assert len(over['residency']) == 256
    assert over['residency_overflow_ns'] > 0
    assert over['attenuation_left_centidb'] == 12750
    checks.append('Over-cap setting residency is counted explicitly instead of replacing prior buckets')

    write(0x12200040, 0)
    wait_active(2)
    before_reset = snapshot()
    with socket.socket(socket.AF_UNIX) as sock:
        sock.settimeout(5)
        sock.connect(str(qmp_path))
        with sock.makefile('rwb', buffering=0) as qm:
            assert 'QMP' in json.loads(qm.readline())
            for command in ('qmp_capabilities', 'system_reset'):
                qm.write((json.dumps({'execute': command}) + '\n').encode())
                while True:
                    response = json.loads(qm.readline())
                    if 'event' in response:
                        continue
                    assert 'return' in response, response
                    break
    step(1000)
    wait_active(1)
    after_reset_window = snapshot()
    assert after_reset_window['power']['components']['cpu1']['state'] == 'off'
    assert (after_reset_window['power']['cpu_active_count_ns'][2] ==
            before_reset['power']['cpu_active_count_ns'][2])
    checks.append('Whole-machine reset returns to single-core residency without losing the old overlap')
    new_lifetime = settings()
    assert all(row['residency_start_ns'] > over['residency_start_ns'] for row in new_lifetime.values())
    assert all(row['residency_overflow_ns'] == 0 and not row['active']
               and row['attenuation_left_centidb'] == 6000
               and row['full_scale_nominal_mv_rms'] == 1730 for row in new_lifetime.values())
    checks.append('Machine reset clears the settings residency lifetime and restores register defaults')
    return dict(held_dac_mj=held_mj, parked_dac_mj=parked_mj, exposure_seconds=1,
                cpu_register=dict(single=dict(start=single_start,end=single_end),
                                  dual=dict(start=dual_start,end=dual_end),
                                  off=dict(start=off_start,end=off_end)),
                nand_read=dict(start=read_start, end=read_end))



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', required=True, type=Path)
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    with (out / 'sd.img').open('xb') as sd:
        sd.write(b'9' * 512)
        sd.truncate(16 * 1024 * 1024)
    profile = b'sd_ma 40\nsd_transfer_ma 41\nnand_ma 21\nnand_array_read_ma 22\n'
    (out / 'model.txt').write_bytes(profile)
    def workload(qt, ctl, checks):
        return run(qt, ctl, checks, out / 'm.sock')

    energy_qtest.run(args.binary, out, __file__, workload,
                     machine='q2,power-trace=trace.log,power-model=model.txt',
                     extra=['-drive', 'file=sd.img,if=sd,format=raw',
                            '-qmp', 'unix:m.sock,server=on,wait=off'],
                     inputs=[out / 'model.txt', out / 'sd.img'])


if __name__ == '__main__':
    main()
