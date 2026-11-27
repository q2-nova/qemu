#!/usr/bin/env python3
"""Qualify the capture-independent DMA0 PCM payload counters through real Q2 MMIO."""
import argparse
import json
from pathlib import Path
import socket
import struct

import energy_qtest

CPM = 0x10000000
AUDIO = 0x134d0000
COUNTERS = ('zero_frames', 'nonzero_frames', 'underrun_attempts')
RATE = 48_000


def run(qt, ctl, checks, qmp_path):
    def command(stream, text):
        stream.write(text.encode() + b'\n')
        return stream.readline().decode().strip()

    def qtest(text):
        response = command(qt, text)
        assert response.startswith('OK'), (text, response)
        return response[2:].strip()

    def write(addr, value):
        qtest(f'writel {addr:#x} {value:#x}')

    def wr(offset, value):
        write(AUDIO + offset, value)

    def read(offset):
        return int(qtest(f'readl {AUDIO + offset:#x}'), 0)

    def step_frames(count):
        qtest(f'clock_step {(count * 1_000_000_000 + RATE - 1) // RATE}')

    def power():
        answer = command(ctl, 'power-json')
        assert answer.startswith('ok '), answer
        return json.loads(answer[3:])

    def observed(report):
        return {(row['format_code'], row['channels']): row
                for row in report['i2s_dma0_pcm']['formats']}

    def delta(first, last, key):
        old = observed(first).get(key, {})
        now = observed(last)[key]
        assert first['run_id'] == last['run_id']
        return tuple(now[name] - old.get(name, 0) for name in COUNTERS)

    def check(label, condition):
        assert condition, label
        checks.append(label)

    start = power()
    check('ordinary power-json has an empty payload ledger without PCM capture', not observed(start))
    write(CPM + 0x7c, (1 << 29) | (32 << 20) | 12500)
    wr(0x6014, 0x20311)
    wr(0x6018, (1 << 16) | 3)
    wr(0x4020, 9 << 10)  # DMA0, source 8, slot 9
    wr(0x4028, 9 << 5)   # BAIC1 target
    wr(0x4000, 1 << 9)

    def configure(code, channels, data):
        wr(0x6024, 0)
        wr(8, 2)
        wr(0x2000, ((channels-1) << 12) | (code << 8) | 1)
        qtest(f'write 0x200000 {len(data)} 0x{data.hex()}')
        desc = struct.pack('<4I', 0, 0x200000, 0, len(data) // 4)
        qtest(f'write 0x100000 16 0x{desc.hex()}')
        wr(0x1000, 256)
        wr(0x1008, 1 << 16)
        wr(0x14, 0x100000)
        wr(0x1004, 1)
        wr(8, 1)

    rows = []
    for code, channels in [(3, 2), (7, 2), (0, 1), (0, 2), (1, 2), (2, 2),
                           (4, 2), (5, 2), (6, 2), (7, 16), (3, 2)]:
        width = 1 if code == 0 else 2 if code <= 3 else 4
        frame = width * channels
        zero = bytes(frame)
        # A low bit on the last channel, then a high storage bit on the
        # first sample. QPCM records the storage bytes including any pad.
        right = bytes(frame-width) + b'\x01' + bytes(width-1)
        high = bytes(width-1) + b'\x80' + bytes(frame-width)
        payload = (zero*3 + right*5 + high*8)
        begin = power()
        configure(code, channels, payload)
        step_frames(16)
        prefetch = power()
        assert read(0) == 0x200000 + len(payload)
        assert observed(prefetch) == observed(begin)
        wr(0x6024, 8)
        start = power()
        step_frames(16)
        # MMIO settles deferred model FIFO work at this observation instant.
        # The ledger records only frames actually processed by the model.
        read(0)
        drained = power()
        key = code, channels
        assert key in observed(drained), (key, command(ctl, 'audio'))
        assert observed(drained)[key]['sample_bytes'] == width
        assert delta(start, drained, key) == (3, 13, 0), (code, channels, delta(start, drained, key))
        step_frames(3)
        read(0)
        starved = power()
        assert delta(drained, starved, key)[:2] == (0, 0)
        assert delta(drained, starved, key)[2] > 0
        wr(0x6024, 0)
        before_idle = power()
        step_frames(32)
        assert observed(power()) == observed(before_idle)
        rows.append(dict(code=code, channels=channels, sample_bytes=width,
                         drained_zero_frames=3, drained_nonzero_frames=13,
                         later_underrun_attempts=delta(drained, starved, key)[2]))
    checks.extend([
        'prefetch without BAIC output clock does not count as emission',
        'complete frames split accurately across converter widths, stereo, mono and 16 channels',
        'storage-only high bits are classified from their actual tap bytes',
        'real underruns and disabled clocks never fabricate zero payload',
        'DMA reset and reuse preserve separate cumulative format counters',
    ])

    currents = []
    energy_ns = []
    for byte in (0, 0x7f):
        configure(3, 2, bytes([byte])*64)
        wr(0x6024, 8)
        first = power()
        step_frames(8)
        read(0)
        last = power()
        components = last['components']
        currents.append([components[name]['ma'] for name in ('i2s', 'dac')])
        energy_ns.append([components[name]['state_ns'][state] - first['components'][name]['state_ns'][state]
                          for name, state in (('i2s', 'play'), ('dac', 'off'))])
        assert delta(first, last, (3, 2)) == ((8, 0, 0) if byte == 0 else (0, 8, 0))
    check('equal all-zero and nonzero playback have identical modeled state and current',
          currents[0] == currents[1] and energy_ns[0] == energy_ns[1])

    configure(3, 2, bytes(64))
    wr(0x6024, 8)
    start_timer_only = power()
    step_frames(128)
    before = power()
    check('ordinary timer drain is visible without audio register reads',
          delta(start_timer_only, before, (3, 2))[:2] == (16, 0))
    with socket.socket(socket.AF_UNIX) as conn:
        conn.connect(str(qmp_path))
        conn.settimeout(5)
        with conn.makefile('rwb', buffering=0) as qmp:
            assert 'QMP' in json.loads(qmp.readline())
            for execute in ('qmp_capabilities', 'system_reset'):
                qmp.write((json.dumps(dict(execute=execute))+'\n').encode())
                while True:
                    response = json.loads(qmp.readline())
                    if 'event' not in response:
                        assert 'return' in response, response
                        break
    qtest('clock_step 1')
    after = power()
    check('machine reset retains the ledger under the same run ID',
          before['run_id'] == after['run_id'] and observed(before) == observed(after))
    check('fixture wrote no audio sidecar', not list(qmp_path.parent.glob('*.pcm')))
    return dict(cases=rows, final_ledger=after['i2s_dma0_pcm'], capture_enabled=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    energy_qtest.run(args.binary, args.out, __file__, lambda qt, ctl, checks: run(
        qt, ctl, checks, args.out.resolve()/'m.sock'),
        extra=('-qmp', 'unix:m.sock,server=on,wait=off'))
