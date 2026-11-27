#!/usr/bin/env python3
"""Deterministic audio MMIO/DMA regression; QEMU qtest CPUs never run the kernel.

All inputs are generated descriptors/PCM. The kernel is loaded only because
-M q2 requires a valid boot image. Tests exercise stock descriptor rings, pause, timing and capture integrity.
LINK-bit semantics remain provisional; FIFO and IRQ cases are covered below.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import time
import uuid
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pcm_capture

ROOT = Path(__file__).resolve().parents[2]
BASE = 0x134d0000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    ap.add_argument('--binary', type=Path, default=ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = args.binary.resolve()
    out = ROOT / 'build/qemu-x2000' / ('aud-test-' + uuid.uuid4().hex[:10])
    out.mkdir()
    name = out.name
    image = subprocess.check_output(['podman', 'image', 'inspect', '--format', '{{.Id}}', 'q2-qemu-build'], text=True).strip()
    command = ['podman', 'run', '--rm', '--name', name, '--network', 'none',
               '--security-opt', 'label=disable', '-v', f'{ROOT}:/w', '-w', '/w', image,
               '/w/' + str(binary.relative_to(ROOT)), '-M', f'q2,audio-wav=/w/{out.relative_to(ROOT)}/audio.wav', '-accel', 'qtest',
               '-kernel', '/w/' + str(kernel.relative_to(ROOT)), '-display', 'none',
               '-nic', 'none', '-serial', 'null', '-monitor', 'none',
               '-chardev', f'socket,id=q2ctl,path=/w/{out.relative_to(ROOT)}/ctl.sock,server=on,wait=off',
               '-qtest', f'unix:/w/{out.relative_to(ROOT)}/qtest.sock,server=on,wait=off',
               '-qmp', f'unix:/w/{out.relative_to(ROOT)}/qmp.sock,server=on,wait=off']
    log = (out / 'qemu.log').open('w')
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    result = {'checks': [], 'kernel_sha256': hashlib.sha256(kernel.read_bytes()).hexdigest(),
              'qemu_sha256': hashlib.sha256(binary.read_bytes()).hexdigest(), 'command': command,
              'test_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'capture_reader_sha256': hashlib.sha256(Path(pcm_capture.__file__).read_bytes()).hexdigest(),
              'hardware': False}
    sockets = []

    def connect(filename):
        for _ in range(200):
            if proc.poll() is not None:
                raise RuntimeError((out / 'qemu.log').read_text())
            s = socket.socket(socket.AF_UNIX)
            try:
                directory = os.open(out, os.O_DIRECTORY)
                try:
                    s.connect(f'/proc/self/fd/{directory}/{filename}')
                finally:
                    os.close(directory)
                s.settimeout(10)
                sockets.append(s)
                return s.makefile('rwb', buffering=0)
            except (FileNotFoundError, ConnectionRefusedError):
                s.close()
                time.sleep(.05)
        raise TimeoutError(filename)

    try:
        qt = connect('qtest.sock')
        qm = connect('qmp.sock')
        ctl = connect('ctl.sock')
        json.loads(qm.readline())

        def qmp(cmd, arguments=None):
            qm.write((json.dumps({'execute': cmd, 'arguments': arguments or {}}) + '\n').encode())
            while True:
                r = json.loads(qm.readline())
                if 'event' in r:
                    continue
                assert 'return' in r, r
                return r['return']

        qmp('qmp_capabilities')

        def qtest(cmd):
            qt.write((cmd + '\n').encode())
            response = qt.readline().decode().strip()
            assert response.startswith('OK'), (cmd, response)
            return response[2:].strip()

        def write(addr, value):
            qtest(f'writel {addr:#x} {value:#x}')

        def read(off):
            return int(qtest(f'readl {BASE + off:#x}'), 0)

        def wr(off, value):
            write(BASE + off, value)

        def step(ns):
            qtest(f'clock_step {ns}')

        def check(label, condition):
            assert condition, label
            result['checks'].append(label)

        def descriptor(addr, buf, frames, next_addr=None, control=0x100):
            data = struct.pack('<4I', control, buf,
                               addr if next_addr is None else next_addr, frames)
            qtest(f'write {addr:#x} 16 0x{data.hex()}')

        def setup(c, desc):
            wr(0x1000 + 16 * c, 1)
            wr(0x1008 + 16 * c, 1 << 16)
            wr(0x1004 + 16 * c, 1)
            wr(0x2000 + 4 * c, 0x1301)  # stereo, 16-bit storage
            wr(24 * c + 0x14, desc)
            wr(24 * c + 8, 1)

        def route(c, slot=None):
            slot = c + 9 if slot is None else slot
            reg, shift = ((0x4020, 10), (0x4020, 16), (0x4020, 21),
                          (0x4024, 0), (0x4024, 5))[c]
            wr(reg, (read(reg) & ~(31 << shift)) | (slot << shift))
            wr(0x4028, slot << 5)  # BAIC1 target, not BAIC0 or SPDIF
            wr(0x4000, 1 << slot)

        def pos(c=0):
            # Audible position: DMA has prefetched FIFO data ahead of output.
            dma = read(24 * c)
            queued = (read(0x100c + 16 * c) >> 16) * 4
            return dma - queued

        def stats():
            ctl.write(b'audio\n')
            return ctl.readline().decode().strip()

        def reset():
            qmp('system_reset')
            qtest('memset 0x200000 65536 0x35')
            qtest('memset 0x300000 65536 0x76')
            # 1200 MHz * 32/12500 / 64 = exactly 48000 frames/s.
            write(0x1000007c, (1 << 29) | (32 << 20) | 12500)
            wr(0x6014, 0x20311)
            wr(0x6018, (1 << 16) | 3)
            wr(0x6024, 8)
            route(0)

        def wav_frames():
            import wave
            with wave.open(str(out / 'audio.wav'), 'rb') as w:
                check('WAV metadata', (w.getframerate(), w.getnchannels(), w.getsampwidth()) == (48000, 2, 2))
                return w.readframes(w.getnframes())

        reset()
        descriptor(0x100000, 0x200000, 4096)
        descriptor(0x101000, 0x300000, 4096)
        setup(0, 0x100000)
        step(10_000)  # 0.48 frame: start channel 1 after channel 0.
        setup(1, 0x101000)
        route(1)
        step(15_000)  # channel 0 retains 0.48 frame; channel 1 = 0.72.
        check('unrouted source retains its pointer',
              pos() == 0x200000 and pos(1) == 0x300000)
        route(0)
        step(15_000)
        check('independent fractional frames across route changes',
              pos() == 0x200004 and pos(1) == 0x300000)
        route(1)
        step(10_000)
        check('second channel preserves its own fraction', pos(1) == 0x300004)
        wr(0x1004, 0)
        wr(8, 0)
        paused = pos()
        captured = wav_frames()
        step(10_000_000)
        check('pause retains pointer and emits no audio', pos() == paused and wav_frames() == captured)
        check('other channel continues during pause', pos(1) > 0x300004)
        route(0)
        wr(8, 1)
        wr(0x1004, 1)
        step(1_000_000)
        check('resume advances from saved pointer', pos() == paused + 48 * 4)
        wr(8, 1)
        step(1_000_000)
        check('redundant start does not reload descriptor', pos() == paused + 96 * 4)
        wr(8, 2)
        check('channel reset clears pointer and command bit', pos() == 0 and read(8) == 0)
        wr(8, 1)
        step(1_000_000)
        check('reset then start reloads original descriptor', pos() == 0x200000 + 48 * 4)
        check('captured PCM is byte exact', wav_frames() == bytes([0x35]) * ((1 + 96 + 48) * 4))

        reset()
        check('machine reset clears all channel pointers', pos() == 0 and pos(1) == 0)
        check('machine reset clears frame counters', 'frames=0' in stats())
        descriptor(0x100000, 0x200000, 48, next_addr=0, control=0)
        before = len(wav_frames())
        setup(0, 0x100000)
        step(10_000_000)
        check('finite descriptor stops at its actual length', pos() == 0x2000c0 and not (read(12) & 2))
        check('finite capture has no fabricated tail', len(wav_frames()) - before == 48 * 4)
        check('frame statistics count actual transfers', 'frames=48,' in stats())
        wr(8, 2)
        descriptor(0x100000, 0x200000, 48, next_addr=0x101000)
        descriptor(0x101000, 0x300000, 48, next_addr=0, control=0)
        setup(0, 0x100000)
        # Descriptor control and next pointer are fetched with the buffer/count.
        write(0x100008, 0)
        step(1_000_000)
        check('descriptor is latched and chain switches at exact boundary', pos() == 0x300000)
        step(1_000_000)
        check('linked finite descriptor finishes without extra timer tick', pos() == 0x3000c0 and not (read(12) & 2))
        check('linked PCM bytes retain order', wav_frames()[-384:] == bytes([0x35]) * 192 + bytes([0x76]) * 192)
        wr(8, 2)
        descriptor(0x100000, 0x200000, 0)
        setup(0, 0x100000)
        before = len(wav_frames())
        step(10_000_000)
        check('empty descriptor cannot spin or emit bytes', not (read(12) & 2) and len(wav_frames()) == before)
        descriptor(0x100000, 0x200000, 48)
        wr(8, 2)
        setup(0, 0x100000)
        step(3_500_000)
        check('stock cyclic ring wraps repeatedly', pos() == 0x200060)
        before = len(wav_frames())
        # Replay the Q2 kernel driver's probe: 4 KiB, 32-byte bursts, with a
        # valid second descriptor. Check the endpoint independently of the IRQ.
        def period_ring(control, irq_enable):
            reset()
            for i in range(8):
                addr = 0x100000 + i * 16
                next_addr = 0x100000 + ((i + 1) % 8) * 16
                descriptor(addr, 0x200000 + i * 4096, 128, next_addr, control)
            wr(0x1000, 384)
            wr(0x1008, 8 << 16)
            wr(0x1004, 1)
            wr(0x2000, 0x1301)
            wr(0x14, 0x100000)
            wr(0x10, irq_enable)
            wr(8, 1)

        for control in (0x12c, 0x128):
            period_ring(control, 1)
            step(50_000_000)
            check(f'Q2 last descriptor {control:#x} terminates at first 4 KiB',
                  read(0) == 0x201000 and read(12) & 0x3e == 0x1c)
            check('LTIE raises DMA0 summary and INTC source 0',
                  read(0x110) == 1 and int(qtest('readl 0x12300000'), 0) & 1)
            wr(12, 0x1c)
            check('acknowledged LTT clears summary and leaves transfer stopped',
                  read(12) & 0x3e == 0 and read(0x110) == 0 and read(0) == 0x201000)

        # The cyclic Q2 trace reports TT_INT and the last completed descriptor
        # index as DMA advances into the next period. Observe one complete wrap.
        period_ring(0x124, 2)
        for seq in range(9):
            for _ in range(25):
                step(1_000_000)
                if read(0x110) & 1:
                    break
            dsr = read(12)
            check(f'cyclic period {seq} reports completed descriptor and TT interrupt',
                  dsr & 0xff3c == (seq % 8) << 8 | 0x28 and read(0x110) == 1)
            wr(12, 0x28)
            check('cyclic acknowledgement retains descriptor offset and lowers source',
                  read(12) & 0xff3c == (seq % 8) << 8 and read(0x110) == 0)
        # Real FIFO allocation: DMA completion precedes the last sample.
        reset()
        descriptor(0x100000, 0x200000, 4, next_addr=0, control=0x112)
        wr(0x6024, 0)  # no serial sink clock; DMA may still prefetch
        wr(0x1000, 8)  # 8 words / 32 bytes
        wr(0x1008, (4 << 16) | (1 << 9))
        wr(0x2000, 0x1301)
        wr(0x14, 0x100000)
        wr(0x1004, 1)
        wr(8, 1)
        check('FIFO prefetch advances DMA without emitting samples',
              read(0) == 0x200020 and read(0x100c) >> 16 == 8)
        before = len(wav_frames())
        qtest('memset 0x200000 32 0x99')
        step(1_000_000)
        check('stopped BAIC leaves FIFO and capture stable',
              read(0) == 0x200020 and len(wav_frames()) == before)
        wr(0x6024, 8)
        step(166_666)
        check('DMA completion IRQ is not early',
              not (int(qtest('readl 0x12300000'), 0) & 1))
        step(1)  # eight frames; second DMA burst has filled the FIFO
        check('DMA completion IRQ occurs without a register poll',
              int(qtest('readl 0x12300000'), 0) & 1)
        check('DMA completion leaves buffered output',
              read(0) == 0x200040 and not (read(12) & 2) and read(0x100c) >> 16 == 8)
        check('DMA transfer interrupt reaches INTC source 0',
              read(12) & 0x28 == 0x28 and read(0x110) == 1 and
              int(qtest('readl 0x12300000'), 0) & 1)
        wr(0x110, 1)
        check('DMA summary cannot be acknowledged directly', read(0x110) == 1)
        wr(12, 0x28)
        check('DMA W1C clears pending interrupt', read(0x110) == 0)
        step(166_667)
        check('FIFO drains after DMA completion with exact queued bytes',
              read(0x100c) >> 16 == 0 and
              wav_frames()[before:] == bytes([0x35]) * 64)
        step(21_000)
        check('empty enabled transmitter latches underrun IRQ',
              read(0x100c) & 0x24 == 0x24 and read(0x110) == 1)
        wr(0x6024, 0)
        wr(0x100c, 0x24)
        check('underrun W1C clears IRQ after stopping transmitter', read(0x110) == 0)
        wr(8, 2)
        descriptor(0x100000, 0x300000, 64)
        wr(0x14, 0x100000)
        wr(8, 1)
        check('next start refills FIFO', read(0x100c) >> 16 > 0)
        wr(8, 0)
        wr(0x1004, 5)
        check('FIFO flush empties queued data and self-clears',
              read(0x100c) >> 16 == 0 and read(0x1004) == 1)
        reset()
        before = len(wav_frames())
        # A WAV file cannot represent changing formats; preserve its first header
        # and stop capture explicitly while the emulated DMA continues.
        wr(8, 2)
        descriptor(0x100000, 0x200000, 4096)
        setup(0, 0x100000)
        wr(0x1000, 2)
        wr(0x2000, 0x1701)  # 32-bit stereo
        step(1_000_000)
        check('format change preserves existing WAV', len(wav_frames()) == before)
        check('format change does not halt DMA', pos() == 0x200000 + 48 * 8)
        reset()
        descriptor(0x100000, 0x200000, 16384)
        setup(0, 0x100000)
        # Use several real target rates, testing actual pointer progress.
        for rate, numerator, denominator, bdiv in ((44100, 294, 15625, 8),
                                                  (48000, 32, 12500, 1),
                                                  (96000, 64, 12500, 1)):
            write(0x1000007c, (1 << 29) | (numerator << 20) | denominator)
            wr(0x6018, (bdiv << 16) | 3)
            before_pos = pos()
            step(10_000_000)
            check(f'{rate} Hz follows fractional clock and BAIC divider',
                  pos() - before_pos == rate // 100 * 4)
        # Halving frame BCLK count doubles sample rate.
        wr(0x6018, (1 << 16) | 1)
        before_pos = pos()
        step(1_000_000)
        check('BAIC frame divider controls sample rate', pos() - before_pos == 192 * 4)
        wr(0x6018, (1 << 16) | 3)
        # EPLL 600 MHz, while APLL remains 1200 MHz.
        write(0x10000018, (24 << 20) | (1 << 11) | 1)
        write(0x1000007c, (1 << 30) | (1 << 29) | (64 << 20) | 12500)
        before_pos = pos()
        step(1_000_000)
        check('I2S mux selects programmed EPLL', pos() - before_pos == 48 * 4)
        # EPLL bypass is CPPCR bit 26, independent of MPLL bit 28.
        write(0x1000000c, 1 << 26)
        write(0x1000007c, (1 << 30) | (1 << 29) | (128 << 20) | 1000)
        before_pos = pos()
        step(1_000_000)
        check('EPLL bypass uses 24 MHz', pos() - before_pos == 48 * 4)
        write(0x10000000, 1 << 30)  # SCLKA external clock
        write(0x1000007c, (1 << 29) | (128 << 20) | 1000)
        before_pos = pos()
        step(1_000_000)
        check('SCLKA external parent uses 24 MHz', pos() - before_pos == 48 * 4)
        for label, addr, disabled, enabled in (
                ('audio bus gate', 0x10000020, 1 << 11, 0),
                ('I2S gate', 0x10000028, 1 << 9, 0),
                ('fractional clock enable', 0x1000007c, (128 << 20) | 1000,
                 (1 << 29) | (128 << 20) | 1000),
                ('zero denominator', 0x1000007c, (1 << 29) | (128 << 20),
                 (1 << 29) | (128 << 20) | 1000),
                ('FIFO enable', BASE + 0x1004, 0, 1),
                ('format converter', BASE + 0x2000, 0x1300, 0x1301),
                ('BAIC transmitter', BASE + 0x6024, 0, 8),
                ('external slave clock absent', BASE + 0x6014, 0x20310, 0x20311)):
            # Exercise a mid-tick transition, not just a timer boundary.
            step(500_000)
            write(addr, disabled)
            before_pos = pos()
            step(5_000_000)
            check(label + ' stops progress', pos() == before_pos)
            write(addr, enabled)
            step(1_000_000)
            check(label + ' resumes without catch-up', pos() == before_pos + 48 * 4)

        reset()
        descriptor(0x100000, 0x200000, 16384)
        setup(0, 0x100000)
        check('DSP timeslot enable is visible in BTSR', read(0x4008) == 1 << 9)
        wr(0x4000, 1 << 10)
        check('BTSET preserves other enabled slots', read(0x4008) == (1 << 9) | (1 << 10))
        wr(0x4004, 1 << 10)
        check('BTCLR only clears selected slots', read(0x4008) == 1 << 9)
        wr(0x4008, 0xffffffff)
        check('BTSR ignores writes', read(0x4008) == 1 << 9)
        for label, off, disabled, enabled in (
                ('disabled timeslot', 0x4004, 1 << 9, None),
                ('unassigned source', 0x4020, 0, 9 << 10),
                ('unassigned target', 0x4028, 0, 9 << 5),
                ('mismatched target', 0x4028, 10 << 5, 9 << 5),
                ('different BAIC target', 0x4028, 9, 9 << 5),
                ('unsupported source collision', 0x401c, 9, 0)):
            step(500_000)
            wr(off, disabled)
            before_pos = pos()
            step(5_000_000)
            check(label + ' does not consume DMA', pos() == before_pos)
            if enabled is None:
                wr(0x4000, 1 << 9)
            else:
                wr(off, enabled)
            step(1_000_000)
            check(label + ' restores without catch-up', pos() == before_pos + 48 * 4)
        wr(0x4004, 0xffffffff)
        route(0, 31)
        check('timeslot 31 uses the top enable bit', read(0x4008) == 1 << 31)
        before_pos = pos()
        step(1_000_000)
        check('nondefault timeslot carries playback', pos() == before_pos + 48 * 4)
        route(0, 0)
        wr(0x4000, 1)
        before_pos = pos()
        step(1_000_000)
        check('slot zero is never a connected route', pos() == before_pos and not (read(0x4008) & 1))
        reset()
        for c in range(5):
            descriptor(0x100000 + 32 * c, 0x200000 + 4096 * c, 512)
            setup(c, 0x100000 + 32 * c)
        for c in range(5):
            route(c)
            before_pos = [pos(i) for i in range(5)]
            step(1_000_000)
            check(f'DMA{c} source mapping and exclusive BAIC1 sink',
                  [pos(i) - before_pos[i] for i in range(5)] ==
                  [192 if i == c else 0 for i in range(5)])
        for c in range(5, 10):
            descriptor(0x100000 + 32 * c, 0x300000, 512)
            setup(c, 0x100000 + 32 * c)
            before_pos = pos(c)
            step(1_000_000)
            check(f'capture DMA{c} cannot fabricate playback', pos(c) == before_pos)
        qmp('system_reset')
        check('reset clears DSP routes and enabled timeslots',
              all(read(off) == 0 for off in (0x4008, 0x401c, 0x4020, 0x4024, 0x4028, 0x402c)))
        ctl.write(b'audio-capture-reset\n')
        check('idle capture reset truncates only the WAV',
              ctl.readline() == b'ok\n' and (out / 'audio.wav').stat().st_size == 0)
        reset()
        descriptor(0x100000, 0x200000, 4096)
        setup(0, 0x100000)
        step(1_000_000)
        before_pos, before_stats, before_pcm = pos(), stats(), wav_frames()
        ctl.write(b'audio-capture-reset\n')
        check('active DMA rejects capture reset', ctl.readline().startswith(b'error: playback must be idle'))
        check('rejected capture reset preserves pointer, counters and PCM',
              stats() == before_stats and pos() == before_pos and wav_frames() == before_pcm)
        step(1_000_000)
        check('playback advances after rejected capture reset', pos() == before_pos + 48 * 4)
        qmp('system_reset')
        ctl.write(b'audio-capture-reset\n')
        check('new idle reset succeeds after active capture',
              ctl.readline() == b'ok\n' and (out / 'audio.wav').stat().st_size == 0)

        # A format transition used to disable the only capture. Exercise the
        # actual FIFO with known onset bytes, including deliberately bad handoff
        # and payload controls. This is digital model coverage, not a decoder
        # or analog-codec reproduction of the reported FLAC -> MP3 noise.
        transition_results = []
        def transition(old, new, fault=None):
            reset()
            ctl.write(b'audio-capture-reset\n')
            assert ctl.readline() == b'ok\n'
            def configure(domain, address, data):
                rate, channels, width = domain
                numerator, denominator, divider = {48000:(32,12500,1),44100:(294,15625,8)}[rate]
                write(0x1000007c,(1<<29)|(numerator<<20)|denominator)
                wr(0x6018,(divider<<16)|3)
                wr(0x2000,((channels-1)<<12)|((3 if width==2 else 7)<<8)|1)
                qtest(f'write {address:#x} {len(data)} 0x{data.hex()}')
                descriptor(0x100000,address,len(data)//4,next_addr=0,control=0)
                wr(0x1000,16);wr(0x1008,1<<16);wr(0x14,0x100000)
                wr(0x1004,1);wr(8,1)
            def tone(domain, frames):
                _, channels, width=domain
                values=[((-1 if channel%2 else 1)*(300+n%37))*(65536 if width==4 else 1)
                        for n in range(frames) for channel in range(channels)]
                return struct.pack('<'+('h' if width==2 else 'i')*len(values),*values)
            wr(0x6024,0)
            first=tone(old,128)
            configure(old,0x200000,first)
            wr(0x6024,8);step((8*1_000_000_000+old[0]-1)//old[0]);wr(0x6024,0);wr(8,0)
            prior=pcm_capture.read(out/'audio.wav.pcm')
            pcm_capture.exact(prior,*old,first[:8*old[1]*old[2]])
            check('old-format FIFO really contains pending samples',read(0x100c)>>16>0)
            if fault!='stale-fifo':wr(8,2)
            expected=bytes(64*new[1]*new[2])+tone(new,64)
            data=(b'\xff\x7f\x35\x76'+expected[4:]) if fault=='corrupt-onset' else expected
            configure(new,0x300000,data)
            wr(0x6024,8);step((128*1_000_000_000+new[0]-1)//new[0]);wr(0x6024,0);wr(8,0)
            rows=pcm_capture.read(out/'audio.wav.pcm')[len(prior):]
            rejected=False
            try:pcm_capture.exact(rows,*new,expected)
            except ValueError:rejected=True
            check(f'format transition {old}->{new} fault={fault}',rejected==bool(fault))
            # Freeze each case before the next explicit capture reset.
            case=out/f'transition-{len(transition_results):02}.pcm'
            case.write_bytes((out/'audio.wav.pcm').read_bytes())
            transition_results.append(dict(old=old,new=new,fault=fault,rejected=rejected,
                capture=case.name,sha256=hashlib.sha256(case.read_bytes()).hexdigest()))
        domains=[(48000,2,2),(48000,2,4),(44100,2,4),(48000,1,2)]
        for old,new in [(domains[0],d) for d in domains]+[(d,domains[0]) for d in domains[1:]]:
            transition(old,new)
        transition(domains[0],domains[1],'stale-fifo')
        transition(domains[1],domains[0],'stale-fifo')
        transition(domains[0],domains[1],'corrupt-onset')
        result['format_transitions']=transition_results
        result['pass'] = True
    except Exception as e:
        result['pass'] = False
        result['error'] = repr(e)
        raise
    finally:
        for s in sockets:
            s.close()
        subprocess.run(['podman', 'stop', '--time', '1', name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        proc.wait(timeout=10)
        log.close()
        (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(out / 'result.json')


if __name__ == '__main__':
    main()
