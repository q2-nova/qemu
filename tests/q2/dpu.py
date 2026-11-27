#!/usr/bin/env python3
"""Deterministic DPU MMIO/DMA regression; QEMU qtest CPUs never run the kernel.

All inputs are generated descriptors/pixels. The kernel is loaded only because
-M q2 requires a valid boot image. Test expectations come from SDK register
fields and the stock driver's direct-output descriptors, not DRM code.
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

ROOT = Path(__file__).resolve().parents[2]
BASE = 0x13050000
START, END, DISPLAY, ACK = 1 << 14, 1 << 9, 1 << 17, 1 << 6
PERIOD = 19_440_000  # 384 * 405 / (24 MHz / 3)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('dpu-test-' + uuid.uuid4().hex[:10])
    out.mkdir()
    name = out.name
    image = subprocess.check_output(['podman', 'image', 'inspect', '--format', '{{.Id}}', 'q2-qemu-build'], text=True).strip()
    command = ['podman', 'run', '--rm', '--name', name, '--network', 'none',
               '--security-opt', 'label=disable', '-v', f'{ROOT}:/w', '-w', '/w', image,
               '/w/' + str(binary.relative_to(ROOT)), '-M', 'q2', '-accel', 'qtest',
               '-kernel', '/w/' + str(kernel.relative_to(ROOT)), '-display', 'none',
               '-nic', 'none', '-serial', 'null', '-monitor', 'none',
               '-chardev', f'socket,id=q2ctl,path=/w/{out.relative_to(ROOT)}/ctl.sock,server=on,wait=off',
               '-qtest', f'unix:/w/{out.relative_to(ROOT)}/qtest.sock,server=on,wait=off',
               '-qmp', f'unix:/w/{out.relative_to(ROOT)}/qmp.sock,server=on,wait=off']
    log = (out / 'qemu.log').open('w')
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    result = {'checks': [], 'kernel_sha256': hashlib.sha256(kernel.read_bytes()).hexdigest(),
              'qemu_sha256': hashlib.sha256(binary.read_bytes()).hexdigest(), 'command': command,
              'model_sources': {name: hashlib.sha256((ROOT / 'hw/mips/x2000' / name).read_bytes()).hexdigest()
                                for name in ['misc.c', 'gpio.c', 'dpu.c', 'ctl.c']}}
    sockets = []

    def connect(filename):
        for _ in range(200):
            if proc.poll() is not None:
                raise RuntimeError((out / 'qemu.log').read_text())
            s = socket.socket(socket.AF_UNIX)
            try:
                # Worktree paths can exceed AF_UNIX's pathname limit. The
                # relative name resolves to the same socket inode.
                previous = Path.cwd()
                try:
                    os.chdir(out)
                    s.connect(filename)
                finally:
                    os.chdir(previous)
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

        def pwm_state():
            ctl.write(b'pwm-state 0\n')
            reply = ctl.readline().decode().strip()
            assert reply.startswith('ok '), reply
            return json.loads(reply[3:])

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

        def step(ns=PERIOD):
            qtest(f'clock_step {ns}')

        def check(label, condition):
            assert condition, label
            result['checks'].append(label)

        def irq():
            return bool(int(qtest('readl 0x12300000'), 0) & (1 << 31))

        def descriptor(addr, layer, buf, color, control=4, mask=START | END | DISPLAY):
            fd = [addr, (375 << 16) | 320, control, 0, 320, layer, 0, 0, 0, 0x10, mask]
            ld = [(375 << 16) | 320, 0x400ff, buf, 0, 0, 0, 0, 0, 0, 320, 0, 0]
            for base, words in ((addr, fd), (layer, ld)):
                data = struct.pack('<' + 'I' * len(words), *words)
                qtest(f'write {base:#x} {len(data)} 0x{data.hex()}')
            qtest(f'memset {buf:#x} {320 * 375 * 4} {color}')

        def screenshot(label, byte):
            path = out / (label + '.ppm')
            qmp('screendump', {'filename': '/w/' + str(path.relative_to(ROOT))})
            data = path.read_bytes().split(b'\n', 3)
            check(label, data[:3] == [b'P6', b'320 375', b'255'] and
                  data[3] == bytes([byte]) * (320 * 375 * 3))

        # Use EXCLK / 3 for an exact, independently calculated period.
        # Positive PWM preserves exact RGB; a dark backlight hides scanout.
        write(0x134c0030, 0)
        write(0x134c00b0, (9374 << 16) | 1)
        write(0x134c0020, 1)
        write(0x134c0300, 1)
        write(0x134c0010, 1)
        write(0x10000064, (2 << 30) | 2)
        wr(0x9000, (20 << 16) | 384)
        wr(0x9004, (2 << 16) | 405)
        descriptor(0x100000, 0x101000, 0x200000, 0x22)
        descriptor(0x102000, 0x103000, 0x300000, 0x66)
        wr(0, 0x100000)
        wr(0x200c, DISPLAY)
        wr(4, 1)
        check('composer start and working status', read(0x2010) == START and read(0x2004) & 0x11 == 0x11)
        check('global mask suppresses start IRQ', not irq())
        screenshot('no-instant-frame', 0)
        step(PERIOD - 1)
        check('no early completion', not (read(0x2010) & DISPLAY))
        step(1)
        check('composer/display flags, no SRDMA flag', read(0x2010) == START | END | DISPLAY and irq())
        screenshot('first-frame', 0x22)
        write(0x134c00b0, 9375 << 16)
        write(0x134c0020, 1)
        check('V017 endpoint is electrically dark despite EN/OEN',
              pwm_state()['enabled'] and not pwm_state()['phase_valid'] and pwm_state()['duty'] == 0)
        screenshot('V017-full-duty-dark', 0)
        # Stock's endpoint policy uses PC00 GPIO, not an invalid PWM phase.
        write(0x10010218, 1)  # interrupt clear
        write(0x10010224, 1)  # GPIO mode
        write(0x10010238, 1)  # output
        write(0x10010244, 1)  # constant high
        check('stock GPIO high overrides dark PWM output', pwm_state()['backlight_duty'] == 1)
        screenshot('stock-GPIO-high-lit', 0x22)
        write(0x10010248, 1)  # constant low
        screenshot('stock-GPIO-low-dark', 0)
        write(0x10010228, 1)  # return to device function
        write(0x134c00b0, (9374 << 16) | 1)
        write(0x134c0020, 1)
        check('V018 endpoint has two phases and positive modeled output',
              pwm_state()['phase_valid'] and pwm_state()['duty'] > .999)
        screenshot('V018-full-duty-lit', 0x22)
        write(0x134c0014, 1)
        screenshot('PWM-off-with-retained-frame', 0)
        write(0x134c0010, 1)
        screenshot('PWM-wake-with-retained-frame', 0x22)
        wr(0x2010, 0xffffffff)
        check('INT_FLAG read only', irq())
        wr(0x2008, 0xffffffff)
        check('write-one clear deasserts IRQ, preserves busy', not irq() and read(0x2004) == 0x11)
        step()
        check('continuous descriptor refresh', irq())
        wr(0x2008, 0xffffffff)
        # Queue B: A remains current until end; B appears after a complete B frame.
        wr(0, 0x102000)
        wr(4, 1)  # Redundant start cannot reset the active frame's deadline.
        check('queued descriptor does not switch immediately', read(0x2200) == 0x100000)
        step()
        check('queued descriptor latched at boundary', read(0x2200) == 0x102000)
        screenshot('old-frame-at-switch', 0x22)
        # Mutating a latched layer address must not redirect this frame's DMA.
        write(0x103008, 0x200000)
        step()
        screenshot('latched-layer-frame', 0x66)
        step()
        screenshot('next-layer-frame', 0x22)
        wr(0x2008, 0xffffffff)
        wr(0x2000, 8)
        check('general stop retains current frame', read(0x2004) & 1 and not (read(0x2010) & ACK))
        step()
        check('general stop acknowledged after frame', read(0x2010) & ACK and not (read(0x2004) & 1))
        wr(0x2008, 0xffffffff)
        step(PERIOD * 3)
        check('stopped engine has no late event', read(0x2010) == 0)
        wr(4, 1)
        wr(0x2008, 0xffffffff)
        wr(0x2000, 1)
        step(PERIOD * 2)
        check('quick stop cancels timer without completion/ack', read(0x2010) == 0 and not (read(0x2004) & 1))
        # Stop descriptor and descriptor-level interrupt mask.
        descriptor(0x100000, 0x101000, 0x200000, 0x44, control=5, mask=END)
        wr(0, 0x100000)
        wr(4, 1)
        step()
        check('descriptor interrupt mask and stop bit', read(0x2010) == END and not (read(0x2004) & 1) and not irq())
        screenshot('one-shot-frame', 0x44)
        # Divider changes and clock gate must influence time, not only metadata.
        wr(0x2008, 0xffffffff)
        write(0x10000064, (2 << 30) | 5)
        wr(4, 1)
        step(PERIOD * 2 - 1)
        check('LCD divider doubles period', read(0x2010) == 0)
        step(1)
        check('divided clock completes at calculated boundary', read(0x2010) == END)
        wr(0x2008, 0xffffffff)
        write(0x10000020, 1 << 23)
        wr(4, 1)
        step(PERIOD * 5)
        check('gated LCD has no completion', read(0x2010) == 0)
        write(0x10000020, 0)
        step(1_000_000)  # Next gate poll schedules a full frame.
        step(PERIOD * 2)
        check('ungated LCD resumes', read(0x2010) == END)
        # Follow a descriptor next pointer, independently of FRM_CFG_ADDR updates.
        wr(0x2008, 0xffffffff)
        write(0x10000064, (2 << 30) | 2)
        descriptor(0x100000, 0x101000, 0x200000, 0x11)
        descriptor(0x102000, 0x103000, 0x300000, 0x77, control=5)
        write(0x100000, 0x102000)
        wr(0, 0x100000)
        wr(4, 1)
        step()
        check('DMA follows descriptor next pointer', read(0x2200) == 0x102000)
        step()
        screenshot('linked-descriptor-frame', 0x77)
        check('linked stop descriptor halts engine', not (read(0x2004) & 1))
        wr(0x2008, 0xffffffff)
        # MPLL = 24 MHz * 50, divider 150 -> 8 MHz, same exact period.
        write(0x10000064, (1 << 30) | 149)
        wr(0, 0x102000)
        wr(4, 1)
        wr(0x2008, 0xffffffff)
        step(PERIOD - 1)
        check('MPLL-derived period not early', read(0x2010) == 0)
        step(1)
        check('MPLL-derived period completes', read(0x2010) == END | DISPLAY)
        wr(0x200c, 0)
        check('masking pending event lowers IRQ', not irq())
        wr(0x200c, DISPLAY)
        check('unmasking pending event raises IRQ', irq())
        qmp('system_reset')
        check('reset clears status and timers', read(0x2010) == 0 and read(0x2004) == 0)
        screenshot('reset-frame', 0)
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
