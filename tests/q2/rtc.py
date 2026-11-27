#!/usr/bin/env python3
"""Deterministic X2000 RTC register, counter and interrupt regression.

Sources: SDK X2000 rtc.h and stock RTC write sequence. No guest CPU executes.
Oscillator calibration and physical wake/reset retention are not qualified.
"""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
BASE = 0x10003000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('rt-test-' + uuid.uuid4().hex[:10])
    out.mkdir()
    name = out.name
    image = subprocess.check_output(['podman', 'image', 'inspect', '--format', '{{.Id}}', 'q2-qemu-build'], text=True).strip()
    command = ['podman', 'run', '--rm', '--name', name, '--network', 'none',
               '--security-opt', 'label=disable', '-v', f'{ROOT}:/w', '-w', '/w', image,
               '/w/' + str(binary.relative_to(ROOT)), '-M', 'q2', '-accel', 'qtest',
               '-kernel', '/w/' + str(kernel.relative_to(ROOT)), '-display', 'none',
               '-rtc', 'base=2040-01-01T00:00:00,clock=vm',
               '-nic', 'none', '-serial', 'null', '-monitor', 'none',
               '-chardev', f'socket,id=q2ctl,path=/w/{out.relative_to(ROOT)}/ctl.sock,server=on,wait=off',
               '-qtest', f'unix:/w/{out.relative_to(ROOT)}/qtest.sock,server=on,wait=off',
               '-qmp', f'unix:/w/{out.relative_to(ROOT)}/qmp.sock,server=on,wait=off']
    log = (out / 'qemu.log').open('w')
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    result = {'checks': [], 'kernel_sha256': hashlib.sha256(kernel.read_bytes()).hexdigest(),
              'qemu_sha256': hashlib.sha256(binary.read_bytes()).hexdigest(), 'command': command}
    sockets = []

    def connect(filename):
        for _ in range(200):
            if proc.poll() is not None:
                raise RuntimeError((out / 'qemu.log').read_text())
            s = socket.socket(socket.AF_UNIX)
            try:
                s.connect(str(out / filename))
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

        def protected(off, value):
            wr(0x3c, 0xa55a)
            wr(off, value)

        def irq():
            return int(qtest('readl 0x12300020'), 0) & 1

        check('configured UTC base and reset control', read(4) == 2208988800 and read(0) == 0x81)
        wr(4, 123)
        check('locked writes ignored', read(4) == 2208988800)
        wr(0x3c, 0xa55b)
        wr(4, 123)
        check('incorrect key rejected', read(0x3c) == 0xa55b and read(4) == 2208988800)
        wr(0x3c, 0xa55a)
        check('valid key opens write latch', read(0x3c) == 0x8000a55a)
        wr(4, 100)
        wr(4, 200)
        check('protected write consumes latch', read(4) == 100 and read(0x3c) == 0xa55a)
        protected(0x34, 0x12345678)
        step(400_000_000)
        for _ in range(100):
            read(4)
            protected(0, read(0))
            step(1_000_000)
        check('reads and control writes retain subsecond phase', read(4) == 100)
        protected(0, 0)
        step(2_000_000_000)
        check('disabled counter is frozen', read(4) == 100 and not irq())
        protected(0, 0x21)
        step(499_999_999)
        check('resume does not catch up or fire early', read(4) == 100 and not irq())
        step(1)
        check('update flag and IRQ at retained deadline', read(4) == 101 and read(0) == 0xe1 and irq())
        protected(0, 0x41)
        check('masked update flag remains pending', read(0) == 0xc1 and not irq())
        protected(0, 0x61)
        check('unmasking sticky update raises IRQ', irq())
        protected(0, 0x21)
        check('write zero clears update flag and IRQ', read(0) == 0xa1 and not irq())
        protected(0, 0x71)
        check('writing ones cannot synthesize status flags', read(0) == 0xa1 and not irq())
        protected(8, 103)
        protected(0, 0x0d)
        step(1_000_000_000)
        check('alarm does not fire before equality', read(4) == 102 and not (read(0) & 0x10) and not irq())
        step(1_000_000_000)
        check('alarm comparator raises sticky flag and IRQ', read(4) == 103 and (read(0) & 0x50) == 0x50 and irq())
        protected(0, 0x55)
        check('alarm mask preserves status', (read(0) & 0x50) == 0x50 and not irq())
        protected(0, 0x5d)
        check('alarm unmask raises IRQ without new compare', irq())
        protected(0, 0x4d)
        check('alarm flag cleared independently of update', (read(0) & 0x50) == 0x40 and not irq())
        protected(8, 104)
        protected(0, 1)
        step(1_000_000_000)
        check('disabled comparator cannot set alarm flag', read(4) == 104 and not (read(0) & 0x10))
        protected(4, 0xfffffffe)
        protected(8, 0)
        protected(0, 0x0d)
        step(1_999_999_999)
        check('unsigned counter reaches final second without early alarm', read(4) == 0xffffffff and not irq())
        step(1)
        check('counter wrap matches alarm zero', read(4) == 0 and irq())
        step(250_000_000)
        wr(0x3c, 0xa55a)
        qmp('system_reset')
        qmp('query-status')
        check('warm reset retains time, scratch and pending IRQ', read(4) == 0 and read(0x34) == 0x12345678 and irq())
        check('warm reset closes write latch', not (read(0x3c) & 0x80000000))
        protected(0, 1)
        step(749_999_999)
        check('warm reset retains fractional phase', read(4) == 0)
        step(1)
        check('retained phase reaches next second', read(4) == 1)
        protected(8, 1)
        protected(0, 0x0d)
        check('equal alarm does not fire on programming or read', not irq())
        step(1_000_000_000)
        check('equal alarm is not retroactive', read(4) == 2 and not irq())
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
