#!/usr/bin/env python3
"""Deterministic X2000 watchdog register and deadline regression.

Sources: SDK ingenic_wdt.h/.c and clk-x2000.c. No guest CPU executes.
Pretimeout IRQ and physical clock/reset persistence are not qualified here.
"""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import subprocess
import time

BASE = 0x10002000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, required=True)
    ap.add_argument('--qemu', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = args.qemu.resolve()
    out = args.out.resolve()
    out.mkdir(parents=True)
    command = [str(binary), '-M', 'q2', '-accel', 'qtest',
               '-kernel', str(kernel), '-display', 'none',
               '-nic', 'none', '-serial', 'null', '-monitor', 'none',
               '-chardev', 'socket,id=q2ctl,path=ctl.sock,server=on,wait=off',
               '-qtest', 'unix:qtest.sock,server=on,wait=off',
               '-qmp', 'unix:qmp.sock,server=on,wait=off']
    log = (out / 'qemu.log').open('w')
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, cwd=out)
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

        def enable(value):
            qtest(f'writeb {BASE + 4:#x} {value}')

        def setup(ctrl=2, full=65535, rtc=True):
            # OPCR bit 2 selects the 32768 Hz RTC clock; clear, the RTC
            # input is EXCLK / 512.
            opcr = int(qtest('readl 0x10000024'), 0)
            write(0x10000024, opcr | 4 if rtc else opcr & ~4)
            enable(0)
            wr(0x3c, 1 << 16)
            wr(0, full)
            wr(8, 0)
            wr(12, ctrl)
            enable(1)

        # CPM register classes from the X2000 SDK/upstream CGU map. Busy
        # bit 28 masking must not destroy scratch, USB or fractional fields.
        for off in (0x34, 0x38, 0x3c, 0x40, 0x44, 0x48, 0x60, 0x70,
                    0x7c, 0x80, 0x84, 0x88, 0x8c, 0x90, 0x94, 0x98,
                    0x9c, 0xa0, 0xac):
            write(0x10000000 + off, 1 << 28)
            check(f'CPM noninteger register {off:#x} preserves bit 28',
                  int(qtest(f'readl {0x10000000 + off:#x}'), 0) == 1 << 28)
        qmp('system_reset')
        qmp('query-status')
        check('reset defaults', all(read(o) == 0 for o in (0, 4, 8, 12, 0x1c)))
        setup()
        step(1_000_000)
        check('byte enable and RTC counter', read(4) == 1 and read(8) == 32)
        # Frequent writes/readbacks must not discard partial RTC ticks.
        for _ in range(100):
            wr(4, 1)
            step(10_000)
            read(8)
        check('fraction survives redundant enable and reads', read(8) == 65)
        before = read(8)
        wr(0x2c, 1 << 16)
        step(100_000_000)
        check('stop-set freezes counter', read(8) == before and read(0x1c) == 1 << 16)
        wr(0x2c, 1)
        wr(0x3c, 1)
        check('other TCU channels cannot affect watchdog stop', read(0x1c) == 1 << 16)
        wr(0x1c, 0)
        check('stop status read-only', read(0x1c) == 1 << 16)
        wr(0x3c, 1 << 16)
        step(1_000_000)
        check('stop-clear resumes without catch-up', read(8) == 98)
        enable(0)
        before = read(8)
        step(100_000_000)
        check('disable freezes counter', read(8) == before)
        enable(1)
        step(1_000_000)
        check('enable resumes position', read(8) == 131)
        qtest(f'writew {BASE + 12:#x} {2 | (1 << 10)}')
        check('CLRZ clears counter and self-clears', read(8) == 0 and read(12) == 2)
        step(1_000_000)
        wr(12, read(12))
        check('TCSR read-modify-write does not repeat CLRZ', read(8) == 32)
        for div in range(6):
            setup(2 | div << 3)
            step(1_000_000_000)
            check(f'RTC divisor {4 ** div}', read(8) == 32768 // (4 ** div))
        setup(2, rtc=False)
        step(1_000_000_000)
        check('RTC source without OPCR bit 2 counts EXCLK / 512', read(8) == 46875)
        setup(4 | 5 << 3)
        step(1_000_000_000)
        check('external clock divisor', read(8) == 23437)
        step(1_000_000_000)
        check('fractional external Hz retained over time', read(8) == 46875)
        # APB from SCLKA = EXCLK, divided by two: 12 MHz, 11718.75 Hz at /1024.
        cpccr = int(qtest('readl 0x10000000'), 0)
        apb = (cpccr & ~(3 << 30 | 3 << 24 | 15 << 16)) | 1 << 30 | 1 << 24 | 1 << 16
        write(0x10000000, apb)
        setup(1 | 5 << 3)
        step(100_000_000)
        check('PCLK from CPM', read(8) == 1171)
        write(0x10000000, (apb & ~(15 << 16)) | (3 << 16))
        step(100_000_000)
        check('PCLK changes settle old interval', read(8) == 1757)
        write(0x10000000, apb)
        gates = int(qtest('readl 0x10000020'), 0)
        before = read(8)
        write(0x10000020, gates | (1 << 28))
        step(1_000_000_000)
        check('CPM APB gate freezes PCLK watchdog without reset', read(8) == before and read(4) == 1)
        write(0x10000020, gates)
        step(100_000_000)
        check('CPM APB ungate resumes without gated-time catch-up', read(8) == 2929)
        write(0x10000000, cpccr)
        for ctrl in (0, 3, 7, 2 | 6 << 3, 2 | 7 << 3):
            setup(ctrl)
            step(1_000_000_000)
            check(f'unsupported source/divisor {ctrl:#x} cannot fabricate ticks', read(8) == 0)
        setup()
        wr(0, 0x1234ffff)
        qtest(f'writew {BASE:#x} 65534')
        check('full and half compare storage', read(0) == 0x1234fffe)
        # Unknown writes used to double-count elapsed time on the next access.
        step(1_000_000)
        wr(0x10, 0)
        check('unimplemented register write cannot double-count time', read(8) == 32)
        wr(8, 100)
        check('counter write', read(8) == 100)
        # A one-tick RTC deadline is 30517.578125 ns: never round down.
        setup(2, 1)
        step(30517)
        check('no early reset before RTC tick', read(4) == 1 and read(8) == 0)
        step(1)
        # Flush the reset request through the main loop before inspecting MMIO.
        qmp('query-status')
        check('expiry resets machine', read(4) == 0 and read(0) == 0)
        setup(2 | 5 << 3, 32)
        step(500_000_000)
        wr(12, (2 | 5 << 3) | (1 << 10))
        step(999_999_999)
        check('ping postpones expiry', read(4) == 1 and read(8) == 31)
        step(1)
        qmp('query-status')
        check('pinged deadline expires', read(4) == 0)
        setup(2 | 5 << 3, 32)
        step(500_000_000)
        wr(0x2c, 1 << 16)
        step(2_000_000_000)
        check('stop gate cancels pending reset', read(4) == 1 and read(8) == 16)
        wr(0x3c, 1 << 16)
        step(499_999_999)
        check('resume retains remaining interval', read(4) == 1)
        step(1)
        qmp('query-status')
        check('resumed deadline expires', read(4) == 0)
        result['pass'] = True
    except Exception as e:
        result['pass'] = False
        result['error'] = repr(e)
        raise
    finally:
        for s in sockets:
            s.close()
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
        log.close()
        (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(out / 'result.json')


if __name__ == '__main__':
    main()
