#!/usr/bin/env python3
"""Deterministic X2000 peripheral clock, divider and gate regression."""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
BASE = 0x10002000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    ap.add_argument('--binary', type=Path,
                    default=ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel')
    ap.add_argument('--out', type=Path)
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = args.binary.resolve()
    name = 'q2-clk-test-' + uuid.uuid4().hex[:10]
    out = args.out.resolve() if args.out else ROOT / 'build/qemu-x2000' / name
    out.mkdir(parents=True, exist_ok=False)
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
              'runner_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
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

        def rd(addr):
            return int(qtest(f'readl {addr:#x}'), 0)

        for base in (0x12000000, 0x12100000, 0x12100100):
            cnt = 0x10 if base == 0x12000000 else 0x18
            for prescale in range(4):
                write(base + 4, 0)
                write(base, prescale)
                write(base + 8, 1)
                write(base + 4, 1)
                step(1_000_000)
                check(f'{base:#x} divisor {4 ** prescale}',
                      rd(base + cnt) == 24000 // (4 ** prescale))
                before = rd(base + cnt)
                write(0x10000020, 1 << 20)
                step(1_000_000)
                check(f'{base:#x} divisor {prescale} gated', rd(base + cnt) == before)
                write(0x10000020, 0)
                step(1_000_000)
                check(f'{base:#x} divisor {prescale} resumed',
                      rd(base + cnt) == before + 24000 // (4 ** prescale))
            write(base + 4, 0)
            write(base, 0)
            write(base + 8, 1)
            write(base + 4, 1)
            for _ in range(100):
                step(1)
                write(base + 4, 1)
                rd(base + cnt)
            check(f'{base:#x} fractional cycles survive reads/writes', rd(base + cnt) == 2)
            write(base, 1)
            step(100)
            check(f'{base:#x} rate change preserves fractional tick', rd(base + cnt) == 3)
            write(base + 4, 0)
        for base in (0x12100000, 0x12100100):
            write(base, 0)
            write(base + 8, 1)
            write(base + 0x14, 24)
            write(base + 0x0c, 0)
            write(base + 0x10, 0)
            write(base + 4, 1)
            step(500)
            write(0x10000020, 1 << 20)
            step(10_000)
            check(f'{base:#x} gate cancels compare deadline', rd(base + 0x0c) == 0)
            write(0x10000020, 0)
            step(499)
            check(f'{base:#x} compare never early', rd(base + 0x0c) == 0)
            step(1)
            check(f'{base:#x} resumed compare fires', rd(base + 0x0c) == 1 and rd(base + 0x18) == 0)
            write(base + 0x0c, 0)
            write(base, 1)
            step(3999)
            check(f'{base:#x} divided compare never early', rd(base + 0x0c) == 0)
            step(1)
            check(f'{base:#x} divided periodic compare fires', rd(base + 0x0c) == 1)
            write(base + 4, 0)
        qmp('system_reset')
        qmp('query-status')
        check('warm reset clears timers and gates',
              all(rd(base + 4) == 0 and rd(base) == 0
                  for base in (0x12000000, 0x12100000, 0x12100100)))
        for n in range(6):
            base = 0x10050000 + n * 0x1000
            gate = 0x10000020 if n < 4 else 0x10000028
            bit = 7 + n if n < 4 else n - 4
            write(base, 3)  # standard speed
            write(base + 0x14, 591)
            write(base + 0x18, 600)  # +9 = 1200 PCLKs/SCL
            write(base + 4, 0x7e)  # generated absent target
            write(base + 0x6c, 1)
            write(base + 0x10, 0x200)
            step(90_000)  # half an address/data transfer at 100 kHz
            check(f'I2C{n} transfer not immediate', rd(base + 0x74) == 1 and rd(base + 0x80) == 0)
            write(gate, 1 << bit)
            step(1_000_000)
            check(f'I2C{n} clock gate freezes transfer', rd(base + 0x74) == 1 and rd(base + 0x80) == 0)
            write(gate, 0)
            step(89_999)
            check(f'I2C{n} transfer deadline not early', rd(base + 0x80) == 0)
            step(1)
            check(f'I2C{n} resumes to real address NACK', rd(base + 0x80) == 1 and rd(base + 0x74) == 0)
            rd(base + 0x54)  # clear abort
            write(base + 0x10, 0x200)
            cpccr = rd(0x10000000)
            write(0x10000000, (cpccr & ~(15 << 16)) | (4 << 16))
            step(89_999)
            check(f'I2C{n} faster PCLK deadline not early', rd(base + 0x80) == 0)
            step(1)
            check(f'I2C{n} divider changes wire speed', rd(base + 0x80) == 1)
            write(0x10000000, cpccr)
            rd(base + 0x54)
            write(base + 0x10, 0x200)
            write(base + 0x6c, 0)
            step(1_000_000)
            check(f'I2C{n} disable cancels queued transfer', rd(base + 0x80) == 0 and rd(base + 0x74) == 0)
        console = 0x10033000
        write(console + 4, 2)
        check('direct-boot UART3 exposes enabled console TX request',
              rd(console + 12) == 3 and rd(console + 8) & 15 == 2)
        write(console + 4, 0)
        for n in range(10):
            base = 0x10030000 + n * 0x1000
            gate = 0x10000020 if n < 3 else 0x10000028
            bit = n + 14 if n < 3 else n + 13
            write(base + 12, 0x83)
            write(base, 15)  # 24 MHz / 16 / 15 = 100 kbaud
            write(base + 4, 0)
            write(base + 12, 3)
            write(base + 8, 0xd7)  # UART enabled, FIFO mode with both FIFOs cleared
            write(base + 16, 0x10)  # loopback
            write(base + 4, 1)  # RX IRQ
            write(base, 0x51)
            step(50_000)
            check(f'UART{n} shift register is timed', rd(base + 20) & 0x61 == 0x20)
            write(gate, 1 << bit)
            step(1_000_000)
            check(f'UART{n} gate pauses shift register', rd(base + 20) & 0x41 == 0)
            write(gate, 0)
            step(49_999)
            check(f'UART{n} no early transmit', rd(base + 20) & 1 == 0)
            step(1)
            check(f'UART{n} resumed character completes', rd(base + 20) & 0x61 == 0x61)
            step(200_000)
            write(gate, 1 << bit)
            step(1_000_000)
            check(f'UART{n} RX timeout pauses with clock', rd(base + 8) & 15 == 1)
            write(gate, 0)
            step(199_999)
            check(f'UART{n} RX timeout not early', rd(base + 8) & 15 == 1)
            step(1)
            check(f'UART{n} RX timeout resumes', rd(base + 8) & 15 == 12)
            check(f'UART{n} loopback byte preserved', rd(base) == 0x51)
            write(base, 0x52)
            write(base, 0x53)
            step(100_000)
            check(f'UART{n} first FIFO byte in order', rd(base) == 0x52 and rd(base + 20) & 0x40 == 0)
            step(100_000)
            check(f'UART{n} second FIFO byte in order', rd(base) == 0x53 and rd(base + 20) & 0x40 != 0)
        # SFC: 1.2 GHz / 30 / 4 = 10 MHz, ID command has 24 wire clocks.
        base = 0x13440000
        write(0x10000074, 29)
        write(base + 0x00, 1 << 14)     # GLB0.CDT_EN, as the stock and mainline drivers set
        write(base + 0x2c, 2)
        write(base + 0x800, 0)
        write(base + 0x804, (1 << 24) | (1 << 16) | 0x9f)
        write(base + 0x7c, 1 << 31)
        write(base + 0x64, 1)
        step(1200)
        check('SFC command waits for serial clocks', rd(base + 0x68) == 0)
        write(0x10000020, 1 << 2)
        step(1_000_000)
        check('SFC gate freezes serial transfer', rd(base + 0x68) == 0)
        write(0x10000020, 0)
        step(1199)
        check('SFC resumed transfer not early', rd(base + 0x68) == 0)
        step(1)
        check('SFC timed ID read completes', rd(base + 0x68) == 4 and rd(base + 0x1000) & 65535 == 0x72e5)
        write(base + 0x6c, 31)
        write(base + 0x64, 1)
        step(1200)
        write(0x10000074, 59)  # halve serial clock mid-command
        step(2399)
        check('SFC divider slows remaining transfer', rd(base + 0x68) == 0)
        step(1)
        check('SFC divided transfer completes', rd(base + 0x68) == 4)
        write(base + 0x64, 2)
        check('SFC STOP cancels pending FIFO without END', rd(base + 0x68) == 0)
        for n in (1, 2):
            base = 0x13430000 + n * 0x30000
            cdr = 0x100000a4 if n == 1 else 0x100000a8
            gate = 0x10000020 if n == 1 else 0x10000028
            bit = 5 if n == 1 else 25
            write(cdr, 5)  # 100 MHz controller input
            write(base + 0x34, 1)  # command complete enable
            write(base + 0x2c, 0x505)  # 10 MHz SD clock
            write(base + 0x0c, 0)  # CMD0 has 48 clocks and no response
            step(2400)
            check(f'MSC{n} command inhibit during timed transfer', rd(base + 0x24) & 1 and rd(base + 0x30) & 1 == 0)
            write(gate, 1 << bit)
            step(1_000_000)
            check(f'MSC{n} gate pauses command', rd(base + 0x30) & 1 == 0)
            write(gate, 0)
            step(2399)
            check(f'MSC{n} command completion not early', rd(base + 0x30) & 1 == 0)
            step(1)
            check(f'MSC{n} command completes after ungating', rd(base + 0x30) & 1 and rd(base + 0x24) & 1 == 0)
            write(base + 0x30, 1)
            write(base + 0x0c, 0)
            step(2400)
            write(cdr, 11)  # halve controller source rate
            step(4799)
            check(f'MSC{n} divider slows pending command', rd(base + 0x30) & 1 == 0)
            step(1)
            check(f'MSC{n} divided command completes', rd(base + 0x30) & 1)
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
