#!/usr/bin/env python3
"""CS43131 control-port/reset regression through X2000 I2C5 and GPIO MMIO.

Expectations: Cirrus DS1155F2 sections 4.13 and 6; stock four-address loops
and PB14 reset pulse. No kernel instructions execute under qtest.
"""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import struct
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
BASE = 0x10055000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('cs-test-' + uuid.uuid4().hex[:10])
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

        virtual_ns = 0

        def qtest(cmd):
            nonlocal virtual_ns
            qt.write((cmd + '\n').encode())
            response = qt.readline().decode().strip()
            assert response.startswith('OK'), (cmd, response)
            if cmd.startswith('clock_step'):
                virtual_ns = int(response[2:].strip(), 0)
            return response[2:].strip()

        def write(addr, value):
            qtest(f'writel {addr:#x} {value:#x}')

        def read(off):
            return int(qtest(f'readl {BASE + off:#x}'), 0)

        def wr(off, value):
            write(BASE + off, value)
            if off == 0x10:
                # Advance to actual controller deadlines, including address ACK.
                while read(0x74):
                    qtest('clock_step')

        def step(ns):
            qtest(f'clock_step {ns}')

        def now():
            return virtual_ns

        def until(deadline):
            step(max(0, deadline - now()))

        def check(label, condition):
            assert condition, label
            result['checks'].append(label)

        def select(addr=0x31):
            wr(0x6c, 0)
            wr(4, addr)
            read(0x54)  # clear TX abort
            read(0x40)
            wr(0x6c, 1)

        def send(data, stop=True):
            for i, byte in enumerate(data):
                wr(0x10, byte | (0x200 if stop and i == len(data) - 1 else 0))
            return read(0x80)

        def regwrite(reg, values, ctrl=0, addr=0x31):
            select(addr)
            data = list(reg.to_bytes(3, 'big')) + [ctrl] + list(values)
            return send(data)

        def regread(reg, count=1, ctrl=0, addr=0x31):
            select(addr)
            assert not send(list(reg.to_bytes(3, 'big')) + [ctrl], stop=False)
            data = []
            for i in range(count):
                wr(0x10, 0x100 | (0x400 if i == 0 else 0) |
                   (0x200 if i == count - 1 else 0))
                assert not read(0x80)
                data.append(read(0x10))
            return data

        def ready():
            ctl.write(b'dac\n')
            reply = ctl.readline().decode().strip()
            assert reply.startswith('ok '), reply
            return json.loads(reply[3:])[1]['ready']

        def reset_pin(level):
            bit = 1 << 14
            write(0x10010118, bit)  # GPIOB INT clear
            write(0x10010124, bit)  # mask = GPIO
            write(0x10010138, bit)  # direction = output
            write(0x10010144 if level else 0x10010148, bit)

        select()
        check('codec held in board reset NACKs', send([1]) & 1)
        reset_pin(0)
        step(1_498_649)
        select()
        check('control port unavailable before 1.5 ms startup', send([1]) & 1)
        step(1)
        for addr in range(0x30, 0x34):
            check(f'endpoint {addr:#x} device ID', regread(0x10000, 3, 1, addr) == [0x43, 0x13, 0x10])
            check(f'endpoint {addr:#x} reset power state', regread(0x20000, addr=addr) == [0xfe])
        check('no auto-increment repeats selected register', regread(0x10000, 3) == [0x43] * 3)
        check('bit 23 is address data, not auto-increment', regread(0x810000) == [0])
        # Mainline regmap uses a zero pad/control byte; stock writes INCR=1.
        check('mainline-style single register write accepted', not regwrite(0x90001, [0x42]))
        check('control byte is not register data', regread(0x90001) == [0x42])
        regwrite(0x90001, [0x31, 0x32], ctrl=1)
        check('stock-style incrementing write and read', regread(0x90001, 2, 1) == [0x31, 0x32])
        regwrite(0x90001, [0x21, 0x22], ctrl=0)
        check('nonincrementing writes target same register', regread(0x90001, 2, 1) == [0x22, 0x32])
        for addr in range(0x30, 0x34):
            regwrite(0x90001, [addr], addr=addr)
        check('four register files are independent', [regread(0x90001, addr=a)[0] for a in range(0x30, 0x34)] == list(range(0x30, 0x34)))
        regwrite(0x10000, [0, 0, 0], ctrl=1)
        check('device identity read only', regread(0x10000, 3, 1) == [0x43, 0x13, 0x10])
        regwrite(0xf0000, [0xff])
        check('software cannot fabricate interrupt status', regread(0xf0000) == [0])
        check('reserved control sizes reject data', regwrite(0x90001, [0x77], ctrl=2) & 8)
        check('rejected control leaves register unchanged', regread(0x90001) == [0x31])
        select()
        send([1, 0, 0], stop=False)
        wr(0x10, 0x700)
        check('missing control byte rejected on repeated-start read', read(0x80) & 1)
        reset_pin(1)
        select()
        check('asserted reset rejects transactions', send([1]) & 1)
        step(1_000_000)
        reset_pin(0)
        step(1_500_000)
        for addr in range(0x30, 0x34):
            check(f'board reset restores endpoint {addr:#x}', regread(0x90001, addr=addr) == [0x78])
        regwrite(0x90001, [0x11])
        qmp('system_reset')
        reset_pin(0)
        step(1_500_000)
        check('machine reset restores codec registers', regread(0x90001) == [0x78])
        # Readiness is delayed and canceled if the block is stopped/reset.
        regwrite(0x20000, [0xf6])  # crystal on, PLL off
        crystal_start = now()
        check('crystal not instantly ready', regread(0xf0000) == [0])
        until(crystal_start + 6_499_999)
        check('crystal startup boundary not early', ready() == 0)
        step(1)
        check('crystal ready at modeled maximum startup delay', regread(0xf0000) == [0x10])
        check('live ready condition survives status read', regread(0xf0000) == [0x10])
        regwrite(0x20000, [0xfe])
        check('powered-down crystal retains unread sticky status', regread(0xf0000) == [0x10])
        check('inactive sticky condition clears after read', regread(0xf0000) == [0])
        regwrite(0x30001, [1])  # PLL start while powered down
        step(2_000_000)
        check('PLL start needs PLL power', regread(0xf0000) == [0])
        regwrite(0x20000, [0xfa])
        step(999_999)
        check('PLL lock boundary not early', ready() == 0)
        step(1)
        check('PLL ready after modeled lock delay', regread(0xf0000) == [4])
        regwrite(0x30001, [0])
        check('PLL stop leaves sticky ready until read', regread(0xf0000) == [4] and regread(0xf0000) == [0])
        regwrite(0x30001, [1])
        step(500_000)
        regwrite(0x20000, [0xfe])
        step(1_000_000)
        check('power-down cancels pending PLL readiness', regread(0xf0000) == [0])
        regwrite(0x20000, [0xf6])
        reset_pin(1)
        step(10_000_000)
        reset_pin(0)
        step(1_500_000)
        check('reset cancels pending ready events', regread(0xf0000) == [0])
        ctl.write(b'dac\n')
        reply = ctl.readline().decode().strip()
        check('DAC diagnostics expose four separate endpoints', reply.startswith('ok ') and len(json.loads(reply[3:])) == 4)
        result['dac'] = json.loads(reply[3:])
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
