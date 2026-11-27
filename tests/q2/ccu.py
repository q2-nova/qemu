#!/usr/bin/env python3
"""X2000 CCU masks, pending levels and reset isolation via deterministic qtest.

Source: SDK xburst2/core/smp.c and core/include/ccu.h. CPU WAIT/offline
semantics are separately tested by the mainline hotplug regression.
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
BASE = 0x12200000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('cc-test-' + uuid.uuid4().hex[:10])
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

        def state():
            ctl.write(b'ccu\n')
            line = ctl.readline().decode().strip()
            assert line.startswith('ok '), line
            return json.loads(line[3:])

        def delivered():
            return state()['delivered']

        check('secondary held in reset', state()['reset'] == 2)
        check('loader preset enables CPU0 peripheral/OST paths', read(0x120) == 1 and read(0x1a0) == 1 and delivered() == [0, 0, 0])
        wr(0x120, 0)
        wr(0x1a0, 0)
        wr(0x1000, 1)
        wr(0x1004, 2)
        check('mailboxes retain independent pending levels while masked',
              read(0x1000) == 1 and read(0x1004) == 2 and read(0x140) == 3 and delivered()[1] == 0)
        wr(0x160, 3)
        check('reset-held core cannot receive mailbox IRQ', delivered()[1] == 1)
        wr(0xf00, 0x80001000)
        wr(0x40, 0)
        qmp('query-status')
        check('release delivers retained pending mailbox', delivered()[1] == 3)
        wr(0x160, 2)
        check('mailbox mask withdraws only selected core IRQ', delivered()[1] == 2)
        wr(0x1004, 0)
        check('mailbox clear withdraws IRQ', read(0x140) == 1 and delivered()[1] == 0)
        wr(0x160, 3)
        check('unmask restores still-pending mailbox', delivered()[1] == 1)
        wr(0x1000, 0)
        check('all mailbox sources cleared', delivered()[1] == 0)
        # Generate a peripheral level through the existing SADC/INTC path.
        write(0x1230000c, 1 << 11)
        write(0x1230010c, 1 << 11)
        write(0x10070008, 0)
        write(0x10070000, 1)
        check('peripheral source waits behind both CCU gates', read(0x100) == 3 and delivered()[0] == 0)
        wr(0x120, 1)
        check('peripheral core0 gate', delivered()[0] == 1)
        wr(0x120, 2)
        check('peripheral core1 gate', delivered()[0] == 2)
        wr(0x120, 3)
        check('peripheral level fans out only to enabled cores', delivered()[0] == 3)
        write(0x12300108, 1 << 11)
        check('INTC per-core mask propagates into CCU', read(0x100) == 1 and delivered()[0] == 1)
        write(0x1007000c, 1)
        check('peripheral acknowledgement lowers CCU IRQ', delivered()[0] == 0)
        # OST software flag writes generate each core's input independently.
        for cpu in range(2):
            write(0x12100010 + cpu * 0x100, 0)
            write(0x1210000c + cpu * 0x100, 1)
        check('OST flags retained while CCU masked', read(0x180) == 3 and delivered()[2] == 0)
        wr(0x1a0, 1)
        check('OST core0 gate', delivered()[2] == 1)
        wr(0x1a0, 2)
        check('OST core1 gate', delivered()[2] == 2)
        wr(0x40, 2)
        qmp('query-status')
        check('holding core1 resets its external IRQ delivery', delivered() == [0, 0, 0])
        wr(0x1004, 4)
        check('pending mailbox survives while core reset is held', read(0x140) == 2 and delivered()[1] == 0)
        wr(0x40, 0)
        qmp('query-status')
        check('reset release restores all enabled pending inputs', delivered() == [0, 2, 2])
        for off in (0x100, 0x140, 0x180, 0x20):
            before = read(off)
            wr(off, 0xffffffff)
            check(f'status {off:#x} is read-only', read(off) == before)
        wr(0x120, 0xfffffffc)
        wr(0x160, 0xfffffffc)
        wr(0x1a0, 0xfffffffc)
        check('nonexistent core mask bits cannot route IRQs', delivered() == [0, 0, 0])
        qmp('system_reset')
        check('machine reset clears pending and restores loader masks', state()['reset'] == 2 and
              state()['pending'] == [0, 0, 0] and delivered() == [0, 0, 0] and
              [read(o) for o in (0x120, 0x160, 0x1a0)] == [1, 0, 1])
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
