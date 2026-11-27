#!/usr/bin/env python3
"""X2000 SADC channel mapping, narrow MMIO and interrupt regression.

Sources: pristine soc_adc.ko jump table and X2000 SDK ADC v13 driver.
No guest CPU executes; analog timing and repeat mode remain unqualified.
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
BASE = 0x10070000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('ad-test-' + uuid.uuid4().hex[:10])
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

        def check(label, condition):
            assert condition, label
            result['checks'].append(label)

        def irq():
            return int(qtest('readl 0x12300000'), 0) & (1 << 11)

        def inputs(values):
            for channel, value in enumerate(values):
                ctl.write(f'adc {channel} {value}\n'.encode())
                assert ctl.readline().startswith(b'ok')

        values = [17, 193, 367, 541, 719, 1001]
        inputs(values)
        check('powered down at reset', read(0) == 0x8000 and not irq())
        wr(0, 0x803f)
        check('power down inhibits conversion', read(0xc) == 0)
        wr(0, 0)
        for channel, value in enumerate(values):
            wr(0, 1 << channel)
            offset = 0x10 + (channel // 2) * 4
            shift = (channel % 2) * 16
            check(f'channel {channel} correct data pair and completion',
                  ((read(offset) >> shift) & 1023) == value and
                  read(0xc) == 1 << channel and irq())
            wr(0xc, 0)
            check(f'channel {channel} W1C zero preserves flag', irq())
            wr(8, 1 << channel)
            check(f'channel {channel} mask preserves pending flag',
                  not irq() and read(0xc) == 1 << channel)
            wr(8, 0)
            check(f'channel {channel} unmask reasserts IRQ', irq())
            wr(0xc, 1 << channel)
            check(f'channel {channel} acknowledge clears IRQ', not irq())
        wr(0, 0x3f)
        check('simultaneous six-channel conversion', read(0xc) == 0x3f)
        wr(0xc, 0x15)
        check('selective acknowledge preserves other channels', read(0xc) == 0x2a and irq())
        qtest(f'writeb {BASE + 8:#x} 0x2a')
        check('byte interrupt mask', read(8) == 0x2a and not irq())
        qtest(f'writeb {BASE + 9:#x} 0xa5')
        check('upper byte does not corrupt mask', read(8) == 0xa52a and not irq())
        qtest(f'writeb {BASE + 13:#x} 0xff')
        check('upper-byte W1C does not acknowledge lower flags', read(0xc) == 0x2a)
        qtest(f'writeb {BASE + 12:#x} 0x2a')
        check('byte W1C acknowledge', read(0xc) == 0 and not irq())
        qtest(f'writew {BASE:#x} 0x8000')
        check('halfword power-down handshake', read(0) == 0x8000)
        wr(8, 0)
        inputs([1024, 65535, 0, 1, 1022, 1023])
        qtest(f'writew {BASE:#x} 0x3f')
        check('input clipping and all three pairs',
              [read(o) for o in (0x10, 0x14, 0x18)] ==
              [0x03ff03ff, 0x00010000, 0x03ff03fe])
        check('halfword data reads select channel lanes',
              int(qtest(f'readw {BASE + 0x18:#x}'), 0) == 1022 and
              int(qtest(f'readw {BASE + 0x1a:#x}'), 0) == 1023)
        check('byte data read selects upper channel byte',
              int(qtest(f'readb {BASE + 0x1b:#x}'), 0) == 3)
        qmp('system_reset')
        qmp('query-status')
        check('warm reset clears pending IRQ and conversion registers',
              read(0) == 0x8000 and read(0xc) == 0 and not irq() and
              all(read(o) == 0 for o in (0x10, 0x14, 0x18)))
        wr(0, 1)
        check('external input survives device reset', read(0x10) == 1023 and irq())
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
