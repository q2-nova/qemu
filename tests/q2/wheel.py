#!/usr/bin/env python3
"""Q2 wheel and touchscreen protocol, reset and IRQ regression.

No guest CPU executes. Protocols come from pristine hyn_slider.ko and hyn_touch.ko;
30 ms boot window, 10 ms scans and 200 us IRQ pulses remain model timings.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import uuid

from panel_bus import set_panel_supply

ROOT = Path(__file__).resolve().parents[2]
BASE = 0x10052000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    ap.add_argument('--qemu', type=Path, default=ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = args.qemu.resolve()
    os.chdir(ROOT)
    out = ROOT / 'build/qemu-x2000' / ('wh-test-' + uuid.uuid4().hex[:10])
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
                s.connect(str((out / filename).relative_to(ROOT)))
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
        base = BASE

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
            return int(qtest(f'readl {base + off:#x}'), 0)

        def wr(off, value):
            write(base + off, value)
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

        def regread(reg, count=1, boot=False):
            select(0x6a if boot else 0x15)
            command = list(reg.to_bytes(2, 'big')) if boot else [reg]
            if send(command, stop=False):
                return None
            data = []
            for i in range(count):
                wr(0x10, 0x100 | (0x400 if i == 0 else 0) |
                   (0x200 if i == count - 1 else 0))
                if read(0x80):
                    return None
                data.append(read(0x10))
            return data

        def bootcmd(data):
            select(0x6a)
            return send(data)

        def reset_pin(level, port=1, pin=20):
            gpio = 0x10010000 + port * 0x100
            bit = 1 << pin
            # PAT0 supplies the raw reset level.
            write(gpio + (0x44 if level else 0x48), bit)
            write(gpio + 0x18, bit)
            write(gpio + 0x24, bit)
            write(gpio + 0x38, bit)

        def irq_high(port=1, pin=21):
            gpio = 0x10010000 + port * 0x100
            return bool(int(qtest(f'readl {gpio:#x}'), 0) & (1 << pin))

        def control(command, expected='ok'):
            ctl.write(command.encode() + b'\n')
            reply = ctl.readline().decode().strip()
            assert reply == expected, (command, reply)

        check('application identity and released position',
              regread(0xa7, 4) == [0xb6, 2, 1, 0] and regread(0x21) == [0])
        check('boot endpoint absent without reset window', regread(0xa003, boot=True) is None)
        control('wheel 50')
        pulse_start = now()
        check('touch updates position and asserts IRQ', regread(0x21) == [50] and not irq_high())
        until(pulse_start + 199_999)
        check('IRQ pulse remains low until model deadline', not irq_high())
        step(1)
        check('IRQ pulse ends at model deadline', irq_high())
        control('wheel 50')
        check('unchanged position does not pulse IRQ', irq_high())
        control('wheel up')
        check('release reports zero', regread(0x21) == [0])
        control('wheel spin 1 200 100')
        step(10_000_000)
        check('scan advances at modeled interval', regread(0x21) == [20])
        reset_pin(0)
        check('held reset NACKs both addresses and releases IRQ',
              regread(0x21) is None and regread(0xa003, boot=True) is None and irq_high())
        control('wheel 100')
        control('wheel spin 1 200 10')
        step(100_000_000)
        check('touch/spin suppressed while reset is held', irq_high())
        reset_pin(1)
        boot_start = now()
        check('release opens boot window and clears stale touch',
              regread(0xa003, boot=True) == [0] and regread(0x21) == [0])
        until(boot_start + 29_990_000)
        check('boot window before boundary', regread(0xa003, boot=True) == [0])
        # Repeated writes of a released reset pin must not extend the window.
        reset_pin(1)
        until(boot_start + 30_000_000)
        check('boot window closes without a fresh reset edge', regread(0xa003, boot=True) is None)
        reset_pin(0)
        step(11_000_000)
        reset_pin(1)
        check('boot enter command accepted', bootcmd([0xa0, 1, 0xab]) == 0)
        step(100_000_000)
        check('boot mode persists beyond entry window', regread(0xa003, boot=True) == [0xc1])
        check('application endpoint absent in boot mode', regread(0x21) is None)
        control('wheel 123')
        control('wheel spin 1 200 10')
        step(20_000_000)
        check('boot mode suppresses touch IRQ', irq_high())
        check('stock firmware checksum response', bootcmd([0xa0, 3, 0]) == 0 and
              regread(0xa000, boot=True) == [1] and regread(0xa008, 2, boot=True) == [0xdc, 0x56])
        check('boot exit restores released application', bootcmd([0xa0, 6, 0xee]) == 0 and
              regread(0x21) == [0] and regread(0xa003, boot=True) is None)
        control('wheel spin 1 200 1000')
        step(30_000_000)
        qmp('system_reset')
        step(2_000_000_000)
        check('machine reset cancels scan/pulse and touch state', regread(0x21) == [0] and irq_high())
        reset_pin(0)
        reset_pin(1)
        bootcmd([0xa0, 1, 0xab])
        qmp('system_reset')
        check('machine reset exits boot and clears entry window', regread(0xa7) == [0xb6] and
              regread(0xa003, boot=True) is None)
        reset_pin(0)
        reset_pin(1)
        base = BASE + 0x1000  # Separate touchscreen on I2C3.
        check('without ALDO3 neither panel address acknowledges',
              regread(0xa7) is None and regread(0xa003, boot=True) is None)
        set_panel_supply(write, True)
        check('touchscreen boot address refuses wheel reset',
              regread(0xa003, boot=True) is None)
        step(30_000_000)
        reset_pin(0, 0, 14)
        control('touchscreen down', 'error: touchscreen unavailable during reset or boot')
        check('PA14 held low NACKs panel and disarms PA15',
              regread(0, 15) is None and regread(0xa003, boot=True) is None
              and irq_high(0, 15))
        reset_pin(1, 0, 14)
        base = BASE
        check('PB20 boot window does not follow PA14',
              regread(0xa003, boot=True) is None)
        base = BASE + 0x1000
        check('panel boot handshake and firmware checksum',
              bootcmd([0xa0, 1, 0xab]) == 0 and regread(0xa003, boot=True) == [0xc1]
              and bootcmd([0xa0, 3, 0]) == 0 and regread(0xa000, boot=True) == [1]
              and regread(0xa008, 2, boot=True) == [0x25, 0xb9])
        check('panel application endpoint unavailable until boot exits',
              regread(0, 15) is None and bootcmd([0xa0, 6, 0xee]) == 0)
        check('panel app identity is reachable before normal mode',
              regread(0xa7, 4) == [0xb6, 2, 1, 0])
        control('touchscreen down 319 374', 'error: touchscreen unavailable during reset or boot')
        check('reset-only startup has no report or PA15 edge',
              regread(0, 15) is None and irq_high(0, 15))
        select(0x15)
        check('stock normal mode admits an idle application report',
              send([0xe5, 0]) == 0 and regread(2) == [0])
        control('touchscreen down 319 374')
        check('touchscreen down asserts PA15 alone', not irq_high(0, 15) and irq_high())
        check('retail report contains one contact with full 12-bit coordinates',
              regread(0, 15) == [0, 0, 1, 1, 63, 1, 118, 0, 0, 0, 0, 0xf0, 0, 0, 0])
        step(200_000)
        check('PA15 IRQ pulse returns high', irq_high(0, 15))
        control('touchscreen down 319 374')
        check('unchanged contact causes no extra IRQ', irq_high(0, 15))
        control('touchscreen down 0 0')
        check('moving contact updates coordinates and reasserts PA15',
              not irq_high(0, 15) and regread(0, 7) == [0, 0, 1, 0, 0, 0, 0])
        step(200_000)
        control('touchscreen up')
        check('release reports zero contacts and asserts PA15',
              not irq_high(0, 15) and regread(0, 7) == [0, 0, 0, 0x40, 0, 0, 0])
        control('touchscreen down 320 0',
                'error: usage: touchscreen down [X(0-319) Y(0-374)]|up')
        select(0x15)
        check('stock standby disables report reads', send([0xe5, 3]) == 0
              and regread(0, 15) is None)
        control('touchscreen down', 'error: touchscreen unavailable during reset or boot')
        set_panel_supply(write, False)
        check('ALDO3 release cancels panel reports and leaves the wheel independent',
              regread(0xa7) is None and irq_high(0, 15) and irq_high())
        qmp('system_reset')
        check('machine reset leaves the panel supply disabled',
              irq_high(0, 15) and regread(2) is None)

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
