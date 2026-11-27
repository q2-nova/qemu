#!/usr/bin/env python3
"""DWC2 device interrupt hierarchy, endpoint controls and warm-reset regression.

No guest CPU executes. Register bits follow Linux dwc2/hw.h and gadget.c.
X2000-specific core identification and PHY behavior remain unqualified.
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
BASE = 0x13500000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    args = ap.parse_args()
    kernel = args.kernel.resolve()
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('us-test-' + uuid.uuid4().hex[:10])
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
            return int(qtest('readl 0x12300000'), 0) & 2

        def control(command):
            ctl.write((command + '\n').encode())
            reply = ctl.readline().decode()
            assert reply.startswith('ok')
            return reply

        def phy_on():
            write(0x10000020, 0)
            write(0x10000024, 1 << 7)
            write(0x1000003c, 0)
            write(0x10000048, 0)
            write(0x100000c4, 0)

        # The analog bank stores the vendor controls, without analog timing.
        write(0x10078100, 64)
        check('analog receiver control is retained', int(qtest('readl 0x10078100'), 0) == 64)
        write(0x10000048, 7 << 28)
        check('USBPCR1 pull-down bits are not divider busy flags',
              int(qtest('readl 0x10000048'), 0) == 7 << 28)
        phy_on()
        check('global interrupt disabled at reset', read(8) == 0 and not irq())
        check('no cable session at reset', read(0) & 0xc0000 == 0)
        endpoints = ((ep, base, 1 << (ep + (16 if base == 0xb00 else 0)))
                     for ep in (1, 2, 7, 8, 15) for base in (0x900, 0xb00))
        for ep, base, summary in endpoints:
            reg = base + ep * 32
            direction = ('IN' if base == 0x900 else 'OUT') + str(ep)
            wr(0x810 if base == 0x900 else 0x814, 0)
            wr(0x81c, 0)
            wr(reg, 1 << 31)
            wr(reg, 1 << 30)
            check(f'{direction} disable clears EPENA and sets status',
                  not (read(reg) & (1 << 31)) and read(reg + 8) == 2)
            check(f'{direction} masked endpoint absent from DAINT', read(0x818) & summary == 0)
            wr(0x810 if base == 0x900 else 0x814, 2)
            check(f'{direction} endpoint interrupt reaches DAINT', read(0x818) & summary)
            wr(0x81c, read(0x81c) | summary)
            wr(0x18, (1 << 18) | (1 << 19))
            check(f'{direction} AHB gate blocks IRQ but preserves summary', not irq())
            wr(8, 1)
            check(f'{direction} global enable delivers IRQ', irq())
            wr(0x14, (1 << 18) | (1 << 19))
            check(f'{direction} endpoint summary is not globally W1C', irq())
            wr(0x81c, 0)
            check(f'{direction} DAINT mask blocks IRQ without clearing status', not irq() and read(reg + 8) == 2)
            wr(0x81c, summary)
            check(f'{direction} unmask reasserts IRQ', irq())
            wr(reg + 8, 0)
            check(f'{direction} zero ack preserves pending interrupt', irq())
            wr(reg + 8, 2)
            check(f'{direction} W1C clears status, summary and IRQ', read(reg + 8) == 0 and not irq())
            wr(reg, 1 << 27)
            check(f'{direction} SNAK sets NAK status', read(reg) & (1 << 17))
            wr(reg, 1 << 26)
            check(f'{direction} CNAK clears NAK status', not (read(reg) & (1 << 17)))
            wr(8, 0)
        wr(8, 1)
        for status, set_nak, clear_nak, effective in ((4, 128, 256, 64), (8, 512, 1024, 128)):
            wr(0x18, effective)
            wr(0x804, 2 | status)
            check(f'global NAK {status} status is read-only', read(0x804) == 2 and not irq())
            wr(0x804, 2 | set_nak)
            check(f'global NAK {status} command self-clears and becomes effective',
                  read(0x804) == 2 | status and read(0x14) & effective and irq())
            wr(0x14, effective)
            check(f'global NAK {status} effective indication is level status', irq())
            wr(0x804, 2)
            check(f'global NAK {status} persists without clear command', irq())
            wr(0x804, 2 | clear_nak)
            check(f'global NAK {status} clear command releases status and IRQ',
                  read(0x804) == 2 and not irq())
        wr(0x18, (1 << 18) | (1 << 19))
        # Leave an endpoint interrupt asserted through system reset.
        wr(0x940, 1 << 31)
        wr(0x940, 1 << 30)
        wr(0x81c, 4)
        wr(8, 1)
        check('pending endpoint IRQ before reset', irq())
        write(0x100000c4, 1 << 12)
        check('CPM controller reset clears endpoint state and IRQ',
              read(0x948) == 0 and read(0x818) == 0 and not irq())
        write(0x100000c4, 0)
        qmp('system_reset')
        qmp('query-status')
        phy_on()
        check('warm reset clears endpoint state and deasserts IRQ immediately',
              read(0x948) == 0 and read(0x818) == 0 and not irq())
        wr(8, 1)
        wr(0x18, (1 << 30) | 4)
        control('usb in')
        check('cable insertion sets session status and request IRQ',
              read(0) & 0xc0000 == 0xc0000 and read(0x14) & (1 << 30) and irq())
        wr(0x14, 1 << 30)
        check('session request is W1C', not irq())
        control('usb out')
        check('cable removal sets OTG session-end summary', read(4) & 4 and irq() and read(0) & 0xc0000 == 0)
        wr(0x14, 4)
        check('OTG summary cannot be cleared through GINTSTS', irq())
        wr(4, 4)
        check('OTG source W1C clears summary and IRQ', not irq())
        control('usb in')
        qmp('system_reset')
        qmp('query-status')
        phy_on()
        check('warm reset retains external cable but clears IRQ', read(0) & 0xc0000 == 0xc0000 and not irq())
        # Keep reset IRQ unacknowledged: bus timing must not depend on the
        # guest servicing an interrupt. Prime EP0 so an early SETUP is visible.
        wr(0xb14, 0x100000)
        wr(0xb10, 8 | (1 << 19))
        wr(0xb00, 1 << 31)
        wr(0x804, 0)
        write(0x10000024, 0)
        qtest('clock_step 20000000')
        check('PHY suspend stops host DMA and enumeration', not (read(0x14) & ((1 << 12) | (1 << 13))))
        for address, value in ((0x10000024, (1 << 7) | (1 << 23)),
                               (0x10000020, 1 << 3),
                               (0x1000003c, 1 << 22),
                               (0x10000048, 1 << 21)):
            phy_on()
            write(address, value)
            qtest('clock_step 20000000')
            check(f'PHY/controller gate {address:#x} blocks enumeration',
                  not (read(0x14) & ((1 << 12) | (1 << 13))))
        phy_on()
        qtest('clock_step 125000')
        check('bus reset starts before speed enumeration',
              read(0x14) & (1 << 12) and not (read(0x14) & (1 << 13)))
        qtest('clock_step 9875000')
        check('reset held for 10 ms', not (read(0x14) & (1 << 13)))
        qtest('clock_step 125000')
        check('speed enumeration at end of reset', read(0x14) & (1 << 13))
        qtest('clock_step 9875000')
        check('no SETUP during reset recovery', read(0xb08) == 0 and read(0xb00) & (1 << 31))
        qtest('clock_step 375000')
        check('first SETUP after 10 ms recovery without IRQ acknowledgment',
              read(0xb08) & 8 and not (read(0xb00) & (1 << 31)))
        check('first SETUP requests device descriptor',
              qtest('read 0x100000 8') == '0x8006000100001200')
        # Minimal synthetic gadget: exercise host parsing through real DMA
        # registers, without executing a guest or opening a network backend.
        def tick():
            qtest('clock_step 125000')

        def memory(addr, data):
            if data:
                qtest(f'write {addr:#x} {len(data)} 0x{data.hex()}')

        def exchange(data=b''):
            wr(0xb08, 0xffffffff)
            wr(0xb14, 0x100000)
            wr(0xb10, 8 | (1 << 19))
            wr(0xb00, 1 << 31)
            for _ in range(400):
                tick()
                if read(0xb08) & 8:
                    break
            else:
                raise AssertionError('host did not send SETUP')
            setup = bytes.fromhex(qtest('read 0x100000 8')[2:])
            length = int.from_bytes(setup[6:8], 'little')
            wr(0xb08, 0xffffffff)
            if setup[0] & 0x80:
                assert len(data) < 64
                memory(0x101000, data)
                wr(0x914, 0x101000)
                wr(0x910, len(data) | (1 << 19))
                wr(0x900, (1 << 31) | (1 << 26))
                tick()
                wr(0xb10, 1 << 19)
                wr(0xb00, (1 << 31) | (1 << 26))
                tick()
            else:
                if length:
                    wr(0xb14, 0x102000)
                    wr(0xb10, length | (1 << 19))
                    wr(0xb00, (1 << 31) | (1 << 26))
                    tick()
                wr(0x910, 1 << 19)
                wr(0x900, (1 << 31) | (1 << 26))
                tick()
            return setup

        descriptor = bytes.fromhex('120100020000004034127856000101020301')
        config = bytes.fromhex('09022000010100803209040000020a0000000705810200020007050202000200')
        query = struct.pack('<6I', 0x80000004, 30, 1, 0, 6, 16) + bytes.fromhex('020000000001')

        def start_gadget():
            qmp('system_reset')
            qmp('query-status')
            phy_on()
            wr(0x804, 0)
            check('synthetic gadget gets device descriptor request', exchange(descriptor)[1] == 6)
            check('synthetic gadget gets address request', exchange()[1] == 5)

        def enumerate_gadget(header=None, full=None, query_response=None):
            start_gadget()
            exchange(config[:9] if header is None else header)
            if header is not None:
                return
            exchange(config if full is None else full)
            if full is not None:
                return
            exchange()  # SET_CONFIGURATION
            exchange()  # INITIALIZE command
            exchange(struct.pack('<6I', 0x80000002, 24, 1, 0, 1, 0))
            exchange()  # QUERY command
            exchange(query if query_response is None else query_response)
            if query_response is not None:
                return
            exchange()  # SET command
            exchange(struct.pack('<4I', 0x80000005, 16, 1, 0))
            tick()
            check('synthetic RNDIS gadget enumerates', 'rndis=1' in control('usb'))

        for bad in (b'\x09\x02', bytes.fromhex('090201020101008032')):
            enumerate_gadget(header=bad)
            tick()
            check('reject short or oversized configuration header', 'state=3 rndis=0' in control('usb'))
        for bad in (config[:9] + bytes(23), config[:9] + b'\x02\x04' + bytes(21), config[:-1]):
            enumerate_gadget(full=bad)
            tick()
            check('reject malformed configuration descriptor', 'state=3 rndis=0' in control('usb'))

        for bad in (bytes(8), struct.pack('<7I', 0x80000004, 28, 1, 0, 6, 0xfffffffc, 0),
                    struct.pack('<7I', 0x80000004, 28, 1, 0, 6, 0, 0)):
            enumerate_gadget(query_response=bad)
            check('reject short or wrapped RNDIS query response', 'rndis=0' in control('usb'))

        def bulk(data):
            memory(0x103000, data)
            wr(0x934, 0x103000)
            wr(0x930, len(data) | (1 << 19))
            wr(0x920, (1 << 31) | (2 << 18) | 512)
            qtest('clock_step 1000000')

        # Wrapped offsets, wrapped lengths, and transfers above the host's
        # advertised 16 KiB limit must not read past a received DMA buffer.
        for off, length in ((0xfffffffc, 14), (36, 0xffffffff), (0, 14)):
            enumerate_gadget()
            packet = struct.pack('<11I', 1, 58, off, length, 0, 0, 0, 0, 0, 0, 0) + bytes(14)
            bulk(packet)
            check('reject malformed RNDIS packet bounds', 'rndis=0' in control('usb'))
        enumerate_gadget()
        bulk(struct.pack('<2I', 1, 0xffffffff))
        check('reject oversized declared RNDIS message', 'rndis=0' in control('usb'))
        enumerate_gadget()
        bulk(bytes(16385))
        check('reject transfer above advertised host limit', 'rndis=0' in control('usb'))
        enumerate_gadget()
        packet = struct.pack('<11I', 1, 58, 36, 14, 0, 0, 0, 0, 0, 0, 0) + bytes(14)
        write(0x10000020, 1 << 3)
        bulk(packet)
        check('controller clock gate stops armed buffer DMA', read(0x920) & (1 << 31))
        write(0x10000020, 0)
        qtest('clock_step 1000000')
        check('clock ungate resumes armed buffer DMA', not (read(0x920) & (1 << 31)))
        wr(0x804, 1 << 7)
        bulk(packet)
        check('global nonperiodic IN NAK blocks DMA transfer', read(0x920) & (1 << 31))
        wr(0x804, 1 << 8)
        qtest('clock_step 1000000')
        check('clearing global IN NAK permits valid RNDIS transfer',
              not (read(0x920) & (1 << 31)) and 'rndis=1' in control('usb'))
        stats = control('usb')
        before = int(stats.split('frames_from_guest=')[1].split()[0])
        packet = struct.pack('<11I', 1, 512, 36, 468, 0, 0, 0, 0, 0, 0, 0) + bytes(468)
        bulk(packet)
        check('full-packet bulk IN waits for transfer terminator',
              f'frames_from_guest={before}' in control('usb'))
        bulk(b'')
        check('zero-length packet terminates full-packet RNDIS message',
              f'frames_from_guest={before + 1}' in control('usb'))
        bulk(packet + b'\x00')
        bulk(packet + bytes(64))
        check('RNDIS zero padding does not contaminate the next transfer',
              f'frames_from_guest={before + 3}' in control('usb') and
              'rndis=1' in control('usb'))
        bulk(packet[:-1])
        check('short USB transfer with truncated RNDIS message is rejected',
              'rndis=0' in control('usb'))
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
