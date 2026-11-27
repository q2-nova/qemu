#!/usr/bin/env python3
"""SFC PIO / DS35Q2GA protection, status and program/erase regression.

Uses only a freshly generated NAND image. Dosilicon DS35X2GAXXX Rev.09
sections 3.1-3.3, 3.7-3.12 are the flash protocol source. No guest CPU runs.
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
BASE = 0x13440000
PAGE = 2112
BLOCK = 64 * PAGE


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernel', type=Path, default=ROOT / 'build/linux/out/arch/mips/boot/uImage.gz')
    ap.add_argument('--readonly', action='store_true')
    ap.add_argument('--short-image', action='store_true')
    args = ap.parse_args()
    if args.short_image:
        args.readonly = True
    kernel = args.kernel.resolve()
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('nf-test-' + uuid.uuid4().hex[:10])
    out.mkdir()
    name = out.name
    nand = out / 'nand.img'
    with nand.open('wb') as f:
        chunk = b'\xff' * (16 * BLOCK)
        for _ in range(128):
            f.write(chunk)
    if args.short_image:
        with nand.open('r+b') as f:
            f.truncate(2560)  # block backends expose sector-aligned lengths
            f.seek(0)
            f.write(b'\x81\x42\x24')
            f.seek(PAGE)
            f.write(b'\x12\x34\x56')
    image = subprocess.check_output(['podman', 'image', 'inspect', '--format', '{{.Id}}', 'q2-qemu-build'], text=True).strip()
    command = ['podman', 'run', '--rm', '--name', name, '--network', 'none',
               '--security-opt', 'label=disable', '-v', f'{ROOT}:/w', '-w', '/w', image,
               '/w/' + str(binary.relative_to(ROOT)), '-M', 'q2', '-accel', 'qtest',
               '-kernel', '/w/' + str(kernel.relative_to(ROOT)), '-display', 'none',
               '-drive', f'if=mtd,format=raw,file=/w/{nand.relative_to(ROOT)},readonly={"on" if args.readonly else "off"}',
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
        ct = connect('ctl.sock')

        def fault(command, ok=True):
            ct.write(('nand ' + command + '\n').encode())
            reply = ct.readline().decode().strip()
            assert (reply == 'ok') if ok else reply.startswith('error:'), reply
            return reply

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

        def check(label, condition):
            assert condition, label
            result['checks'].append(label)

        def wait_sfc(mask):
            for _ in range(10):
                if read(0x68) & mask:
                    return
                qtest('clock_step')
            raise AssertionError(f'SFC never reached {mask:#x}')

        def pending_time(ns):
            delta = command.started + ns - virtual_ns
            assert delta > 0, (ns, delta)
            qtest(f'clock_step {delta}')

        def command(op, addr=0, payload=None, length=0, settle=True):
            wr(0x64, 2)
            wr(0x6c, 0x1f)
            wr(0x00, 1 << 14)     # GLB0.CDT_EN: command-table mode, PIO
            wr(0x80, addr)
            size = len(payload) if payload is not None else length
            wr(0x2c, size)
            wr(0x800, 0)
            wr(0x804, (3 << 26) | (1 << 24) | (bool(size) << 16) | op)
            wr(0x808, 0)
            wr(0x80c, 0)
            wr(0x7c, (bool(size) << 31) | ((payload is not None) << 30))
            wr(0x64, 1)
            data = bytearray()
            for i in range(0, size, 4):
                if payload is not None:
                    assert read(0x68) & 8, 'missing PIO write request'
                    wr(0x1000, int.from_bytes(payload[i:i + 4].ljust(4, b'\0'), 'little'))
                else:
                    wait_sfc(4)
                    assert read(0x68) & 4, 'missing PIO read request'
                    data += struct.pack('<I', read(0x1000))
            wait_sfc(16)
            assert read(0x68) & 16, 'missing command completion'
            if op in (0x13, 0x10, 0xd8, 0xff):
                command.started = virtual_ns
            if settle and op in (0x13, 0x10, 0xd8, 0xff):
                qtest(f'clock_step { {0x13: 90000, 0x10: 320000, 0xd8: 2000000, 0xff: 500000}[op]}')
            return bytes(data[:size])

        def feature(addr, value=None):
            if value is not None:
                command(0x1f, addr, bytes([value]))
            return command(0x0f, addr, length=1)[0]

        def cached(length=8, col=0):
            return command(0x03, col, length=length)

        def page(row, length=8, col=0):
            command(0x13, row)
            return cached(length, col)

        def program(row, payload=b'\xa5', col=0):
            command(0x06)
            command(0x02, col, payload)
            command(0x10, row)
            return feature(0xc0)

        def erase(row):
            command(0x06)
            command(0xd8, row)
            return feature(0xc0)

        if args.short_image:
            check('power-on cache contains first page', cached() == b'\x81\x42\x24' + b'\xff' * 5)
            check('partial backend page preserves erased tail', page(1) == b'\x12\x34\x56' + b'\xff' * 5)
            check('partial page beyond backend reads erased', cached(8, 448) == b'\xff' * 8)
            check('missing backend pages read erased', page(2) == b'\xff' * 8)
            result['pass'] = True
            result['short_image'] = True
            return
        check('power-on locked and ECC enabled', feature(0xa0) == 0x3e and feature(0xb0) == 0x10)
        check('power-on page-zero cache', cached() == b'\xff' * 8)
        check('device identity', command(0x9f, length=2) == b'\xe5\x72')
        feature(0xc0, 0xff)
        check('SET FEATURES cannot forge WEL, ECC or failure status', feature(0xc0) == 0)
        command(0x06)
        feature(0xc0, 0)
        check('SET FEATURES cannot clear WEL', feature(0xc0) == 2)
        command(0x04)
        check('WRITE DISABLE clears WEL', feature(0xc0) == 0)
        check('locked program fails and consumes WEL', program(0) == 8 and page(0, 1) == b'\xff')
        check('locked erase fails independently', erase(0) == 12)
        command(0xff)
        check('SPI reset clears status but retains protection', feature(0xc0) == 0 and feature(0xa0) == 0x3e)
        feature(0xa0, 0)
        command(0x02, 0, b'\0')
        command(0x10, 0)
        check('program without WREN leaves storage unchanged', page(0, 1) == b'\xff' and feature(0xc0) == 0)
        command(0x06)
        command(0x10, 0)
        check('program load without WREN leaves cache unchanged', page(0, 1) == b'\xff')
        command(0xff)
        feature(0xd0, 0xff)
        feature(0xa0, 0xff)
        feature(0xb0, 0x3e)
        feature(0x91, 0xff)
        check('feature masks and unknown address', feature(0xd0) == 0x60 and feature(0xa0) == 0xbe and feature(0xb0) == 0x10 and feature(0x91) == 0)
        feature(0xa0, 0)
        if args.readonly:
            check('read-only backend program reports PFAIL', program(0) == 8)
            check('read-only backend erase reports EFAIL', erase(0) == 12)
            check('read-only backend remains intact', page(0) == b'\xff' * 8)
            command(0xff)
            check('reset clears backend failure flags', feature(0xc0) == 0)
        else:
            check('unlocked program succeeds', program(0, b'\xa5\x5a\xf0') == 0)
            check('partial program and untouched tail', page(0) == b'\xa5\x5a\xf0' + b'\xff' * 5)
            check('program only clears bits', program(0, b'\x0f\xff\x0f') == 0 and page(0, 3) == b'\x05\x5a\0')
            command(0xd8, 0)
            check('erase without WREN is ignored', page(0, 3) == b'\x05\x5a\0')
            check('erase restores complete block', erase(63) == 0 and page(0) == b'\xff' * 8)
            command(0x06)
            command(0x02, 1, b'\x12\x34')
            command(0x84, 2048, b'\x56\x78')
            command(0x10, 64)
            check('random load preserves prior cache and OOB', page(64, 4) == b'\xff\x12\x34\xff' and cached(2, 2048) == b'\x56\x78')
            check('dummy row bits ignored', page(0xfe0040, 4) == b'\xff\x12\x34\xff')
            # Each mode uses a distinct page in each tested block, so an
            # attempted protected write cannot hide a previous successful one.
            mode = 0
            for bp in range(8):
                for inv in range(2):
                    for cmp in range(2):
                        count = 2048 >> (7 - bp) if 0 < bp < 7 else 0
                        boundaries = sorted({0, 1, 2047, max(0, count - 1), count,
                                             2047 - count, 2048 - count} - {2048})
                        feature(0xa0, (bp << 3) | (inv << 2) | (cmp << 1))
                        for block in boundaries:
                            if bp == 0:
                                locked = False
                            elif bp == 7:
                                locked = True
                            elif bp == 6 and cmp:
                                locked = block == 0  # literal datasheet exception
                            else:
                                locked = (block < count if inv else block >= 2048 - count) != bool(cmp)
                            row = block * 64 + mode + 1
                            status = program(row)
                            check(f'protection bp={bp} inv={inv} cmp={cmp} block={block}',
                                  status == (8 if locked else 0) and
                                  page(row, 1) == (b'\xff' if locked else b'\xa5'))
                        mode += 1
            feature(0xa0, 0)
            check('successful program clears only PFAIL', program(128) == 0)
            feature(0xa0, 0x38)
            erase(128)
            feature(0xa0, 0)
            check('successful program retains previous EFAIL', program(129) == 4)
            check('successful erase clears EFAIL', erase(128) == 0)
            feature(0xa0, 0x38)
            program(128)
            feature(0xa0, 0)
            check('successful erase retains previous PFAIL', erase(128) == 8)
            command(0xff)
            feature(0xb0, 0x50)
            check('unimplemented OTP never aliases main-array reads', page(64) == b'\xff' * 8)
            check('unimplemented OTP cannot program main array', program(64) == 8)
            check('unimplemented OTP cannot erase main array', erase(64) == 12)
            feature(0xb0, 0x10)
            check('OTP operations preserve normal-array content', page(64, 4) == b'\xff\x12\x34\xff')
            command(0xff)
        # SPI command completion is distinct from array completion.
        command(0x13, 64, settle=False)
        check('read exposes busy status', feature(0xc0) & 1)
        command(0x06)
        feature(0xa0, 0x38)
        check('busy flash ignores WREN and SET FEATURES', feature(0xc0) == 1 and feature(0xa0) == 0)
        pending_time(89000)
        check('ECC read does not finish early', feature(0xc0) & 1)
        pending_time(90000)
        check('ECC read ready at 90 us', feature(0xc0) == 0)
        feature(0xb0, 0)
        command(0x13, 64, settle=False)
        pending_time(24000)
        check('raw read does not finish early', feature(0xc0) & 1)
        pending_time(25000)
        check('raw read ready at 25 us', feature(0xc0) == 0)
        feature(0xb0, 0x10)

        # Stock-style linked CDT read: PAGE READ, poll OIP=0, READ CACHE.
        wr(0x6c, 0x1f)
        wr(0, 1 << 14)            # GLB0.CDT_EN, as stock writes (0x5000/0xd000)
        wr(0x80, 0)
        wr(0x84, 64)
        wr(0x88, 0xc0)
        wr(0x2c, 4)
        wr(0x800, (1 << 31) | 1)  # ROW
        wr(0x804, (3 << 26) | (1 << 24) | 0x13)
        wr(0x810, (1 << 31) | 2)  # STA0
        wr(0x814, (1 << 26) | (1 << 25) | (1 << 24) | 0x0f)
        wr(0x818, 0)
        wr(0x81c, 1)
        wr(0x820, 0)              # COL
        wr(0x824, (2 << 26) | (1 << 24) | (1 << 16) | 0x03)
        wr(0x7c, 1 << 31)
        wr(0x70, 0)
        wr(0x64, 1)
        check('CDT poll suppresses premature FIFO and END', read(0x68) == 0)
        qtest('clock_step 89999')
        check('CDT remains waiting until flash completion', read(0x68) == 0)
        wait_sfc(4)
        check('CDT resumes at cache read after busy clears', read(0x68) == 4)
        value = read(0x1000)
        check('CDT delivers completed cache data then END',
              value == (0xffffffff if args.readonly else 0xff3412ff) and read(0x68) == 16)
        # An impossible condition must not silently report success.
        wr(0x6c, 0x1f)
        wr(0x818, 1)
        wr(0x7c, 1)
        wr(0x64, 1)
        qtest('clock_step 10000000')
        check('unsatisfied poll remains incomplete', read(0x68) == 0)
        wr(0x64, 2)
        command(0x0f, 0xc0, length=1)
        check('STOP permits a fresh transfer after stalled poll', read(0x68) == 16)
        # Phase (TRAN_CONF) mode with GLB0.CDT_EN clear, as the Q2's SPL
        # issues READ ID: TRAN_CONF0(0) = cmd 0x9f, CMDEN, DATEEN; 2 bytes.
        wr(0x64, 2)
        wr(0x6c, 0x1f)
        wr(0x9c, 0)
        wr(0x14, 0x0101009f)
        wr(0x00, 0x1000)
        wr(0x2c, 2)
        wr(0x30, 0)
        wr(0x64, 4)
        wr(0x64, 1)
        wait_sfc(4)
        ident = read(0x1000) & 0xffff
        check('phase-mode READ ID returns the DS35Q2GA ID', ident in (0x72e5, 0xe572))
        wr(0x00, 1 << 14)
        # Stop a PIO read before draining it, with RREQ unmasked.
        wr(0x6c, 0x1f)
        wr(0x2c, 4)
        wr(0x7c, (1 << 31) | 2)
        wr(0x64, 1)
        wait_sfc(4)
        check('PIO request asserts SFC IRQ7', int(qtest('readl 0x12300000'), 0) & 128)
        wr(0x64, 2)
        check('STOP drops PIO request and IRQ without END',
              read(0x68) == 0 and not (int(qtest('readl 0x12300000'), 0) & 128))

        if not args.readonly:
            feature(0xb0, 0)
            command(0x06)
            command(0x02, 0, b'\x7e')
            command(0x10, 256, settle=False)
            pending_time(299000)
            check('raw program remains busy before 300 us', feature(0xc0) == 3)
            pending_time(300000)
            check('raw program completes at 300 us', feature(0xc0) == 0 and page(256, 1) == b'\x7e')
            feature(0xb0, 0x10)
            command(0x06)
            command(0x02, 0, b'\x37')
            command(0x10, 192, settle=False)
            check('program busy retains WEL until completion', feature(0xc0) == 3)
            with nand.open('rb') as f:
                f.seek(192 * PAGE)
                check('pending program has not changed backing storage', f.read(1) == b'\xff')
            pending_time(319000)
            check('ECC program remains busy before 320 us', feature(0xc0) == 3)
            pending_time(320000)
            check('program completion clears WEL and commits data', feature(0xc0) == 0 and page(192, 1) == b'\x37')
            command(0x06)
            command(0xd8, 192, settle=False)
            wr(0x64, 2)
            pending_time(1999000)
            check('STOP does not abort flash erase', feature(0xc0) == 3)
            pending_time(2000000)
            check('erase completes at 2 ms', feature(0xc0) == 0 and page(192, 1) == b'\xff')
            command(0x06)
            command(0x02, 0, b'\x13')
            command(0x10, 192, settle=False)
            qmp('system_reset')
            qmp('query-status')
            qtest('clock_step 320000')
            check('SoC reset retains pending external flash operation', feature(0xc0) == 0 and page(192, 1) == b'\x13')
            command(0x06)
            command(0xd8, 192, settle=False)
            command(0xff, settle=False)
            pending_time(499000)
            check('reset during erase remains busy for 500 us', feature(0xc0) == 1)
            pending_time(500000)
            check('SPI reset atomic-abort model preserves pre-erase data', feature(0xc0) == 0 and page(192, 1) == b'\x13')
        command(0xff, settle=False)
        pending_time(4000)
        check('idle reset remains busy before 5 us', feature(0xc0) == 1)
        pending_time(5000)
        check('idle reset completes at 5 us', feature(0xc0) == 0)
        feature(0xa0, 0x2c)
        feature(0xb0, 0x11)
        command(0x06)
        qmp('system_reset')
        qmp('query-status')
        check('SoC reset retains external flash features and WEL',
              feature(0xa0) == 0x2c and feature(0xb0) == 0x11 and feature(0xc0) == 2)
        command(0xff)
        check('SPI reset retains configuration and clears WEL',
              feature(0xa0) == 0x2c and feature(0xb0) == 0x11 and feature(0xc0) == 0)
        if not args.readonly:
            with nand.open('rb') as f:
                f.seek(64 * PAGE)
                check('program reaches backing image', f.read(4) == b'\xff\x12\x34\xff')
                f.seek(64 * PAGE + 2048)
                check('OOB reaches backing image', f.read(2) == b'\x56\x78')
                f.seek(128 * PAGE)
                check('erase reaches backing image', f.read(BLOCK) == b'\xff' * BLOCK)
        # Deterministic media faults use real status bits and cache data. No
        # extra guest-visible register or guessed ECC parity algorithm.
        feature(0xa0, 0)
        feature(0xb0, 0x10)
        baseline = page(512)
        fault('ecc 512 corrected')
        check('correctable ECC returns original bytes and 01 status',
              page(512) == baseline and feature(0xc0) == 0x10)
        command(0x13, 513, settle=False)
        check('new read clears previous ECC before completion', feature(0xc0) == 1)
        fault('clear', ok=False)
        qtest('clock_step 90000')
        check('clean next page clears ECC result', feature(0xc0) == 0)
        feature(0xb0, 0)
        check('ECC disabled exposes deterministic single bit error',
              page(512) == bytes([baseline[0] ^ 1]) + baseline[1:] and feature(0xc0) == 0)
        feature(0xb0, 0x10)
        fault('ecc 512 uncorrectable')
        corrupt = bytes([baseline[0] ^ 0x1f]) + baseline[1:]
        check('uncorrectable ECC returns corrupt bytes and 10 status',
              page(512) == corrupt and feature(0xc0) == 0x20)
        command(0xff)
        check('reset clears ECC status but retains fault stimulus',
              feature(0xc0) == 0 and page(512) == corrupt and feature(0xc0) == 0x20)
        qmp('system_reset')
        qmp('query-status')
        check('SoC reset preserves external media fault', page(512) == corrupt)
        fault('ecc 512 clean')
        check('cleared ECC fault restores data without modifying image',
              page(512) == baseline and feature(0xc0) == 0)
        for invalid in ('ecc -1 corrected', 'ecc 131072 clean', 'ecc 0 reserved',
                        'program 0 maybe', 'erase 2048 on', 'bad 2048', 'wat 0 on'):
            fault(invalid, ok=False)
        check('fault controls reject invalid index and state', True)
        if args.readonly:
            fault('bad 9', ok=False)
            check('bad marker injection rejects read-only backend', True)
            command(0x06)
            command(0x02, 0, b'\x12')
            command(0x10, 512, settle=False)
            fault('cut 1', ok=False)
            check('power cut rejects read-only backend without aborting',
                  feature(0xc0) == 3)
            pending_time(320000)
            check('rejected cut preserves read-only media and normal failure',
                  feature(0xc0) == 8 and page(512) == baseline)

        else:
            fault('program 512 on')
            command(0x06)
            command(0x02, 0, b'\x12')
            command(0x10, 512, settle=False)
            check('injected program failure remains busy until normal deadline', feature(0xc0) == 3)
            pending_time(319000)
            check('failed program does not complete early', feature(0xc0) == 3)
            pending_time(320000)
            check('failed program consumes WEL and leaves atomic fixture intact',
                  feature(0xc0) == 8 and page(512) == baseline)
            check('program fault isolated to selected page', program(513, b'\x34') == 0)
            fault('program 512 off')
            check('program succeeds after fault removed', program(512, b'\x12') == 0)
            fault('erase 8 on')
            check('erase fault applies to whole block and consumes WEL', erase(575) == 4)
            check('failed erase retains both programmed pages', page(512, 1) == b'\x12' and page(513, 1) == b'\x34')
            fault('clear')
            check('erase succeeds after faults cleared', erase(512) == 0 and page(512) == b'\xff' * 8)
            fault('bad 9')
            check('bad markers occupy first spare byte of first two pages',
                  page(576, 2, 2048) == b'\0\xff' and page(577, 2, 2048) == b'\0\xff')
            check('bad marking preserves main data and other OOB', page(576) == b'\xff' * 8 and page(578, 2, 2048) == b'\xff' * 2)
            fault('clear')
            qmp('system_reset')
            qmp('query-status')
            check('media markers survive reset and clearing fault configuration', page(576, 1, 2048) == b'\0')
            with nand.open('rb') as f:
                f.seek(576 * PAGE + 2048)
                check('bad marker stored in backend', f.read(1) == b'\0')
            check('raw erase can destroy bad marker as datasheet warns', erase(576) == 0 and page(576, 1, 2048) == b'\xff')
        if not args.readonly:
            # The byte prefix is an explicit synthetic outcome, not inferred
            # from elapsed time or a claimed physical NAND programming order.
            fault('clear')
            fault('cut 1', ok=False)
            row = 640
            for prefix, delay in ((0, 1), (1024, 160000), (2049, 319000)):
                feature(0xa0, 0)
                erase(row)
                command(0x06)
                command(0x02, 0, b'\xa5' * PAGE)
                command(0x10, row, settle=False)
                qtest(f'clock_step {delay}')
                fault('cut 2113', ok=False)
                fault(f'cut {prefix}')
                qmp('query-status')
                check(f'program cut {prefix} resets flash protection/status',
                      feature(0xa0) == 0x3e and feature(0xc0) == 0)
                expected = b'\xa5' * prefix + b'\xff' * (PAGE - prefix)
                check(f'program cut {prefix} leaves selected prefix and OOB',
                      page(row, PAGE) == expected)
                qtest('clock_step 1000000')
                check(f'program cut {prefix} cancels old completion',
                      page(row, PAGE) == expected)
                with nand.open('rb') as f:
                    f.seek(row * PAGE)
                    check(f'program cut {prefix} persists exact backing bytes',
                          f.read(PAGE) == expected)
                feature(0xa0, 0)
                check(f'program cut {prefix} allows erase/reprogram recovery',
                      erase(row) == 0 and program(row, b'\x5a') == 0 and
                      page(row, 1) == b'\x5a')
            feature(0xa0, 0)
            erase(row)
            program(row, b'\x11' * PAGE)
            program(row + 1, b'\x22' * PAGE)
            program(row + 63, b'\x33' * PAGE)
            command(0x06)
            command(0xd8, row, settle=False)
            qtest('clock_step 1000000')
            fault(f'cut {PAGE + 100}')
            qmp('query-status')
            check('erase cut spans a page and partial next page',
                  page(row, PAGE) == b'\xff' * PAGE and
                  page(row + 1, PAGE) ==
                  b'\xff' * 100 + b'\x22' * (PAGE - 100) and
                  page(row + 63, PAGE) == b'\x33' * PAGE)
            qtest('clock_step 3000000')
            check('erase cut cancels original array deadline',
                  page(row + 63, 1) == b'\x33')
            feature(0xa0, 0)
            check('erase cut recovers through a complete block erase',
                  erase(row) == 0 and page(row + 63, PAGE) == b'\xff' * PAGE)
            # Gate the controller while an already-accepted program runs.
            command(0x06)
            command(0x02, 0, b'\x69')
            command(0x10, row, settle=False)
            write(0x10000020, 1 << 2)
            qtest('clock_step 320000')
            with nand.open('rb') as f:
                f.seek(row * PAGE)
                check('NAND internal program continues with SFC clock gated',
                      f.read(1) == b'\x69')
            write(0x10000020, 0)
            check('ungated controller reads completed array operation',
                  feature(0xc0) == 0 and page(row, 1) == b'\x69')
        fault('clear')
        result['readonly'] = args.readonly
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
