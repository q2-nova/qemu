#!/usr/bin/env python3
"""Bare-metal CP0, VTLB mapping/protection/read-only/reset probes on both XBurst2 CPUs.

Source: Ingenic XBurst2 CPU Core Programming Manual, Config1 and L1 cache
sections. This checks register reporting, not cache storage or coherency.
"""
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
BASE = 0x12200000


def main():
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('cp-test-' + uuid.uuid4().hex[:10])
    out.mkdir()
    name = out.name
    image = subprocess.check_output(['podman', 'image', 'inspect', '--format', '{{.Id}}', 'q2-qemu-build'], text=True).strip()
    guest = '/w/' + str(out.relative_to(ROOT))
    kernel = out / 'probe.uImage'
    prefix = ['podman', 'run', '--rm', '--network', 'none', '--security-opt', 'label=disable',
              '-v', f'{ROOT}:/w', '-w', '/w', image]
    with (out / 'build.log').open('w') as log:
        for command in (
            ['mipsel-linux-gnu-gcc', '-nostdlib', '-static', '-mips32r5', '-mhard-float', '-mfp64',
             '-mnan=2008', '-mno-abicalls', '-fno-pic', '-fno-pie', '-no-pie',
             '-Wl,-Ttext,0x80100000,-e,_start,--build-id=none', '-o', guest + '/probe.elf',
             'tests/q2/cpu-config.S'],
            ['mipsel-linux-gnu-objcopy', '-O', 'binary', '-j', '.text', guest + '/probe.elf', guest + '/probe.bin'],
            ['mkimage', '-A', 'mips', '-O', 'linux', '-T', 'kernel', '-C', 'none',
             '-a', '0x80100000', '-e', '0x80100000', '-n', 'CP0 fixture',
             '-d', guest + '/probe.bin', guest + '/probe.uImage']):
            subprocess.run(prefix + command, stdout=log, stderr=subprocess.STDOUT, check=True)
    command = ['podman', 'run', '--rm', '--name', name, '--network', 'none',
               '--security-opt', 'label=disable', '-v', f'{ROOT}:/w', '-w', '/w', image,
               '/w/' + str(binary.relative_to(ROOT)), '-M', 'q2', '-accel', 'tcg',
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
                directory = os.open(out, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    s.connect(f'/proc/self/fd/{directory}/{filename}')
                finally:
                    os.close(directory)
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

        def read(addr):
            return int(qtest(f'readl {addr:#x}'), 0)

        def check(label, condition):
            assert condition, label
            result['checks'].append(label)

        def probe(cpu):
            addr = 0x8000 + cpu * 256
            end = time.monotonic() + 10
            while read(addr + 8) != 0x43505531:
                if time.monotonic() > end:
                    raise TimeoutError(f'CPU{cpu} did not finish CP0 probe')
                time.sleep(.01)
            config1 = read(addr)
            result[f'cpu{cpu}_config1'] = hex(config1)
            check(f'CPU{cpu} Config1 read-only', config1 == read(addr + 4))
            check(f'CPU{cpu} 32-entry VTLB', (config1 >> 25) & 63 == 31)
            check(f'CPU{cpu} XBurst2 identity', read(addr + 52) == 0x00132000)
            check(f'CPU{cpu} Config3 supported features only, read-only',
                  read(addr + 12) == read(addr + 16) == 0x90003020)
            check(f'CPU{cpu} Config4 six scratch registers and whole-MMU invalidate',
                  read(addr + 20) == read(addr + 24) == 0xe0fcc126)
            check(f'CPU{cpu} Config5 only MSAEn writable',
                  read(addr + 28) == read(addr + 36) == 0 and read(addr + 32) == 1 << 27)
            check(f'CPU{cpu} PageGrain RI/XI always enabled, no extended PA',
                  read(addr + 40) == read(addr + 44) == read(addr + 48) == 0xc0000000)
            check(f'CPU{cpu} Random bounds and Wired floor',
                  read(addr + 56) < 32 and 30 <= read(addr + 60) < 32)
            check(f'CPU{cpu} all six KScratch registers usable', read(addr + 64) == 0)
            check(f'CPU{cpu} indexed TLB write/probe/read at last VTLB entry',
                  read(addr + 68) == 31 and read(addr + 72) == 0x8016 and read(addr + 76) == 0x8056)
            check(f'CPU{cpu} even and odd page translation',
                  read(addr + 80) == 0x11223344 and read(addr + 84) == 0x55667788)
            check(f'CPU{cpu} ASID mismatch misses and global pair survives TLBINV',
                  read(addr + 88) & 0x80000000 and read(addr + 92) == 31)
            check(f'CPU{cpu} write-protect Mod exception and intact data',
                  (read(addr + 104) >> 2) & 31 == 1 and read(addr + 108) == 0x00400000 and read(addr + 132) == 0x11223344)
            check(f'CPU{cpu} read-inhibit TLBL exception',
                  (read(addr + 112) >> 2) & 31 == 2 and read(addr + 116) == 0x00400000)
            check(f'CPU{cpu} TLBINV drops matching ASID and TLBINVF drops globals',
                  read(addr + 120) & 0x80000000 and read(addr + 124) & 0x80000000)
            check(f'CPU{cpu} EntryLo accepts only 32-bit PFN and RI/XI',
                  read(addr + 128) == 0xc3ffffff)
            check(f'CPU{cpu} FP64 arithmetic and NaN2008 reset mode',
                  read(addr + 136) & 0xc0000 == 0xc0000 and read(addr + 140) == 0 and read(addr + 144) == 0x40000000)
            check(f'CPU{cpu} MSA enable and vector operation', read(addr + 148) == 42)
            for label, sets, line, ways in (
                ('instruction', (config1 >> 22) & 7, (config1 >> 19) & 7, (config1 >> 16) & 7),
                ('data', (config1 >> 13) & 7, (config1 >> 10) & 7, (config1 >> 7) & 7)):
                check(f'CPU{cpu} 32 KiB 8-way 32-byte L1 {label} geometry',
                      (sets, line, ways) == (1, 4, 7))

            end = time.monotonic() + 5
            while not read(BASE + 0x20) & (1 << cpu):
                if time.monotonic() > end:
                    raise TimeoutError(f'CPU{cpu} did not enter WAIT')
                time.sleep(.01)
            write(BASE + 0x160, 1 << cpu)
            write(BASE + 0x1000 + cpu * 4, 1)
            end = time.monotonic() + 5
            while read(addr + 152) != 1:
                if time.monotonic() > end:
                    raise TimeoutError(f'CPU{cpu} WAIT did not wake with IE clear')
                time.sleep(.01)
            check(f'CPU{cpu} WAIT wakes with IE clear without taking exception',
                  read(addr + 156) & 7 == 0)
            write(BASE + 0x1000 + cpu * 4, 0)

        probe(0)
        write(BASE + 0xf00, 0xa0100000)
        write(BASE + 0x40, 0)
        probe(1)
        check('both logical CPUs expose identical Config1', result['cpu0_config1'] == result['cpu1_config1'])
        qmp('stop')
        write(0x8008, 0)
        write(0x8108, 0)
        qmp('system_reset')
        qmp('cont')
        probe(0)
        write(BASE + 0xf00, 0xa0100000)
        write(BASE + 0x40, 0)
        probe(1)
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
