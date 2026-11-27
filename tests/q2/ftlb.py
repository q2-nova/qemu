#!/usr/bin/env python3
"""Bare-metal XBurst2 FTLB sets, LRU, invalidation and protection probes."""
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
    binary = ROOT / 'build/qemu-x2000/qemu-build/qemu-system-mipsel'
    out = ROOT / 'build/qemu-x2000' / ('ft-test-' + uuid.uuid4().hex[:10])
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
             'tests/q2/ftlb.S'],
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

        def read(addr):
            return int(qtest(f'readl {addr:#x}'), 0)

        def check(label, condition):
            assert condition, label
            result['checks'].append(label)

        def probe(cpu, features=0):
            addr = 0xa000 + cpu * 1024
            end = time.monotonic() + 10
            while read(addr + 8) != 0x46544c42:
                if time.monotonic() > end:
                    raise TimeoutError(f'CPU{cpu} did not finish CP0 probe')
                time.sleep(.01)
            values = {str(off): read(addr + off) for off in range(0, 136, 4)}
            result[f'cpu{cpu}'] = values
            check(f'CPU{cpu} advertises dual MMU and 64x4 FTLB',
                  (read(addr) >> 7) & 7 == 4 and read(addr + 4) == 0xe0fcc126)
            check(f'CPU{cpu} core reset preserves CFCR {features}',
                  read(addr + 128) == features and
                  read(addr + 132) == (31 if features & 4 else 32))
            check(f'CPU{cpu} reset invalidates final slot', read(addr + 12) == 0x400)
            for off, expected in ((16,95),(20,159),(24,223),(28,287),
                                  (32,0x13579bdf),(36,0x2468ace0),
                                  (44,95),(48,223),(52,159),(56,287),
                                  (60,0),(72,287),(80,0xe0fcc226),(84,63),
                                  (88,0x76543210),(92,0x6000),(104,31),
                                  (116,0),(120,31)):
                check(f'CPU{cpu} result {off} = {expected:#x}', read(addr + off) == expected)
            for off in (40,64,68,76):
                check(f'CPU{cpu} eviction/ASID/invalidation miss {off}', read(addr + off) & 0x80000000)
            for off in (108,112,124):
                check(f'CPU{cpu} Machine Check for malformed FTLB write {off}',
                      (read(addr + off) >> 2) & 31 == 24)

        probe(0)
        write(BASE + 0xf00, 0xa0100000)
        write(BASE + 0x40, 0)
        probe(1)

        write(BASE + 0x40, 2)
        write(BASE + 0xfe0, 6)
        write(0xa408, 0)
        write(BASE + 0x40, 0)
        probe(1, 6)

        qmp('stop')
        write(0xa008, 0)
        write(0xa408, 0)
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
