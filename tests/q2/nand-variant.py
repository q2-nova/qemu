#!/usr/bin/env python3
"""Read real SFC NAND ID, measure ECC-on page-array residency, check block lock."""
import argparse
import json
from pathlib import Path
import subprocess

import energy_qtest

CPM = 0x10000000
SFC = 0x13440000


def check(qt, ctl, checks, physical, ecc_read_us=None):
    def query(stream, command, prefix):
        stream.write(command.encode() + b'\n')
        result = stream.readline().decode().strip()
        assert result.startswith(prefix), (command,result)
        return result[len(prefix):]

    def wr(offset,value):
        query(qt,f'writel {SFC+offset:#x} {value:#x}','OK')

    def step(ns):
        query(qt,f'clock_step {ns}','OK')

    def nand(opcode,length=0):
        for offset,value in ((0,1<<14),(0x2c,length),(0x80,0),(0x800,0),
                             (0x804,(3<<26)|(1<<24)|(bool(length)<<16)|opcode),
                             (0x7c,bool(length)<<31),(0x64,1)):
            wr(offset,value)

    nand_id, pages, read_ns = (0x71, 65536, 70_000) if physical else (0x72, 131072, 90_000)
    if ecc_read_us is not None:
        read_ns = ecc_read_us * 1000
    info=json.loads(query(ctl,'nand info','ok '))
    assert (info['manufacturer'],info['id'],info['pages'],info['ecc_read_us'],info['features_b0']) == (
        0xe5,nand_id,pages,read_ns//1000,0x10)
    checks.append('Modeled NAND geometry and ECC-on timing are selected explicitly')
    query(qt,f'writel {CPM+0x20:#x} 0x0','OK')
    query(qt,f'writel {CPM+0x74:#x} 0x40000004','OK')
    nand(0x9f, 4)
    step(20_000)
    data=int(query(qt,f'readl {SFC+0x1000:#x}','OK '),0)
    assert data == int.from_bytes(bytes((0xe5,nand_id))*2,'little'),hex(data)
    checks.append('Real SFC READ ID returns the chosen physical or legacy ID')
    nand(0x13)
    initial=json.loads(query(ctl,'power-json','ok '))['components']['nand']['state_ns'].get('array_read',0)
    step(read_ns + 10_000)
    final=json.loads(query(ctl,'power-json','ok '))['components']['nand']['state_ns']['array_read']
    assert final-initial == read_ns,(initial,final,read_ns)
    checks.append('Modeled residency matches the selected ECC-enabled array-read deadline')
    # Toggle the emulated feature and issue the exact same Page Read. The
    # trial only affects the ECC-on path.
    assert info['features_b0'] == 0x10
    for offset,value in ((0x64,2),(0x6c,0x1f),(0,1<<14),(0x2c,1),(0x80,0xb0),
                         (0x800,0),(0x804,(3<<26)|(1<<24)|(1<<16)|0x1f),
                         (0x7c,3<<30),(0x64,1)):
        wr(offset,value)
    assert int(query(qt,f'readl {SFC+0x68:#x}','OK '),0) & 8
    wr(0x1000,0)
    step(20_000)
    assert json.loads(query(ctl,'nand info','ok '))['features_b0'] & 0x10 == 0
    nand(0x13)
    step(100_000)
    raw=json.loads(query(ctl,'power-json','ok '))['components']['nand']['state_ns']['array_read']
    assert raw-final == 25_000
    checks.append('ECC-off array-read latency stays at 25 us')
    assert query(ctl,f'nand ecc {pages-1} clean','ok')==''
    assert query(ctl,f'nand ecc {pages} clean','error: ')=='NAND index out of range'
    checks.append('Fault fixture respects the chosen last NAND page')
    check_protection(qt, query, step, pages // 64)
    checks.append('Block-lock ranges are fractions of the chosen block count')


def check_protection(qt, query, step, blocks):
    """DS35X1GAXXX Rev.03 and DS35X2GAXXX Rev.09 Table 3.4, PIO commands."""
    def wr(offset, value):
        query(qt, f'writel {SFC+offset:#x} {value:#x}', 'OK')

    def rd(offset):
        return int(query(qt, f'readl {SFC+offset:#x}', 'OK '), 0)

    def command(opcode, addr=0, payload=None, length=0):
        size = len(payload) if payload is not None else length
        for offset, value in ((0x64, 2), (0x6c, 0x1f), (0, 1 << 14), (0x80, addr),
                              (0x2c, size), (0x800, 0),
                              (0x804, (3 << 26) | (1 << 24) | (bool(size) << 16) | opcode),
                              (0x808, 0), (0x80c, 0),
                              (0x7c, (bool(size) << 31) | ((payload is not None) << 30)),
                              (0x64, 1)):
            wr(offset, value)
        data = b''
        if payload is not None:
            assert rd(0x68) & 8, hex(opcode)
            wr(0x1000, int.from_bytes(payload.ljust(4, b'\0'), 'little'))
        elif size:
            step(20_000)
            assert rd(0x68) & 4, hex(opcode)
            data = rd(0x1000).to_bytes(4, 'little')[:size]
        step(20_000)
        assert rd(0x68) & 16, hex(opcode)
        return data

    def status_after_program(row):
        command(0x06)
        command(0x02, 0, b'\xa5')
        command(0x10, row)
        step(400_000)
        return command(0x0f, 0xc0, length=1)[0]

    for bp in range(1, 7):
        for inv in range(2):
            for cmp in range(2):
                command(0x1f, 0xa0, bytes([(bp << 3) | (inv << 2) | (cmp << 1)]))
                count = blocks >> (7 - bp)
                for block in sorted({0, 1, count - 1, count, blocks - count - 1,
                                     blocks - count, blocks - 1}):
                    if bp == 6 and cmp:
                        locked = block == 0
                    else:
                        locked = (block < count if inv else block >= blocks - count) != bool(cmp)
                    status = status_after_program(block * 64)
                    assert status == (8 if locked else 0), (bp, inv, cmp, block, status)
    command(0x1f, 0xa0, b'\0')


def reject_bad_trials(qemu, out, checks):
    for name, properties, expected in (
            ('wrong-chip', 'nand-ds35q1ga-ecc-read-us=36', 'requires nand-ds35q1ga=on'),
            ('too-low', 'nand-ds35q1ga=on,nand-ds35q1ga-ecc-read-us=24', 'requires 25..70 us'),
            ('too-high', 'nand-ds35q1ga=on,nand-ds35q1ga-ecc-read-us=71', 'requires 25..70 us'),
            ('not-number', 'nand-ds35q1ga=on,nand-ds35q1ga-ecc-read-us=36x', 'requires 25..70 us')):
        argv = [str(qemu.resolve()), '-M', f'q2,boot-source=nand,{properties}',
                '-display', 'none', '-nic', 'none']
        with (out / f'{name}.log').open('xb') as log:
            run = subprocess.run(argv, stdout=log, stderr=subprocess.STDOUT, timeout=5)
        assert run.returncode and expected in (out / f'{name}.log').read_text(), name
    checks.append('Machine rejects wrong chip and invalid ECC delays before NAND boot')


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--physical',action='store_true')
    parser.add_argument('--ecc-read-us',type=int,choices=range(25,71))
    a=parser.parse_args()
    if a.ecc_read_us is not None and not a.physical:
        parser.error('--ecc-read-us requires --physical')
    machine = 'q2,nand-ds35q1ga=on' if a.physical else 'q2'
    if a.ecc_read_us is not None:
        machine += f',nand-ds35q1ga-ecc-read-us={a.ecc_read_us}'
    a.out.mkdir(parents=True,exist_ok=False)
    pages = 65536 if a.physical else 131072
    with (a.out / 'nand.img').open('xb') as image:
        image.truncate(pages * 2112)
    def workload(qt, ctl, checks):
        check(qt, ctl, checks, a.physical, a.ecc_read_us)
        if a.ecc_read_us is not None:
            reject_bad_trials(a.qemu, a.out, checks)
    energy_qtest.run(a.qemu, a.out.resolve(), __file__, workload, machine=machine,
                     extra=('-drive', 'if=mtd,format=raw,file=nand.img'))
