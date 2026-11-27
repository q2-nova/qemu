#!/usr/bin/env python3
"""Check PDMA MCU firmware upload and the stock driver's ring access via qtest."""
import argparse
from pathlib import Path

import energy_qtest


TCSM = 0x13422000
TCSM_SIZE = 32 * 1024
MCU_BASE = 0xF4000000


def workload(qt, _ctl, checks):
    def qtest(command):
        qt.write((command + '\n').encode())
        response = qt.readline().decode().split()
        assert response and response[0] == 'OK', (command, response)
        return int(response[1], 0) if len(response) > 1 else None

    def check(label, condition):
        assert condition, label
        checks.append(label)

    check('firmware header initially has no ring pointer',
          qtest(f'readl {TCSM + 0x14:#x}') == 0)
    # In the stock firmware's libmcu-bare, header offset 0x14 addresses the write ring.
    ring_pointer = MCU_BASE + 0x3CE0
    qtest(f'writel {TCSM + 0x14:#x} {ring_pointer:#x}')
    uploaded_pointer = qtest(f'readl {TCSM + 0x14:#x}')
    check('host reads the uploaded MCU firmware header', uploaded_pointer == ring_pointer)
    # The stock firmware's soc_mcu.ko mcu_write_data adds 0x1f422000 and uses KSEG1.
    ring = (uploaded_pointer + 0x1F422000) & 0x1FFFFFFF
    check('stock driver lands in the uploaded TCSM', ring == TCSM + 0x3CE0)
    check('ring metadata defaults to empty without MCU execution',
          qtest(f'readl {ring + 4:#x}') == 0)
    qtest(f'writel {ring + 4:#x} 0x76543210')
    qtest(f'writeb {ring + 5:#x} 0xab')
    check('ring metadata supports word and byte access',
          qtest(f'readl {ring + 4:#x}') == 0x7654AB10)

    end = TCSM + TCSM_SIZE
    qtest(f'writel {TCSM - 4:#x} 0xaabbccdd')
    qtest(f'writel {end - 4:#x} 0x12345678')
    qtest(f'writel {end:#x} 0xaabbccdd')
    check('only the 32 KiB MCU aperture is writable RAM',
          qtest(f'readl {TCSM - 4:#x}') == 0
          and qtest(f'readl {end - 4:#x}') == 0x12345678
          and qtest(f'readl {end:#x}') == 0)
    qtest('writel 0x12400014 0x11223344')
    check('CPU TCSM and MCU TCSM have independent storage',
          qtest(f'readl {TCSM + 0x14:#x}') == ring_pointer)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    energy_qtest.run(args.binary, out, __file__, workload)


if __name__ == '__main__':
    main()
