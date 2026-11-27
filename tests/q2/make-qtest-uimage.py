#!/usr/bin/env python3
"""Write a synthetic MIPS uImage for paused Q2 board tests."""
import argparse
import struct
import zlib
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    payload = bytes(4)  # one MIPS NOP, never executed in qtest
    load = 0x80100000
    header = struct.pack('>7I4B32s', 0x27051956, 0, 0, len(payload), load,
                         load, zlib.crc32(payload), 5, 5, 2, 0, b'Q2 qtest')
    checksum = struct.pack('>I', zlib.crc32(header))
    with args.output.open('xb') as stream:
        stream.write(header[:4] + checksum + header[8:] + payload)


if __name__ == '__main__':
    main()
