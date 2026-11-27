#!/usr/bin/env python3
"""Compile/run the production device-DDMA engine using generated RAM only."""
from pathlib import Path
import argparse
import subprocess
ROOT=Path(__file__).resolve().parents[2]
out=ROOT/'build/qemu-usb-ddma'
out.mkdir(parents=True,exist_ok=True)
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cc', default='clang')
parser.add_argument('--case',choices=['all','out-cross','out-overflow'],default='all')
args=parser.parse_args()
command=[args.cc,'-std=c11','-Wall','-Wextra','-Werror','-fsanitize=undefined,address','-g',
         str(ROOT/'tests/q2/usb-ddma.c'),'-o',str(out/'usb-ddma-test')]
subprocess.run(command,check=True)
with (out/'result.log').open('w') as log:
    subprocess.run([str(out/'usb-ddma-test')]+([] if args.case=='all' else [args.case]),stdout=log,stderr=subprocess.STDOUT,check=True)
print((out/'result.log').read_text(),end='')
