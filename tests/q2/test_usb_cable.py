#!/usr/bin/env python3
"""Compile the actual AXP reset body against external cable-level controls.

This proves digital reset/board-wire consistency only, not electrical charging.
The pre-fix body is an independent negative control with --source.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import uuid

ROOT = Path(__file__).resolve().parents[2]


def function(text, name):
    start = text.index('static void ' + name + '(')
    brace = text.index('{', start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=ROOT/'hw/mips/x2000/axp2101.c')
    args = parser.parse_args()
    source = args.source.read_text()
    out = ROOT/'build/qemu-usb-cable'/('cable-control-' + uuid.uuid4().hex[:8])
    out.mkdir(parents=True)
    shim = '''#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef struct { unsigned unused; } DeviceState;
typedef struct { uint8_t reg[256], ptr; bool have_ptr; uint8_t seen[32]; } X2000Axp2101;
#define X2000_AXP2101(dev) ((X2000Axp2101 *)(dev))
static bool cable;
static bool x2000_usb_cable_present(void) __attribute__((unused));
static bool x2000_usb_cable_present(void) { return cable; }
static void x2000_touchscreen_set_supply(bool powered) { (void)powered; }
'''
    status = function(source, 'axp_update_charge_status') if 'static void axp_update_charge_status(' in source else ''
    body = shim + function(source, 'axp_set_vbat') + '\n' + status + '\n' + function(source, 'axp_reset') + '''
int main(void) {
    X2000Axp2101 pmic;
    unsigned state = 0x12345678;
    for (unsigned i = 0; i < 1026; i++) {
        state = state * 1664525 + 1013904223;
        cable = i < 2 ? i != 0 : !!(state & 0x80000000);
        memset(&pmic, 0xa5, sizeof(pmic));
        axp_reset((DeviceState *)&pmic);
        assert(!!(pmic.reg[0] & 0x20) == cable);
        assert((pmic.reg[0] & ~0x20) == 0x18);
        assert(pmic.reg[1] == (cable ? 0x22 : 0x40));
        assert(pmic.reg[0x49] == 0); /* reset is not a new cable edge */
    }
    puts("1026 cable/reset sequences pass; no synthetic cold plug IRQ");
}
'''
    (out/'control.c').write_text(body)
    subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-O2',str(out/'control.c'),'-o',str(out/'control')], check=True)
    result = subprocess.run([str(out/'control')], capture_output=True, text=True)
    (out/'output.log').write_text(result.stdout + result.stderr)
    receipt = dict(hardware=False, passed=result.returncode == 0,
                   source_sha256=hashlib.sha256(args.source.read_bytes()).hexdigest(),
                   actual_reset_body=True, sequence_count=1026, returncode=result.returncode)
    (out/'result.json').write_text(json.dumps(receipt, indent=2) + '\n')
    print(out/'result.json')
    raise SystemExit(result.returncode != 0)


if __name__ == '__main__':
    main()
