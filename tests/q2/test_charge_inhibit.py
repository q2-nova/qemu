#!/usr/bin/env python3
"""Execute actual AXP I2C handlers against digital charge/cable transitions."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]

from c_function import function

SHIM = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef struct { uint8_t reg[256],ptr; bool have_ptr; uint8_t seen[32]; } X2000Axp2101;
typedef X2000Axp2101 I2CSlave;
typedef X2000Axp2101 DeviceState;
#define X2000_AXP2101(dev) (dev)
#define LOG_UNIMP 1
#define LOG_GUEST_ERROR 2
static void qemu_log_mask(int mask,const char *format,...) { (void)mask; (void)format; }
#define SHUTDOWN_CAUSE_GUEST_SHUTDOWN 1
static void qemu_system_shutdown_request(int cause) { assert(cause==1); }
static bool cable;
static bool x2000_usb_cable_present(void) { return cable; }
static void x2000_touchscreen_set_supply(bool powered) { (void)powered; }
'''
MAIN = r'''
int main(void) {
 X2000Axp2101 s; unsigned states=0;
 for(unsigned usb=0;usb<2;usb++) {
  cable=usb; axp_reset(&s);
  assert(s.reg[0x18]&2);
  assert(s.reg[1]==(usb?0x22:0x40));
  assert(s.reg[0x49]==0);
  for(unsigned module=0;module<256;module++) {
   for(unsigned status=0;status<256;status++) {
    memset(&s,0xa5,sizeof(s));s.reg[0]=0x18|(usb?0x20:0);
    s.reg[1]=status;uint8_t old[256];memcpy(old,s.reg,sizeof(old));
    s.ptr=0x18;s.have_ptr=true;assert(!axp_send(&s,module));
    assert(s.ptr==0x19 && s.reg[0x18]==module);
    unsigned expected=usb?(module&2?0x22:0):0x40;
    assert(s.reg[1]==((status&~0x67)|expected));
    for(unsigned n=0;n<256;n++) if(n!=1 && n!=0x18) assert(s.reg[n]==old[n]);
    s.ptr=1;assert(axp_recv(&s)==s.reg[1] && s.ptr==2);
    uint8_t before=s.reg[1];s.ptr=1;axp_send(&s,0xff);assert(s.reg[1]==before);
    x2000_axp2101_set_usb(&s,!usb);
    assert(!!(s.reg[0]&0x20)==!usb);
    expected=!usb?(module&2?0x22:0):0x40;
    assert(s.reg[1]==((status&~0x67)|expected));
    assert(s.reg[0x18]==module);states++;
   }
  }
 }
 assert(states==131072);puts("ACTUAL_AXP_CHARGE_INHIBIT_PASS 131072 states");
}
'''


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    source = ROOT/'hw/mips/x2000/axp2101.c'; text = source.read_text()
    names = ('axp_trace','axp_set_vbat','axp_update_charge_status',
             'x2000_axp2101_set_usb','axp_reset','axp_recv','axp_send')
    body = '\n'.join(function(text, name) for name in names)
    variants = [('actual', body, True),
                ('ignore-inhibit', body.replace('(s->reg[0x18] & 0x02)', 'true'), False),
                ('inhibit-disconnects-usb', body.replace('axp_update_charge_status(s);\n        break;',
                 's->reg[0x00] &= ~0x20; axp_update_charge_status(s);\n        break;'), False),
                ('stale-direction', body.replace('& ~0x67', '& ~0x07'), False)]
    result = dict(passed=False, hardware=False, states=131072,
                  source_sha256=sha(source), tool_sha256=sha(Path(__file__)), cases=[],
                  scope='digital charger enable, USB supply and status consistency; no chemistry/current/temperature model')
    try:
        for name, impl, want in variants:
            if name != 'actual' and impl == body: raise ValueError('inactive negative')
            path=out/(name+'.c');path.write_text(SHIM+impl+MAIN);binary=out/name
            built=subprocess.run(['cc','-std=gnu11','-Wall','-Wextra','-Werror','-O2',str(path),'-o',str(binary)],capture_output=True,timeout=30)
            log=out/(name+'.build.log');log.write_bytes(built.stdout+built.stderr)
            if built.returncode: raise ValueError('compile '+name)
            done=subprocess.run([str(binary)],capture_output=True,timeout=30)
            log=out/(name+'.log');log.write_bytes(done.stdout+done.stderr)
            result['cases'].append(dict(name=name,exit_status=done.returncode,
                expected_success=want,source_sha256=sha(path),binary_sha256=sha(binary),log_sha256=sha(log)))
            if (done.returncode==0)!=want: raise ValueError('unexpected '+name+' result')
        if result['source_sha256'] != sha(source): raise ValueError('source changed')
        result['passed']=True
    finally: (out/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    print(json.dumps(run(p.parse_args().out),indent=2))
