#!/usr/bin/env python3
"""Actual board-handoff function: observed bits, preservation and idempotence."""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]

from c_function import function
PREFIX=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
struct {uint32_t reg[1024];} cpm,*the_cpm=&cpm;
static unsigned traces;
static void cpm_pm_trace(const char*op,uint64_t offset,uint32_t value){assert(!strcmp(op,"handoff"));assert(offset==(traces%2?0x24:4));assert(value==cpm.reg[offset/4]);traces++;}
'''
MAIN=r'''
int main(void){
 uint32_t expected[1024];
 for(unsigned sample=0;sample<129;sample++){
  for(unsigned i=0;i<1024;i++)cpm.reg[i]=sample?((sample*0x01020304U)^(i*0x05060708U)):0;
  memcpy(expected,cpm.reg,sizeof(expected));expected[1]|=0x1f00;expected[9]|=0x701500;
  traces=0;x2000_cpm_bootrom_handoff();assert(traces==2 && !memcmp(expected,cpm.reg,sizeof(expected)));
  x2000_cpm_bootrom_handoff();assert(traces==4 && !memcmp(expected,cpm.reg,sizeof(expected)));
 }
 puts("ACTUAL_CPM_HANDOFF_PASS 129 complete register files, preservation and idempotence");
}
'''
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(out):
 out.mkdir(parents=True,exist_ok=False);source=ROOT/'hw/mips/x2000/cpm.c';body=function(source.read_text(),'x2000_cpm_bootrom_handoff')
 variants=[('actual',body,True),('missing-LCR-negative',body.replace('0x00001f00','0'),False),('missing-OPCR-negative',body.replace('0x00701500','0'),False),('replace-register-negative',body.replace('|=','='),False),('preseed-USB-state-negative',body.replace('0x00701500','0x00701580'),False)]
 report=dict(passed=False,hardware=False,source_sha256=sha(source),cases=[],scope='observed board handoff fields only; no silicon reset/timing or energy claim')
 try:
  for name,impl,want in variants:
   if name!='actual' and impl==body:raise ValueError('inactive negative')
   src=out/(name+'.c');src.write_text(PREFIX+impl+'\n'+MAIN);binary=out/name
   r=subprocess.run(['cc','-std=gnu11','-Wall','-Wextra','-Werror','-O2',str(src),'-o',str(binary)],capture_output=True,timeout=30);(out/(name+'.build.log')).write_bytes(r.stdout+r.stderr)
   if r.returncode:raise ValueError('compile failed: '+name)
   r=subprocess.run([str(binary)],capture_output=True,timeout=30);log=out/(name+'.log');log.write_bytes(r.stdout+r.stderr)
   report['cases'].append(dict(name=name,expected_success=want,exit_status=r.returncode,source_sha256=sha(src),binary_sha256=sha(binary),log_sha256=sha(log)))
   if (r.returncode==0)!=want:raise ValueError('wrong causal outcome: '+name)
  report['passed']=True
 finally:(out/'result.json').write_text(json.dumps(report,indent=2)+'\n')
 return report
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args();print(json.dumps(run(a.out),indent=2))
