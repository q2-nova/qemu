#!/usr/bin/env python3
"""Actual CPM/DDR reset eligibility; no analogue retention or power prediction."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[2]

from c_function import function
PREFIX=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define BIT(n) (1U<<(n))
#define CPM_CPCCR 0
struct X2000Cpm {uint32_t reg[1024];};
static struct X2000Cpm cpm,*the_cpm=&cpm;
typedef struct {bool wake_requested,self_refresh,pll_down,dfi_start;uint64_t wakes;} X2000Ddr;
static X2000Ddr ddr,*the_ddr=&ddr;
'''
MAIN=r'''
int main(void){
 const unsigned bits[]={30,22,21,20,3,2,31,26};unsigned cases=0;
 for(unsigned mode=0;mode<4;mode++)for(unsigned flags=0;flags<256;flags++)
 for(unsigned keep=0;keep<2;keep++)for(unsigned mismatch=0;mismatch<2;mismatch++)
 for(unsigned state=0;state<16;state++){
  uint32_t opcr=keep?BIT(4):0;for(unsigned b=0;b<8;b++)if(flags&BIT(b))opcr|=BIT(bits[b]);
  cpm.reg[4/4]=mode;cpm.reg[0x24/4]=opcr;cpm.reg[0]=mismatch?0x10:0;
  bool deep=mode==1 && flags==63 && !mismatch;
  bool idle=mode==2 && (flags&65)==1 && !mismatch;
  assert(x2000_cpm_ddr_reset_wake()==(deep||idle));
  ddr=(X2000Ddr){.self_refresh=!!(state&1),.pll_down=!!(state&2),.dfi_start=!!(state&4),.wake_requested=!!(state&8),.wakes=13};
  bool expected=(deep||idle) && state==7;
  assert(x2000_ddr_prepare_wake()==expected);
  assert(ddr.wakes==13U+(unsigned)expected && ddr.wake_requested==(!!(state&8)||expected));
  assert(!x2000_ddr_prepare_wake());assert(ddr.wakes==13U+(unsigned)expected);
  cases++;
 }
 the_ddr=NULL;assert(!x2000_ddr_prepare_wake());
 assert(cases==65536);printf("ACTUAL_DDR_CPU_RESET_ELIGIBILITY_PASS %u states; one wake per handshake\n",cases);
}
'''
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def run(out):
 out.mkdir(parents=True,exist_ok=False)
 cpm=ROOT/'hw/mips/x2000/cpm.c';ddr=ROOT/'hw/mips/x2000/ddr.c'
 body='\n'.join([function(cpm.read_text(),n) for n in ('x2000_cpm_deep_sleep','x2000_cpm_cpu_idle_pd','x2000_cpm_ddr_reset_wake')]+[function(ddr.read_text(),'x2000_ddr_prepare_wake')])
 variants=[('actual',body,True),
 ('old-full-sleep-only-negative',body.replace('return x2000_cpm_deep_sleep() || x2000_cpm_cpu_idle_pd();','return x2000_cpm_deep_sleep();'),False),
 ('ignore-CPU-state-negative',body.replace('!x2000_cpm_ddr_reset_wake()','false'),False),
 ('missing-self-refresh-negative',body.replace('!s->self_refresh ||','false ||'),False),
 ('missing-PLL-down-negative',body.replace('!s->pll_down ||','false ||'),False),
 ('missing-DFI-start-negative',body.replace('!s->dfi_start ||','false ||'),False),
 ('duplicate-wake-negative',body.replace('s->wake_requested ||','false ||'),False)]
 report=dict(passed=False,hardware=False,source_sha256=sha(Path(__file__)),inputs={str(p.relative_to(ROOT)):sha(p) for p in (cpm,ddr)},states=65536,cases=[],scope='digital CPU reset eligibility plus complete manual DDR handshake; hardware behavior/energy unqualified')
 try:
  for name,impl,want in variants:
   if name!='actual' and impl==body:raise ValueError('inactive mutation: '+name)
   src=out/(name+'.c');src.write_text(PREFIX+impl+'\n'+MAIN);binary=out/name
   result=subprocess.run(['cc','-std=gnu11','-Wall','-Wextra','-Werror','-O2',str(src),'-o',str(binary)],capture_output=True,timeout=30)
   (out/(name+'.build.log')).write_bytes(result.stdout+result.stderr)
   if result.returncode:raise ValueError('compile failed: '+name)
   done=subprocess.run([str(binary)],capture_output=True,timeout=30);log=out/(name+'.log');log.write_bytes(done.stdout+done.stderr)
   report['cases'].append(dict(name=name,expected_success=want,exit_status=done.returncode,source_sha256=sha(src),binary_sha256=sha(binary),log_sha256=sha(log)))
   if (done.returncode==0)!=want:raise ValueError('incorrect control outcome: '+name)
  if any(sha(ROOT/n)!=d for n,d in report['inputs'].items()):raise ValueError('model changed during controls')
  report['passed']=True
 finally:(out/'result.json').write_text(json.dumps(report,indent=2)+'\n')
 return report
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args();print(json.dumps(run(a.out),indent=2))
