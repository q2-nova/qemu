#!/usr/bin/env python3
"""Exercise actual CPM/CCU state logic; not an analogue oscillator/power model."""
import argparse, hashlib, json, subprocess, sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]

from c_function import function
PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define BIT(n) (1U<<(n))
#define CPM_CPCCR 0
#define CCU_PIMR 0x120
#define CCU_MIMR 0x160
#define CCU_OIMR 0x1a0
#define CCU_CSRR 0x40
#define CCU_RER 0xf00
#define X2000_NCPU 2
#define CCU_CPUS 3
struct X2000Cpm{uint32_t reg[1024];};static struct X2000Cpm cpm,*the_cpm=&cpm;
static bool sleeping_,ram,deep,external;
static bool x2000_intc_wake_pending(void){return external;}static unsigned starts;
typedef struct X2000Ccu {uint32_t reg[0x2000/4],pending[3],delivered[3];bool reset_pending;int out[3][2];bool(*sleeping)(void*,int);void(*start)(void*,int,uint32_t);void*opaque;} X2000Ccu;
static bool asleep(void*p,int cpu){(void)p;(void)cpu;return sleeping_;}
static void start(void*p,int cpu,uint32_t pc){(void)p;assert(cpu==0 && pc==0xb2400000);starts++;}
static bool x2000_ddr_ram_available(void){return ram;}
static bool x2000_ddr_prepare_wake(void){return deep;}
static void qemu_set_irq(int line,int level){(void)line;(void)level;}
'''
MAIN = r'''int main(void){unsigned cases=0;
for(unsigned mode=0;mode<4;mode++)for(unsigned control=0;control<4;control++)for(unsigned sleep=0;sleep<2;sleep++)for(unsigned cpu1=0;cpu1<2;cpu1++)for(unsigned irq=0;irq<2;irq++)for(unsigned mask=0;mask<2;mask++)for(unsigned available=0;available<2;available++)for(unsigned divider=0;divider<2;divider++)for(unsigned d=0;d<2;d++)for(unsigned wake=0;wake<2;wake++){
 X2000Ccu s={.sleeping=asleep,.start=start};s.reg[CCU_CSRR/4]=cpu1?2:0;s.reg[CCU_PIMR/4]=mask;s.reg[CCU_RER/4]=0xb2400000;s.pending[0]=irq;
 cpm.reg[4/4]=mode;cpm.reg[0x24/4]=((control&1)?BIT(30):0)|((control&2)?BIT(31):0);cpm.reg[0]=divider?0x10:0;
 sleeping_=sleep;ram=available;deep=d;external=wake;starts=0;
 bool cpu_eligible=mode==2 && control==1 && !divider;
 assert(x2000_cpm_cpu_idle_pd()==cpu_eligible);
 bool expected=sleep && cpu1 && (mode==1?wake:irq) && mask && ((cpu_eligible && available)||d);
 ccu_update(&s);assert(starts==(unsigned)expected);
 ccu_update(&s);ccu_update(&s);assert(starts==(unsigned)expected);
 sleeping_=false;ccu_update(&s);assert(!s.reset_pending);
 sleeping_=sleep;ccu_update(&s);assert(starts==2U*(unsigned)expected);cases++;
}const unsigned bits[]={30,22,21,20,3,2,31,26};unsigned sleep_cases=0;
for(unsigned mode=0;mode<4;mode++)for(unsigned flags=0;flags<256;flags++)for(unsigned keep=0;keep<2;keep++)for(unsigned mismatch=0;mismatch<2;mismatch++){
 uint32_t opcr=keep?BIT(4):0;for(unsigned b=0;b<8;b++)if(flags&BIT(b))opcr|=BIT(bits[b]);
 cpm.reg[4/4]=mode;cpm.reg[0x24/4]=opcr;cpm.reg[0]=mismatch?0x10:0;
 assert(x2000_cpm_deep_sleep()==(mode==1 && flags==63 && !mismatch));sleep_cases++;
}
assert(sleep_cases==4096);printf("ACTUAL_SLEEP_O1SE_PASS %u states\n",sleep_cases);
printf("ACTUAL_CPU_IDLE_PD_CCU_PASS %u states, pending reset coalescing and rearm\n",cases);return 0;}
'''
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def run(out):
 out.mkdir(parents=True,exist_ok=False)
 cpm=ROOT/'hw/mips/x2000/cpm.c';ccu=ROOT/'hw/mips/x2000/ccu.c'
 body='\n'.join([function(cpm.read_text(),'x2000_cpm_sleep_selected'),function(cpm.read_text(),'x2000_cpm_deep_sleep'),function(cpm.read_text(),'x2000_cpm_cpu_idle_pd'),function(ccu.read_text(),'ccu_update')])
 variants=[('actual',body,True),
 ('old-oscillator-off-only-negative',body.replace('uint32_t cleared = BIT(31) | BIT(26);','uint32_t cleared = BIT(31) | BIT(26) | BIT(4);'),False),
 ('missing-powerdown-negative',body.replace('BIT(20) | BIT(3) | BIT(2)','BIT(20) | BIT(2)'),False),
 ('duplicate-reset-negative',body.replace('kind == 0 && !s->reset_pending &&','kind == 0 &&'),False),
 ('ignore-idle-pd-negative',body.replace('x2000_cpm_cpu_idle_pd() && x2000_ddr_ram_available()','x2000_ddr_ram_available()'),False)]
 report=dict(passed=False,hardware=False,inputs={str(p.relative_to(ROOT)):sha(p) for p in (cpm,ccu)},cases=[],sleep_states=4096,ccu_states=4096,scope='register eligibility and one-reset coalescing only; no oscillator timings, energy or physical wake proof')
 try:
  for name,impl,want in variants:
   if name!='actual' and impl==body:raise ValueError('inactive causal mutation: '+name)
   src=out/(name+'.c');src.write_text(PREFIX+impl+'\n'+MAIN);binary=out/name
   comp=subprocess.run(['cc','-std=gnu11','-Wall','-Wextra','-Werror','-O2',str(src),'-o',str(binary)],capture_output=True,timeout=30)
   (out/(name+'.build.log')).write_bytes(comp.stdout+comp.stderr)
   if comp.returncode:raise ValueError('compile failed: '+name)
   result=subprocess.run([str(binary)],capture_output=True,timeout=30)
   (out/(name+'.log')).write_bytes(result.stdout+result.stderr)
   report['cases'].append(dict(name=name,expected_success=want,exit_status=result.returncode,source_sha256=sha(src),binary_sha256=sha(binary),log_sha256=sha(out/(name+'.log'))))
   if (result.returncode==0)!=want:raise ValueError('wrong causal outcome: '+name)
  if any(sha(ROOT/n)!=d for n,d in report['inputs'].items()):raise ValueError('model source changed during controls')
  report['passed']=True
 finally:(out/'result.json').write_text(json.dumps(report,indent=2)+'\n')
 return report
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args();print(json.dumps(run(a.out),indent=2))
