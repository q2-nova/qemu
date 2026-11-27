#!/usr/bin/env python3
"""Actual CPM eligibility and CCU asynchronous-reset state-machine controls."""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
W=Path(__file__).resolve().parents[2]
from c_function import function
PREFIX=r'''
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
static bool sleeping_,ram,deep,wake;static unsigned starts;
typedef struct X2000Ccu {uint32_t reg[0x2000/4],pending[3],delivered[3];bool reset_pending;int out[3][2];bool(*sleeping)(void*,int);void(*start)(void*,int,uint32_t);void*opaque;} X2000Ccu;
static bool asleep(void*p,int cpu){(void)p;(void)cpu;return sleeping_;}
static void start(void*p,int cpu,uint32_t pc){(void)p;assert(cpu==0 && pc==0xb2400000);starts++;}
static bool x2000_ddr_ram_available(void){return ram;}
static bool x2000_ddr_prepare_wake(void){return deep;}
static bool x2000_intc_wake_pending(void){return wake;}
static void qemu_set_irq(int line,int level){(void)line;(void)level;}
'''
MAIN=r'''
int main(void){unsigned cases=0;
for(unsigned mode=0;mode<4;mode++)for(unsigned control=0;control<4;control++)for(unsigned sleep=0;sleep<2;sleep++)for(unsigned cpu1=0;cpu1<2;cpu1++)for(unsigned irq=0;irq<2;irq++)for(unsigned mask=0;mask<2;mask++)for(unsigned available=0;available<2;available++)for(unsigned divider=0;divider<2;divider++)for(unsigned d=0;d<2;d++){
 X2000Ccu s={.sleeping=asleep,.start=start};s.reg[CCU_CSRR/4]=cpu1?2:0;s.reg[CCU_PIMR/4]=mask;s.reg[CCU_RER/4]=0xb2400000;s.pending[0]=irq;
 cpm.reg[4/4]=mode;cpm.reg[0x24/4]=((control&1)?BIT(30):0)|((control&2)?BIT(31):0);cpm.reg[0]=divider?0x10:0;
 sleeping_=sleep;ram=available;deep=d;wake=irq;starts=0;
 bool cpu_eligible=mode==2 && control==1 && !divider;
 assert(x2000_cpm_cpu_idle_pd()==cpu_eligible);
 bool expected=sleep && cpu1 && irq && mask && ((cpu_eligible && available)||d);
 ccu_update(&s);assert(starts==(unsigned)expected);
 ccu_update(&s);ccu_update(&s);assert(starts==(unsigned)expected);
 sleeping_=false;ccu_update(&s);assert(!s.reset_pending);
 sleeping_=sleep;ccu_update(&s);assert(starts==2U*(unsigned)expected);cases++;
}printf("ACTUAL_CPU_IDLE_PD_CCU_PASS %u states, pending reset coalescing and rearm\n",cases);return 0;}
'''
def run(out):
 out.mkdir(parents=True,exist_ok=False);cpm=W/'hw/mips/x2000/cpm.c';ccu=W/'hw/mips/x2000/ccu.c';a=function(cpm.read_text(),'x2000_cpm_sleep_selected')+'\n'+function(cpm.read_text(),'x2000_cpm_cpu_idle_pd');b=function(ccu.read_text(),'ccu_update')
 variants=[('actual',a,b,True),('removed-cpu-idle-pd',a,b.replace('(x2000_cpm_cpu_idle_pd() && x2000_ddr_ram_available())','false'),False),('duplicate-asynchronous-reset',a,b.replace('!s->reset_pending &&',''),False),('ignore-cpu-power-control',a.replace('(opcr & (BIT(30) | BIT(31))) == BIT(30)','true'),b,False),('ignore-sleep-wake-bank',a,b.replace('x2000_intc_wake_pending()','false'),False)]
 rows=[]
 for name,one,two,want in variants:
  src=out/(name+'.c');src.write_text(PREFIX+one+'\n'+two+'\n'+MAIN);binary=out/name
  build=subprocess.run(['cc','-std=gnu11','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-unused-variable','-O2',str(src),'-o',str(binary)],capture_output=True);(out/(name+'.build.log')).write_bytes(build.stdout+build.stderr);assert not build.returncode,build.stderr
  r=subprocess.run([str(binary)],capture_output=True);(out/(name+'.log')).write_bytes(r.stdout+r.stderr);assert (r.returncode==0)==want,(name,r.stderr)
  rows.append(dict(name=name,exit_status=r.returncode,expected_success=want,source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest()))
 report=dict(passed=True,hardware=False,inputs={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (cpm,ccu)},rows=rows)
 (out/'result.json').write_text(json.dumps(report,indent=2)+'\n');print('actual CPU/CCU controls and 4 causal negatives pass')
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);run(p.parse_args().out)
