#!/usr/bin/env python3
"""Actual CPM/external-INTC register and clock semantics; not electrical timing."""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]

from c_function import function
PREFIX=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#define BIT(n) (1U<<(n))
#define X2000_NCPU 2
#define X2000_NIRQ 64
#define HWADDR_PRIx PRIx64
#define LOG_GUEST_ERROR 1
#define LOG_UNIMP 2
#define qemu_log_mask(...) ((void)0)
#define MEMTX_OK 0
#define MEMTX_DECODE_ERROR 1
typedef uint64_t hwaddr;
typedef int MemTxResult;
typedef int MemTxAttrs;
typedef int qemu_irq;
typedef struct {bool wake;} MemoryRegion;
typedef int MemoryRegionOps;
static const MemoryRegionOps core_ops=1,wake_ops=2;
#define g_new0(type,n) ((type*)calloc(n,sizeof(type)))
static unsigned mappings;
static void memory_region_init_io(MemoryRegion*m,void*owner,const MemoryRegionOps*ops,void*opaque,const char*name,uint64_t size){m->wake=ops==&wake_ops;assert(size==0x1000);}
static void memory_region_add_subregion(MemoryRegion*sys,uint64_t addr,MemoryRegion*m){assert(addr==(m->wake?0x10001000:0x12300000));mappings++;}
static void qemu_register_reset(void(*fn)(void*),void*opaque){}
static qemu_irq* qemu_allocate_irqs(void(*fn)(void*,int,int),void*opaque,unsigned count){assert(count==64);return calloc(count,sizeof(qemu_irq));}
struct X2000Cpm {uint32_t reg[1024];};static struct X2000Cpm cpm,*the_cpm=&cpm;
typedef struct X2000Intc {MemoryRegion core,wake;qemu_irq*in;uint32_t wake_mask[2],mcu_mask[2],src[2],mask[2][2];int out[2];} X2000Intc;
static X2000Intc intc,*the_intc=&intc;
static int levels[2];
static bool mcu_irq;
static void x2000_mcu_intc_level(bool level){mcu_irq=level;}
static void qemu_set_irq(int irq,int level){levels[irq]=level;}
static void x2000_ccu_refresh(void){}
'''
MAIN=r'''
int main(void){
 intc.out[0]=0;intc.out[1]=1;unsigned states=0;
 for(unsigned sample=0;sample<16384;sample++){
  uint32_t a=(sample*0x01020304U)^0xcafe1234U,b=(sample*0x05060708U)^0x1234cafeU;
  intc.src[0]=a;intc.src[1]=b;
  intc.mask[0][0]=a^0x5aa5a55aU;intc.mask[0][1]=b^0xa55a5aa5U;
  intc.mask[1][0]=~a;intc.mask[1][1]=~b;
  uint32_t before[2][2];memcpy(before,intc.mask,sizeof(before));
  for(unsigned gate=0;gate<2;gate++){
   cpm.reg[0x28/4]=gate?BIT(26):0;
   intc.wake_mask[0]=intc.wake_mask[1]=~0U;
   uint64_t value=0x1234;
   if(gate){
    assert(wake_write(&intc,4,0,4,0)==MEMTX_DECODE_ERROR && intc.wake_mask[0]==~0U);
    assert(wake_read(&intc,4,&value,4,0)==MEMTX_DECODE_ERROR && value==0);
    assert(!x2000_intc_wake_pending());
   }else{
    assert(wake_write(&intc,4,~a,4,0)==MEMTX_OK);
    assert(wake_write(&intc,0x24,~b,4,0)==MEMTX_OK);
    assert(wake_read(&intc,4,&value,4,0)==MEMTX_OK && value==~a);
    assert(wake_read(&intc,0x24,&value,4,0)==MEMTX_OK && value==~b);
    assert(wake_read(&intc,0x10,&value,4,0)==MEMTX_OK && value==a);
    assert(wake_read(&intc,0x30,&value,4,0)==MEMTX_OK && value==b);
    assert(x2000_intc_wake_pending()==!!(a|b));
    assert(wake_write(&intc,8,~0U,4,0)==MEMTX_OK);
    assert(wake_write(&intc,0x28,~0U,4,0)==MEMTX_OK);
    assert(!x2000_intc_wake_pending());
    assert(wake_write(&intc,0xc,a,4,0)==MEMTX_OK);
    assert(wake_write(&intc,0x2c,b,4,0)==MEMTX_OK);
    assert(x2000_intc_wake_pending()==!!(a|b));
   }
   assert(!memcmp(before,intc.mask,sizeof(before)));
   intc_update(&intc);
   assert(levels[0]==!!((a&~before[0][0])|(b&~before[0][1])));
   assert(levels[1]==!!((a&~before[1][0])|(b&~before[1][1])));
   states++;
  }
 }
 cpm.reg[0x28/4]=0;
 /* Manual table 24-2: the PDMA masks are independent of system wake. */
 intc.mcu_mask[0]=intc.mcu_mask[1]=~0U;
 intc.src[0]=32;intc.src[1]=2;
 intc.wake_mask[0]=intc.wake_mask[1]=~0U;
 for(unsigned bank=0;bank<2;bank++){
  unsigned base=0x34+12*bank;
  uint64_t value=0;
  assert(wake_read(&intc,base,&value,4,0)==MEMTX_OK && value==intc.src[bank]);
  assert(wake_read(&intc,base+4,&value,4,0)==MEMTX_OK && value==~0U);
  assert(wake_write(&intc,base+4,~intc.src[bank],4,0)==MEMTX_OK && mcu_irq);
  assert(wake_read(&intc,base+8,&value,4,0)==MEMTX_OK && value==intc.src[bank]);
  assert(!x2000_intc_wake_pending());
  assert(wake_write(&intc,base+4,~0U,4,0)==MEMTX_OK && !mcu_irq);
 }
 for(unsigned off=0x4c;off<0x1000;off+=4){
  uint64_t value=0;assert(wake_read(&intc,off,&value,4,0)==MEMTX_DECODE_ERROR);
  assert(wake_write(&intc,off,0,4,0)==MEMTX_DECODE_ERROR);
 }
 MemoryRegion sys={0};qemu_irq outputs[2]={0,1};X2000Intc*created=x2000_intc_create(&sys,outputs);
 assert(mappings==2 && created->wake_mask[0]==~0U && created->wake_mask[1]==~0U);
 assert(created->mask[0][0]==~0U && created->mask[1][1]==~0U);free(created->in);free(created);
 the_intc=NULL;assert(!x2000_intc_wake_pending());
 assert(states==32768);puts("ACTUAL_CLOCKED_WAKE_BANK_PASS 32768 states; independent masks, both groups, source pending and clock gating");
}
'''
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(out):
 out.mkdir(parents=True,exist_ok=False);cpm=ROOT/'hw/mips/x2000/cpm.c';intc=ROOT/'hw/mips/x2000/intc.c'
 body='\n'.join([function(cpm.read_text(),'x2000_cpm_wake_intc_enabled')]+[function(intc.read_text(),n) for n in ('x2000_intc_wake_pending','x2000_intc_mcu_refresh','intc_update','intc_set','wake_read','wake_write','intc_reset','x2000_intc_create')])
 variants=[('actual',body,True),
 ('missing-reserved-bounds',body.replace('if (g >= 2)', 'if (false)'),False),
 ('permissive-reserved-window',body.replace('s, "x2000.wake-intc", 0x1000','s, "x2000.wake-intc", 0x40'),False),
 ('ignore-clock',body.replace('!(the_cpm->reg[0x28 >> 2] & BIT(26))','true'),False),
 ('wrong-gate',body.replace('BIT(26)','BIT(25)'),False),
 ('cpu0-alias',body.replace('s->wake_mask','s->mask[0]'),False),
 ('merge-groups',body.replace('s->wake_mask[g]','s->wake_mask[0]'),False),
 ('ignore-wake-mask',body.replace('~s->wake_mask[0]','~0U').replace('~s->wake_mask[1]','~0U'),False)]
 r=dict(passed=False,hardware=False,states=32768,inputs={str(p.relative_to(ROOT)):sha(p) for p in (cpm,intc)},tool_sha256=sha(Path(__file__)),cases=[],scope='digital gate and independent wake-bank semantics; no physical clock, retention or power qualification')
 try:
  for name,impl,want in variants:
   if name!='actual' and impl==body:raise ValueError('inactive negative '+name)
   source=out/(name+'.c');source.write_text(PREFIX+impl+'\n'+MAIN);binary=out/name
   built=subprocess.run(['cc','-std=gnu11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-parameter',str(source),'-o',str(binary)],capture_output=True,timeout=30);(out/(name+'.build.log')).write_bytes(built.stdout+built.stderr)
   if built.returncode:
    if name=='missing-reserved-bounds' and not want and b'[-Werror=array-bounds' in built.stderr:
     r['cases'].append(dict(name=name,expected_success=False,phase='compile',build_exit_status=built.returncode,exit_status=None,source_sha256=sha(source),log_sha256=sha(out/(name+'.build.log')),scope='compiler rejects the removed reserved-register bound; no mutant execution claimed'))
     continue
    raise ValueError('compile '+name)
   done=subprocess.run([str(binary)],capture_output=True,timeout=30);log=out/(name+'.log');log.write_bytes(done.stdout+done.stderr)
   r['cases'].append(dict(name=name,expected_success=want,exit_status=done.returncode,source_sha256=sha(source),binary_sha256=sha(binary),log_sha256=sha(log)))
   if (done.returncode==0)!=want:raise ValueError('incorrect outcome '+name)
  if any(sha(ROOT/n)!=d for n,d in r['inputs'].items()):raise ValueError('source changed')
  r['passed']=True
 finally:(out/'result.json').write_text(json.dumps(r,indent=2)+'\n')
 return r
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args();print(json.dumps(run(a.out),indent=2))
