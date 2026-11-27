#!/usr/bin/env python3
"""Seeded, replayable bounded component DST: real PWM provider + QEMU model.

No guest/kernel scheduling, real DMA engine, analog waveform, optical transfer
or battery is simulated. Ownership/busy faults are injected at named boundaries.
"""
import argparse
import ctypes
import hashlib
import json
from pathlib import Path
import random
import re
import subprocess

ROOT=Path(__file__).resolve().parents[2]


def function(text,name):
    m=re.search(r'^(?:static )?(?:uint64_t|void|double|int) '+re.escape(name)+r'\(',text,re.M)
    start=m.start(); end=text.index('{',m.end())+1; depth=1
    while depth:
        depth+=(text[end]=='{')-(text[end]=='}');end+=1
    return text[start:end]+'\n'


def build(source,baseline,out,model_path=None):
    model=(model_path or ROOT/'hw/mips/x2000/misc.c').read_text()
    current=source.read_text();old=baseline.read_text()
    template=(ROOT/'tests/q2/pwm-dst-shim.c').read_text()
    defs='\n'.join(x for x in current.splitlines() if x.startswith('#define PWM_'))+'\n#define PWM_NCH 16\n'
    model_type=re.search(r'typedef struct \{\n    MemoryRegion mr;\n    uint32_t reg\[0x400 / 4\];.*?\} X2000Pwm;',model,re.S).group(0)
    text=template.replace('/* DEFINITIONS */',defs).replace('/* MODEL TYPE */',model_type)
    text=text.replace('/* MODEL FUNCTIONS */','\n'.join(function(model,n) for n in ['pwm_read','pwm_write','x2000_pwm_duty']))
    actual='\n'.join(function(current,n) for n in ['x2000_pwm_update','x2000_pwm_apply','x2000_pwm_get_state'])
    actual+=function(old,'x2000_pwm_apply').replace('x2000_pwm_apply(', 'baseline_apply(',1)
    text=text.replace('/* PROVIDER FUNCTIONS */',actual)
    (out/'shim.c').write_text(text)
    subprocess.run(['cc','-std=gnu11','-O2','-shared','-fPIC','-Wall','-Wextra','-Werror',
                    '-Wno-unused-parameter',str(out/'shim.c'),'-o',str(out/'shim.so')],check=True)
    lib=ctypes.CDLL(str((out/'shim.so').resolve()))
    lib.dst_reset.argtypes=[ctypes.c_ulong]
    lib.dst_apply.argtypes=[ctypes.c_uint,ctypes.c_uint64,ctypes.c_uint64,*[ctypes.c_int]*4]
    lib.dst_duty.argtypes=[ctypes.c_uint];lib.dst_duty.restype=ctypes.c_double
    lib.dst_state.argtypes=[ctypes.c_uint,ctypes.POINTER(ctypes.c_uint64)]
    lib.dst_wave.argtypes=[ctypes.c_uint];lib.dst_wave.restype=ctypes.c_uint32
    lib.dst_reg.argtypes=[ctypes.c_uint];lib.dst_reg.restype=ctypes.c_uint32
    return lib


def snapshot(lib):
    result=[]
    for c in range(16):
        state=(ctypes.c_uint64*3)();lib.dst_state(c,state)
        result.append({'wave':lib.dst_wave(c),'duty':lib.dst_duty(c),'state':list(state),
                       'enabled':bool(lib.dst_reg(0x18)&(1<<c)),
                       'output':bool(lib.dst_reg(0x300)&(1<<c)),
                       'initial':bool(lib.dst_reg(0x30)&(1<<c)),
                       'idle':bool(lib.dst_reg(0x30)&(1<<(c+16))),
                       'scale':(lib.dst_reg((c//8)*4)>>((c%8)*4))&15,
                       'dma_mode':bool(lib.dst_reg(0x110)&(1<<c)),
                       'dma_loop':bool(lib.dst_reg(0x114)&(1<<c))})
    return result


def replay(lib,trace,baseline=False):
    lib.dst_reset(trace['rate'])
    for index,op in enumerate(trace['operations']):
        before=snapshot(lib)
        c,p,d,on,pol,fault=op
        ret=lib.dst_apply(c,p,d,on,pol,fault,baseline)
        after=snapshot(lib)
        def fail(label):return {'index':index,'property':label,'operation':op,'before':before[c],'after':after[c]}
        # The component contract rejects invalid polarity/periods and cannot
        # acknowledge an injected ownership/busy failure as successful work.
        ticks=p*trace['rate']//1000000000
        duty_ticks=d*trace['rate']//1000000000
        scale=0
        while ticks>65535 and scale<15:
            ticks>>=1;duty_ticks>>=1;scale+=1
        expected=-22 if pol else -110 if fault==1 else 0
        if not expected and on:
            if p>1000000000 or not ticks or ticks>65535:expected=-34
            elif not baseline and duty_ticks>=ticks and ticks<2:expected=-34
            elif fault==2:expected=-110
        if ret!=expected:return fail('status_matches_contract')
        if any(a!=b for n,(a,b) in enumerate(zip(before,after)) if n!=c):return fail('channel_isolation')
        if after[c]['dma_loop']!=before[c]['dma_loop']:return fail('dma_loop_is_preserved')
        if ret:
            if after!=before or lib.dst_writes()!=0:return fail('errors_are_atomic')
            continue
        if fault==1 or (fault==2 and on) or pol:return fail('fault_is_observed')
        high=after[c]['wave']>>16;low=after[c]['wave']&65535
        if not on and (after[c]['enabled'] or after[c]['duty']!=0):return fail('disabled_is_dark')
        if on and d==0 and after[c]['duty']!=0:return fail('zero_is_dark')
        # Only require lit output where high duty is actually representable.
        if on and d>0 and ((d*trace['rate']//1000000000)>>after[c]['scale'])>0:
            if after[c]['duty']<=0:return fail('positive_representable_request_is_lit')
            if low==0:return fail('positive_waveform_has_low_phase')
            if not 0<after[c]['state'][1]<=after[c]['state'][0]:return fail('roundtrip_bounds')
        if on and (high>65535 or low>65535):return fail('phase_width_bounds')
        # Readback/reapplication must settle to the same represented output,
        # even when the requested nanoseconds were rounded to clock counts.
        period,duty,enabled=after[c]['state']
        if lib.dst_apply(c,period,duty,enabled,0,0,baseline)!=0:return fail('roundtrip_is_accepted')
        if snapshot(lib)!=after:return fail('roundtrip_is_stable')
    return None


def minimize(lib,trace):
    # Delta-debug removal followed by single deletion: a replayable 1-minimal
    # operation sequence for the same failure property, not a globally minimum.
    original=replay(lib,trace,True);wanted=original['property'];wanted_op=original['operation']
    ops=trace['operations'][:];chunk=max(1,len(ops)//2)
    while chunk:
        at=0
        while at<len(ops):
            trial=ops[:at]+ops[at+chunk:]
            failure=replay(lib,{**trace,'operations':trial},True)
            if failure and failure['property']==wanted and failure['operation']==wanted_op:ops=trial
            else:at+=chunk
        chunk//=2
    result={**trace,'operations':ops};result['failure']=replay(lib,result,True)
    return result


def generate(seed,count):
    rng=random.Random(seed);rate=rng.choice([50000000,93750000,1000000000])
    # Edge-transition coverage is guaranteed before randomized stateful mixing.
    ops=[[0,100000,50000,1,0,0],[0,100000,100000,1,0,0],
         [0,100000,100000,0,0,0],[0,100000,100000,1,0,0],
         [1,500,499,1,0,0],[0,100000,0,1,0,0]]
    for _ in range(count):
        c=rng.randrange(16)
        p=rng.choice([1,10,11,22,500,100000,65535,65536,1000000000,1000000001])
        d=rng.choice([0,1,max(0,p-1),p,p//2,rng.randrange(p+1)])
        ops.append([c,p,d,int(rng.random()>.12),int(rng.random()<.02),rng.choices([0,1,2],[90,5,5])[0]])
    return {'seed':seed,'rate':rate,'operations':ops}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,required=True);ap.add_argument('--baseline',type=Path,required=True)
    ap.add_argument('--seed',type=int,action='append');ap.add_argument('--steps',type=int,default=1000)
    ap.add_argument('--before-model',type=Path,help='optional original model source for calibration negative control');ap.add_argument('--replay',type=Path);ap.add_argument('--out',type=Path,default=ROOT/'build/perf/pwm-dst')
    args=ap.parse_args();out=args.out.resolve();out.mkdir(parents=True,exist_ok=True)
    lib=build(args.source,args.baseline,out)
    paths=[args.source,args.baseline,ROOT/'hw/mips/x2000/misc.c',ROOT/'tests/q2/pwm-dst-shim.c',Path(__file__)]
    summary={'scope':'bounded provider/model component DST; hardware final step required',
             'initial_state':'all output disabled; quiescent DMA mode=0xa5a5 and loop=0x5a5a',
             'hashes':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},'runs':[],
             'operation_fields':['channel','period_ns','duty_ns','enabled','polarity','fault'],
             'faults':{'0':'none','1':'DMA ownership timeout before any write','2':'BUSY timeout at poll; disabled output bypasses poll'}}
    if args.before_model:
        before_out=out/'before-model';before_out.mkdir(exist_ok=True)
        previous=build(args.source,args.baseline,before_out,args.before_model)
        values=[]
        for candidate in [previous,lib]:
            candidate.dst_reset(93750000)
            assert candidate.dst_apply(0,100000,100000,1,0,0,1)==0
            values.append(candidate.dst_duty(0))
        assert values==[1.0,0.0],values
        summary['model_negative_control']={'before_modeled_duty':values[0],'after_modeled_duty':values[1],
                                           'before_source_sha256':hashlib.sha256(args.before_model.read_bytes()).hexdigest(),
                                           'limit':'provider prediction low=0; physical V017 snapshot was high=0 instead, mismatch unresolved'}
    traces=[json.loads(args.replay.read_text())] if args.replay else [generate(s,args.steps) for s in args.seed or [1,57,9375,20261103,0x2000]]
    for trace in traces:
        name=f'seed-{trace["seed"]}'
        (out/(name+'.json')).write_text(json.dumps(trace,indent=2)+'\n')
        failure=replay(lib,trace)
        if failure:raise AssertionError({'seed':trace['seed'],'failure':failure})
        baseline=replay(lib,trace,True)
        assert baseline, 'negative control must reproduce the reported endpoint defect'
        small=minimize(lib,trace)
        (out/(name+'-minimized.json')).write_text(json.dumps(small,indent=2)+'\n')
        assert replay(lib,small) is None
        summary['runs'].append({'seed':trace['seed'],'rate':trace['rate'],'operations':len(trace['operations']),
                                'coverage':{'channels':sorted({op[0] for op in trace['operations']}),
                                            'dma_faults':sum(op[5]==1 for op in trace['operations']),
                                            'busy_faults':sum(op[5]==2 for op in trace['operations']),
                                            'off_requests':sum(not op[3] for op in trace['operations']),
                                            'zero_duties':sum(op[2]==0 for op in trace['operations']),
                                            'full_requests':sum(op[2]==op[1] for op in trace['operations']),
                                            'nearfull_requests':sum(op[2]==op[1]-1 for op in trace['operations'])},
                                'fixed':'pass','baseline_failure':baseline,'minimized_operations':len(small['operations'])})
    summary['passed']=True;(out/'result.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({'passed':True,'runs':len(traces),'operations':sum(len(t['operations']) for t in traces),
                      'baseline_minimized_operations':[x['minimized_operations'] for x in summary['runs']]},indent=2))


if __name__=='__main__':main()
