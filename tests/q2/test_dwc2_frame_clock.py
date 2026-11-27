#!/usr/bin/env python3
"""Actual DWC2 frame/microframe clock controls; caller holds QEMU lease.

This selects an explicit digital host fixture. It is not board role, VBUS,
analog/current, Linux USB-audio or audible playback qualification.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import socket
import signal
import subprocess
import time
import uuid
ROOT=Path(__file__).resolve().parents[2]

def main():
    def interrupted(signum, frame):
        raise TimeoutError('bounded generated controller fixture interrupted')
    signal.signal(signal.SIGTERM, interrupted)
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--qemu',required=True,type=Path)
    ap.add_argument('--kernel',required=True,type=Path)
    ap.add_argument('--speed',choices=['full','high'],default='full')
    ap.add_argument('--legacy',action='store_true')
    a=ap.parse_args();binary=a.qemu.resolve();kernel=a.kernel.resolve()
    assert binary.is_relative_to(ROOT/'build')
    out=ROOT/'build/qemu-usb-host'/('clock-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
    tag='host-'+out.name;inside=lambda p:'/r/'+str(p.relative_to(ROOT))
    period=1000000 if a.speed=='full' else 125000
    device=['-audiodev','none,id=silent','-device','usb-audio,id=fixture-dac,port=1,audiodev=silent']
    if a.speed=='high':
        (out/'disk.raw').write_bytes(bytes(1048576))
        device=['-drive','if=none,id=generated-disk,file='+inside(out/'disk.raw')+',format=raw',
                '-device','usb-storage,id=fixture-dac,port=1,drive=generated-disk']
    machine='q2,usb-host-fixture=on,usb=on'+(',usb-host-legacy-fixture=on' if a.legacy else '')
    command=['podman','run','--rm','--name',tag,'--network','none','--security-opt','label=disable',
             '-v',str(ROOT)+':/r','-v',str(kernel)+':/fixture/kernel:ro','q2-qemu-build',inside(binary),
             '-M',machine,'-kernel','/fixture/kernel','-accel','qtest',
             '-display','none','-serial','null','-nic','none',*device,
             '-qtest','unix:'+inside(out/'q.sock')+',server=on,wait=off',
             '-qmp','unix:'+inside(out/'m.sock')+',server=on,wait=off',
             '-chardev','socket,id=q2ctl,path='+inside(out/'c.sock')+',server=on,wait=off']
    receipt=dict(passed=False,hardware=False,cpu_execution=False,host_role_fixture=True,
                 qemu_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                 kernel_sha256=hashlib.sha256(kernel.read_bytes()).hexdigest(),
                 runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),speed=a.speed,legacy=a.legacy,command=command,checks=[])
    os.chdir(ROOT);sockets=[]
    with (out/'qemu.log').open('wb') as log:
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        try:
            def connect(name):
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    if proc.poll() is not None:raise RuntimeError('owned model did not start; see qemu.log')
                    sock=socket.socket(socket.AF_UNIX);sock.settimeout(3)
                    try:sock.connect(str((out/name).relative_to(ROOT)));sockets.append(sock);return sock.makefile('rwb',buffering=0)
                    except (FileNotFoundError,ConnectionRefusedError):sock.close();time.sleep(.03)
                raise TimeoutError('owned model socket')
            qt=connect('q.sock');ctl=connect('c.sock');monitor=connect('m.sock')
            assert 'QMP' in json.loads(monitor.readline())
            events=[]
            def qmp(name,arguments=None):
                command={'execute':name}
                if arguments is not None:command['arguments']=arguments
                monitor.write((json.dumps(command)+'\n').encode())
                while True:
                    reply=json.loads(monitor.readline())
                    if 'event' in reply:events.append(reply);continue
                    return reply
            assert 'return' in qmp('qmp_capabilities')
            def q(command):
                qt.write((command+'\n').encode());reply=qt.readline().decode().strip()
                assert reply.startswith('OK'),(command,reply)
                return reply[2:].strip()
            def control(command):
                ctl.write((command+'\n').encode());reply=ctl.readline().decode().strip()
                assert reply.startswith('ok ') or reply=='ok',reply
                return reply[3:]
            def write(addr,value):q(f'writel {addr:#x} {value:#x}')
            def read(addr):return int(q(f'readl {addr:#x}'),0)
            def step():q(f'clock_step {period}')
            usb=0x13500000;cpm=0x10000000
            def clocks(enabled):
                write(cpm+0x20,(read(cpm+0x20)&~8) if enabled else read(cpm+0x20)|8)
                write(cpm+0x24,(read(cpm+0x24)|128)&~(1<<23))
                write(cpm+0x3c,read(cpm+0x3c)&~(1<<22))
                write(cpm+0x48,read(cpm+0x48)&~(1<<21))
                write(cpm+0xc4,read(cpm+0xc4)&~(1<<12))
            assert 'plugged=0' in control('usb') and 'pmic_vbus=0' in control('usb')
            assert read(usb+0x40)==(0x4f54294a if a.legacy else 0x4f54300a)
            assert ((read(usb+0x48)>>14)&15)+1==(8 if a.legacy else 16)
            assert read(usb+0x14)&1
            clocks(True)
            write(usb+0x440,(1<<12)|(1<<8));step();write(usb+0x440,1<<12);step()
            assert read(usb+0x440)&5==5
            assert (read(usb+0x440)>>17)&3==(1 if a.speed=='full' else 0)
            samples=[]
            previous=read(usb+0x408)&0x3fff
            for tick in range(8):
                step()
                current=read(usb+0x408)&0x3fff
                delta=(current-previous)&0x3fff
                samples.append(dict(tick=tick,previous=previous,current=current,delta=delta))
                previous=current
            receipt['frame_samples']=samples
            assert all(s['delta']==1 for s in samples), ('HFNUM must advance once per USB frame/microframe',samples)
            receipt['checks'].append('HFNUM advances exactly once per speed-specific virtual USB frame/microframe')
            for elapsed,expected in [(period*15//2,7),(period//2,1),(period*16384,0),(period,1)]:
                before=read(usb+0x408)&0x3fff
                q(f'clock_step {elapsed}')
                after=read(usb+0x408)&0x3fff
                delta=(after-before)&0x3fff
                receipt.setdefault('elapsed_controls',[]).append(dict(ns=elapsed,expected=expected,actual=delta))
                assert delta==expected, (elapsed,expected,delta)
            receipt['checks'].append('fractional frames retain phase; delayed callback catches up once; 14-bit HFNUM wraps')
            for hfir in [6000,11999,48000]:
                write(usb+0x404,hfir)
                before=read(usb+0x408)&0x3fff
                step()
                assert ((read(usb+0x408)&0x3fff)-before)&0x3fff==1
            receipt['checks'].append('HFIR PHY-cycle field never divides nanoseconds for frame count')
            if not a.legacy:
                clocks(False)
                before=read(usb+0x408)&0x3fff
                q('clock_step 100000000')
                assert read(usb+0x408)&0x3fff==before
                clocks(True)
                step()
                assert ((read(usb+0x408)&0x3fff)-before)&0x3fff==1
                receipt['checks'].append('clock gate freezes counter; ungate restarts USB phase without counting stopped time')

            receipt['passed']=True
        finally:
            receipt['qmp_events']=locals().get('events',[])
            for sock in sockets:sock.close()
            subprocess.run(['podman','stop','--time','1',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=8)
            proc.wait(timeout=10)
            receipt['owned_container_removed']=subprocess.run(['podman','container','exists',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==1
            (out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n');print(out/'result.json')
if __name__=='__main__':main()
