#!/usr/bin/env python3
"""Default8-channel DWC2 behavior/v1 VMState controls; caller holds QEMU lease.

The explicit legacy component fixture leaves upstream identity, channel count
and clock defaults intact. This checks DWC2 state only, not full Q2 migration
fidelity (custom board models are outside this test's scope).
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import signal
import socket
import subprocess
import time
import uuid
ROOT=Path(__file__).resolve().parents[2]

def definition(text,marker):
    start=text.index(marker);brace=text.index('{',start);depth=1;end=brace+1
    while depth:
        depth+=(text[end]=='{')-(text[end]=='}');end+=1
    return text[start:end+1]

def main():
    def interrupted(signum, frame):
        raise TimeoutError('bounded generated controller fixture interrupted')
    signal.signal(signal.SIGTERM, interrupted)
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--qemu',type=Path,required=True);ap.add_argument('--kernel',type=Path,required=True)
    ap.add_argument('--upstream-source',type=Path,required=True)
    a=ap.parse_args();binary=a.qemu.resolve();kernel=a.kernel.resolve();upstream=a.upstream_source.resolve()
    assert binary.is_relative_to(ROOT/'build') and upstream.is_relative_to(ROOT/'build')
    out=ROOT/'build/qemu-usb-host'/('legacy-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
    os.chdir(ROOT);inside=lambda p:'/r/'+str(p.relative_to(ROOT));owned=[]
    receipt=dict(passed=False,hardware=False,cpu_execution=False,legacy_default_profile=True,
                 qemu_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),checks=[])
    try:
        old=subprocess.check_output(['git','show','HEAD:hw/usb/hcd-dwc2.c'],cwd=upstream,text=True)
        new=(upstream/'hw/usb/hcd-dwc2.c').read_text()
        for name in ['static const VMStateDescription vmstate_dwc2_state_packet =',
                     'const VMStateDescription vmstate_dwc2_state =']:
            assert definition(old,name)==definition(new,name),'v1 VMState descriptor changed'
        header=(upstream/'hw/usb/hcd-dwc2.h').read_text()
        assert re.search(r'#define DWC2_NB_CHAN\s+8\b',header)
        assert re.search(r'#define DWC2_MAX_XFER_SIZE\s+65536\b',header)
        assert '#define DWC2_HREG1_SIZE     (0x20 * DWC2_NB_CHAN)' in header
        receipt['checks'].append('v1 field descriptors/counts exactly match pinned upstream; legacy array views remain8')
        class Guest:
            def __init__(self,name,audio=True,incoming=False):
                self.out=out/name;self.out.mkdir();self.tag='dwc2-'+out.name+'-'+name;self.sockets=[];self.events=[]
                self.log=(self.out/'qemu.log').open('wb');owned.append(self)
                cmd=['podman','run','--rm','--name',self.tag,'--network','none','--security-opt','label=disable',
                     '-v',str(ROOT)+':/r','-v',str(kernel)+':/fixture/kernel:ro','q2-qemu-build',inside(binary),
                     '-M','q2,usb-host-fixture=on,usb-host-legacy-fixture=on,usb=on','-kernel','/fixture/kernel',
                     '-accel','qtest','-display','none','-serial','null','-nic','none',
                     '-qtest','unix:'+inside(self.out/'q.sock')+',server=on,wait=off',
                     '-qmp','unix:'+inside(self.out/'m.sock')+',server=on,wait=off']
                if audio:cmd+=['-audiodev','none,id=silent','-device','usb-audio,id=legacy-dac,port=1,audiodev=silent']
                if incoming:cmd+=['-incoming','defer']
                self.command=cmd;self.proc=subprocess.Popen(cmd,stdout=self.log,stderr=subprocess.STDOUT)
                self.qt=self.connect('q.sock');self.monitor=self.connect('m.sock')
                assert 'QMP' in json.loads(self.monitor.readline())
                assert 'return' in self.qmp('qmp_capabilities')
            def connect(self,name):
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    if self.proc.poll() is not None:raise RuntimeError('owned legacy guest did not start')
                    s=socket.socket(socket.AF_UNIX);s.settimeout(5)
                    try:s.connect(str((self.out/name).relative_to(ROOT)));self.sockets.append(s);return s.makefile('rwb',buffering=0)
                    except (FileNotFoundError,ConnectionRefusedError):s.close();time.sleep(.02)
                raise TimeoutError('owned legacy socket')
            def qmp(self,name,arguments=None):
                cmd={'execute':name}
                if arguments is not None:cmd['arguments']=arguments
                self.monitor.write((json.dumps(cmd)+'\n').encode())
                while True:
                    reply=json.loads(self.monitor.readline())
                    if 'event' in reply:self.events.append(reply);continue
                    return reply
            def q(self,command):
                self.qt.write((command+'\n').encode());reply=self.qt.readline().decode().strip()
                assert reply.startswith('OK'),(command,reply)
                return reply[2:].strip()
            def write(self,addr,value):self.q(f'writel {addr:#x} {value:#x}')
            def read(self,addr):return int(self.q(f'readl {addr:#x}'),0)
            def put(self,addr,data):self.q(f'write {addr:#x} {len(data)} 0x'+data.hex())
            def get(self,addr,size):return bytes.fromhex(self.q(f'read {addr:#x} {size}').removeprefix('0x'))
            def step(self):self.q('clock_step 1000000')
        source=Guest('source');usb=0x13500000;memory=0x12401000;reg=usb+0x500+32*7
        assert source.read(usb+0x40)==0x4f54294a
        assert ((source.read(usb+0x48)>>14)&15)+1==8
        # No CPM enable: this is the unchanged upstream unclocked default.
        source.write(usb+0x440,(1<<12)|(1<<8));source.step();source.write(usb+0x440,1<<12);source.step()
        def transfer(address,length,pid,incoming=False):
            source.write(reg+8,0xffffffff);source.write(reg+12,0x7ff)
            source.write(reg+16,length|(1<<19)|(pid<<29));source.write(reg+20,address)
            source.write(reg,64|(1<<20)|(incoming<<15)|(1<<31))
            for _ in range(20):
                source.step()
                if source.read(reg+8)&2:break
            assert source.read(reg+8)&3==3
        source.put(memory,bytes.fromhex('8006000100001200'))
        transfer(memory,8,3);transfer(memory+128,18,2,True)
        descriptor=source.get(memory+128,18);assert descriptor[:2]==b'\x12\x01' and descriptor[7]==64
        transfer(memory,0,2);source.write(usb+0x600,0x80000040);assert source.read(usb+0x600)==0
        receipt['checks'].append('upstream identity/default8: actual USB-audio control succeeds onchannel7 without board clock hookup; channel8 rejected')
        assert 'return' in source.qmp('device_del',{'id':'legacy-dac'})
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            source.step();source.qmp('query-status')
            if any(e['event']=='DEVICE_DELETED' for e in source.events):break
            time.sleep(.002)
        assert any(e['event']=='DEVICE_DELETED' for e in source.events)
        for channel in range(8):
            base=usb+0x500+32*channel
            source.write(base+16,(channel+1)<<19|channel*17)
            source.write(base+20,memory+256+64*channel)
            source.write(base+12,0x7ff)
        pattern=bytes((i*37)%256 for i in range(128));source.put(memory+2048,pattern)
        snapshot=[source.read(usb+0x500+32*channel+offset) for channel in range(8) for offset in [0,8,12,16,20,28]]
        state=out/'legacy.migration';assert not state.exists()
        reply=source.qmp('migrate',{'uri':'exec:cat > '+shlex.quote(inside(state))});assert 'return' in reply,reply
        deadline=time.monotonic()+15;status={}
        while time.monotonic()<deadline:
            status=source.qmp('query-migrate')['return']
            if status.get('status') in ['completed','failed','cancelled']:break
            time.sleep(.02)
        assert status.get('status')=='completed',status
        assert state.stat().st_size>0
        target=Guest('target',audio=False,incoming=True)
        reply=target.qmp('migrate-incoming',{'uri':'exec:cat '+shlex.quote(inside(state))});assert 'return' in reply,reply
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            status=target.qmp('query-status')['return']
            if status.get('status') not in ['inmigrate','prelaunch']:break
            time.sleep(.02)
        restored=[target.read(usb+0x500+32*channel+offset) for channel in range(8) for offset in [0,8,12,16,20,28]]
        assert restored==snapshot,(restored,snapshot)
        assert target.get(memory+2048,128)==pattern
        receipt['checks'].append('actual default8 migration stream roundtrips all8channel register states and generated RAM into a fresh instance')
        receipt['migration_sha256']=hashlib.sha256(state.read_bytes()).hexdigest();receipt['migration_bytes']=state.stat().st_size
        receipt['passed']=True
    finally:
        receipt['guests']=[]
        for guest in owned:
            for sock in guest.sockets:sock.close()
            subprocess.run(['podman','stop','--time','1',guest.tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=8)
            if hasattr(guest,'proc'):guest.proc.wait(timeout=10)
            guest.log.close()
            removed=subprocess.run(['podman','container','exists',guest.tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==1
            receipt['guests'].append(dict(command=getattr(guest,'command',[]),owned_container_removed=removed,events=guest.events))
        (out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n');print(out/'result.json')
if __name__=='__main__':main()
