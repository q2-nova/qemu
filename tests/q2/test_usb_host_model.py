#!/usr/bin/env python3
"""Generated actual-Q2 DWC2 host component controls; caller holds QEMU lease.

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
import struct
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
    a=ap.parse_args();binary=a.qemu.resolve();kernel=a.kernel.resolve()
    assert binary.is_relative_to(ROOT/'build')
    out=ROOT/'build/qemu-usb-host'/('model-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
    tag='host-'+out.name;inside=lambda p:'/r/'+str(p.relative_to(ROOT))
    command=['podman','run','--rm','--name',tag,'--network','none','--security-opt','label=disable',
             '-v',str(ROOT)+':/r','-v',str(kernel)+':/fixture/kernel:ro','q2-qemu-build',inside(binary),
             '-M','q2,usb-host-fixture=on,usb=on','-kernel','/fixture/kernel','-accel','qtest',
             '-display','none','-serial','null','-nic','none','-audiodev','none,id=silent',
             '-device','usb-audio,id=fixture-dac,port=1,audiodev=silent',
             '-qtest','unix:'+inside(out/'q.sock')+',server=on,wait=off',
             '-qmp','unix:'+inside(out/'m.sock')+',server=on,wait=off',
             '-chardev','socket,id=q2ctl,path='+inside(out/'c.sock')+',server=on,wait=off']
    receipt=dict(passed=False,hardware=False,cpu_execution=False,host_role_fixture=True,
                 qemu_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                 kernel_sha256=hashlib.sha256(kernel.read_bytes()).hexdigest(),command=command,checks=[])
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
            def delete_dac():
                before=sum(e['event']=='DEVICE_DELETED' for e in events)
                assert 'return' in qmp('device_del',{'id':'fixture-dac'})
                deadline=time.monotonic()+3
                while time.monotonic()<deadline:
                    step();qmp('query-status');time.sleep(.002)
                    if sum(e['event']=='DEVICE_DELETED' for e in events)>before:return
                raise AssertionError('owned USB-audio device was not retired')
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
            def put(addr,data):q(f'write {addr:#x} {len(data)} 0x'+data.hex())
            def get(addr,size):return bytes.fromhex(q(f'read {addr:#x} {size}').removeprefix('0x'))
            def step():q('clock_step 1000000')
            usb=0x13500000;cpm=0x10000000;ddr=0x13010000
            memory=0x12401000;channel=15;reg=usb+0x500+32*channel
            def clocks(enabled):
                write(cpm+0x20,(read(cpm+0x20)&~8) if enabled else read(cpm+0x20)|8)
                write(cpm+0x24,(read(cpm+0x24)|128)&~(1<<23))
                write(cpm+0x3c,read(cpm+0x3c)&~(1<<22))
                write(cpm+0x48,read(cpm+0x48)&~(1<<21))
                write(cpm+0xc4,read(cpm+0xc4)&~(1<<12))
            def transfer(address,length,pid=0,incoming=False,expect=3):
                write(reg+8,0xffffffff);write(reg+12,0x7ff)
                write(reg+16,length|(1<<19)|(pid<<29));write(reg+20,address)
                before=(read(reg+16),read(reg+20))
                write(reg,64|(1<<20)|(incoming<<15)|(1<<31))
                for _ in range(20):
                    step()
                    if read(reg+8)&2:break
                result=read(reg+8)
                assert result&expect==expect,(hex(result),hex(expect))
                return before,result
            assert 'plugged=0' in control('usb') and 'pmic_vbus=0' in control('usb')
            assert read(usb+0x40)==0x4f54300a
            assert ((read(usb+0x48)>>14)&15)+1==16 and read(usb+0x4c)>>16==3576
            assert read(usb+0x14)&1
            clocks(True)
            write(usb+0x440,(1<<12)|(1<<8));step();write(usb+0x440,1<<12);step()
            assert read(usb+0x440)&5==5
            write(usb+8,1);write(usb+0x18,1<<25);write(usb+0x418,1<<15)
            setup=bytes.fromhex('8006000100001200');put(memory,setup)
            transfer(memory,8,3)
            assert read(usb+0x414)&(1<<15) and read(usb+0x14)&(1<<25)
            transfer(memory+128,18,2,True)
            descriptor=get(memory+128,18)
            receipt['device_descriptor_hex']=descriptor.hex()
            receipt['in_registers']={'hctsiz':read(reg+16),'hcdma':read(reg+20),'hcint':read(reg+8)}
            assert descriptor[:2]==b'\x12\x01' and descriptor[7]==64
            transfer(memory,0,2)
            receipt['device_descriptor_hex']=descriptor.hex()
            receipt['checks'].append('actual USB-audio device descriptor via DWC2channel15 with real host/global interrupts')
            write(usb+0x700,0x80000040)
            assert read(usb+0x700)==0
            receipt['checks'].append('channel16 out-of-range access rejected; 16channels total')
            # Clock-stopped requests retain their exact transfer cursor.
            put(memory,setup);clocks(False)
            write(reg+8,0xffffffff);write(reg+16,8|(1<<19)|(3<<29));write(reg+20,memory)
            write(reg,64|(1<<20)|(1<<31))
            for _ in range(10):step()
            assert read(reg+8)==0 and read(reg+20)==memory and read(reg)&(1<<31)
            clocks(True)
            for _ in range(10):step()
            assert read(reg+8)&3==3
            transfer(memory+128,18,2,True);transfer(memory,0,2)
            receipt['checks'].append('clock stop issues no packets/DMA; pending channel resumes exactly once')
            # A disabled channel must not issue its clock-pending transfer later.
            clocks(False);put(memory,setup)
            write(reg+8,0xffffffff);write(reg+16,8|(1<<19)|(3<<29));write(reg+20,memory)
            write(reg,64|(1<<20)|(1<<31))
            write(reg,64|(1<<20)|(1<<31)|(1<<30))
            assert read(reg+8)&2 and not read(reg)&(1<<31)
            write(reg+8,0xffffffff);clocks(True)
            for _ in range(10):step()
            assert not read(reg+8)&1, 'disabled pending channel emitted USB data after clocks returned'
            assert read(reg+20)==memory
            receipt['checks'].append('disable retires clock-pending channel; no packet/cursor advance after ungating')
            # Unavailable DRAM must cause terminal AHBERR without cursor credit.
            put(0x04000000,setup)
            write(ddr+0x20,0);write(ddr+0x28,0);write(ddr+0x10,0x20)
            before,result=transfer(0x04000000,8,3,expect=6)
            assert not result&1 and (read(reg+16),read(reg+20))==before
            assert not read(reg)&(1<<31)
            stats=json.loads(control('ddr'));assert stats['dram_accesses_while_unavailable']>0
            receipt['out_dma_fault_stats']=stats
            write(ddr+0x10,0);write(ddr+0x1008,1);write(ddr+0x1008,0)
            # Rearm successful SETUP, then fail only IN destination DMA.
            put(memory,setup);transfer(memory,8,3)
            write(ddr+0x10,0x20)
            before,result=transfer(0x04000080,18,2,True,expect=6)
            assert not result&1 and (read(reg+16),read(reg+20))==before
            assert not read(reg)&(1<<31)
            receipt['checks'].append('OUT source and IN destination DRAM faults halt/AHBERR with no XFERCOMPL or cursor credit')
            write(ddr+0x10,0);write(ddr+0x1008,1);write(ddr+0x1008,0)
            # Reset also retires a transfer queued while its clock was stopped.
            clocks(False);put(memory,setup)
            write(reg+8,0xffffffff);write(reg+16,8|(1<<19)|(3<<29));write(reg+20,memory)
            write(reg,64|(1<<20)|(1<<31))
            write(cpm+0xc4,read(cpm+0xc4)|(1<<12))
            write(cpm+0xc4,read(cpm+0xc4)&~(1<<12));clocks(True)
            for _ in range(10):step()
            assert read(reg+20)==0 and not read(reg)&(1<<31) and not read(reg+8)&1
            write(usb+0x440,(1<<12)|(1<<8));step();write(usb+0x440,1<<12);step()
            put(memory,setup);transfer(memory,8,3);transfer(memory+128,18,2,True);transfer(memory,0,2)
            receipt['checks'].append('CPM core reset retires pending channel; fresh control transfer succeeds')
            # Detach/replacement on the same port/address must not reuse old work.
            clocks(False);put(memory,setup)
            write(reg+8,0xffffffff);write(reg+16,8|(1<<19)|(3<<29));write(reg+20,memory)
            write(reg,64|(1<<20)|(1<<31))
            delete_dac()
            assert not read(usb+0x440)&1
            assert read(reg+8)&(2|128)==(2|128) and not read(reg+8)&1
            assert not read(reg)&(1<<31) and read(reg+20)==memory
            clocks(True)
            assert 'return' in qmp('device_add',{'driver':'usb-audio','id':'fixture-dac','port':'1','audiodev':'silent'})
            for _ in range(10):step()
            assert read(reg+20)==memory and not read(reg+8)&1
            write(usb+0x440,(1<<12)|(1<<8));step();write(usb+0x440,1<<12);step()
            put(memory,setup);transfer(memory,8,3);transfer(memory+128,18,2,True);transfer(memory,0,2)
            assert 'plugged=0' in control('usb') and 'pmic_vbus=0' in control('usb')
            receipt['checks'].append('hot-unplug retires pending work; same-port/address replacement requires fresh request; PC/VBUS wire stays absent')
            delete_dac() # USB-audio itself is unmigratable; isolate controller guard.
            blocked=qmp('migrate',{'uri':'exec:cat > '+inside(out/'must-not-migrate')})
            assert 'error' in blocked and 'DWC2' in blocked['error']['desc'],blocked
            receipt['checks'].append('experimental16channel/profile migration explicitly rejected')
            receipt['passed']=True
        finally:
            receipt['qmp_events']=locals().get('events',[])
            for sock in sockets:sock.close()
            subprocess.run(['podman','stop','--time','1',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=8)
            proc.wait(timeout=10)
            receipt['owned_container_removed']=subprocess.run(['podman','container','exists',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==1
            (out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n');print(out/'result.json')
if __name__=='__main__':main()
