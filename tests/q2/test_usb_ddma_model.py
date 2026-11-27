#!/usr/bin/env python3
"""Actual paused Q2 model DDMA/control/DRAM guards; caller holds emulator lease.

Generated RAM only, no owner data. This is device-controller digital proof,
not a Linux gadget integration, host audio, board supply or physical PM claim.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import time
import uuid
ROOT=Path(__file__).resolve().parents[2]

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--qemu',required=True,type=Path)
    ap.add_argument('--kernel',required=True,type=Path)
    a=ap.parse_args(); binary=a.qemu.resolve(); kernel=a.kernel.resolve()
    assert binary.is_relative_to(ROOT/'build')
    out=ROOT/'build/qemu-usb-ddma'/('model-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
    tag='ddma-'+out.name
    inside=lambda p:'/r/'+str(p.relative_to(ROOT))
    cmd=['podman','run','--rm','--name',tag,'--network','none','--security-opt','label=disable',
         '-v',str(ROOT)+':/r','-v',str(kernel)+':/fixture/kernel:ro','q2-qemu-build',inside(binary),
         '-M','q2','-kernel','/fixture/kernel','-accel','qtest','-display','none','-serial','null',
         '-nic','none','-qtest','unix:'+inside(out/'q.sock')+',server=on,wait=off',
         '-chardev','socket,id=q2ctl,path='+inside(out/'c.sock')+',server=on,wait=off']
    receipt=dict(passed=False,hardware=False,cpu_execution=False,qemu_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                 kernel_sha256=hashlib.sha256(kernel.read_bytes()).hexdigest(),command=cmd,checks=[])
    os.chdir(ROOT);sockets=[]
    with (out/'qemu.log').open('wb') as log:
        proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
        try:
            def connect(name):
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    sock=socket.socket(socket.AF_UNIX);sock.settimeout(3)
                    try:sock.connect(str((out/name).relative_to(ROOT)));sockets.append(sock);return sock.makefile('rwb',buffering=0)
                    except (FileNotFoundError,ConnectionRefusedError):sock.close();time.sleep(.03)
                raise TimeoutError('owned model socket')
            qt=connect('q.sock');ctl=connect('c.sock')
            def q(command):
                qt.write((command+'\n').encode());reply=qt.readline().decode().strip()
                assert reply.startswith('OK'),(command,reply)
                return reply[2:].strip()
            def control(command):
                ctl.write((command+'\n').encode());reply=ctl.readline().decode().strip()
                assert reply.startswith('ok ' ) or reply=='ok',reply
                return reply[3:]
            def write(addr,value):q(f'writel {addr:#x} {value:#x}')
            def read(addr):return int(q(f'readl {addr:#x}'),0)
            def put(addr,data):q(f'write {addr:#x} {len(data)} 0x'+data.hex())
            def get(addr,size):return bytes.fromhex(q(f'read {addr:#x} {size}').removeprefix('0x'))
            def step():q('clock_step 1000000')
            usb=0x13500000;cpm=0x10000000;ddr=0x13010000
            desc=0x12401000;buffer=0x12402000
            def reset():
                write(cpm+0xc4,read(cpm+0xc4)|(1<<12))
                write(cpm+0xc4,read(cpm+0xc4)&~(1<<12))
                write(cpm+0x20,read(cpm+0x20)&~8)
                write(cpm+0x24,(read(cpm+0x24)|128)&~(1<<23))
                write(cpm+0x3c,read(cpm+0x3c)&~(1<<22))
                write(cpm+0x48,read(cpm+0x48)&~(1<<21))
                write(usb+0x800,1<<23);write(usb+0x804,0)
                write(usb+0x008,1);write(usb+0x814,15);write(usb+0x81c,1<<16)
                control('usb in')
            def prime(status=64|(1<<27)|(1<<25),target=buffer,address=desc):
                put(address,struct.pack('<II',status,target))
                write(usb+0xb14,address);write(usb+0xb00,(1<<31))
            def until_interrupt(mask):
                for _ in range(60):
                    step()
                    if read(usb+0xb08)&mask:return
                raise AssertionError(('endpoint timeout',control('usb')))
            # Decode observed fields; raw unobserved bits remain synthetic.
            assert read(usb+0x40)==0x4f54300a
            hw2=read(usb+0x48);hw3=read(usb+0x4c);hw4=read(usb+0x50)
            assert 1+((hw2>>14)&15)==16 and ((hw2>>10)&15)==8
            assert hw3>>16==3576 and hw4&(1<<30)
            receipt['checks'].append('actual registers: core3.00a/16channels/8deviceEP/depth3576/DDMA')
            reset();prime(status=(3<<30)|(1<<27)|64)
            for _ in range(40):step()
            assert read(usb+0xb08)==0 and read(desc)>>30==3
            prime();until_interrupt(8)
            assert read(desc)>>30==2 and read(desc)&65535==56 and read(desc)&(1<<24)
            assert get(buffer,8)==bytes.fromhex('8006000100001200')
            receipt['checks'].append('host-owned descriptor waits; real SETUP writes exact8bytes/residual56/SR/SETUPirq')
            # Supply GET_DESCRIPTOR IN and status OUT through actual endpoints.
            data=bytes.fromhex('120100020000004034127856000101020301')
            put(buffer+128,data);put(desc+16,struct.pack('<II',(1<<27)|(1<<25)|18,buffer+128))
            write(usb+0x914,desc+16);write(usb+0x900,(1<<31)|(1<<26))
            for _ in range(3):step()
            assert read(desc+16)>>30==2 and read(desc+16)&65535==0
            write(usb+0xb08,15);prime(status=(1<<27)|(1<<25));until_interrupt(1)
            receipt['checks'].append('real control IN then zero-length OUT complete descriptors and endpoints')
            reset();prime();write(cpm+0x20,read(cpm+0x20)|8)
            for _ in range(40):step()
            assert read(desc)>>30==0 and read(usb+0xb08)==0
            write(cpm+0x20,read(cpm+0x20)&~8);until_interrupt(8)
            receipt['checks'].append('clock stop prevents descriptor or buffer DMA; ungating completes pending SETUP')
            # Guard ordinary DMA to DRAM without direct pointers or fake success.
            reset();prime(target=0x04000000)
            write(ddr+0x20,0);write(ddr+0x28,0);write(ddr+0x10,0x20)
            until_interrupt(4)
            assert not read(usb+0xb08)&(1|8)
            assert read(desc)>>30==1
            stats=json.loads(control('ddr'))
            assert stats['dram_accesses_while_unavailable']>0
            receipt['guard_stats']=stats
            receipt['checks'].append('OUT buffer DMA to unavailableDRAM yields AHBERR, no success, descriptor remains owned')
            receipt['passed']=True
        finally:
            for sock in sockets:sock.close()
            subprocess.run(['podman','stop','--time','1',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=8)
            proc.wait(timeout=10)
            receipt['owned_container_removed']=subprocess.run(['podman','container','exists',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==1
            (out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n')
            print(out/'result.json')
if __name__=='__main__':main()
