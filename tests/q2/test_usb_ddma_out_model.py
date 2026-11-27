#!/usr/bin/env python3
"""Actual peripheral DDMA RNDIS OUT boundary controls, generated endpoint stub.

Caller holds emulator lease. No CPU/Linux or board/electrical claim. A generated
USB gadget stub answers normal control requests; a real QEMU socket network
backend then supplies one synthetic Ethernet frame to the actual host_bulk path.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import socket
import struct
import subprocess
import time
import uuid
ROOT=Path(__file__).resolve().parents[2]

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--qemu',required=True,type=Path);ap.add_argument('--kernel',required=True,type=Path)
    ap.add_argument('--case',choices=['cross','overflow'],required=True)
    a=ap.parse_args();binary=a.qemu.resolve();kernel=a.kernel.resolve()
    assert binary.is_relative_to(ROOT/'build')
    out=ROOT/'build/qemu-usb-ddma'/('out-'+a.case+'-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
    tag='ddma-'+out.name;inside=lambda p:'/r/'+str(p.relative_to(ROOT))
    listener=socket.socket();listener.bind(('127.0.0.1',0));listener.listen(1);listener.settimeout(5)
    port=listener.getsockname()[1]
    command=['podman','run','--rm','--name',tag,'--network','host','--security-opt','label=disable',
             '-v',str(ROOT)+':/r','-v',str(kernel)+':/fixture/kernel:ro','q2-qemu-build',inside(binary),
             '-M','q2','-kernel','/fixture/kernel','-accel','qtest','-display','none','-serial','null',
             '-nic',f'socket,connect=127.0.0.1:{port}',
             '-qtest','unix:'+inside(out/'q.sock')+',server=on,wait=off',
             '-chardev','socket,id=q2ctl,path='+inside(out/'c.sock')+',server=on,wait=off']
    receipt=dict(passed=False,hardware=False,cpu_execution=False,generated_gadget_stub=True,
                 case=a.case,qemu_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),command=command)
    os.chdir(ROOT);sockets=[listener]
    with (out/'qemu.log').open('wb') as log:
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        try:
            def connect(name):
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    if proc.poll() is not None:raise RuntimeError('owned model did not start')
                    sock=socket.socket(socket.AF_UNIX);sock.settimeout(3)
                    try:sock.connect(str((out/name).relative_to(ROOT)));sockets.append(sock);return sock.makefile('rwb',buffering=0)
                    except (FileNotFoundError,ConnectionRefusedError):sock.close();time.sleep(.02)
                raise TimeoutError('owned model socket')
            qt=connect('q.sock');ctl=connect('c.sock');wire,_=listener.accept();sockets.append(wire)
            def q(command):
                qt.write((command+'\n').encode());reply=qt.readline().decode().strip()
                assert reply.startswith('OK'),(command,reply)
                return reply[2:].strip()
            def control(command):
                ctl.write((command+'\n').encode());reply=ctl.readline().decode().strip();assert reply.startswith('ok '),reply
                return reply[3:]
            def write(addr,value):q(f'writel {addr:#x} {value:#x}')
            def read(addr):return int(q(f'readl {addr:#x}'),0)
            def put(addr,data):q(f'write {addr:#x} {len(data)} 0x'+data.hex())
            def get(addr,size):return bytes.fromhex(q(f'read {addr:#x} {size}').removeprefix('0x'))
            def step():q('clock_step 1000000')
            usb=0x13500000;cpm=0x10000000;desc=0x12401000;buffer=0x12402000
            def ep(incoming,n,offset):return usb+(0x900 if incoming else 0xb00)+n*32+offset
            def wait(incoming,n,mask):
                for _ in range(100):
                    step()
                    if read(ep(incoming,n,8))&mask:return
                    time.sleep(.001)
                raise AssertionError(('endpoint timeout',incoming,n,control('usb')))
            def prime(incoming,size,data=None):
                address=desc+(32 if incoming else 0);target=buffer+(4096 if incoming else 0)
                if data is not None:put(target,data)
                put(address,struct.pack('<II',(1<<27)|(1<<25)|size,target))
                write(ep(incoming,0,8),0xffffffff);write(ep(incoming,0,20),address)
                write(ep(incoming,0,0),(1<<31)|(1<<26))
            write(cpm+0x20,read(cpm+0x20)&~8);write(cpm+0x24,(read(cpm+0x24)|128)&~(1<<23))
            write(cpm+0x3c,read(cpm+0x3c)&~(1<<22));write(cpm+0x48,read(cpm+0x48)&~(1<<21))
            write(cpm+0xc4,read(cpm+0xc4)&~(1<<12))
            write(usb+0x800,1<<23);write(usb+0x804,0);write(usb+8,1)
            config=bytes.fromhex('09022000010100803209040000020a0000000705810200020007050102000200')
            device=bytes.fromhex('120100020000004034127856000101020301')
            mac=bytes.fromhex('025132000002')
            for index in range(11):
                prime(False,64);wait(False,0,8)
                setup=get(buffer,8);kind,request,value,interface,length=struct.unpack('<BBHHH',setup)
                if kind&128:
                    if request==6:response=(device if value>>8==1 else config)[:length]
                    elif index==8:response=struct.pack('<6I',0x80000004,30,2,0,6,16)+mac
                    elif index==6:response=struct.pack('<13I',0x80000002,52,1,0,1,0,1,0x4000,0,0,0,0,0)
                    else:response=struct.pack('<4I',0x80000005,16,3,0)
                    prime(True,len(response),response);wait(True,0,1)
                    prime(False,0);wait(False,0,1)
                else:
                    if length:prime(False,64);wait(False,0,1)
                    prime(True,0);wait(True,0,1)
            for _ in range(30):
                step()
                if 'rndis=1' in control('usb'):break
            assert 'rndis=1' in control('usb')
            # The actual socket backend supplies a 64-byte Ethernet frame.
            frame=mac+bytes.fromhex('02513200000188b5')+bytes(range(50))
            assert len(frame)==64
            expected=struct.pack('<11I',1,108,36,64,0,0,0,0,0,0,0)+frame
            bulkdesc=desc+256;bulkbuf=buffer+8192;secondbuf=buffer+12288
            first=16|((1<<27)|(1<<25) if a.case=='overflow' else 0)
            put(bulkdesc,struct.pack('<II',first,bulkbuf))
            put(bulkdesc+8,struct.pack('<II',(1<<27)|(1<<25)|128,secondbuf))
            put(bulkbuf,b'\xa5'*128);put(secondbuf,b'\xa5'*128)
            write(ep(False,1,8),0xffffffff);write(ep(False,1,20),bulkdesc)
            write(ep(False,1,0),512|(2<<18)|(1<<31)|(1<<26))
            wire.sendall(struct.pack('!I',len(frame))+frame);wait(False,1,5)
            text=control('usb');irq=read(ep(False,1,8))
            receipt.update(usb_stats=text,ep_interrupt=irq,first_descriptor_status=read(bulkdesc),
                           second_descriptor_status=read(bulkdesc+8),first_buffer_hex=get(bulkbuf,32).hex(),
                           second_buffer_hex=get(secondbuf,128).hex(),expected_packet_hex=expected.hex())
            frames=int(re.search(r'frames_to_guest=(\d+)',text).group(1))
            if a.case=='overflow':
                assert irq&4 and not irq&1 and frames==0,'undersized Last descriptor credited a complete RNDIS packet'
                assert read(bulkdesc)&(3<<28)==3<<28
                assert get(bulkbuf,16)==expected[:16] and get(bulkbuf+16,16)==b'\xa5'*16
            else:
                assert irq&1 and not irq&4 and frames==1
                assert get(bulkbuf,16)+get(secondbuf,92)==expected,'descriptor fragment was mistaken for a short host packet'
                assert read(bulkdesc+8)&65535==36
            receipt['passed']=True
        finally:
            for sock in sockets:sock.close()
            subprocess.run(['podman','stop','--time','1',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=8)
            proc.wait(timeout=10)
            receipt['owned_container_removed']=subprocess.run(['podman','container','exists',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==1
            (out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n');print(out/'result.json')
if __name__=='__main__':main()
