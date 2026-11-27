#!/usr/bin/env python3
"""Actual DWC2 async ownership/clock/reset/unplug fault controls.

Explicit generated USB device holds packets on a virtual timer; this tests the
controller with genuine USB_RET_ASYNC/cancel/completion, not physical audio.
Caller holds the common emulator lease; no CPU or owner data is involved.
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
    ap.add_argument('--qemu',required=True,type=Path);ap.add_argument('--kernel',required=True,type=Path)
    a=ap.parse_args();binary=a.qemu.resolve();kernel=a.kernel.resolve()
    assert binary.is_relative_to(ROOT/'build')
    out=ROOT/'build/qemu-usb-host'/('async-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
    tag='dwc2-'+out.name;inside=lambda p:'/r/'+str(p.relative_to(ROOT))
    command=['podman','run','--rm','--name',tag,'--network','none','--security-opt','label=disable',
        '-v',str(ROOT)+':/r','-v',str(kernel)+':/fixture/kernel:ro','q2-qemu-build',inside(binary),
        '-M','q2,usb-host-fixture=on,usb=on','-kernel','/fixture/kernel','-accel','qtest',
        '-display','none','-serial','null','-nic','none',
        '-device','usb-q2-async-fixture,id=fixture,port=1,delay-ms=10',
        '-qtest','unix:'+inside(out/'q.sock')+',server=on,wait=off',
        '-qmp','unix:'+inside(out/'m.sock')+',server=on,wait=off',
        '-chardev','socket,id=q2ctl,path='+inside(out/'c.sock')+',server=on,wait=off']
    receipt=dict(passed=False,hardware=False,cpu_execution=False,generated_async_usb_device=True,
                 qemu_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),command=command,checks=[])
    os.chdir(ROOT);sockets=[];events=[]
    with (out/'qemu.log').open('wb') as log:
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        try:
            def connect(name):
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    if proc.poll() is not None:raise RuntimeError('owned async guest did not start')
                    s=socket.socket(socket.AF_UNIX);s.settimeout(5)
                    try:s.connect(str((out/name).relative_to(ROOT)));sockets.append(s);return s.makefile('rwb',buffering=0)
                    except (FileNotFoundError,ConnectionRefusedError):s.close();time.sleep(.02)
                raise TimeoutError('owned async socket')
            qt=connect('q.sock');monitor=connect('m.sock');ctl=connect('c.sock')
            assert 'QMP' in json.loads(monitor.readline())
            def qmp(name,arguments=None):
                request={'execute':name}
                if arguments is not None:request['arguments']=arguments
                monitor.write((json.dumps(request)+'\n').encode())
                while True:
                    reply=json.loads(monitor.readline())
                    if 'event' in reply:events.append(reply);continue
                    assert 'return' in reply,(name,reply)
                    return reply['return']
            qmp('qmp_capabilities')
            def q(command):
                qt.write((command+'\n').encode());reply=qt.readline().decode().strip()
                assert reply.startswith('OK'),(command,reply)
                return reply[2:].strip()
            def write(addr,value):q(f'writel {addr:#x} {value:#x}')
            def read(addr):return int(q(f'readl {addr:#x}'),0)
            def put(addr,data):q(f'write {addr:#x} {len(data)} 0x'+data.hex())
            def get(addr,size):return bytes.fromhex(q(f'read {addr:#x} {size}').removeprefix('0x'))
            def step(ms=1):q(f'clock_step {ms*1000000}')
            def stats():
                ctl.write(b'ddr\n');reply=ctl.readline().decode().strip();assert reply.startswith('ok '),reply
                return json.loads(reply[3:])
            def counter(name):return qmp('qom-get',{'path':'/machine/peripheral/fixture','property':name})
            usb=0x13500000;cpm=0x10000000;ddr=0x13010000;memory=0x12401000
            reg=usb+0x500+15*32
            def clocks(enabled):
                write(cpm+0x20,(read(cpm+0x20)&~8) if enabled else read(cpm+0x20)|8)
                write(cpm+0x24,(read(cpm+0x24)|128)&~(1<<23))
                write(cpm+0x3c,read(cpm+0x3c)&~(1<<22));write(cpm+0x48,read(cpm+0x48)&~(1<<21))
                write(cpm+0xc4,read(cpm+0xc4)&~(1<<12))
            def start(address,length,incoming=False,bulk=False,pid=0):
                write(reg+8,0xffffffff);write(reg+12,0x7ff)
                write(reg+16,length|(1<<19)|(pid<<29));write(reg+20,address)
                write(reg,64|(1<<20)|(incoming<<15)|((1<<11)|(2<<18) if bulk else 0)|(1<<31))
            def finish():
                for _ in range(30):
                    step()
                    if read(reg+8)&2:break
                assert read(reg+8)&3==3,hex(read(reg+8))
            def configure():
                write(usb+0x440,(1<<12)|(1<<8));step();write(usb+0x440,1<<12);step()
                put(memory,bytes.fromhex('0009010000000000'));start(memory,8,pid=3);finish()
                start(memory,0,incoming=True,pid=2);finish()
            def disable():
                write(reg,read(reg)|(1<<30)|(1<<31))
                assert read(reg+8)&2 and not read(reg)&(1<<31)
            def sr(enter):
                if enter:write(ddr+0x20,0);write(ddr+0x28,0);write(ddr+0x10,0x20)
                else:write(ddr+0x10,0);write(ddr+0x1008,1);write(ddr+0x1008,0)
            def delete_fixture():
                count=sum(e['event']=='DEVICE_DELETED' for e in events)
                qmp('device_del',{'id':'fixture'});deadline=time.monotonic()+3
                while time.monotonic()<deadline:
                    step();qmp('query-status')
                    if sum(e['event']=='DEVICE_DELETED' for e in events)>count:return
                    time.sleep(.002)
                raise AssertionError('old fixture object was not retired')
            def add_fixture():
                qmp('device_add',{'driver':'usb-q2-async-fixture','id':'fixture','port':'1','delay-ms':10})
                assert counter('submitted')==0 and counter('completed')==0 and counter('canceled')==0
            clocks(True);configure();expected=bytes(i^0x5a for i in range(64))
            # Genuine asynchronous IN completes while controller clock+DRAM stop.
            target=0x04000000;put(target,b'\xa5'*128);start(target,64,True,True)
            assert counter('submitted')==1 and counter('completed')==0
            clocks(False);sr(True);step(20)
            assert counter('completed')==1 and read(reg+8)==0 and read(reg+20)==target
            assert stats()['dram_accesses_while_unavailable']==0
            sr(False);assert get(target,128)==b'\xa5'*128;clocks(True);finish()
            assert get(target,64)==expected and get(target+64,64)==b'\xa5'*64
            assert read(reg+20)==target+64;step(20);assert counter('submitted')==1 and counter('completed')==1
            receipt['checks'].append('actual ASYNC IN completion held across clock/DRAM stop; no unavailableDMA; exactly64bytes after resume')
            # OUT owns its already-read source even if guest memory later changes.
            source=memory+4096;payload=bytes(range(64));put(source,payload)
            start(source,64,False,True);assert counter('submitted')==2
            clocks(False);put(source,b'\xaa'*64);sr(True);step(20)
            assert counter('received-checksum')==sum(payload) and counter('completed')==2
            assert stats()['dram_accesses_while_unavailable']==0 and read(reg+20)==source
            sr(False);clocks(True);finish();assert read(reg+20)==source+64
            receipt['checks'].append('ASYNC OUT retains source ownership; changed guest memory not reread; cursor credited only after clocks return')
            # Disable while USB device still owns an asynchronous request.
            target=memory+8192;put(target,b'\xa5'*128);start(target,64,True,True)
            before=counter('completed');canceled=counter('canceled');disable();step(20)
            assert counter('canceled')==canceled+1 and counter('completed')==before
            assert get(target,128)==b'\xa5'*128 and read(reg+20)==target and not read(reg+8)&1
            receipt['checks'].append('disable cancels actual INFLIGHT USB packet/timer without data/cursor/completion')
            # Disable after device completion but before controller DMA resumes.
            start(target,64,True,True);clocks(False);step(20)
            assert counter('completed')==before+1 and get(target,128)==b'\xa5'*128
            canceled=counter('canceled');disable();clocks(True);step(20)
            assert counter('canceled')==canceled and read(reg+20)==target and not read(reg+8)&1
            assert get(target,128)==b'\xa5'*128
            receipt['checks'].append('disable retires controller-owned clock-deferred completion once; no double cleanup/replay')
            # Reset during an actual pending USB request cancels before port reset.
            start(target,64,True,True);canceled=counter('canceled');before=counter('completed')
            write(cpm+0xc4,read(cpm+0xc4)|(1<<12));write(cpm+0xc4,read(cpm+0xc4)&~(1<<12));step(20)
            assert counter('canceled')==canceled+1 and counter('completed')==before
            assert read(reg+20)==0 and not read(reg+8)&1 and get(target,128)==b'\xa5'*128
            configure();start(target,64,True,True);finish();assert get(target,64)==expected
            receipt['checks'].append('CPM reset cancels true ASYNC before resetting device; fresh request succeeds')
            # Pending old generation must disappear before replacement reuses id/address.
            put(target,b'\xa5'*128);start(target,64,True,True);delete_fixture();step(20)
            assert read(reg+20)==target and not read(reg+8)&1 and get(target,128)==b'\xa5'*128
            add_fixture();step(20);assert counter('completed')==0
            configure();start(target,64,True,True);finish();assert get(target,64)==expected and counter('completed')==1
            receipt['checks'].append('hot-unplug cancels actual pending packet; same-id/address generation receives only fresh request')
            # Same boundary with a completed packet held by controller clock stop.
            put(target,b'\xa5'*128);start(target,64,True,True);clocks(False);step(20)
            assert counter('completed')==2 and get(target,128)==b'\xa5'*128
            delete_fixture();clocks(True);step(20)
            assert read(reg+20)==target and not read(reg+8)&1 and get(target,128)==b'\xa5'*128
            add_fixture();configure();start(target,64,True,True);finish()
            assert get(target,64)==expected and counter('completed')==1
            receipt['checks'].append('hot-unplug retires completed/deferred old USBPacket before replacement; no stale DMA')
            receipt['valid_cycle_ddr_stats']=stats()
            assert receipt['valid_cycle_ddr_stats']['dram_accesses_while_unavailable']==0
            # Explicit failed source DMA must not submit any USB packet.
            failed_source=0x04000100;put(failed_source,bytes(range(64)))
            before_submitted=counter('submitted');before_completed=counter('completed')
            sr(True);start(failed_source,64,False,True)
            assert read(reg+8)&6==6 and not read(reg+8)&1
            assert read(reg+20)==failed_source and (read(reg+16)&0x7ffff)==64
            assert counter('submitted')==before_submitted and counter('completed')==before_completed
            sr(False)
            # IN device completion may occur, but failed destination DMA is not credit.
            failed_target=0x04000200;put(failed_target,b'\xa5'*128)
            sr(True);start(failed_target,64,True,True);step(20)
            assert counter('submitted')==before_submitted+1 and counter('completed')==before_completed+1
            assert read(reg+8)&6==6 and not read(reg+8)&1
            assert read(reg+20)==failed_target and (read(reg+16)&0x7ffff)==64
            sr(False);assert get(failed_target,128)==b'\xa5'*128
            start(target,64,True,True);finish();assert get(target,64)==expected
            receipt['checks'].append('OUT source DMA fault submitszeroUSBpackets; IN destination fault cannot credit completed USBdata; fresh request recovers')
            receipt['intentional_fault_ddr_stats']=stats()
            assert receipt['intentional_fault_ddr_stats']['dram_accesses_while_unavailable']>0
            receipt['passed']=True
        finally:
            receipt['qmp_events']=events
            for sock in sockets:sock.close()
            subprocess.run(['podman','stop','--time','1',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=8)
            proc.wait(timeout=10)
            receipt['owned_container_removed']=subprocess.run(['podman','container','exists',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==1
            (out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n');print(out/'result.json')
if __name__=='__main__':main()
