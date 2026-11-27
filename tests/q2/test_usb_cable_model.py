#!/usr/bin/env python3
"""Paused actual-model USB/PMIC board-wire controls; caller holds QEMU lease."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, required=True)
    parser.add_argument('--kernel', type=Path, required=True)
    args = parser.parse_args()
    args.qemu = args.qemu.resolve(); args.kernel = args.kernel.resolve()
    # AF_UNIX names have a small byte limit, even when the directory is valid.
    # Resolve caller inputs first, then use short root-relative socket names.
    os.chdir(ROOT)
    assert args.qemu.resolve().is_relative_to(ROOT/'build')
    out = ROOT/'build/qemu-usb-cable'/('cable-model-' + uuid.uuid4().hex[:8])
    out.mkdir(parents=True)
    receipt = dict(hardware=False, passed=False, qemu_sha256=hashlib.sha256(args.qemu.read_bytes()).hexdigest(), cases=[])
    inside = lambda p: '/r/' + str(p.resolve().relative_to(ROOT))
    try:
        for network in (False, True):
            tag = out.name + ('-net' if network else '-battery')
            ctl = out/('n.sock' if network else 'b.sock'); monitor = out/('n.mon' if network else 'b.mon')
            command = ['podman','run','--rm','--name',tag,'--network','none','--security-opt','label=disable','-v',str(ROOT)+':/r','q2-qemu-build',inside(args.qemu),'-M','q2','-kernel',inside(args.kernel),'-S','-display','none','-serial','null','-nic','user,restrict=on' if network else 'none','-chardev','socket,id=q2ctl,path='+inside(ctl)+',server=on,wait=off','-monitor','unix:'+inside(monitor)+',server=on,wait=off']
            with (out/(tag+'.log')).open('wb') as log:
                proc = subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic()+15
                    while not ctl.exists() or not monitor.exists():
                        if proc.poll() is not None: raise RuntimeError('paused model did not start')
                        if time.monotonic()>deadline: raise TimeoutError('model socket')
                        time.sleep(.05)
                    with socket.socket(socket.AF_UNIX) as sock, socket.socket(socket.AF_UNIX) as hmp:
                        sock.settimeout(3);sock.connect(str(ctl.relative_to(ROOT))); stream=sock.makefile('rwb',buffering=0)
                        hmp.settimeout(3);hmp.connect(str(monitor.relative_to(ROOT)));hmp.recv(4096)
                        def control(text):
                            stream.write((text+'\n').encode());result=stream.readline().decode().strip();assert result.startswith('ok ' ) or result=='ok',result;return result
                        def snapshot(expected):
                            text=control('usb'); fields=dict(re.findall(r'(plugged|pmic_vbus)=(\d+)',text));assert fields==dict(plugged=str(int(expected)),pmic_vbus=str(int(expected))),text;return text
                        states=[snapshot(network)]
                        for present in (False,True,False,True):
                            control('usb in' if present else 'usb out');states.append(snapshot(present))
                            hmp.sendall(b'system_reset\n');time.sleep(.05);states.append(snapshot(present))
                        receipt['cases'].append(dict(network=network, paused=True, states=states))
                finally:
                    subprocess.run(['podman','stop','--time','1',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=8)
                    proc.wait(timeout=10)
                    assert subprocess.run(['podman','container','exists',tag],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==1
        receipt['passed']=True
    finally:
        (out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n')
        print(out/'result.json')


if __name__=='__main__': main()
