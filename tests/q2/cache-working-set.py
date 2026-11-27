#!/usr/bin/env python3
"""Exercise real TCG memory callbacks at exact CPU0 PC and RAM ranges."""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import subprocess
import time

from energy_qtest import boot_fixture, digest


def smoke(args):
    target = Path(__file__).with_suffix('.S')
    source = Path(__file__).resolve().parents[1] / 'plugins/cache-working-set.c'
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    obj, elf, payload, kernel, plugin = (out / name for name in
        ('guest.o', 'guest.elf', 'guest.bin', 'fixture.uImage', 'cache-working-set.so'))
    subprocess.run(['mipsel-linux-gnu-as', '-EL', '-mips32r2', '-o', obj, target], check=True)
    subprocess.run(['mipsel-linux-gnu-ld', '-Ttext', '0x80010000', '-e', '_start', '-o', elf, obj], check=True)
    subprocess.run(['mipsel-linux-gnu-objcopy', '-O', 'binary', '-j', '.text', elf, payload], check=True)
    boot_fixture(kernel, payload.read_bytes())
    glib = subprocess.check_output(['pkg-config','--cflags','glib-2.0'],text=True).split()
    subprocess.run(['cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-Wno-unused-parameter', *glib, '-I', args.include, source, '-o', plugin], check=True)
    nm = subprocess.check_output(['mipsel-linux-gnu-nm', elf],text=True)
    symbols = {name:int(value,16) for value,_,name in map(str.split,nm.splitlines())}
    windows = [('l1',16384),('l2',262144),('ram',16777216)]
    plugin_args = ','.join([str(plugin),'limit=1048576', *(
        f'window={symbols[name+"_begin"]:x}:{symbols[name+"_end"]:x}:82000000:{span}'
        for name,span in windows)])
    command = [str(args.qemu),'-M','q2','-accel','tcg,thread=single','-icount','shift=2',
               '-kernel',str(kernel),'-display','none','-nic','none','-serial','null','-serial','null',
               '-monitor','none','-qmp','unix:qmp.sock,server=on,wait=off',
               '-plugin',plugin_args,'-d','plugin','-D','plugin.log']
    with (out/'qemu.log').open('xb') as log, subprocess.Popen(
            command, cwd=out, stdout=log, stderr=subprocess.STDOUT) as guest:
        try:
            with socket.socket(socket.AF_UNIX) as socket_client:
                socket_client.settimeout(5)
                until=time.monotonic()+30
                while True:
                    try:
                        socket_client.connect(str(out/'qmp.sock'))
                        break
                    except (FileNotFoundError,ConnectionRefusedError):
                        if guest.poll() is not None or time.monotonic()>=until:
                            raise RuntimeError('TCG control socket failed')
                        time.sleep(.05)
                with socket_client.makefile('rwb',buffering=0) as channel:
                    assert 'QMP' in json.loads(channel.readline())
                    def qmp(name, **kw):
                        channel.write((json.dumps(dict(execute=name,arguments=kw))+'\n').encode())
                        response=json.loads(channel.readline())
                        while 'event' in response:
                            response=json.loads(channel.readline())
                        return response['return']
                    qmp('qmp_capabilities')
                    while '0x6fa5cace' not in qmp('human-monitor-command',**{'command-line':'xp /1wx 0x19000'}):
                        if time.monotonic()>=until:
                            raise TimeoutError('bounded working-set loop never completed')
                        time.sleep(.10)
                    qmp('quit')
            assert guest.wait(timeout=5)==0
        finally:
            if guest.poll() is None:
                guest.kill()
                guest.wait(timeout=5)
    raw = (out/'plugin.log').read_bytes()
    observed=[json.loads(line.split(' ',1)[1]) for line in raw.decode().splitlines() if line.startswith('Q2_CACHE_WINDOW ')]
    expected=[]
    for _,span in windows:
        lines=span//64
        l1=lines if span==16384 else lines*2
        l2=lines*2 if span==16777216 else lines
        expected.append(dict(span=span,loads=lines*2,stores=lines*2,bytes=lines*16,                             l1_misses=l1,l2_misses=l2,rejected=0,unique_lines=lines))
    assert observed==expected,(observed,expected)
    receipt=dict(passed=True,hardware=False,scope='exact CPU0 data callbacks for bare synthetic loops; isolated cold direct-mapped shadow, no XBurst2 fidelity claim',
                 command=command, binary_sha256=digest(args.qemu),plugin_sha256=digest(plugin),
                 plugin_source_sha256=digest(source),asm_sha256=digest(target),runner_sha256=digest(Path(__file__)),
                 kernel_sha256=digest(kernel),plugin_log_sha256=hashlib.sha256(raw).hexdigest(),windows=observed)
    with (out/'result.json').open('x') as stream:
        json.dump(receipt,stream,indent=2);stream.write('\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('qemu','include','out'):
        p.add_argument('--'+key,type=Path,required=True)
    smoke(p.parse_args())
