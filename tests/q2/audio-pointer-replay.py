#!/usr/bin/env python3
"""qtest-only read-view regression; CPUs never execute the kernel.

The kernel image is a board-boot prerequisite only. Recorded model MMIO values
are separately consumed by actual old/new C driver functions, not an analog or
live-kernel timing claim. Holds the common emulator lock throughout.
"""
import argparse,fcntl,hashlib,importlib.util,json,os,socket,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
CANON=Path(subprocess.check_output(['git','-C',ROOT,'rev-parse','--path-format=absolute','--git-common-dir'],text=True).strip()).parent
SHA=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--kernel',type=Path,required=True);ap.add_argument('--kernel-control',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
 out=a.out.resolve();out.mkdir();result={'passed':False,'hardware':False,'binary_sha256':SHA(a.binary),'kernel_image_sha256':SHA(a.kernel),'test_sha256':SHA(__file__),'kernel_control_sha256':SHA(a.kernel_control),'checks':[]};started=time.monotonic()
 def check(name,ok):
  assert ok,name;result['checks'].append(name)
 image=subprocess.check_output(['podman','image','inspect','--format','{{.Id}}','q2-qemu-build'],text=True).strip()
 def run_model(mode):
  d=out/mode;d.mkdir();name='q2-pointer-'+mode+'-'+str(os.getpid());sock=[]
  argv=['podman','run','--rm','--name',name,'--network','none','--security-opt','label=disable','-v',str(CANON)+':/w',image,'/w/'+str(a.binary.resolve().relative_to(CANON)),'-M','q2','-accel',mode,'-kernel','/w/'+str(a.kernel.resolve().relative_to(CANON)),'-display','none','-nic','none','-serial','null','-monitor','none','-chardev',f'socket,id=q2ctl,path=/w/{d.relative_to(CANON)}/ctl.sock,server=on,wait=off','-qtest',f'unix:/w/{d.relative_to(CANON)}/qtest.sock,server=on,wait=off']
  if mode=='tcg':argv+=['-S']
  log=(d/'qemu.log').open('xb');p=subprocess.Popen(argv,stdout=log,stderr=subprocess.STDOUT);result[mode]={'argv':argv};trace=[]
  def connect(file):
   for _ in range(200):
    assert p.poll() is None,'emulator exited';s=socket.socket(socket.AF_UNIX)
    try:
     fd=os.open(d,os.O_DIRECTORY)
     try:s.connect(f'/proc/self/fd/{fd}/{file}')
     finally:os.close(fd)
     s.settimeout(5);sock.append(s);return s.makefile('rwb',buffering=0)
    except (FileNotFoundError,ConnectionRefusedError):s.close();time.sleep(.025)
   raise TimeoutError(file)
  try:
   qt=connect('qtest.sock');ctl=connect('ctl.sock')
   def cmd(f,text):
    f.write((text+'\n').encode());v=f.readline().decode().strip();trace.append([text,v]);return v
   def control(text):return cmd(ctl,'audio-pointer-replay '+text)
   def state(text):
    s=control(text);assert s.startswith('ok '),s;return json.loads(s[3:])
   def read(off):
    s=cmd(qt,f'readl {0x134d0000+off:#x}');assert s.startswith('OK ');return int(s[3:],0)
   def write(off,val):assert cmd(qt,f'writel {0x134d0000+off:#x} {val:#x}')=='OK'
   if mode=='tcg':
    check('TCG even with qtest transport refuses replay',control('observed-fifo-regression 0x100000').startswith('error: pointer replay requires qtest'))
    return
   baseline=[read(x) for x in [0,0x100c,0]];check('default idle reads unchanged',baseline==[0,0,0])
   check('initial replay idle',state('status')['requests']==0)
   state('observed-fifo-regression 0x100000')
   check('active re-arm refused',control('observed-fifo-regression 0x100000').startswith('error:'))
   rows=[{'offset':x,'value':read(x)} for x in [0,0x100c,0]*3]
   complete=state('status');check('exact nine reads complete once',complete['state']==2 and complete['next']==9 and complete['completed']==1 and complete['aborted']==0)
   check('completed re-arm refused',control('observed-fifo-regression 0x100000').startswith('error:'))
   check('read-only replay did not mutate DMA/FIFO',baseline==[read(x) for x in [0,0x100c,0]])
   (d/'reads.json').write_text(json.dumps({'dma_base':0x100000,'reads':rows,'state':complete},indent=2)+'\n')
   state('clear');state('observed-fifo-regression 0x100000');read(0x100c);s=state('status');check('wrong order aborts without completing',s['state']==3 and s['mismatches']==1 and s['completed']==1)
   state('clear');state('observed-fifo-regression 0x100000');read(0);write(8,2);s=state('status');check('reset aborts partial transcript',s['state']==3 and s['next']==1 and s['aborted']==2)
   state('clear');write(0x2000,0x1301);write(0x4020,9<<10);write(0x4028,9<<5);write(0x4000,1<<9);write(0x1004,1);check('routed enabled FIFO refuses arm',control('observed-fifo-regression 0x100000').startswith('error:'));write(0x1004,0)
   check('invalid base refuses arm',control('observed-fifo-regression 0xfffffffc').startswith('error:'))
   check('unrecognized transcript refused',control('arbitrary-sequence').startswith('error:'))
  finally:
   for s in sock:s.close()
   subprocess.run(['podman','stop','--time','1',name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=10);p.wait(timeout=10);log.close()
   absent=subprocess.run(['podman','container','exists',name],capture_output=True).returncode==1;result[mode]['owned_container_absent']=absent;assert absent
   (d/'transport.json').write_text(json.dumps(trace,indent=2)+'\n');result[mode]['transport_sha256']=SHA(d/'transport.json');result[mode]['log_sha256']=SHA(d/'qemu.log')
 try:
  with (CANON/'build/emulator-benchmark.lock').open('a') as lock:
   fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);run_model('qtest');run_model('tcg')
  spec=importlib.util.spec_from_file_location('actual_pointer',a.kernel_control);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  for path,pin in m.SOURCE_PINS.items():assert SHA(m.BASE/path)==pin
  model=json.loads((out/'qtest/reads.json').read_text());readfile=out/'model-reads.txt';readfile.write_text(' '.join(str(r['value']) for r in model['reads'])+'\n');result['model_reads_sha256']=SHA(out/'qtest/reads.json');result['driver_sources']=m.SOURCE_PINS;result['patch_sha256']=SHA(m.PATCH);result['actual_c']={}
  for fixed in [False,True]:
   d=out/('fixed' if fixed else 'old');d.mkdir()
   for name in [m.DRIVER,m.HEADER]:p=d/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes((m.BASE/name).read_bytes())
   if fixed:subprocess.run(['patch','--batch','--fuzz=0','-p1','-i',str(m.PATCH)],cwd=d,capture_output=True,check=True,timeout=10)
   body=r'''
int main(int argc,char **argv) {
 assert(argc==2);FILE *f=fopen(argv[1],"r");assert(f);
 for(unsigned i=0;i<9;i++)assert(fscanf(f,"%u",&reads[i])==1);
 fclose(f);count=9;
 struct runtime rt={.dma_addr=BASE_VALUE};
 struct snd_pcm_substream stream={.runtime=&rt};u32 desc[4];
 struct x2000_audio a={.base=mmio,.substream=&stream,.buffer_bytes=70560,.desc=desc,.diag_enabled=true};
 struct snd_soc_component component={.audio=&a};assert(x2000_prepare(&component,&stream)==0);
 unsigned first=x2000_position(&a,2);assert(cursor==3&&first==14244);
 unsigned hw=generic_alsa_update(109399,105840,17640,1156055040,first/4);assert(hw==109401);
 unsigned second=x2000_position(&a,2);assert(cursor==6);
 unsigned advanced=generic_alsa_update(hw,105840,17640,1156055040,second/4);
#if FIXED
 assert(second==14244&&disposition==Q2_PTR_REGRESSED&&advanced==109401);
#else
 assert(second==14240&&advanced==127040&&advanced>124416);
#endif
 unsigned third=x2000_position(&a,2);assert(cursor==9&&third==14248);
 printf("{\"first\":%u,\"second\":%u,\"third\":%u,\"alsa_hw\":%u}\n",first,second,third,advanced);
}
'''.replace('BASE_VALUE',str(model['dma_base']))
   c=d/'actual.c';c.write_text(m.PRE+m.functions((d/m.DRIVER).read_text())+m.alsa_wrap()+body)
   argv=['cc','-std=c11','-Wall','-Wextra','-Werror','-O2',f'-DFIXED={int(fixed)}',str(c),'-o',str(d/'actual')];p=subprocess.run(argv,capture_output=True,timeout=20);(d/'compiler.log').write_bytes(p.stdout+p.stderr);p.check_returncode()
   p=subprocess.run([str(d/'actual'),str(readfile)],capture_output=True,timeout=5);(d/'stdout').write_bytes(p.stdout);(d/'stderr').write_bytes(p.stderr);p.check_returncode();result['actual_c'][str(fixed)]={'result':json.loads(p.stdout),'source_sha256':SHA(c),'binary_sha256':SHA(d/'actual'),'command':argv,'input_sha256':SHA(readfile)}
  result['passed']=True
 except BaseException as e:result['failure']=repr(e);raise
 finally:
  result['elapsed_s']=time.monotonic()-started;result['limits']='Synthetic read-view replay from captured values, qtest CPUs stopped. Actual kernel C functions compiled natively consume model output; no booted-kernel execution, electrical cause, analog, live timing or hardware qualification claim.'
  (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(out/'result.json')
if __name__=='__main__':main()
