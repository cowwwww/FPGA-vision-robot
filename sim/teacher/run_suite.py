"""Test v11 low-speed line following with the board and teacher pin models."""
import argparse,concurrent.futures,hashlib,json,os,subprocess,sys
from pathlib import Path
from check_path import check_path
here=Path(__file__).resolve().parent
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--output',type=Path,required=True)
p.add_argument('--jobs',type=int,default=4)
a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
subprocess.run([sys.executable,str(here/'run.py'),'straight','--build-only','--output',str(out)],check=True)
root=here.parents[1]
files=list((root/'rtl').rglob('*.sv'))+list((root/'board/rtl').rglob('*.sv'))+[here/'top_level.sv',here/'mission.svh']
(out/'source_sha256.json').write_text(json.dumps({str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},indent=2))
def run(name):
 scenario='straight' if name=='v11_offset' else name
 folder=out/name;(folder/'frames').mkdir(parents=True,exist_ok=True)
 cmd=[str(out/'obj_dir/Vworld_tb'),'+world='+str(here/'worlds'/(name+'.world')),'+out='+str(folder)+'/', ('+sw=769' if scenario in ('straight','no_line') else '+sw=768'),'+case='+scenario]
 print('START '+name,flush=True)
 with (folder/'sim.log').open('w') as log:r=subprocess.run(cmd,cwd=here/'course',stdout=log,stderr=subprocess.STDOUT)
 if r.returncode:
  summary={'mission':name,'passed':False,'returncode':r.returncode,'failures':['Simulation exited with an error; see sim.log']}
  (folder/'summary.json').write_text(json.dumps(summary,indent=2));ok=False
 else:
  try:ok=check_path(folder,scenario)
  except (OSError,ValueError,TypeError,KeyError) as error:
   (folder/'summary.json').write_text(json.dumps({'mission':name,'passed':False,
    'failures':['Could not validate simulation output: '+str(error)]},indent=2))
   ok=False
 print(('PASS ' if ok else 'FAIL ')+name,flush=True)
 return name,ok
names=['straight','v11_offset','no_line']
with concurrent.futures.ThreadPoolExecutor(max_workers=max(1,a.jobs)) as pool:
 results=dict(pool.map(run,names))
(out/'suite.json').write_text(json.dumps({'mode':'Full board at 50 MHz; teacher camera, ultrasonic, UART and chassis models','results':results,'passed':all(results.values())},indent=2))
sys.exit(0 if all(results.values()) else 1)
