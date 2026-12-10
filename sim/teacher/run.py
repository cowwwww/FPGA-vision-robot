#!/usr/bin/env python3
"""Run the board RTL with the teacher's Robot in the Loop models."""
import argparse, hashlib, json, os, subprocess, sys
from pathlib import Path
from check_path import check_path
HERE=Path(__file__).resolve().parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('world',nargs='?',default='straight')
parser.add_argument('--project',type=Path,default=HERE.parents[1])
parser.add_argument('--output',type=Path,default=HERE/'results')
parser.add_argument('--seconds',type=float)
parser.add_argument('--mission',choices=['straight','red_stop','no_line','curve_left','curve_right'])
parser.add_argument('--jobs',type=int,default=2)
parser.add_argument('--build-only',action='store_true')
parser.add_argument('--preview',action='store_true')
parser.add_argument('--check',action='store_true')
args=parser.parse_args()
project=args.project.resolve(); output=args.output.resolve(); output.mkdir(parents=True,exist_ok=True)
world=Path(args.world)
if not world.is_file(): world=HERE/'worlds'/(args.world+'.world')
world=world.resolve()
if not world.is_file(): parser.error('World file not found: '+str(world))
scenario=args.mission or ('straight' if world.stem in ('v11_offset','bright_floor') else world.stem)
if not (args.preview or args.check) and scenario not in ['straight','red_stop','no_line','curve_left','curve_right']:
 parser.error('Choose --mission for a custom world.')
os.environ.setdefault('MPLCONFIGDIR',str(output/'matplotlib_cache'))
course=HERE/'course'
if args.preview or args.check:
 cmd=[sys.executable,str(course/'tools/world_preview.py'),str(world)]
 if args.check: cmd+=['--check']
 else: cmd+=['--out',str(output/(world.stem+'_preview.png'))]
 subprocess.run(cmd,check=True); sys.exit(0)
subprocess.run([sys.executable,str(course/'tools/world_preview.py'),str(world),'--check'],check=True)
qsf=project/'board/quartus/robot_board.qsf'
sources=[]
for line in qsf.read_text().splitlines():
 if line.startswith('set_global_assignment -name SYSTEMVERILOG_FILE '):
  sources.append((qsf.parent/line.split()[-1]).resolve())
models=[course/'tb'/name for name in ['ov7670_capture.sv','world_tb.sv','ugv02_model.sv','robot_world.sv','ov7670_model.sv','hcsr04_model.sv','vga_sink_sim.sv','vga_monitor_model.sv']]
obj=output/'obj_dir'; binary=obj/'Vworld_tb'
cmd=['verilator','--cc','--exe','--main','--build','-j',str(max(1,args.jobs)),'--timing','--assert','-Wno-fatal',
 '--top-module','world_tb','--Mdir',str(obj),'-CFLAGS','-O3','-MAKEFLAGS','OPT_FAST=-O3',
 '+incdir+'+str(HERE),str(course/'tb/course_lint.vlt'),str(HERE/'top_level.sv'),*map(str,sources+models)]
fingerprint=hashlib.sha256(repr(cmd).encode())
for path in [*sources,*models,HERE/'top_level.sv',HERE/'mission.svh',course/'tb/course_lint.vlt']:
 fingerprint.update(path.read_bytes())
stamp=output/'build.sha256'; digest=fingerprint.hexdigest()
if not binary.exists() or not stamp.exists() or stamp.read_text()!=digest:
 print('Building the board RTL with teacher models...',flush=True)
 with (output/'build.log').open('w') as log:
  result=subprocess.run(cmd,cwd=course,stdout=log,stderr=subprocess.STDOUT)
 if result.returncode:
  print((output/'build.log').read_text()[-8000:]); sys.exit(result.returncode)
 stamp.write_text(digest)
if args.build_only: sys.exit(0)
run_dir=output/world.stem; (run_dir/'frames').mkdir(parents=True,exist_ok=True)
cmd=[str(binary),'+world='+str(world),'+out='+str(run_dir)+'/', '+sw=769', '+case='+scenario]
if args.seconds is not None: cmd+=['+max_s='+str(args.seconds)]
print('Running '+world.name+'; log: '+str(run_dir/'sim.log'),flush=True)
with (run_dir/'sim.log').open('w') as log:
 result=subprocess.run(cmd,cwd=course,stdout=log,stderr=subprocess.STDOUT)
if result.returncode:
 (run_dir/'summary.json').write_text(json.dumps({'mission':scenario,'passed':False,
  'returncode':result.returncode,'failures':['Simulation did not complete; see sim.log.']},indent=2)+'\n')
 print('FAILED: simulation did not complete; partial CSV files were not plotted.')
 sys.exit(1)
text=(run_dir/'sim.log').read_text()
for line in text.splitlines():
 if line.startswith(('PASS','FAILED','FAIL:','ok:','[tb]')): print(line)
print('Results: '+str(run_dir))
path_ok=check_path(run_dir,scenario)
sys.exit(0 if result.returncode==0 and path_ok else 1)
