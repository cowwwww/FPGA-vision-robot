"""Native ModelSim regression. No hardware access or motor commands.

Old ModelSim requires forward declarations before procedural references.
Simulation copies only move declarations (wire initializers become assigns).
Production RTL is unchanged. Optional --baseline points to the old project.
"""
import argparse, re, subprocess
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--baseline', type=Path)
p.add_argument('--modelsim', type=Path, default=Path('C:/intelFPGA_lite/18.1/modelsim_ase/win32aloem'))
a=p.parse_args()
root=Path(__file__).resolve().parents[2]
src=a.baseline or root
out=root/'validation_v39'/('baseline' if a.baseline else 'regression')
out.mkdir(parents=True,exist_ok=True)
def run(tool,args):
 r=subprocess.run([str(a.modelsim/(tool+'.exe')),*map(str,args)],cwd=out,capture_output=True,text=True)
 (out/(tool+'.log')).write_text(r.stdout+r.stderr)
 if r.returncode or re.search(r'\*\* (?:Error|Fatal)',r.stdout+r.stderr):
  raise RuntimeError(r.stdout+r.stderr)
 return r.stdout+r.stderr
import shutil
shutil.copyfile(root/'board/tb/v38_stuck4_frame.hex', out/'real_frame.hex')
run('vlib',['work'])
sources=[]
for f in sorted((src/'rtl').rglob('*.sv')):
 s=f.read_text()
 declarations=[]
 if f.name=='robot_core.sv':
  for name in ('shape_full','corner_safe','corner_blocked'):
   s=s.replace('wire '+name+'=', 'assign '+name+'=')
   declarations.append('wire '+name+';')
  s=s.replace('logic obstacle,sensor_fault,nav_inhibit;','')
  declarations.append('logic obstacle,sensor_fault,nav_inhibit;')
 if f.name=='line_detector.sv':
  for decl in ('logic [2:0] auto_ready;', 'logic active,bad,have_end,polarity,frame_robust;', 'logic [7:0] frame_threshold;'):
   s=s.replace(decl,'');declarations.append(decl)
  s=s.replace('wire ordered=','assign ordered=');declarations.append('wire ordered;')
 if declarations:
  pos=s.index('\n);')+4
  s=s[:pos]+'\n'+'\n'.join(declarations)+'\n'+s[pos:]
  f=out/f.name;f.write_text(s)
 sources.append(f.resolve())
run('vlog',['-sv','+define+VERILATOR',*(['+define+BASELINE'] if a.baseline else []),*sources,src/'board/rtl/explorer.sv',src/'board/rtl/mission_vision.sv',src/'board/rtl/branch_arm_tracker.sv',
 root/'board/tb/test_v35_junction.sv',root/'board/tb/test_v35_far_corner.sv',root/'board/tb/test_v36_near_exit.sv',root/'board/tb/test_v37_line_recovery.sv',root/'board/tb/test_v37_motion_quality.sv',root/'board/tb/test_v38_real_frame.sv',root/'board/tb/test_v38_visible_line.sv',root/'board/tb/test_v39_creep.sv',root/'board/tb/test_v39_bottom_stop.sv'])
failures=[]
for top in ('test_v35_junction','test_v35_far_corner','test_v36_near_exit','test_v37_line_recovery','test_v37_motion_quality','test_v38_real_frame','test_v38_visible_line','test_v39_creep','test_v39_bottom_stop'):
 try:
  result=run('vsim',['-c','work.'+top,'-do','run -all; quit -code 0','-l',top+'.log'])
  if 'PASS ' not in result: raise RuntimeError('Missing PASS: '+result)
  print(top+': PASS')
 except RuntimeError as e:
  print(top+': FAIL\n'+str(e));failures.append(top)
if failures: raise SystemExit(1)


