"""Run the real vision/control RTL in the teacher's faster world loop."""
import argparse,ctypes,hashlib,json,os,subprocess,sys
from pathlib import Path
import numpy as np
here=Path(__file__).resolve().parent; teacher=here.parent
sys.path.insert(0,str(teacher/'course/tools'))
import loop
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('world');p.add_argument('--seconds',type=float);p.add_argument('--output',type=Path,required=True)
p.add_argument('--build',type=Path,default=Path('/tmp/group13_fast_obj'));p.add_argument('--no-plot',action='store_true',help=argparse.SUPPRESS)
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
os.environ.setdefault('MPLCONFIGDIR',str(a.output/'mpl'))
root=here.parents[2]
boxed=Path(a.world).stem=='boxed_maze'
card_game=boxed or Path(a.world).stem=='card_maze'
follow = Path(a.world).stem in ('bend30', 'bend40')
if not (follow or card_game):
 p.error('Supported worlds: bend30, bend40, card_maze, boxed_maze; autonomous exploration was removed.')
top = 'v11_follow_top.sv' if follow else 'card_top.sv'
inputs=sorted(list((root/'rtl').rglob('*.sv'))+[root/'board/rtl/chassis_json_tx.sv',root/'board/rtl/course_uart_tx.sv',root/'board/rtl/explorer.sv',root/'board/rtl/mission_vision.sv',root/'board/rtl/marker_pixels.sv',here/top,here/'bridge.cpp'])
a.build=a.build/hashlib.sha256(b''.join(f.read_bytes() for f in inputs)).hexdigest()[:12]
subprocess.run([sys.executable,str(here/'build.py'),str(a.build), 'v11' if follow else 'card_maze' if card_game else Path(a.world).stem],check=True)
lib=ctypes.CDLL(str(a.build.resolve()/'robot.so'));lib.create_robot.restype=ctypes.c_void_p
lib.step_robot.argtypes=[ctypes.c_void_p,ctypes.POINTER(ctypes.c_uint16),ctypes.c_int,ctypes.POINTER(ctypes.c_int)]
lib.delete_robot.argtypes=[ctypes.c_void_p]
robot=lib.create_robot();values=(ctypes.c_int*10)();history=[]
def pwm(command):
 if card_game:
  return (1 if command>0 else -1)*(15+round(abs(command)/5.3)) if command else 0
 target=min(255,abs(command))*200//255
 value=0 if target==0 else min(60,max(32,23+(target*10+26)//53))
 return -value if command<0 else value

def step(picture,t,state):
 pixels=np.ascontiguousarray(loop.rgb565(picture)[1::2,1::2],dtype=np.uint16)
 if Path(a.world).stem=='card_maze' and history:
  previous=history[-1]
  if previous['state'] in (7,8):
   visit=previous['visits']
   held=sum(r['state']==previous['state'] and r['visits']==visit for r in history)
   if previous['state']==7 and visit==1 and 5<=held<15:
    pixels[70:155,106:209]=0x1cc7  # No straight exit at the first T.
   elif previous['state']==7 and 15<=held<23:
    pixels[70:155,106:156]=0x11fc
    pixels[70:155,156:209]=0xf6c4  # Two colours at once.
   elif (previous['state']==7 and held>=23) or (previous['state']==8 and held<=12):
    pixels[70:155,106:209]=[0x11fc,0x1cc7,0xf6c4][min(visit,3)-1]
 lib.step_robot(robot,pixels.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)),state['sonar_mm']['front'],values)
 row=dict(t_s=t,left=values[0],right=values[1],state=values[2],depth=values[3],visits=values[4],returning=values[5],rows=values[6],branches=values[7],centres=[(values[8]>>(9*i))&511 for i in range(3)],nav=values[9])
 if not history or row['state']!=history[-1]['state']:
  print('RTL',row,flush=True)
 history.append(row);state['probe']=row['state']
 return pwm(values[0]),pwm(values[1])
world=Path(a.world)
if not world.exists():world=teacher/'worlds'/(a.world+'.world')
try:
 result=loop.run(str(world),step,max_s=a.seconds,out=str(a.output),frames_every=0 if card_game else 8,period_ms=20 if card_game else 50)
finally:lib.delete_robot(robot)
(a.output/'rtl.json').write_text(json.dumps(history))
states=[r['state'] for r in history]
failures=[]
if not result.passed:failures.append('teacher world checks failed')
if not card_game and not follow and 6 in states:failures.append('controller entered FAIL')
name=world.stem
if follow:
 from follow_checks import check_follow
 failures.extend(check_follow(world, a.output, result.rows))
if card_game:
 choices=[r['depth'] for i,r in enumerate(history) if i and r['state'] in (3,4) and history[i-1]['state']!=r['state']]
 if choices!=[1,2,4]:failures.append('wrong exit sequence')
 for visit in (1,2,3):
  waiting=[r for r in history if r['visits']==visit and r['state']==7]
  if boxed:
   early=[r for r in history if r['visits']==visit-1 and r['depth']==[1,2,4][visit-1] and r['state']==1]
   if not early:failures.append(f'no advance direction for junction {visit}')
   continue
  if len(waiting)<23 or any(r['left'] or r['right'] for r in waiting[4:]):failures.append('did not wait for a valid card')
 last=result.rows[-1]
 if history[-1]["visits"]!=0 or states[-25:]!=[6]*25 or abs(last['y_m']-1.3)>.07 or last['x_m']<.96 or max(abs(last[k]) for k in ('v_left','v_right'))>.005:
  failures.append('did not stop at the red card beyond the third junction')
log=a.output/'sim.log';text=log.read_text().replace('PASS:', 'WORLD CHECKS PASSED:')
text+='\n'+('FAILED: '+ '; '.join(failures) if failures else 'PASS: RTL mission and teacher world checks')+'\n'
log.write_text(text)
summary={'world':name,'source_sha256':{str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in inputs},'position_source':'teacher simulator ground truth, not real robot odometry','passed':not failures,'failures':failures,'mode':'actual vision/control RTL; teacher Python world/chassis; no camera pins or UART timing','last':result.rows[-1]}
(a.output/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps({k:v for k,v in summary.items() if k!='source_sha256'}),flush=True)
sys.exit(1 if failures else 0)
