"""Closed-loop sketch tests: rendered RGB pixels -> actual RTL -> actual UART PWM -> course chassis."""
from pathlib import Path
import argparse,ctypes,hashlib,json,math,subprocess,sys,time
import numpy as np

HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'sim/teacher/course/tools'))
import loop
import ground_patches
ground_patches.install()
RUNNER_HASHES={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
              (HERE/'run.py',HERE/'ground_patches.py')}
FRAME_SECONDS=.039984
HANDOVER_WINDOW_S=.32
HANDOVER_CENTRE_X=159.5
HANDOVER_MAX_NEAR_OFFSET_PX=64
HANDOVER_MAX_HEADING_ERROR_DEG=10
HANDOVER_MAX_AXLE_ERROR_M=.024
# Rounded up from the WIDE_ROI ground-ray bound and 100 × 30 mm strip half-diagonal.
# See green_visibility_bound.py for the calculation using the teacher camera.
GREEN_GOAL_RANGE_LIMIT_M=.302

def distance_to_segments(points,segments):
 p=np.asarray(points,float); a=np.asarray([s[0] for s in segments]);b=np.asarray([s[1] for s in segments]);d=b-a
 t=np.clip(((p[:,None]-a)*d).sum(2)/(d*d).sum(1),0,1)
 return np.linalg.norm(p[:,None]-(a+t[:,:,None]*d),axis=2).min(1)

def choices(history):
 return [r['choice'] for i,r in enumerate(history) if r['state'] in (3,4) and (not i or history[i-1]['state']!=r['state'])]

def turn_metrics(history,rows,exit_paths,ordinary=False):
 times=np.array([r['t_s'] for r in rows]);headings=np.rad2deg(np.unwrap(np.deg2rad([r['heading_deg'] for r in rows])))
 points=np.array([[r['x_m'],r['y_m']] for r in rows])
 if ordinary:
  def turning(r):return r['corner']['active'] and r['corner']['phase']>=2
  def completed(r):return not r['corner']['active'] and not r['corner']['locked']
 else:
  def turning(r):return r['state']==3
  def completed(r):return r['state']==1
 turns=[]
 for i,r in enumerate(history):
  if not turning(r) or (i and turning(history[i-1])):continue
  end_frame=next((n for n in history[i+1:] if not turning(n)),history[-1])
  end=end_frame['t_s']
  h0=float(np.interp(r['t_s'],times,headings));h1=float(np.interp(end,times,headings))
  h2=float(np.interp(end+.2,times,headings));mask=(times>=r['t_s'])&(times<=end+.2)
  sweep=float(np.max(np.abs(headings[mask]-h0))) if mask.any() else 0
  metrics={'type':'ordinary' if ordinary else 'junction','choice':r['choice'],
           'start_s':r['t_s'],'end_s':end,'duration_s':end-r['t_s'],
           'heading_start_deg':h0,'heading_end_deg':h1,'yaw_during_turn_deg':h1-h0,
           'yaw_after_200ms_deg':h2-h0,'max_absolute_yaw_deg':sweep}
  if completed(end_frame) and len(turns)<len(exit_paths):
   a,b=map(np.asarray,exit_paths[len(turns)][:2]);unit=(b-a)/np.linalg.norm(b-a)
   exit_heading=math.degrees(math.atan2(unit[1],unit[0]))
   error=lambda h:(h-exit_heading+180)%360-180
   post=(times>=end)&(times<=end+HANDOVER_WINDOW_S)
   offsets=points[post]-a
   axle_cross=offsets[:,0]*unit[1]-offsets[:,1]*unit[0]
   frames=[n for n in history[i+1:] if end<=n['t_s']<=end+HANDOVER_WINDOW_S]
   near=[n['centres'][2] for n in frames if n['rows']&4]
   pivot_frames=[n for n in history[i:] if n['t_s']<end]
   first_pivot=next((j for j,n in enumerate(pivot_frames) if n['left_pwm']*n['right_pwm']<0),len(pivot_frames))
   brake=next((n for n in pivot_frames[first_pivot+1:] if not n['left_pwm'] and not n['right_pwm']),None)
   metrics['handover']={
      'expected_heading_deg':exit_heading,'heading_error_deg':error(h1),
      'heading_error_after_200ms_deg':error(h2),
      'max_abs_heading_error_deg':float(np.max(np.abs(error(headings[post])))) if post.any() else None,
      'max_abs_axle_cross_track_m':float(np.max(np.abs(axle_cross))) if post.any() else None,
      'near_at_handover_x':end_frame['centres'][2] if end_frame['rows']&4 else None,
      'near_min_x':min(near) if near else None,'near_max_x':max(near) if near else None,
      'max_abs_near_offset_px':max(abs(x-HANDOVER_CENTRE_X) for x in near) if near else None,
      'missing_near_frames':len(frames)-len(near),'frames':len(frames),
      'first_brake_s':brake['t_s'] if brake else None,
      'first_brake_near_x':brake['centres'][2] if brake and brake['rows']&4 else None}
  turns.append(metrics)
 return turns

def evaluate(spec,result,history,geo):
 errors=[];kind=spec['kind'];want=spec['expected'];end=result.rows[-1]
 pts=np.array([[r['x_m'],r['y_m']] for r in result.rows])
 segments=[(a,b) for path in geo['paths'].values() for a,b in zip(path,path[1:])]
 track_error=distance_to_segments(pts,segments)
 picked=choices(history)
 expected_segments=want.get('exit_segments',([want['exit_segment']] if 'exit_segment' in want else []))
 turns=turn_metrics(history,result.rows,[geo['paths'][segment] for segment in expected_segments],
                    ordinary=kind=='ordinary')
 exit_progress={}
 for segment in expected_segments:
  a,b=map(np.array,geo['paths'][segment][:2]);unit=(b-a)/np.linalg.norm(b-a)
  along=(pts-a)@unit;cross=np.abs((pts-a)[:,0]*unit[1]-(pts-a)[:,1]*unit[0])
  exit_progress[segment]=bool(np.any((along>.18)&(along<np.linalg.norm(b-a)+.05)&(cross<.08)))
 if not result.passed:errors.append('teacher world checks failed')
 if any(r['fault'] for r in history[5:]):errors.append('mission hard fault')
 if any(r['state']==6 for r in history[5:]):errors.append('mission FAIL')
 if track_error.max()>.12:errors.append(f'left course: max axle distance to tape {track_error.max():.3f}m')
 # All ordinary recovery and turns are forward or differential rotation; autonomous reverse is absent.
 if any(r['left_pwm']<0 and r['right_pwm']<0 for r in history):errors.append('unexpected two-wheel reversing')
 if any(r['max_absolute_yaw_deg']>200 for r in turns):errors.append('pivot exceeded 200 degrees')
 if kind=='ordinary' and (len(turns)!=1 or 'handover' not in turns[0]):
  errors.append('ordinary bend never completed its turn and handover')
 for turn in turns:
  handover=turn.get('handover')
  if handover is None:continue
  if handover['missing_near_frames'] or handover['max_abs_near_offset_px'] is None:
   errors.append(f"turn at {turn['start_s']:.3f}s lost outgoing near row during handover")
  elif handover['max_abs_near_offset_px']>HANDOVER_MAX_NEAR_OFFSET_PX:
   errors.append(f"turn at {turn['start_s']:.3f}s near line reached x={handover['near_min_x']}..{handover['near_max_x']} during handover")
  if abs(handover['heading_error_after_200ms_deg'])>HANDOVER_MAX_HEADING_ERROR_DEG:
   errors.append(f"turn at {turn['start_s']:.3f}s heading error after 200ms was {handover['heading_error_after_200ms_deg']:.1f} degrees")
  if handover['max_abs_axle_cross_track_m'] is None or handover['max_abs_axle_cross_track_m']>HANDOVER_MAX_AXLE_ERROR_M:
   errors.append(f"turn at {turn['start_s']:.3f}s axle was outside 24 mm outgoing alignment limit")
 stopped_speed=max(abs(end['v_left']),abs(end['v_right']))<.005
 if kind=='wait':
  expected_card=want.get('unavailable_card',0)
  if expected_card and not any(r['card']==expected_card for r in history):errors.append(f'never observed expected unavailable/ambiguous RGB card {expected_card}')
  ignored=want.get('ignored_colour')
  if ignored:
   if not any(r[f'rgb_{ignored}_pixels']>=96 for r in history):errors.append(f'{ignored} strip was not visible in rendered RGB')
   if any(r['card'] or r['pending'] or r['green_seen'] for r in history):errors.append(f'{ignored} produced a direction or stop')
  mixed=want.get('mixed_colours')
  if mixed and not any(all(r[f'rgb_{colour}_pixels']>=96 for colour in mixed) for r in history):
   errors.append('conflicting strips were not simultaneously visible in rendered RGB')
  tail=[r for r in history if r['t_s']>=max(0,result.t_end-.8)]
  if not tail or any(r['state']!=7 or r['left_pwm'] or r['right_pwm'] for r in tail):errors.append('did not remain stopped waiting for a usable card')
  if picked:errors.append(f'unavailable/missing/ambiguous card executed {picked}')
  if not stopped_speed:errors.append('waiting chassis still moving')
 elif kind in ('exit','replacement','ordinary'):
  if kind=='ordinary':
   if picked or any(r['visits'] for r in history):errors.append('ordinary bend was treated as an intersection')
  elif not picked or picked[0]!=want['choice']:errors.append(f'wrong first accepted exit {picked}, expected {want["choice"]}')
  path=geo['paths'][want['exit_segment']];a=np.array(path[0]);b=np.array(path[1]);unit=(b-a)/np.linalg.norm(b-a)
  along=(pts-a)@unit;cross=np.abs((pts-a)[:,0]*unit[1]-(pts-a)[:,1]*unit[0])
  if not np.any((along>.18)&(cross<.08)):errors.append('did not enter commanded outgoing arm')
  if kind=='replacement':
   t=want['replace_at_s'];wait=[r for r in history if t-1<=r['t_s']<t-.1]
   if not wait or any(r['state']!=7 or r['left_pwm'] or r['right_pwm'] for r in wait):errors.append('did not wait before ground-card replacement')
   if any(r['state'] in (3,4) for r in history if r['t_s']<t):errors.append('turned before replacement appeared')
  if want.get('must_not_goal') and any(r['green_seen'] for r in history):errors.append('wrong branch falsely reported green goal')
 elif kind=='goal':
  if picked!=want['choices']:errors.append(f'exit sequence {picked}, expected {want["choices"]}')
  goal=np.array(want['goal']);dist=float(np.linalg.norm(pts[-1]-goal))
  if not all(exit_progress.values()):errors.append('did not physically enter every commanded outgoing arm')
  if not history[-1]['green_seen'] or not history[-1]['stopped'] or not stopped_speed:errors.append(f'green goal not reached and stopped within {result.t_end:.1f}s'+(' (vehicle still moving)' if not stopped_speed else ''))
  if dist>GREEN_GOAL_RANGE_LIMIT_M:errors.append(f'green stop was outside the modeled target region at rest: {dist:.3f}m')
 elif kind=='green_stop':
  if not any((r['left_pwm'] or r['right_pwm']) and not r['green_seen'] for r in history):errors.append('green test never drove before seeing green')
  if not history[-1]['green_seen'] or not history[-1]['stopped'] or not stopped_speed:errors.append('green did not latch a physical stop')
  if picked:errors.append('direction turn occurred despite green stop')
  if want.get('with_red') and not any(r['rgb_green_pixels']>=96 and r['rgb_red_pixels']>=96 for r in history):
   errors.append('green and red were not simultaneously visible in rendered RGB')
 stop_frame=next((r for r in history if r['green_seen']),None)
 if stop_frame and any((r['left_pwm'] or r['right_pwm']) and r['t_s']>stop_frame['t_s']+FRAME_SECONDS/2
                       for r in history):
  errors.append('PWM remained active after the first frame with green stop')
 stop_metrics=None
 if stop_frame:
  stop_time=stop_frame['t_s']
  times=np.array([r['t_s'] for r in result.rows])
  stop_axle=np.array([np.interp(stop_time,times,pts[:,i]) for i in range(2)])
  coast=np.vstack((stop_axle,pts[times>stop_time]))
  zero_frame=next((r for r in history if r['t_s']>=stop_time and not r['left_pwm'] and not r['right_pwm']),None)
  stop_metrics={'detected_s':stop_time,'first_zero_pwm_s':zero_frame['t_s'] if zero_frame else None,
                'axle_at_detection_m':stop_axle.tolist(),
                'coast_arc_m':float(np.linalg.norm(np.diff(coast,axis=0),axis=1).sum()),
                'net_coast_displacement_m':float(np.linalg.norm(pts[-1]-stop_axle))}
  if kind=='goal':
   detection_range=float(np.linalg.norm(stop_axle-goal))
   stop_metrics['goal_range_at_detection_m']=detection_range
   stop_metrics['goal_range_at_rest_m']=dist
   stop_metrics['modeled_goal_range_limit_m']=GREEN_GOAL_RANGE_LIMIT_M
   if detection_range>GREEN_GOAL_RANGE_LIMIT_M:
    errors.append(f'green stop latched outside the modeled visible target region: {detection_range:.3f}m')
  if stop_frame['rgb_green_pixels']<96:
   errors.append('green stop latched without a visible green region in rendered RGB')
 return errors,{'choices':picked,'max_track_error_m':float(track_error.max()),'last':end,
                'turns':turns,'exit_progress':exit_progress,'observed_cards':sorted({r['card'] for r in history}),
                'first_green_seen':stop_frame,'green_stop_motion':stop_metrics,
                'last_rtl':history[-1],'frames':len(history),'simulated_seconds':result.t_end,'wall_seconds':result.wall_s}

def plot(geo,result,dest,title):
 # This is simulator ground truth, never a map estimated or emitted by firmware.
 svg=['<svg xmlns="http://www.w3.org/2000/svg" width="850" height="1020" viewBox="0 0 850 1020">',
 '<rect width="850" height="1020" fill="#f8f7f2"/>',f'<text x="30" y="35" font-size="22" font-family="Arial">{title}</text>']
 def xy(p):return (90+(p[0]+1.4)*245,70+(2.4-p[1])*245)
 for name,path in geo['paths'].items():
  svg.append('<polyline points="'+' '.join(f'{x:.2f},{y:.2f}' for x,y in map(xy,path))+'" fill="none" stroke="#b9bec1" stroke-width="7"/>')
 points=[(r['x_m'],r['y_m']) for r in result.rows]
 svg.append('<polyline points="'+' '.join(f'{x:.2f},{y:.2f}' for x,y in map(xy,points))+'" fill="none" stroke="#d45128" stroke-width="2"/>')
 for name,p in geo['junctions'].items():
  x,y=xy(p);svg.append(f'<text x="{x+10:.2f}" y="{y:.2f}" font-size="16" font-family="Arial">{name}</text>')
 if geo.get('goal'):
  x,y=xy(geo['goal']);svg.append(f'<circle cx="{x}" cy="{y}" r="8" fill="#19993a"/>')
 svg+=['<text x="30" y="990" font-family="Arial" font-size="13">Orange: simulated axle ground truth. Gray: specified tape. No firmware route mapping.</text>','</svg>']
 (dest/'path_ground_truth.svg').write_text('\n'.join(svg),encoding='utf-8')

def run_case(name,spec,library,out,seconds=None,frames_every=20):
 geometry_file=HERE/spec.get('geometry','geometry.json')
 geo=json.loads(geometry_file.read_text());dest=out/name;dest.mkdir(parents=True,exist_ok=True)
 world_hashes={str(p.relative_to(HERE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in
               (HERE/spec['world'],HERE/'worlds/base.world',geometry_file,HERE/'scenarios.json')}
 for line in (HERE/spec['world']).read_text().splitlines():
  if line.startswith('include '):
   included=(HERE/spec['world']).parent/line.split(maxsplit=1)[1]
   world_hashes[str(included.relative_to(HERE))]=hashlib.sha256(included.read_bytes()).hexdigest()
 lib=ctypes.CDLL(str(library));lib.create_robot.restype=ctypes.c_void_p
 lib.step_robot.argtypes=[ctypes.c_void_p,ctypes.POINTER(ctypes.c_uint16),ctypes.c_int,ctypes.POINTER(ctypes.c_int)]
 lib.delete_robot.argtypes=[ctypes.c_void_p]
 robot=lib.create_robot();values=(ctypes.c_int*19)();history=[]
 fields=('left_pwm','right_pwm','state','choice','visits','stopped','rows','branches','centres_packed',
         'nav','card','pending','options','near','good','inhibit','fault','green_seen','corner_debug')
 def step(picture,t,state):
  pixels=np.ascontiguousarray(loop.rgb565(picture)[1::2,1::2],dtype=np.uint16)
  lib.step_robot(robot,pixels.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)),state['sonar_mm']['front'],values)
  row=dict(zip(fields,map(int,values)));row['t_s']=t
  debug=row['corner_debug'];evidence=(debug>>7)&7
  row['corner']={'phase':debug&3,'active':(debug>>2)&1,'locked':(debug>>3)&1,
                 'left_old':(debug>>4)&1,'blocked':(debug>>5)&1,'ambiguous':(debug>>6)&1,
                 'evidence':evidence-8 if evidence&4 else evidence,'centred':(debug>>10)&1,
                 'reacquire':(debug>>11)&3,'shape_full':(debug>>13)&1}
  for key,shift in (('far_bar',14),('mid_bar',17),('near_bar',20)):
   value=(debug>>shift)&7;row['corner'][key]=value-8 if value&4 else value
  row['corner']['stem']=(debug>>23)&511
  rgb=picture[1::2,1::2].astype(np.int16)
  red,green,blue=rgb.transpose(2,0,1)
  for colour,channel,a,b in (('red',red,green,blue),('green',green,red,blue),('blue',blue,red,green)):
   row[f'rgb_{colour}_pixels']=int(((channel>a*1.4)&(channel>b*1.4)&(channel>25)).sum())
  row['rgb_yellow_pixels']=int(((red>blue*1.4)&(green>blue*1.4)&(red>25)&(green>25)).sum())
  row['camera_white_rows']=[]
  for scan_y in (60,120,180):
   xs=np.flatnonzero((rgb[scan_y]>180).all(axis=1))
   row['camera_white_rows'].append({'y':scan_y,'first':int(xs[0]) if len(xs) else -1,
       'last':int(xs[-1]) if len(xs) else -1,'count':len(xs)})
  row['centres']=[(row['centres_packed']>>(9*i))&511 for i in range(3)]
  if not history or any(row[k]!=history[-1][k] for k in ('state','choice','card','branches','fault','nav','inhibit','corner_debug')):
   print('RTL',name,{k:row[k] for k in ('t_s','state','nav','choice','visits','card','branches','rows','left_pwm','right_pwm','inhibit','fault','corner')},flush=True)
  history.append(row);state['probe']=row['state']
  return row['left_pwm'],row['right_pwm']
 try:
  result=loop.run(str(HERE/spec['world']),step,max_s=seconds or spec['max_s'],out=str(dest),
                  frames_every=frames_every,period_ms=20,quiet=True)
 finally:lib.delete_robot(robot)
 (dest/'rtl.json').write_text(json.dumps(history),encoding='utf-8')
 errors,metrics=evaluate(spec,result,history,geo)
 summary={'case':name,'passed':not errors,'failures':errors,'metrics':metrics,
  'duration_override_s':seconds,'complete_test_duration':seconds is None or seconds>=spec['max_s'],
  'world_sha256':hashlib.sha256((HERE/spec['world']).read_bytes()).hexdigest(),
  'world_hashes':world_hashes,'runner_hashes':RUNNER_HASHES,
  'source_hashes':json.loads((library.parent/'source_hashes.json').read_text()),
  'scope':'Actual pixel vision/control/UART PWM RTL with teacher rendered-camera and chassis model; shared simulation clocks; geometry/chassis parameters assumed.',
  'ground_layer':'Physical colour strips cover white tape using sketch/ground_patches.py world-ray adapter; no card injection.',
  'position_source':'teacher simulator ground truth, not firmware map or real odometry'}
 (dest/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
 with (dest/'sim.log').open('a') as f:f.write('\nRTL SKETCH '+('PASS' if not errors else 'FAIL: '+'; '.join(errors))+'\n')
 plot(geo,result,dest,name+(' — PASS' if not errors else ' — FAIL'))
 print(json.dumps({'case':name,'passed':not errors,'failures':errors,'choices':metrics['choices'],'wall_seconds':result.wall_s}),flush=True)
 return summary

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('cases',nargs='*',default=['j1_blue'])
 ap.add_argument('--output',type=Path,default=ROOT/'validation_v31/sketch_runs')
 ap.add_argument('--build',type=Path,default=Path('/tmp/group13_sketch_obj'))
 ap.add_argument('--library',type=Path);ap.add_argument('--seconds',type=float);ap.add_argument('--frames-every',type=int,default=20)
 args=ap.parse_args();specs=json.loads((HERE/'scenarios.json').read_text())
 chosen=list(specs) if args.cases==['all'] else args.cases
 for case in chosen:
  if case not in specs:ap.error('unknown case '+case)
 library=args.library
 if library is None:
  output=subprocess.check_output([sys.executable,str(HERE/'build.py'),str(args.build)],text=True)
  library=Path(output.strip().splitlines()[-1])
 results=[run_case(name,specs[name],library,args.output,args.seconds,args.frames_every) for name in chosen]
 args.output.mkdir(parents=True,exist_ok=True)
 (args.output/'suite_summary.json').write_text(json.dumps({'passed':all(r['passed'] for r in results),'results':results},indent=2),encoding='utf-8')
 suffix=hashlib.sha256(','.join(chosen).encode()).hexdigest()[:8]
 (args.output/('suite_'+suffix+'.json')).write_text(json.dumps({'passed':all(r['passed'] for r in results),'results':results},indent=2),encoding='utf-8')
 return 0 if all(r['passed'] for r in results) else 1

if __name__=='__main__':sys.exit(main())
