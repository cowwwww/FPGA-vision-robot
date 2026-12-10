"""Separate 105/120-degree heading-change probes at close and distant strip placements."""
from pathlib import Path
import argparse,json,math,sys
HERE=Path(__file__).resolve().parent
def generate():
 directory=HERE/'extra_angles';directory.mkdir(exist_ok=True);specs={}
 for degrees in (105,120):
  paths={'approach':[(0,-.75),(0,0)],
         'left':[(0,0),(1.5*math.cos(math.radians(90+degrees)),1.5*math.sin(math.radians(90+degrees)))],
         'right':[(0,0),(1.5*math.cos(math.radians(90-degrees)),1.5*math.sin(math.radians(90-degrees)))]}
  geometry={'junctions':{'J1':[0,0]},'paths':paths,'goal':None,'actual_heading_change_deg':degrees}
  (directory/f'angle{degrees}_geometry.json').write_text(json.dumps(geometry,indent=2),encoding='utf-8')
  lines=['camera height_m=0.075 pitch_deg=45 hfov_deg=52 fwd_m=0.10','floor colour=#505050 grid=0']
  for name,points in paths.items():
   lines.append('line name='+name+' points_m='+';'.join(f'{x:.5f},{y:.5f}' for x,y in points)+' width_mm=24 colour=#FFFFFF')
  (directory/f'angle{degrees}_base.world').write_text('\n'.join(lines)+'\n',encoding='utf-8')
  for side,colour,choice in [('left','#153DE0',1),('right','#E02020',4)]:
   for centre_mm in (190,100):
    name=f'angle{degrees}_{side}' if centre_mm==190 else f'angle{degrees}_close100_{side}'
    body=[f'include angle{degrees}_base.world','robot x_m=0 y_m=-0.45 heading_deg=90',
          f'patch name=instruction x_m=0 y_m={-centre_mm/1000:.3f} heading_deg=90 length_mm=100 width_mm=24 colour={colour}',
          'expect never_touch=*','expect max_s=8 run_to_end=1']
    (directory/f'{name}.world').write_text('\n'.join(body)+'\n',encoding='utf-8')
    specs[name]={'world':f'extra_angles/{name}.world','geometry':f'extra_angles/angle{degrees}_geometry.json',
                 'max_s':8,'kind':'exit','expected':{'choice':choice,'exit_segment':side,'turn_angle_deg':degrees,
                 'strip_length_mm':100,'strip_centre_before_junction_mm':centre_mm,
                 'strip_edges_before_junction_mm':[centre_mm-50,centre_mm+50]}}
 (directory/'manifest.json').write_text(json.dumps({'scope':'Additional actual heading changes of 105/120 degrees','cases':specs},indent=2),encoding='utf-8')
 return specs
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--generate-only',action='store_true');ap.add_argument('--angle',type=int,choices=(105,120));ap.add_argument('--library',type=Path);ap.add_argument('--output',type=Path)
 args=ap.parse_args()
 if args.generate_only:
  print(json.dumps({'extra_cases':list(generate())}));return 0
 if not(args.library and args.output and args.angle):ap.error('--angle, --library and --output required')
 from run import run_case
 specs=json.loads((HERE/'extra_angles/manifest.json').read_text())['cases']
 results=[run_case(name,spec,args.library,args.output,frames_every=10) for name,spec in specs.items() if name.startswith(f'angle{args.angle}_')]
 (args.output/f'angle{args.angle}_summary.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
 return 0 if all(r['passed'] for r in results) else 1
if __name__=='__main__':sys.exit(main())
