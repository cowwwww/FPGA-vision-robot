"""Normalized, dimensioned interpretation of the user's five-junction sketch."""
from pathlib import Path
import json, math, sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'sim/teacher/course/tools'))
import world_file as wf

J={'J1':(0,0),'J2':(-.72,.72),'J3':(-1.30,.72),'J4':(.72,.72),'J5':(.12,1.92)}
paths={
 'start': [(-.80,-.05),(-1.15,-.75),(-.95,-1.15),(-.50,-1.15),(0,-.80),J['J1']],
 'J1_J2':[J['J1'],J['J2']],
 'J2_J3':[J['J2'],J['J3']],
 'J3_up':[J['J3'],(-1.30,1.40)],
 'J3_down':[J['J3'],(-1.30,.08)],
 'green_route':[J['J2'],(-.28,1.16),(.12,.76),(-.08,.56)],
 'J1_J4':[J['J1'],J['J4']],
 'J4_J5':[J['J4'],J['J5']],
 'right_arm':[J['J4'],(1.32,.72),(1.32,-.45),(.72,-.45),(.72,.05)],
 'top_left':[J['J5'],(-1.05,1.92)],
 'top_zigzag':[J['J5'],(.50,2.30),(1.00,1.80),(1.30,2.10)]}
COL={'blue':'#153DE0','green':'#19993A','yellow':'#F2D820','red':'#E02020'}
STRIP_LENGTH_MM=100
CENTRE_MM=100
DISTANT_CENTRE_MM=190

def angle(a,b):return math.degrees(math.atan2(b[1]-a[1],b[0]-a[0]))
def delta(a,b):return (b-a+180)%360-180
def pose(point,heading):return f'robot x_m={point[0]:.5f} y_m={point[1]:.5f} heading_deg={heading:.6f}'
def patch(name,point,heading,colour,length=STRIP_LENGTH_MM,width=24):
 return f'patch name={name} x_m={point[0]:.5f} y_m={point[1]:.5f} heading_deg={heading:.6f} length_mm={length} width_mm={width} colour={COL[colour]}'
def before(junction,heading,d=CENTRE_MM/1000):
 return (J[junction][0]-d*math.cos(math.radians(heading)),J[junction][1]-d*math.sin(math.radians(heading)))

start_heading=angle(paths['start'][0],paths['start'][1])
main_route=paths['start']+paths['J1_J2'][1:]+paths['green_route'][1:]
angles=[abs(delta(angle(a,b),angle(b,c))) for a,b,c in zip(main_route,main_route[1:],main_route[2:])]
ordinary=[(name,i,abs(delta(angle(a,b),angle(b,c)))) for name,pts in paths.items() for i,(a,b,c) in enumerate(zip(pts,pts[1:],pts[2:]),1)]
assert max(angles)<=90.0001 and max(x[2] for x in ordinary)<=90.0001
geometry={'source':'reference.jpg','units':'metres','start':{'xy':paths['start'][0],'heading_deg':start_heading},
 'junctions':J,'paths':paths,'goal':paths['green_route'][-1],
 'instruction_centres':{'J1':before('J1',90),'J2':before('J2',135)},
 'correct_route':{'polyline':main_route,'junction_choices':[{'junction':'J1','colour':'blue','turn':'left','heading_change_deg':45},
   {'junction':'J2','colour':'red','turn':'right','heading_change_deg':-90}], 'max_heading_change_deg':max(angles)},
 'ordinary_corner_angles_deg':ordinary,'assumptions':[
  'Connectivity follows the sketch; pencil spacing is not a measured course dimension.',
  'Metre coordinates are simulation assumptions. The graph spans about 2.6 by 3.5 m.',
  'Every ordinary bend and every turn on the intended start-to-green route is at most 90 degrees.',
  'J1 remains a 45-degree left/right fork rather than being silently changed into a 90-degree T.',
  'Tape width 24 mm; direction strips are 100 mm long and 24 mm wide. They cover 50 to 150 mm before the junction centre.',
  'Green stop strip is 100 by 30 mm.',
  'Camera height75mm, pitch45deg, forward offset100mm; measure on real robot before physical prediction.',
  'Physical colour strips cover tape; sketch/ground_patches.py corrects teacher floor layering without injecting RTL labels.',
  'Correction cases place the new strip in the stopped camera view; the original passed strip is behind the camera.',
  'Wrong unavailable direction waits. Wrong but available direction is obeyed, with no automatic backtracking.'
  ,'Current policy: blue left, red right, green stop, yellow ignored.'
 ]}
(HERE/'geometry.json').write_text(json.dumps(geometry,indent=2),encoding='utf-8')
worlds=HERE/'worlds';worlds.mkdir(exist_ok=True)
base=['# Normalized interpretation of reference.jpg; dimensions are explicit assumptions.',
 'camera height_m=0.075 pitch_deg=45 hfov_deg=52 fwd_m=0.10',
 'floor colour=#505050 grid=0']
for name,pts in paths.items():
 base.append(f'line name={name} points_m='+ ';'.join(f'{x:.5f},{y:.5f}' for x,y in pts)+' width_mm=24 colour=#FFFFFF')
base.append(patch('finish',geometry['goal'],225,'green',100,30))
(worlds/'base.world').write_text('\n'.join(base)+'\n',encoding='utf-8')
specs={}
def case(name,position,heading,seconds,kind,extras=(),geometry_file=None,include='base.world',**expected):
 lines=[f'include {include}',pose(position,heading),*extras,'expect never_touch=*',f'expect max_s={seconds} run_to_end=1']
 f=worlds/(name+'.world');f.write_text('\n'.join(lines)+'\n',encoding='utf-8')
 w=wf.load(str(f));assert not w.errors,(name,w.errors)
 specs[name]={'world':str(f.relative_to(HERE)).replace('\\','/'),'max_s':seconds,'kind':kind,'expected':expected}
 if geometry_file:specs[name]['geometry']=geometry_file

b1=patch('blue_J1',before('J1',90),90,'blue')
corrected_blue=patch('corrected_blue_J1',(0,.03),90,'blue')
r2=patch('red_J2',before('J2',135),135,'red')
case('full_correct',paths['start'][0],start_heading,65,'goal',[b1,r2],choices=[1,4],goal=geometry['goal'],exit_segments=['J1_J2','green_route'])
case('j1_blue',before('J1',90,.45),90,7,'exit',[b1],choice=1,junction='J1',exit_segment='J1_J2')
case('j1_red_wrong_route',before('J1',90,.45),90,7,'exit',
 [patch('wrong_red_J1',before('J1',90),90,'red')],choice=4,junction='J1',exit_segment='J1_J4',must_not_goal=True)
case('j1_yellow_ignored',before('J1',90,.45),90,5,'wait',
 [patch('ignored_yellow_J1',before('J1',90),90,'yellow')],junction='J1',ignored_colour='yellow')
case('j1_missing',before('J1',90,.45),90,5,'wait',junction='J1')
case('j1_mixed',before('J1',90,.45),90,5,'wait',[
 patch('mixed_blue',(-.006,-.10),90,'blue',100,12),patch('mixed_red',(.006,-.10),90,'red',100,12)],junction='J1',mixed_colours=['blue','red'],unavailable_card=5)
case('j1_yellow_then_blue',before('J1',90,.45),90,10,'replacement',[
 patch('ignored_yellow_J1',before('J1',90),90,'yellow'),corrected_blue,
 'event name=remove_ignored at_s=4 hide=ignored_yellow_J1',
 'event name=show_correct at_s=4 show=corrected_blue_J1'],junction='J1',choice=1,replace_at_s=4,exit_segment='J1_J2')
case('j1_missing_then_blue',before('J1',90,.45),90,10,'replacement',[
 corrected_blue,'event name=show_correct at_s=4 show=corrected_blue_J1'],junction='J1',choice=1,replace_at_s=4,exit_segment='J1_J2')
case('j2_red_to_green',before('J2',135,.45),135,20,'goal',[r2],choices=[4],goal=geometry['goal'],exit_segments=['green_route'])
case('j3_blue_left',before('J3',180,.45),180,8,'exit',
 [patch('blue_J3',before('J3',180),180,'blue')],junction='J3',choice=1,exit_segment='J3_down')
case('j3_red_right',before('J3',180,.45),180,8,'exit',
 [patch('red_J3',before('J3',180),180,'red')],junction='J3',choice=4,exit_segment='J3_up')
case('j3_yellow_ignored',before('J3',180,.45),180,5,'wait',
 [patch('yellow_J3',before('J3',180),180,'yellow')],junction='J3',ignored_colour='yellow')
case('green_priority',before('J1',90,.70),90,5,'green_stop',[
 patch('green_before_J1',before('J1',90),90,'green',100,30)],junction='J1')
case('green_with_red_priority',before('J1',90,.70),90,5,'green_stop',[
 patch('red_J1',(-.006,-.10),90,'red',100,12),
 patch('green_J1',(.008,-.10),90,'green',100,16)],junction='J1',with_red=True)

# Isolated junctions hold every physical parameter constant except exit angle.
for turn in (60,75,90):
 local={'junctions':{'J1':(0,0)},'paths':{'approach':[(0,-.75),(0,0)],
        'left':[(0,0),(1.5*math.cos(math.radians(90+turn)),1.5*math.sin(math.radians(90+turn)))],
        'right':[(0,0),(1.5*math.cos(math.radians(90-turn)),1.5*math.sin(math.radians(90-turn)))]},'goal':None}
 local_base=[base[0],base[1],base[2]]
 for name,pts in local['paths'].items():
  local_base.append(f'line name={name} points_m='+ ';'.join(f'{x:.5f},{y:.5f}' for x,y in pts)+' width_mm=24 colour=#FFFFFF')
 (worlds/f'angle{turn}_base.world').write_text('\n'.join(local_base)+'\n',encoding='utf-8')
 (worlds/f'angle{turn}_geometry.json').write_text(json.dumps(local,indent=2),encoding='utf-8')
 for side,col,choice in [('left','blue',1),('right','red',4)]:
  for centre_mm in (DISTANT_CENTRE_MM,75,CENTRE_MM,125,150) if turn==90 else (DISTANT_CENTRE_MM,CENTRE_MM):
   name=f'angle{turn}_{side}' if centre_mm==DISTANT_CENTRE_MM else (
     f'close{centre_mm}_{side}' if turn==90 else f'close100_angle{turn}_{side}')
   start_y=-.45 if centre_mm==DISTANT_CENTRE_MM else -.55
   case(name,(0,start_y),90,8,'exit',[patch('instruction',(0,-centre_mm/1000),90,col)],
        geometry_file=f'worlds/angle{turn}_geometry.json',include=f'angle{turn}_base.world',
        junction='J1',choice=choice,exit_segment=side,turn_angle_deg=turn,
        strip_length_mm=STRIP_LENGTH_MM,strip_centre_before_junction_mm=centre_mm,
        strip_edges_before_junction_mm=[centre_mm-STRIP_LENGTH_MM//2,centre_mm+STRIP_LENGTH_MM//2])
# 10cm is the existing baseline; compare 5cm/15cm at the same19cm centre distance.
for length in (50,100,150):
 case(f'strip{length}_at190',before('J1',90,.55),90,8,'exit',
      [patch('blue_J1',(0,-.19),90,'blue',length,24)],junction='J1',choice=1,exit_segment='J1_J2',
      strip_length_mm=length,strip_centre_before_junction_mm=190)

for name,turn in [('ordinary53_left',53.130102),('ordinary90_right',-90)]:
 local={'junctions':{},'paths':{'approach':[(0,-.75),(0,0)],
         'exit':[(0,0),(1.5*math.cos(math.radians(90+turn)),1.5*math.sin(math.radians(90+turn)))]},'goal':None}
 ordinary_base=[base[0],base[1],base[2]]
 for arm,pts in local['paths'].items():
  ordinary_base.append(f'line name={arm} points_m='+ ';'.join(f'{x:.5f},{y:.5f}' for x,y in pts)+' width_mm=24 colour=#FFFFFF')
 (worlds/f'{name}_base.world').write_text('\n'.join(ordinary_base)+'\n',encoding='utf-8')
 (worlds/f'{name}_geometry.json').write_text(json.dumps(local,indent=2),encoding='utf-8')
 case(name,(0,-.45),90,8,'ordinary',geometry_file=f'worlds/{name}_geometry.json',
      include=f'{name}_base.world',exit_segment='exit',turn_angle_deg=abs(turn))
(HERE/'scenarios.json').write_text(json.dumps(specs,indent=2),encoding='utf-8')

# Static simulator-ground-truth preview, not firmware route reconstruction.
def screen(p):return (90+(p[0]+1.4)*245,70+(2.4-p[1])*245)
svg=['<svg xmlns="http://www.w3.org/2000/svg" width="850" height="1020" viewBox="0 0 850 1020">',
 '<rect width="850" height="1020" fill="#f6f4ee"/>',
 '<text x="35" y="32" font-family="Arial" font-size="22">Sketch course: normalized geometry</text>',
 '<text x="35" y="54" font-family="Arial" font-size="13">Five junctions / assumed dimensions / turns on intended route at most 90 degrees</text>']
for name,pts in paths.items():
 svg.append('<polyline points="'+' '.join(f'{x:.1f},{y:.1f}' for x,y in map(screen,pts))+'" fill="none" stroke="#414b56" stroke-width="8" stroke-linejoin="round"/>')
svg.append('<polyline points="'+' '.join(f'{x:.1f},{y:.1f}' for x,y in map(screen,main_route))+'" fill="none" stroke="#5c8b8f" stroke-width="3"/>')
for name,p in J.items():
 x,y=screen(p);svg.append(f'<circle cx="{x}" cy="{y}" r="7" fill="#fff" stroke="#152638" stroke-width="2"/><text x="{x+12}" y="{y+5}" font-family="Arial" font-size="17">{name}</text>')
for label,p,col in [('START',paths['start'][0],'#226970'),('GREEN: stop',geometry['goal'],COL['green']),('BLUE: left',before('J1',90),COL['blue']),('RED: right',before('J2',135),COL['red'])]:
 x,y=screen(p);svg.append(f'<circle cx="{x}" cy="{y}" r="9" fill="{col}" stroke="#343434"/><text x="{x+14}" y="{y+5}" font-family="Arial" font-size="14">{label}</text>')
svg+=['<text x="35" y="992" font-family="Arial" font-size="13">Correct instructions: J1 blue-left, J2 red-right, then stop at green. No automatic backtracking.</text>','</svg>']
(HERE/'geometry.svg').write_text('\n'.join(svg),encoding='utf-8')
print(json.dumps({'worlds':len(specs),'junctions':len(J),'max_correct_route_turn_deg':max(angles),'worlds_parse':'PASS'}))
