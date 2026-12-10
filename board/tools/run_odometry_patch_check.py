"""Exercise the real camera matcher using the motion configuration in robot_board."""
import argparse,json,re,subprocess
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--label',default='patch_check')
a=p.parse_args()
root=Path(__file__).resolve().parents[2]
out=root/'validation_odom43'/a.label
out.mkdir(parents=True,exist_ok=True)
board=(root/'board/rtl/robot_board.sv').read_text()
m=re.search(r'camera_motion\s*#\((.*?)\)\s+motion\s*\(',board,re.S)
assert m, 'Board motion configuration not found'
(out/'board_motion_config.svh').write_text('`define BOARD_MOTION_CONFIG '+m.group(1).replace('\n',' ')+'\n')
fixture=root/'board/tb/odometry_recorded_floor.hex'
assert fixture.exists()
(out/'recorded_floor.hex').write_bytes(fixture.read_bytes())
bin=Path('C:/intelFPGA_lite/18.1/modelsim_ase/win32aloem')
def run(tool,args):
 r=subprocess.run([str(bin/(tool+'.exe')),*map(str,args)],cwd=out,capture_output=True,text=True,timeout=300)
 text=r.stdout+r.stderr
 (out/(tool+'.log')).write_text(text)
 return r.returncode==0 and not re.search(r'\*\* (?:Error|Fatal)',text),text
ok,text=run('vlib',['work']);assert ok,text
ok,text=run('vlog',['-sv','+incdir+.',*[root/'rtl/vision'/f for f in ('camera_motion.sv','image_translation_sad.sv','motion_result.sv')],root/'board/tb/test_odometry_floor_patch.sv']);assert ok,text
ok,text=run('vsim',['-c','work.test_odometry_floor_patch','-do','run -all; quit -code 0'])
ok=bool(ok and 'PASS board odometry:' in text)
(out/'result.json').write_text(json.dumps(dict(passed=ok,board_motion_parameters=m.group(1)),indent=2))
print(text)
raise SystemExit(0 if ok else 1)
