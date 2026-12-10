"""Wait for this build's success, verify evidence, program firmware45, read back.
Does not write start controls or start the motors.
"""
from pathlib import Path
import hashlib,json,re,subprocess,time

root=Path(__file__).resolve().parents[2]
out=root/'validation_final'
quartus=Path('C:/intelFPGA_lite/18.1/quartus/bin64')
def read(p):
    b=p.read_bytes()
    return b.decode('utf-16') if b[:2] in (b'\xff\xfe',b'\xfe\xff') else b.decode('utf-8-sig',errors='replace')
def run(name,args,log):
    p=subprocess.run([str(quartus/name),*map(str,args)],capture_output=True,text=True,timeout=180)
    s=p.stdout+p.stderr;(out/log).write_text(s,encoding='utf-8')
    if p.returncode or re.search(r'Error \(',s):raise RuntimeError(s[-5000:])
    print(s[-3500:],flush=True)
    return s

deadline=time.monotonic()+2400
print('Waiting for Quartus PASS; no programming before validation.',flush=True)
while time.monotonic()<deadline:
    log=read(out/'build_console.log')
    if 'PASS compile and' in log:break
    if 'Quartus failed with exit code' in log or 'Timing failed: minimum slack' in log:
        raise RuntimeError('Build failed; board left unchanged')
    time.sleep(3)
else:raise TimeoutError('Build wait expired; board left unchanged')

inputs=json.loads(read(out/'build_input_sha256.json'))
assert all(hashlib.sha256((root/p).read_bytes()).hexdigest()==h for p,h in inputs.items())
tests=json.loads(read(out/'regression/result_summary.json'))
assert tests['all_passed'] and len(tests['tests'])==19 and Path(tests['source']).resolve()==root
assert all(v=='PASS' for v in tests['tests'].values())
base=root.parent/'MTRX3700_Group13_final_fix'
assert read(root/'board/rtl/robot_board.sv')==read(base/'board/rtl/robot_board.sv').replace("8'd42,SW,KEY,LEDR","8'd45,SW,KEY,LEDR")
for p in ('rtl/vision/camera_motion.sv','rtl/vision/image_translation_sad.sv','rtl/vision/motion_result.sv','board/rtl/image_distance_display.sv'):
    assert (root/p).read_bytes()==(base/p).read_bytes(),p
slacks=[float(s) for s in re.findall(r'^Slack\s*:\s*(-?\d+(?:\.\d+)?)',read(root/'board/quartus/output_files/robot_board.sta.summary'),re.M)]
assert slacks and min(slacks)>=0
sof=root/'board/quartus/output_files/robot_board.sof'
digest=hashlib.sha256(sof.read_bytes()).hexdigest()
result=dict(firmware=45,native_tests=19,all_native_passed=True,minimum_slack_ns=min(slacks),timing_checks=len(slacks),
            odometry_identical_to42=True,sof_sha256=digest,source_files_checked=len(inputs),programmed=False,
            physical_red_blue_route_tested=False,r6='Cancelled by user; not run on Ed')
(out/'release_result.json').write_text(json.dumps(result,indent=2)+'\n')
(root/'SOF_SHA256.txt').write_text(digest+'  board/quartus/output_files/robot_board.sof\n')
run('quartus_pgm.exe',['-m','JTAG','-c','DE-SoC [USB-1]','-o','p;'+sof.as_posix()+'@2'],'program45.log')
io=run('quartus_stp.exe',['-t',root/'board/tools/read_board_io.tcl'],'readback45.log')
assert re.search(r'^firmware_version=45\s*$',io,re.M),'Firmware readback mismatch'
assert 'LEDR3=1' in io and 'LEDR5=0' in io,'Inspect stopped/motor state'
result['programmed']=True
(out/'release_result.json').write_text(json.dumps(result,indent=2)+'\n')
run('quartus_stp.exe',['-t',root/'board/tools/read_mission.tcl'],'mission45.log')
run('quartus_stp.exe',['-t',root/'board/tools/read_guided_branch.tcl'],'guided45.log')
print('PASS firmware45 programmed and read back; stopped, motors disabled.',flush=True)
