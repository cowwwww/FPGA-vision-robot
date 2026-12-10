"""Validate this diagnostic build, program it, and verify firmware46. No start writes."""
from pathlib import Path
import hashlib,json,re,subprocess,time
root=Path(__file__).resolve().parents[2];out=root/'validation_final'
quartus=Path('C:/intelFPGA_lite/18.1/quartus/bin64')
def read(p):
    b=p.read_bytes();return b.decode('utf-16') if b[:2] in (b'\xff\xfe',b'\xfe\xff') else b.decode('utf-8-sig',errors='replace')
def run(name,args,log):
    p=subprocess.run([str(quartus/name),*map(str,args)],capture_output=True,text=True,timeout=180)
    s=p.stdout+p.stderr;(out/log).write_text(s,encoding='utf-8')
    if p.returncode or re.search(r'Error \(',s):raise RuntimeError(s[-4000:])
    print(s[-3200:],flush=True);return s
print('Waiting for firmware46 compile and full timing verification.',flush=True)
deadline=time.monotonic()+2700
while time.monotonic()<deadline:
    s=read(out/'build_console.log')
    if 'PASS compile and' in s:break
    if 'Quartus failed with exit code' in s or 'Timing failed: minimum slack' in s:raise RuntimeError('Compile/timing failed; no programming')
    time.sleep(3)
else:raise TimeoutError('Compile wait expired')
inputs=json.loads(read(out/'build_input_sha256.json'))
assert all(hashlib.sha256((root/p).read_bytes()).hexdigest()==h for p,h in inputs.items())
tests=json.loads(read(out/'stop46/result_summary.json'))
assert tests['all_passed'] and len(tests['tests'])==3 and Path(tests['source']).resolve()==root
base=root.parent/'MTRX3700_Group13_fork45'
unchanged=[]
for folder in ('rtl','board/rtl'):
    for p in (base/folder).rglob('*.sv'):
        rel=p.relative_to(base)
        if rel.as_posix()=='board/rtl/robot_board.sv':continue
        assert p.read_bytes()==(root/rel).read_bytes(),str(rel)
        unchanged.append(rel.as_posix())
slacks=[float(x) for x in re.findall(r'^Slack\s*:\s*(-?\d+(?:\.\d+)?)',read(root/'board/quartus/output_files/robot_board.sta.summary'),re.M)]
assert slacks and min(slacks)>=0
sof=root/'board/quartus/output_files/robot_board.sof';digest=hashlib.sha256(sof.read_bytes()).hexdigest()
result=dict(firmware=46,based_on=45,compile_passed=True,timing_checks=len(slacks),minimum_slack_ns=min(slacks),
            new_native_tests_passed=3,real_uart_simulated_trials=12,unchanged_existing_rtl=unchanged,
            source_files_checked=len(inputs),sof_sha256=digest,programmed=False,physical_stop_latency_trials=0,
            measurement='Synchronized KEY1 or decoded IR1 stop event to existing UART complete-zero-packet pulse; 50MHz cycles',
            display='ceiling microseconds; page8 last, pageC worst, pageA sample count',r6='Not requested; previously cancelled')
(out/'release_result.json').write_text(json.dumps(result,indent=2)+'\n')
(root/'SOF_SHA256.txt').write_text(digest+'  board/quartus/output_files/robot_board.sof\n')
run('quartus_pgm.exe',['-m','JTAG','-c','DE-SoC [USB-1]','-o','p;'+sof.as_posix()+'@2'],'program46.log')
io=run('quartus_stp.exe',['-t',root/'board/tools/read_board_io.tcl'],'readback46.log')
assert re.search(r'^firmware_version=46\s*$',io,re.M)
assert 'LEDR3=1' in io and 'LEDR5=0' in io,'Inspect board stopped state'
result['programmed']=True
(out/'release_result.json').write_text(json.dumps(result,indent=2)+'\n')
run('quartus_stp.exe',['-t',root/'board/tools/read_stop_latency.tcl'],'latency46_initial.log')
print('PASS firmware46 programmed/read back, stopped; physical latency awaits user trials.',flush=True)
