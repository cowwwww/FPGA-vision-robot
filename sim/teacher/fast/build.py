from pathlib import Path
import subprocess,sys,hashlib,fcntl
here=Path(__file__).resolve().parent
root=here.parents[2]
out=Path(sys.argv[1]).resolve();out.mkdir(parents=True,exist_ok=True)
# One build at a time when scenarios share the cache.
lock=(out/'build.lock').open('w')
fcntl.flock(lock,fcntl.LOCK_EX)
if not any(mode in sys.argv[2:] for mode in ('v11', 'card_maze')):
 raise SystemExit('Use v11 (line following) or card_maze (direction cards); autonomous exploration was removed.')
top = 'v11_follow_top.sv' if 'v11' in sys.argv[2:] else 'card_top.sv'
sources=list((root/'rtl').rglob('*.sv'))+[root/'board/rtl/chassis_json_tx.sv',root/'board/rtl/course_uart_tx.sv',root/'board/rtl/explorer.sv',root/'board/rtl/mission_vision.sv',root/'board/rtl/marker_pixels.sv',here/top]
digest=hashlib.sha256(b''.join(p.read_bytes() for p in sources+[here/'bridge.cpp'])).hexdigest()
if (out/'stamp').exists() and (out/'stamp').read_text()==digest:sys.exit(0)
cmd=['verilator','--cc','--build','-j','4','--assert','-Wno-fatal','--top-module','fast_top','--Mdir',str(out),'-CFLAGS','-O3 -fPIC',*map(str,sources)]
with (out/'build.log').open('w') as log:
 subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,check=True)
inc=Path(subprocess.check_output(['verilator','--getenv','VERILATOR_ROOT'],text=True).strip())/'include'
subprocess.run(['c++','-std=c++17','-O3','-shared','-fPIC','-pthread','-I'+str(inc),'-I'+str(out),str(here/'bridge.cpp'),str(out/'Vfast_top__ALL.a'),str(inc/'verilated.cpp'),str(inc/'verilated_threads.cpp'),'-o',str(out/'robot.so')],check=True)
(out/'stamp').write_text(digest)
