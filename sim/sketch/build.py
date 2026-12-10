from pathlib import Path
import subprocess,sys,hashlib,fcntl,json
here=Path(__file__).resolve().parent;root=here.parents[1]
sources=sorted((root/'rtl').rglob('*.sv'))+[root/'board/rtl'/n for n in
 ('chassis_json_tx.sv','course_uart_tx.sv','explorer.sv','branch_arm_tracker.sv','mission_vision.sv','marker_pixels.sv')]+[here/'real_top.sv']
files=sources+[here/'bridge.cpp',Path(__file__).resolve()]
# Freeze the input bytes before hashing/compilation. Parallel reviews can edit
# the working tree while a long C++ build runs; its manifest must still describe
# exactly the source Verilator compiled, never a later working-tree revision.
inputs={p:p.read_bytes() for p in files}
digest=hashlib.sha256(b''.join(inputs[p] for p in files)).hexdigest()
cache=Path(sys.argv[1] if len(sys.argv)>1 else '/tmp/group13_sketch_obj')/digest[:16]
cache.mkdir(parents=True,exist_ok=True)
lock=(cache/'build.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
if not (cache/'robot.so').exists():
 for p,data in inputs.items():
  target=cache/'source'/p.relative_to(root);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(data)
 frozen=[cache/'source'/p.relative_to(root) for p in sources]
 with (cache/'build.log').open('w') as log:
  subprocess.run(['verilator','--cc','--build','-j','4','--assert','-Wno-fatal','--top-module','fast_top',
   '--Mdir',str(cache),'-CFLAGS','-O3 -fPIC',*map(str,frozen)],stdout=log,stderr=subprocess.STDOUT,check=True)
 inc=Path(subprocess.check_output(['verilator','--getenv','VERILATOR_ROOT'],text=True).strip())/'include'
 subprocess.run(['c++','-std=c++17','-O3','-shared','-fPIC','-pthread','-I'+str(inc),'-I'+str(cache),
  str(cache/'source'/ (here/'bridge.cpp').relative_to(root)),str(cache/'Vfast_top__ALL.a'),str(inc/'verilated.cpp'),str(inc/'verilated_threads.cpp'),
  '-o',str(cache/'robot.so')],check=True)
 (cache/'source_hashes.json').write_text(json.dumps({str(p.relative_to(root)):hashlib.sha256(inputs[p]).hexdigest() for p in files},indent=2))
print(cache/'robot.so')
