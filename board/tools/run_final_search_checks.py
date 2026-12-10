"""Native ModelSim bounded-search regression; no hardware operations."""
import argparse
import re
import subprocess
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('--label', default='regression')
p.add_argument('--modelsim', type=Path, default=Path('C:/intelFPGA_lite/18.1/modelsim_ase/win32aloem'))
a = p.parse_args()
root = Path(__file__).resolve().parents[2]
out = root / 'validation_final_search' / a.label
out.mkdir(parents=True, exist_ok=True)

def run(tool, args):
    r = subprocess.run([str(a.modelsim / (tool + '.exe')), *map(str, args)], cwd=out, capture_output=True, text=True)
    output = r.stdout + r.stderr
    (out / (tool + '.log')).write_text(output)
    if r.returncode or re.search(r'\*\* (?:Error|Fatal)', output):
        raise RuntimeError(output)
    return output

run('vlib', ['work'])
sources = []
for f in sorted((root / 'rtl').rglob('*.sv')):
    s = f.read_text()
    declarations = []
    if f.name == 'robot_core.sv':
        for name in ('shape_full', 'corner_safe', 'corner_blocked'):
            s = s.replace('wire ' + name + '=', 'assign ' + name + '=')
            declarations.append('wire ' + name + ';')
        s = s.replace('logic obstacle,sensor_fault,nav_inhibit;', '')
        declarations.append('logic obstacle,sensor_fault,nav_inhibit;')
    if f.name == 'line_detector.sv':
        for decl in ('logic [2:0] auto_ready;', 'logic active,bad,have_end,polarity,frame_robust;', 'logic [7:0] frame_threshold;'):
            s = s.replace(decl, '')
            declarations.append(decl)
        s = s.replace('wire ordered=', 'assign ordered=')
        declarations.append('wire ordered;')
    if declarations:
        pos = s.index('\n);') + 4
        s = s[:pos] + '\n' + '\n'.join(declarations) + '\n' + s[pos:]
        f = out / f.name
        f.write_text(s)
    sources.append(f.resolve())
run('vlog', ['-sv', '+define+VERILATOR', *sources, root / 'board/tb/test_final_search.sv'])
result = run('vsim', ['-c', 'work.test_final_search', '-do', 'run -all; quit -code 0', '-l', 'test_final_search.log'])
if 'PASS FINAL' not in result:
    raise RuntimeError(result)
print('test_final_search: PASS')
