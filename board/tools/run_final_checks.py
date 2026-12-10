"""Native behavioural checks; never accesses hardware. Python 3 + ModelSim."""
import argparse
import json
import re
import shutil
import subprocess
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('--source', type=Path, help='Run final tests against another source tree')
p.add_argument('--tops', nargs='+')
p.add_argument('--label', default='regression', help='Isolated evidence directory')
p.add_argument('--modelsim', type=Path, default=Path('C:/intelFPGA_lite/18.1/modelsim_ase/win32aloem'))
a = p.parse_args()
root = Path(__file__).resolve().parents[2]
src = (a.source or root).resolve()
out = root / 'validation_final' / ('baseline_' + src.name if a.source else a.label)
out.mkdir(parents=True, exist_ok=True)
tops = a.tops or [
    'test_final_junction', 'test_v35_far_corner', 'test_v36_near_exit',
    'test_v37_motion_quality', 'test_v38_real_frame', 'test_v38_visible_line',
    'test_v39_bottom_stop', 'test_image_distance_display',
    'test_final_shallow_fork', 'test_v40_tracker_handoff',
    'test_final_search', 'test_final_guided_search', 'test_final_second_fork',
    'test_final_card_reappearance', 'test_final_deadline_handoff', 'test_visible_turn_recovery', 'test_v39_turn_preserved',
    'test_corner44_handoff', 'test_fork45_capture', 'test_fork45_straight',
    'test_stop_latency_meter', 'test_stop_latency_display', 'test_stop_latency_transport',
]

def run(tool, args, log):
    r = subprocess.run([str(a.modelsim / (tool + '.exe')), *map(str, args)],
                       cwd=out, capture_output=True, text=True, timeout=300)
    output = r.stdout + r.stderr
    (out / log).write_text(output, encoding='utf-8')
    if r.returncode or re.search(r'\*\* (?:Error|Fatal)', output):
        raise RuntimeError(output)
    return output

shutil.copyfile(root / 'board/tb/v38_stuck4_frame.hex', out / 'real_frame.hex')
shutil.copyfile(root / 'board/tb/fork45_real_frame.hex', out / 'fork45_real_frame.hex')
shutil.copyfile(root / 'board/tb/fork45_straight_frame.hex', out / 'fork45_straight_frame.hex')
run('vlib', ['work'], 'vlib.log')
sources = []
for f in sorted((src / 'rtl').rglob('*.sv')):
    s = f.read_text()
    declarations = []
    if f.name == 'robot_core.sv':
        for name in ('shape_full', 'corner_safe', 'corner_blocked'):
            s = s.replace('wire ' + name + '=', 'assign ' + name + '=')
            declarations.append('wire ' + name + ';')
        s = s.replace('logic obstacle,sensor_fault,nav_inhibit;', '')
        declarations.append('logic obstacle,sensor_fault,nav_inhibit;')
    if f.name == 'line_detector.sv':
        for decl in ('logic [2:0] auto_ready;',
                     'logic active,bad,have_end,polarity,frame_robust;',
                     'logic [7:0] frame_threshold;'):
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
sources += [src / 'board/rtl' / (name + '.sv') for name in
            ('explorer', 'mission_vision', 'branch_arm_tracker', 'image_distance_display', 'fork_path45', 'stop_latency_meter', 'chassis_json_tx', 'course_uart_tx')]
sources += [root / 'board/tb' / (top + '.sv') for top in tops]
run('vlog', ['-sv', '+define+VERILATOR', *sources], 'vlog.log')
results = {}
for top in tops:
    try:
        output = run('vsim', ['-c', 'work.' + top, '-do', 'run -all; quit -code 0',
                             '-l', top + '.transcript.log'], top + '.log')
        if 'PASS ' not in output:
            raise RuntimeError('Missing PASS\n' + output)
        results[top] = 'PASS'
        print(top + ': PASS', flush=True)
    except (RuntimeError, subprocess.TimeoutExpired) as e:
        results[top] = 'FAIL'
        print(top + ': FAIL\n' + str(e), flush=True)
(out / 'result_summary.json').write_text(json.dumps(
    {'source': str(src), 'tests': results, 'all_passed': all(x == 'PASS' for x in results.values())},
    indent=2), encoding='utf-8')
raise SystemExit(0 if all(x == 'PASS' for x in results.values()) else 1)



