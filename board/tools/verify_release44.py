"""Verify source/test/bitstream agreement before distributing firmware44."""
import hashlib
import json
import re
from pathlib import Path

root = Path(__file__).resolve().parents[2]
validation = root / 'validation_final'

def read(path):
    b = path.read_bytes()
    return b.decode('utf-16') if b[:2] in (b'\xff\xfe', b'\xfe\xff') else b.decode('utf-8-sig')

inputs = json.loads(read(validation / 'build_input_sha256.json'))
assert all(hashlib.sha256((root / p).read_bytes()).hexdigest() == v for p, v in inputs.items())
assert ".probe({8'd44,SW,KEY,LEDR})" in read(root / 'board/rtl/robot_board.sv')
tests = json.loads(read(validation / 'regression/result_summary.json'))
assert Path(tests['source']).resolve() == root
assert tests['all_passed'] and len(tests['tests']) == 18
assert all(v == 'PASS' for v in tests['tests'].values())
extended = json.loads(read(validation / 'corner_extended/result_summary.json'))
assert extended['all_passed']
baseline = json.loads(read(validation / 'baseline_MTRX3700_Group13_odom43/result_summary.json'))
assert baseline['tests']['test_corner44_handoff'] == 'FAIL'
assert json.loads(read(root / 'validation_odom43/patch_check/result.json'))['passed']
assert 'PASS compile and' in read(validation / 'build_console.log')
output = root / 'board/quartus/output_files'
slacks = [float(s) for s in re.findall(r'^Slack\s*:\s*(-?\d+(?:\.\d+)?)',
          read(output / 'robot_board.sta.summary'), re.M)]
assert slacks and min(slacks) >= 0
digest = hashlib.sha256((output / 'robot_board.sof').read_bytes()).hexdigest()
assert digest not in ('1d410dcfee6042f91cbaf327688d23802a7c33bbf8250e45132dd66e1eecede7',
                      '47df512aefd706117b02f9143e4080267087560ccfe6382a2b70421e042dc012')
result = dict(release='turn44', firmware_id=44, based_on_firmware=43,
              quartus_compile_passed=True, timing_checks=len(slacks),
              minimum_slack_ns=min(slacks), native_tests_passed=18,
              odometry_patch_test_passed=True, total_native_tests_passed=19,
              native_all_passed=True, extended_corner_test_passed=True,
              baseline43_corner_test_failed_as_expected=True,
              sources_unchanged_during_build=True, source_config_files_checked=len(inputs),
              sof_sha256=digest, physical_red_blue_route_tested=False,
              firmware44_programming_verified=False,
              verilator_full_suite='Unavailable', distance_scale_mm_per_pixel=1.94,
              change='Ordinary corner handoff: no centering/heading requirement; near/mid single row; read-only CRNR probe',
              unchanged='Colour-guided controller, approach timing, motor amplitude, stops and image odometry from43')
(validation / 'release_result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
(validation / 'SOF_SHA256.txt').write_text(digest + '  board/quartus/output_files/robot_board.sof\n', encoding='ascii')
print(json.dumps(result, indent=2))
