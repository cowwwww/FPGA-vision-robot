"""Package the verified final source, native-test evidence and matching SOF."""
import hashlib
import json
import re
import zipfile
from pathlib import Path

root = Path(__file__).resolve().parents[2]
sof = root / 'board/quartus/output_files/robot_board.sof'
summary = root / 'validation_final/regression/result_summary.json'
release = root / 'validation_final/release_result.json'
tests = json.loads(summary.read_text())
assert tests['all_passed'], 'Native regression did not pass'
result = json.loads(release.read_text())
assert len(tests['tests']) == result['native_tests_passed'] == 18
assert result['odometry_patch_test_passed'] and result['total_native_tests_passed'] == 19
assert result['quartus_compile_passed'] and result['minimum_slack_ns'] >= 0
assert result['sof_sha256'] == hashlib.sha256(sof.read_bytes()).hexdigest()

def included(p):
    rel = p.relative_to(root)
    if any(x in ('db', 'incremental_db', 'work', '__pycache__', 'build') for x in rel.parts):
        return False
    if any(x.startswith('validation_v') for x in rel.parts):
        return False
    if p.suffix in ('.wlf', '.pyc') or p.name == 'transcript':
        return False
    if len(rel.parts) == 1 and (p.suffix == '.log' or re.match(r'(RELEASE_V|V\d+_|REPORT)', p.name)):
        return False
    if rel.parts[:2] == ('board', 'quartus') and len(rel.parts) == 3 and p.suffix in ('.log', '.txt'):
        return False
    if rel.parts[0].startswith(('validation_final','validation_odom43')) and p.suffix not in ('.log', '.json', '.txt'):
        return False
    return p.name != 'SHA256SUMS.json'

files = sorted(p for p in root.rglob('*') if p.is_file() and included(p))
hashes = {p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
(root / 'SHA256SUMS.json').write_text(json.dumps(hashes, indent=2), encoding='utf-8')
files.append(root / 'SHA256SUMS.json')
out = root.parent / (root.name + '.zip')
with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED, compresslevel=9) as z:
    for p in files:
        z.write(p, (Path(root.name) / p.relative_to(root)).as_posix())
with zipfile.ZipFile(out) as z:
    assert z.testzip() is None
    for name, digest in hashes.items():
        assert hashlib.sha256(z.read(root.name + '/' + name)).hexdigest() == digest, name
digest = hashlib.sha256(out.read_bytes()).hexdigest()
(out.with_suffix('.zip.sha256')).write_text(digest + '  ' + out.name + '\n', encoding='ascii')
print(json.dumps({'zip': str(out), 'files': len(files), 'bytes': out.stat().st_size,
                  'sha256': digest, 'all_entry_hashes_verified': True}, indent=2))
