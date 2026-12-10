"""Bundle the exact V39 build with targeted verification and captured evidence."""
import hashlib, json, re, zipfile
from pathlib import Path
root=Path(__file__).resolve().parents[2]
v=root/'validation_v39'; out=root/'board/quartus/output_files'
log=(v/'quartus_compile.log').read_text()
assert 'Full Compilation was successful' in log, 'Compilation incomplete'
slacks=[float(x) for x in re.findall(r'^Slack\s*:\s*(-?\d+(?:\.\d+)?)',(out/'robot_board.sta.summary').read_text(),re.M)]
assert slacks and min(slacks)>=0, 'Timing failed'
summary=json.loads((v/'result_summary.json').read_text())
for name in summary['tests']:
    t=(v/'regression'/(name+'.log')).read_text()
    assert 'PASS ' in t and not re.search(r'\*\* (?:Error|Fatal)',t),name
for name,digest in json.loads((v/'source_sha256.json').read_text()).items():
    assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
sof=out/'robot_board.sof'; digest=hashlib.sha256(sof.read_bytes()).hexdigest()
release=dict(full_compilation='PASS',timing_checks=len(slacks),minimum_slack_ns=min(slacks),sof_sha256=digest,physical_driving_verified=False)
release['programming_verified']=((v/'program.log').exists() and
    'Configuration succeeded' in (v/'program.log').read_text() and
    (v/'after_program_board.log').exists() and
    'firmware_version=39' in (v/'after_program_board.log').read_text())
(v/'release_result.json').write_text(json.dumps(release,indent=2))
(root/'SOF_SHA256.txt').write_text(digest+'  board/quartus/output_files/robot_board.sof\n')
source_manifest={str(f.relative_to(root)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
    for folder in ('rtl','board/rtl','board/quartus') for f in (root/folder).glob('**/*')
    if f.is_file() and f.suffix in {'.sv','.v','.qsf','.qpf','.sdc'}
    and not {'db','incremental_db','output_files'}.intersection(f.relative_to(root).parts)}
(root/'SHA256SUMS.json').write_text(json.dumps(source_manifest,indent=2))
archive=root.with_suffix('.zip')
skip={'db','incremental_db','work','__pycache__','.git','build'}
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for f in root.rglob('*'):
        rel=f.relative_to(root)
        if f.is_file() and not skip.intersection(rel.parts):z.write(f,Path(root.name)/rel)
print(json.dumps(dict(archive=str(archive),**release),indent=2))
