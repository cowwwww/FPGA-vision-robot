"""Package the reviewed sources, SOF, timing reports and regression evidence."""
import hashlib, json, re, zipfile
from pathlib import Path
r=Path(__file__).resolve().parents[2]
v=r/'validation_v37'
out=r/'board/quartus/output_files'
summary=(out/'robot_board.sta.summary').read_text()
slacks=[float(x) for x in re.findall(r'^Slack\s*:\s*(-?\d+(?:\.\d+)?)',summary,re.M)]
assert slacks and min(slacks)>=0, 'Timing not clean; refusing release package'
log=(v/'quartus_compile.log').read_text()
assert 'Full Compilation was successful' in log, 'Incomplete compile'
for name in ('test_v35_junction','test_v35_far_corner','test_v36_near_exit','test_v37_line_recovery','test_v37_motion_quality'):
 t=(v/'regression'/(name+'.log')).read_text()
 assert 'PASS ' in t and '** Fatal' not in t and '** Error' not in t, name
sof=out/'robot_board.sof'
digest=hashlib.sha256(sof.read_bytes()).hexdigest()
(v/'release_result.json').write_text(json.dumps(dict(sof_sha256=digest,
 timing_checks=len(slacks),minimum_slack_ns=min(slacks),hardware_tested=False),indent=2))
(r/'SOF_SHA256.txt').write_text(digest+'  board/quartus/output_files/robot_board.sof\n')
skip={'db','incremental_db','work','__pycache__','.git','build'}
archive=r.with_suffix('.zip')
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for f in r.rglob('*'):
  rel=f.relative_to(r)
  if not f.is_file() or skip.intersection(rel.parts): continue
  if rel.parts[0]=='validation_v37' and f.suffix not in {'.log','.diff','.json','.png','.bin'}: continue
  z.write(f,Path(r.name)/rel)
print(json.dumps(dict(archive=str(archive),bytes=archive.stat().st_size,
 minimum_slack_ns=min(slacks),sof_sha256=digest),indent=2))


