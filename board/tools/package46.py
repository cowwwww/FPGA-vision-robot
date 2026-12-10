"""Package the programmed emergency-stop measurement firmware and its evidence."""
from pathlib import Path
import hashlib,json,zipfile
r=Path(__file__).resolve().parents[2]
proof=json.loads((r/'validation_final/release_result.json').read_text())
assert proof['firmware']==46 and proof['programmed'] and proof['compile_passed']
assert proof['new_native_tests_passed']==3 and proof['minimum_slack_ns']>=0
skip={'db','incremental_db','work','__pycache__','build','.git'}
files=[]
for p in r.rglob('*'):
    rel=p.relative_to(r)
    if not p.is_file() or any(x in skip for x in rel.parts) or p.suffix in ('.wlf','.pyc','.smsg') or p.name=='SHA256SUMS.json':continue
    if 'output_files' in rel.parts and p.suffix not in ('.sof','.summary','.rpt'):continue
    files.append(p)
hashes={p.relative_to(r).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
(r/'SHA256SUMS.json').write_text(json.dumps(hashes,indent=2)+'\n');files.append(r/'SHA256SUMS.json')
dest=r.with_suffix('.zip')
with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for p in files:z.write(p,r.name+'/'+p.relative_to(r).as_posix())
with zipfile.ZipFile(dest) as z:
    assert z.testzip() is None
    for p,h in hashes.items():assert hashlib.sha256(z.read(r.name+'/'+p)).hexdigest()==h
h=hashlib.sha256(dest.read_bytes()).hexdigest();dest.with_suffix('.zip.sha256').write_text(h+'  '+dest.name+'\n')
print(str(dest),len(files),'files; all hashes verified; SHA256',h)
