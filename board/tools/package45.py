"""Package the verified firmware45 source, bitstream and validation evidence."""
from pathlib import Path
import hashlib,json,zipfile
root=Path(__file__).resolve().parents[2]
result=json.loads((root/'validation_final/release_result.json').read_text())
assert result['firmware']==45 and result['programmed'] and result['all_native_passed']
assert result['minimum_slack_ns']>=0 and result['odometry_identical_to42']
skip={'db','incremental_db','work','__pycache__','build','.git'}
files=[]
for p in root.rglob('*'):
    rel=p.relative_to(root)
    if not p.is_file() or any(x in skip for x in rel.parts) or p.suffix in ('.wlf','.pyc','.smsg') or p.name=='SHA256SUMS.json':continue
    if 'output_files' in rel.parts and p.suffix not in ('.sof','.summary','.rpt'):continue
    files.append(p)
hashes={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
(root/'SHA256SUMS.json').write_text(json.dumps(hashes,indent=2)+'\n')
files.append(root/'SHA256SUMS.json')
dest=root.with_suffix('.zip')
with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for p in files:z.write(p,root.name+'/'+p.relative_to(root).as_posix())
with zipfile.ZipFile(dest) as z:
    assert z.testzip() is None
    for p,h in hashes.items():assert hashlib.sha256(z.read(root.name+'/'+p)).hexdigest()==h
digest=hashlib.sha256(dest.read_bytes()).hexdigest()
dest.with_suffix('.zip.sha256').write_text(digest+'  '+dest.name+'\n')
print(str(dest),len(files),'files; all archive hashes verified; SHA256',digest)
