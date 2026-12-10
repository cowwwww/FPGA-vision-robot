"""Verify the separate 105/120-degree probes against the supplied V31 library."""
from pathlib import Path
import argparse,hashlib,json,subprocess,sys
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('output',type=Path)
parser.add_argument('--library',type=Path,required=True)
args=parser.parse_args()
out=args.output
library=args.library
specs=json.loads((HERE/'extra_angles/manifest.json').read_text(encoding='utf-8'))['cases']
source=json.loads((library.parent/'source_hashes.json').read_text(encoding='utf-8'))
runner={p.name:sha(p) for p in (HERE/'run.py',HERE/'ground_patches.py')}
results=[];errors=[]
for name in specs:
 p=out/name/'summary.json'
 if not p.exists():errors.append(name+': missing completed result');continue
 r=json.loads(p.read_text(encoding='utf-8'));results.append(r)
 if not r['passed']:errors.append(name+': '+'; '.join(r['failures']))
 if r['source_hashes']!=source:errors.append(name+': source mismatch')
 if r['runner_hashes']!=runner:errors.append(name+': runner mismatch')
 if not r.get('complete_test_duration',False):errors.append(name+': incomplete duration')
 for path,digest in r['world_hashes'].items():
  if sha(HERE/path)!=digest:errors.append(name+': changed world '+path)
manifest={'scope':'Additional actual vehicle heading changes of 105/120 degrees',
          'passed':not errors,'complete':len(results)==len(specs),'expected_cases':len(specs),
          'completed_cases':len(results),'passed_cases':sum(r['passed'] for r in results),
          'errors':errors,'library':str(library.resolve()),'library_sha256':sha(library),
          'source_hashes':source,'runner_hashes':runner,'extra_driver_sha256':sha(HERE/'extra_angles.py'),
          'extra_world_manifest_sha256':sha(HERE/'extra_angles/manifest.json'),
          'teacher_model_hashes':{str(p.relative_to(ROOT)):sha(p) for p in
             (ROOT/'sim/teacher/course/tools/loop.py',ROOT/'sim/teacher/course/tools/world_file.py')},
          'results':[{'case':r['case'],'passed':r['passed'],'choices':r['metrics']['choices'],
                      'turns':r['metrics']['turns'],'max_track_error_m':r['metrics']['max_track_error_m'],
                      'summary_sha256':sha(out/r['case']/'summary.json')} for r in results]}
(out/'EXTRA_MANIFEST.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
subprocess.check_call([sys.executable,str(HERE/'report.py'),str(out)])
print(json.dumps({k:manifest[k] for k in ('passed','complete','completed_cases','passed_cases','errors')}))
sys.exit(0 if not errors else 1)
