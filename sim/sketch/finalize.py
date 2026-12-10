"""Verify final scenario provenance and produce a reproducible result manifest."""
from pathlib import Path
import argparse,hashlib,json,subprocess,sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def main():
 ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);ap.add_argument('--library',type=Path,required=True);args=ap.parse_args()
 specs=json.loads((HERE/'scenarios.json').read_text());source=json.loads((args.library.parent/'source_hashes.json').read_text())
 errors=[];results=[];runner={p.name:sha(p) for p in (HERE/'run.py',HERE/'ground_patches.py')}
 for name,spec in specs.items():
  p=args.output/name/'summary.json'
  if not p.exists():errors.append(name+': missing completed result');continue
  result=json.loads(p.read_text());results.append(result)
  if result['source_hashes']!=source:errors.append(name+': RTL/harness source hashes differ from frozen library')
  if result.get('runner_hashes')!=runner:errors.append(name+': runner hashes differ')
  for relative,digest in result.get('world_hashes',{}).items():
   if sha(HERE/relative)!=digest:errors.append(name+': changed world source '+relative)
  if not result.get('complete_test_duration',False):errors.append(name+': diagnostic duration is not a complete scenario')
  if not result['passed']:errors.append(name+': '+ '; '.join(result['failures']))
 manifest={'complete':len(results)==len(specs),'passed':not errors,'expected_cases':len(specs),
           'completed_cases':len(results),'passed_cases':sum(r['passed'] for r in results),'errors':errors,
           'library':str(args.library.resolve()),'library_sha256':sha(args.library),'rtl_source_hashes':source,
           'runner_hashes':runner,'scenario_index_sha256':sha(HERE/'scenarios.json'),
           'teacher_model_hashes':{str(p.relative_to(ROOT)):sha(p) for p in
              (ROOT/'sim/teacher/course/tools/loop.py',ROOT/'sim/teacher/course/tools/world_file.py')},
           'case_summary_sha256':{r['case']:sha(args.output/r['case']/'summary.json') for r in results},
           'scope':'Rendered RGB camera -> actual RTL vision/control/UART PWM -> teacher chassis. Dimensions and physical response are model assumptions.'}
 (args.output/'FINAL_MANIFEST.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
 subprocess.check_call([sys.executable,str(HERE/'report.py'),str(args.output)])
 full=next((r for r in results if r['case']=='full_correct'),None)
 if full:
  history=json.loads((args.output/'full_correct/rtl.json').read_text())
  green=next((r['t_s'] for r in history if r['green_seen']),None)
  manifest['full_course']={'choices':full['metrics']['choices'],'exit_progress':full['metrics'].get('exit_progress'),
                           'first_green_seen_s':green,'last':full['metrics']['last'],
                           'green_stop_motion':full['metrics'].get('green_stop_motion'),
                           'max_track_error_m':full['metrics']['max_track_error_m']}
  (args.output/'FINAL_MANIFEST.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
  report=args.output/'REPORT.md';body=report.read_text(encoding='utf-8')
  text=f'Frozen library: `{args.library.parent.name}`. Provenance checks: '+('PASS' if not errors else 'FAIL')+'.\n\n'
  text+=f'Completed {len(results)}/{len(specs)} scenarios; {sum(r["passed"] for r in results)} passed.\n\n'
  if full['passed']:text+=f'Full route accepted {full["metrics"]["choices"]}, detected green at {green:.3f}s and stayed stopped through 65s.\n\n'
  report.write_text(body.replace('\n\n','\n\n'+text,1),encoding='utf-8')
 print(json.dumps({k:manifest[k] for k in ('passed','complete','completed_cases','passed_cases','errors')}))
 return 0 if not errors else 1
if __name__=='__main__':sys.exit(main())
