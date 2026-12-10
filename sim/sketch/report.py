"""Aggregate independently completed scenario outputs without mistaking static parse for RTL PASS."""
from pathlib import Path
import argparse,json

def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);args=ap.parse_args()
    results=[json.loads(p.read_text()) for p in sorted(args.output.glob('*/summary.json'))]
    report={'passed':bool(results) and all(r['passed'] for r in results),'count':len(results),
            'passed_count':sum(r['passed'] for r in results),'results':results}
    (args.output/'aggregate.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    lines=['# Sketch closed-loop simulation results','',
           'Actual camera RGB pixels → RTL vision/control → transmitted UART PWM → teacher chassis.',
           'Dimensions, camera mounting and chassis response are simulation assumptions. Course geometry is ground truth, not firmware mapping.','',
           '| Scenario | Result | Accepted choices | Peak near offset (px) | Heading error at +200 ms (°) | Details |',
           '|---|---|---|---|---|---|']
    for r in results:
        handovers=[turn['handover'] for turn in r['metrics']['turns'] if 'handover' in turn]
        near=', '.join(f"{turn['max_abs_near_offset_px']:.1f}" if turn['max_abs_near_offset_px'] is not None else 'missing'
                       for turn in handovers) or '—'
        yaw=', '.join(f"{turn['heading_error_after_200ms_deg']:+.1f}" for turn in handovers) or '—'
        details='<br>'.join(r['failures']) or 'Assertions satisfied'
        lines.append(f"| {r['case']} | {'PASS' if r['passed'] else 'FAIL'} | {r['metrics']['choices']} | {near} | {yaw} | {details} |")
    (args.output/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k!='results'}))
if __name__=='__main__':main()
