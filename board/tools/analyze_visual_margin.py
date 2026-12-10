"""Read-only offline candidate analysis of recorded ODOM/OSTA samples.
Re-thresholding SAD candidates does not establish ground-truth motion.
"""
import argparse,json,re
from collections import Counter
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('log',type=Path)
p.add_argument('--start-ms',type=int,default=19000)
p.add_argument('--end-ms',type=int,default=35000)
p.add_argument('--out',type=Path)
a=p.parse_args()
def field(v,s,w,signed=False):
 n=(v>>s)&((1<<w)-1)
 return n-(1<<w) if signed and n&(1<<(w-1)) else n
samples=[]
for m in re.finditer(r'VO t_ms=(\d+) packed=(\d+) stats=(\d+)',a.log.read_text(encoding='utf-8-sig')):
 t,v,q=map(int,m.groups())
 r={'t_ms':t}
 for name,s,w,sg in [('x',140,32,1),('y',108,32,1),('dx',102,6,1),('dy',96,6,1),('ref',80,16,0),('current',64,16,0),('best',48,16,0),('second',32,16,0),('contrast',24,8,0),('dropped',8,16,0),('accepted_now',6,1,0),('rejected_now',5,1,0),('tracking',4,1,0),('continuity_lost',3,1,0),('boundary',1,1,0),('match_valid',0,1,0)]:r[name]=field(v,s,w,sg)
 r.update(accepted_results=field(q,64,32),rejected_results=field(q,32,32),gross_y=field(q,0,32))
 r['margin']=r['second']-r['best'];samples.append(r)
def unique(rows):
 seen=set();out=[]
 for r in rows:
  key=(r['ref'],r['current'])
  if key not in seen:out.append(r);seen.add(key)
 return out
def base(r):return r['current']==((r['ref']+1)&65535) and not r['boundary'] and r['contrast']>=32 and r['best']<=5120
thresholds={str(t):(lambda r,t=t:t) for t in (64,128,256,512)}
thresholds['adaptive_max64_best_div8']=lambda r:max(64,r['best']//8)
def metrics(rows):
 out={}
 for name,threshold in thresholds.items():
  accepted=[r for r in rows if base(r) and r['margin']>=threshold(r)]
  out[name]={'observed_pairs':len(rows),'candidate_accepted':len(accepted),'acceptance_percent':round(100*len(accepted)/len(rows),2) if rows else None,
   'candidate_net_y':sum(r['dy'] for r in accepted),'candidate_abs_y':sum(abs(r['dy']) for r in accepted),'candidate_net_x':sum(r['dx'] for r in accepted),
   'candidate_negative_y_pairs':sum(r['dy']<0 for r in accepted),'candidate_abs_dy_ge5_pairs':sum(abs(r['dy'])>=5 for r in accepted),
   'max_abs_dy':max((abs(r['dy']) for r in accepted),default=0),
   'max_abs_dx':max((abs(r['dx']) for r in accepted),default=0),
   'max_dy_change_between_adjacent_accepted_frame_ids':max((abs(b['dy']-c['dy']) for c,b in zip(accepted,accepted[1:]) if ((b['current']-c['current'])&65535)==1),default=0),
   'dy_histogram':dict(sorted(Counter(r['dy'] for r in accepted).items()))}
 return out
window=[r for r in samples if a.start_ms<=r['t_ms']<=a.end_ms]
rows=unique(window)
old=[r for r in rows if base(r) and r['margin']>=512]
rejected=[r for r in rows if base(r) and r['margin']<512]
report={'input':str(a.log.resolve()),'window_ms':[a.start_ms,a.end_ms],'warning':'Offline re-thresholding uses already-selected SAD candidates, not verified displacement or calibrated real distance. Polling may omit frame pairs.',
 'observed_unique_pairs':len(rows),'result_id_gaps':sum(((b['current']-c['current'])&65535)!=1 for c,b in zip(rows,rows[1:])),
 'threshold_comparison':metrics(rows),'rejected_by_old_512':{'count':len(rejected),'net_y':sum(r['dy'] for r in rejected),'abs_y':sum(abs(r['dy']) for r in rejected),'dy_histogram':dict(sorted(Counter(r['dy'] for r in rejected).items()))},
 'other_rejections':{'boundary':sum(bool(r['boundary']) for r in rows),'high_sad':sum(r['best']>5120 for r in rows),'low_contrast':sum(r['contrast']<32 for r in rows),'nonconsecutive_pair':sum(r['current']!=((r['ref']+1)&65535) for r in rows)},
 'per_abs_dy':[{'abs_dy':dy,'pairs':sum(abs(r['dy'])==dy for r in rows),'accepted_512':sum(abs(r['dy'])==dy for r in old),'rejected_512':sum(abs(r['dy'])==dy for r in rejected)} for dy in sorted(set(abs(r['dy']) for r in rows))],
 'largest_candidate_steps':sorted(rows,key=lambda r:(abs(r['dy']),abs(r['dx'])),reverse=True)[:8],
 'nominal_stationary_before':metrics(unique([r for r in samples if r['t_ms']<a.start_ms-1000])),
 'nominal_stationary_after':metrics(unique([r for r in samples if r['t_ms']>a.end_ms+1000]))}
if window:
 first,last=window[0],window[-1]
 report['window_board_counter_delta']={k:last[k]-first[k] for k in ('x','y','gross_y','accepted_results','rejected_results','dropped')}
 report['window_first_last']=[first,last]
out=a.out or a.log.with_suffix('.margin_analysis.json');out.write_text(json.dumps(report,indent=2))
print(json.dumps({k:report[k] for k in ('observed_unique_pairs','result_id_gaps','threshold_comparison','rejected_by_old_512','other_rejections','per_abs_dy','window_board_counter_delta')},indent=2))
print('Saved '+str(out))
