"""Fit ground distance(cm)=(a*y+b)/(c*y+1) from >=3 known ruler marks.
Calibration only: does not change FPGA or claim measured robot odometry.
Example: python tools/ruler_calibrate.py --point 20:15 --point 120:7 --point 220:3 --out calibration.json
The example numbers are NOT this robot's calibration.
"""
import argparse,json
import numpy as np
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--point',action='append',required=True,help='pixel_y:distance_cm')
p.add_argument('--out',required=True)
a=p.parse_args();pts=np.array([[float(v) for v in x.split(':')] for x in a.point])
if len(pts)<3 or pts.shape[1]!=2:raise SystemExit('Need at least three distinct ruler marks')
y,d=pts.T
if min(y)<0 or max(y)>239 or len(set(y))<3:raise SystemExit('Use distinct image rows 0..239')
A=np.column_stack((y,np.ones(len(y)),-y*d))
k,_,rank,_=np.linalg.lstsq(A,d,rcond=None)
if rank<3:raise SystemExit('Degenerate ruler points')
aa,b,c=map(float,k);den=c*np.arange(240)+1
if min(den)*max(den)<=0:raise SystemExit('Invalid fit: projective pole inside image')
pred=(aa*y+b)/(c*y+1)
result={'status':'calibration candidate; validate with known physical travel before use',
 'units':'distance cm, y QVGA image row','points':pts.tolist(),'a':aa,'b':b,'c':c,
 'fit_max_error_cm':float(max(abs(pred-d))),
 'roi_y':180,'roi_local_mm_per_pixel':10*abs((aa-b*c)/(c*180+1)**2),
 'limitations':'Longitudinal local scale only; not yaw, not x/y pose; angle and height must stay fixed. Three points fit exactly and do not independently validate accuracy.'}
with open(a.out,'w') as f:json.dump(result,f,indent=2)
print(json.dumps(result,indent=2))
