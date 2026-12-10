"""Static course/trajectory previews from simulator ground truth."""
from pathlib import Path
import argparse,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE=Path(__file__).resolve().parent
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--run',type=Path);args=ap.parse_args()
    geo_path=HERE/'geometry.json'
    if args.run:
        specs=json.loads((HERE/'scenarios.json').read_text())
        spec=specs.get(args.run.name,{})
        geo_path=HERE/spec.get('geometry','geometry.json')
    geo=json.loads(geo_path.read_text());fig,ax=plt.subplots(figsize=(8,10),layout='constrained')
    for name,path in geo['paths'].items():
        ax.plot(*zip(*path),color='#777f84',linewidth=5,solid_capstyle='round')
    if 'correct_route' in geo:
        ax.plot(*zip(*geo['correct_route']['polyline']),color='#2a7e83',linewidth=2,label='Intended route')
    for name,(x,y) in geo['junctions'].items():
        ax.scatter(x,y,s=95,c='white',edgecolors='#223849',zorder=5)
        ax.annotate(name,(x,y),xytext=(8,5),textcoords='offset points',fontsize=12)
    labels=[]
    if 'start' in geo:labels.append(('START',geo['start']['xy'],'#286f78'))
    if geo.get('goal'):labels.append(('GREEN → stop',geo['goal'],'#19993a'))
    if 'correct_route' in geo:
        labels += [('BLUE → left',geo['instruction_centres']['J1'],'#153de0'),
                   ('RED → right',geo['instruction_centres']['J2'],'#e02020')]
    for label,xy,col in labels:
        ax.scatter(*xy,s=125,color=col,zorder=7)
        ax.annotate(label,xy,xytext=(8,-18),textcoords='offset points',fontsize=10)
    if args.run:
        import csv
        with (args.run/'path.csv').open() as f:rows=list(csv.DictReader(f))
        ax.plot([float(r['x_m']) for r in rows],[float(r['y_m']) for r in rows],color='#e86a27',lw=2,label='Simulated axle')
        summary=json.loads((args.run/'summary.json').read_text())
        if summary['metrics']['last_rtl']['green_seen']:
            ax.scatter(float(rows[-1]['x_m']),float(rows[-1]['y_m']),s=65,marker='s',color='#19993a',
                       zorder=8,label='Green stop')
    ax.set_aspect('equal');ax.set_xlabel('x (m)\nSimulator ground truth, not firmware route mapping.');ax.set_ylabel('y (m)');ax.grid(alpha=.15);ax.legend(loc='upper left')
    ax.set_title((args.run.name if args.run else 'Five-junction sketch: normalized geometry')+'\nAssumed dimensions; intended-route turns ≤90°')
    fig.savefig((args.run/'path_ground_truth.png') if args.run else HERE/'geometry.png',dpi=160)
if __name__=='__main__':main()
