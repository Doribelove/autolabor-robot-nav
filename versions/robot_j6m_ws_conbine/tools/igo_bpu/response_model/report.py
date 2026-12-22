#!/usr/bin/env python3
"""Aggregate saved evidence and build portable offline plots/replay."""
import argparse,importlib.util,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3]
COLORS=dict(baseline='#1767ad',full='#df711b',speed='#20936b')
LABELS=dict(baseline='Current physics',full='Speed + steering residual',speed='Speed residual only')

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);a=ap.parse_args();r=a.root.resolve();figdir=r/'figures';figdir.mkdir(exist_ok=True)
    training=json.loads((r/'training.json').read_text());prediction=json.loads((r/'prediction_validation.json').read_text())
    closed={}
    for f in (r/'closed_loop').glob('*/summary.json'):closed[f.parent.name]=json.loads(f.read_text())
    board={}
    for f in (r/'board').glob('hbm_int16_*/results/summary.json'):
        s=json.loads(f.read_text());board[str(s['rows'])]=s
    summary=dict(training=training,prediction=prediction,closed_loop=closed,board=board,
                 conclusion='experimental only: nonuniform closed-loop benefits, no production replacement',
                 production_changed=False,real_vehicle_tested=False)
    if (r/'board/solver_results.json').exists():summary['solver']=json.loads((r/'board/solver_results.json').read_text())
    (r/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    fig,axes=plt.subplots(1,2,figsize=(12,4.2))
    for axis,kind in zip(axes,['one_step','recursive']):
        for j,mode in enumerate(COLORS):
            vals=[p[kind][mode]['rmse'][0]for p in prediction];axis.bar(np.arange(len(vals))+(j-1)*.25,vals,.25,label=LABELS[mode],color=COLORS[mode])
        axis.set_xticks(range(4));axis.set_xticklabels(['Route 1','Route 2','Repair 7 m','Repair 90 deg']);axis.set_ylabel('Speed RMSE (m/s)');axis.set_title('Held-out one-step forecast'if kind=='one_step'else'Held-out recursive forecast (2 s)');axis.grid(axis='y',alpha=.25)
    axes[0].legend(fontsize=8);fig.tight_layout();fig.savefig(figdir/'prediction_error.png',dpi=170);plt.close(fig)
    names=['leg2_stall','yaw90_stall','straight7','fixed_reverse2'];fig,axes=plt.subplots(1,2,figsize=(12,4.4))
    for ax,plant in zip(axes,['nominal','slow_response']):
        for j,mode in enumerate(COLORS):
            vals=[next(x['duration'] for x in closed[mode]if x['name']==name and x['plant_name']==plant)for name in names]
            ax.bar(np.arange(4)+(j-1)*.25,vals,.25,label=LABELS[mode],color=COLORS[mode])
        ax.set_xticks(range(4));ax.set_xticklabels(['Route 2 end','90 deg end','7 m forward','2 m reverse']);ax.set_ylabel('Time to stop inside goal tolerance (s)');ax.set_title(plant+' independent plant / seed 17');ax.grid(axis='y',alpha=.25)
    axes[0].legend(fontsize=8);fig.tight_layout();fig.savefig(figdir/'closed_loop.png',dpi=170);plt.close(fig)
    if board:
        fig,ax=plt.subplots(figsize=(7.4,4.4));ns=sorted(map(int,board))
        for method,label in [('cpp_cpu','C++ CPU'),('numpy','NumPy CPU'),('cpp_bpu','C++ resident BPU'),('python_bpu','Python -> resident BPU')]:
            ax.plot(ns,[board[str(n)]['timings'][method]['p50']for n in ns],'-o',label=label)
        ax.set_xscale('log',base=2);ax.set_yscale('log');ax.set_xticks(ns);ax.set_xticklabels(ns);ax.set_xlabel('Independent response predictions per submission');ax.set_ylabel('Complete model call P50 (ms)');ax.grid(alpha=.25);ax.legend();fig.tight_layout();fig.savefig(figdir/'board_scaling.png',dpi=180);plt.close(fig)
    # Offline interactive replay: all coordinates are simulated, never publishes.
    spec=importlib.util.spec_from_file_location('inputs',ROOT/'validation/igo_highspeed_20261111/run.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);cases=mod.make_cases();view={}
    for plant in ['nominal','slow_response']:
        for name in names:
            c=next(x for x in cases if x['name']==name);paths={}
            for mode in COLORS:
                d=json.loads((r/'closed_loop'/mode/plant/(name+'.json')).read_text());paths[mode]=dict(summary=d['summary'],states=[q['state']for q in d['rows']if'cmd'in q]+[d['summary']['end']],dt=d['config'][11])
            xy=np.concatenate([np.array(p['states'])[:,:2]for p in paths.values()]);lo=xy.min(0)-2;hi=xy.max(0)+2
            gy,gx=np.where(c['costs']>=253);g=c['grid'];obs=np.column_stack((g['origin_x']+(gx+.5)*g['resolution'],g['origin_y']+(gy+.5)*g['resolution']));obs=obs[np.all((obs>=lo)&(obs<=hi),axis=1)]
            view[plant+'/'+name]=dict(paths=paths,goal=c['reference'][-1][:3],bounds=[lo.tolist(),hi.tolist()],obstacles=obs.tolist(),resolution=g['resolution'],footprint=c['footprint'])
    template=Path(__file__).with_name('replay.html').read_text();html=template.replace('__DATA__',json.dumps(view,separators=(',',':')))
    (r/'IGO_response_comparison.html').write_text(html,encoding='utf-8')
    print(json.dumps(dict(closed_loop_cases=sum(map(len,closed.values())),board_shapes=sorted(map(int,board)),report=str(r/'summary.json'))))
if __name__=='__main__':main()
