#!/usr/bin/env python3
"""Aggregate only completed five-round order-control series with fixed protocols."""
import argparse,csv,json
from pathlib import Path
import numpy as np

def stats(values):
    x=np.asarray(values,dtype=float)
    return dict(n=len(x),mean=float(x.mean()),p50=float(np.percentile(x,50)),
                p95=float(np.percentile(x,95)),min=float(x.min()),max=float(x.max()))

def summarize(root):
    result={}
    specs=[('free','v3_free_r*'),('pin2','v3_pin2_r*'),('metrics','metrics_r*'),('warm','warm_r*')]
    for name,pattern in specs:
        paths=sorted(root.glob(pattern+'/timings.csv'))
        if len(paths)!=5:raise ValueError(f'{name}: expected five rounds, got {len(paths)}')
        rows=[r for p in paths for r in csv.DictReader(p.open(encoding='utf-8-sig'))]
        result[name]={}
        for condition in dict.fromkeys(r['condition'] for r in rows):
            rr=[r for r in rows if r['condition']==condition]
            if len(rr)!=5000:raise ValueError((name,condition,len(rr)))
            metrics={k:stats([r[k] for r in rr]) for k in rr[0]
                     if k not in ('round','condition','index','cpu_before','cpu_after')}
            if 'cpu_before' in rr[0]:
                metrics['endpoint_cpu_changes']=sum(r['cpu_before']!=r['cpu_after'] for r in rr)
            if name=='metrics':
                metrics['multiplexed_samples']=sum(float(r['enabled_ns'])!=float(r['running_ns']) for r in rr)
                stable=[r for r in rr if float(r['voluntary_switches'])==0 and float(r['involuntary_switches'])==0]
                metrics['zero_switch_samples']=len(stable)
                metrics['zero_switch_wall_us']=stats([r['wall_us'] for r in stable])
                metrics['cycles_per_instruction']=stats([float(r['cycles'])/float(r['instructions']) for r in rr])
            result[name][condition]=metrics
    result['scope']=dict(shape=[1,48,21,5],rounds=5,warmup_per_condition=50,
        samples_per_round=1000,uninst_numpy_evaluations=400000,
        metrics_windows=30000,warm_windows=40000,
        excluded_exploratory='Three incomplete preflight runs violated executor state ordering; fixed before all v3 series. Pilots not aggregated.',
        failures_in_completed_series=0,
        timing_units='microseconds; PMU event counts are raw user-space counts; instrumentation is separate')
    return result

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    a.out.write_text(json.dumps(summarize(a.root),indent=2)+'\n')
