#!/usr/bin/env python3
"""Recompute all published statistics from original per-call measurements."""
import argparse
import csv
import json
import re
from pathlib import Path
import numpy as np


def stats(values):
    a = np.asarray(values, dtype=np.float64)
    return dict(n=len(a), mean=float(a.mean()), p50=float(np.percentile(a, 50)),
                p95=float(np.percentile(a, 95)), min=float(a.min()), max=float(a.max()))


def aggregate(root):
    def read_csv(p):
        with p.open(encoding='utf-8-sig', newline='') as f:
            return list(csv.DictReader(f))
    blocked = [r for p in sorted(root.glob('round_*/timings.csv')) for r in read_csv(p)]
    interleaved = [r for p in sorted(root.glob('interleaved_*/timings.csv')) for r in read_csv(p)]
    result = dict(scope='Fixed [1,48,21,5] weighted-square reduction; not full IGO',
                  blocked={}, interleaved={}, accuracy_groups={})
    for method in ('numpy', 'python_bpu', 'cpp_bpu', 'cpp_cpu'):
        result['blocked'][method] = stats([float(r['total_ms']) for r in blocked if r['path'] == method])
    for method in ('numpy', 'python_bpu'):
        result['interleaved'][method] = stats([float(r[method+'_ms']) for r in interleaved])
    accuracy = json.loads((root/'round_00/accuracy.json').read_text())
    groups = dict(edge=lambda s: s in ('zero','one','first_impulse','last_impulse'),
                  random=lambda s: s.startswith('normal'),
                  business=lambda s: s.startswith('business'),
                  near_tie=lambda s: s.startswith('near'))
    for name, predicate in groups.items():
        rows = [r for r in accuracy if predicate(r['case'])]
        errors=[]
        for r in rows:
            with np.load(root/'round_00/correctness'/(r['case']+'.npz')) as data:
                errors.append((data['bpu'].astype(np.float64)-data['reference_f32']).ravel())
        delta=np.concatenate(errors)
        result['accuracy_groups'][name]=dict(cases=len(rows), outputs=len(delta),
            max_abs=float(np.abs(delta).max()), rmse=float(np.sqrt(np.mean(delta**2))),
            strict_argmin_matches=sum(r['argmin_equal'] for r in rows),
            numerical_passes=sum(r['numerical_pass'] for r in rows))
    result['worst_case']=max(accuracy,key=lambda r:r['max_abs'])
    result['argmin_mismatches']=[r for r in accuracy if not r['argmin_equal']]
    result['max_selected_regret_f64']=max(r['chosen_cost_regret_f64'] for r in accuracy)
    result['stage']=json.loads((root/'stage_summary.json').read_text())
    m={k:v['mean'] for k,v in result['stage'].items()}
    result['stage']['residual_mean_ms']=m['total_ms']-sum(m[k] for k in (
        'input_copy_ms','output_copy_ms','create_task_ms','submit_task_ms',
        'wait_task_ms','release_task_ms','invalidate_output_ms'))
    result['load_ms']=stats([json.loads(p.read_text())['engine_load_ms']
                            for p in sorted(root.glob('round_*/summary.json'))])
    result['interleaved_load_ms']=stats([json.loads(p.read_text())['engine_load_ms']
                                       for p in sorted(root.glob('interleaved_*/summary.json'))])
    result['per_round']={p.parent.name:json.loads(p.read_text())['timing_ms']
                        for p in sorted(root.glob('*/summary.json'))}
    # The official tool has aggregate counters, not our 50+1000 per-call protocol.
    with (root/'official_profile/profiler.csv').open(newline='') as f:
        profile={r[0]:r[1:] for r in csv.reader(f) if r}
    result['official_profile']=dict(frames=int(profile['frame_count'][0]), warmup_discarded=False,
        core_mean_ms=float(profile['Stage2-BpuCoreProcess'][0]),
        bpu_node_mean_ms=float(profile['BPU_inference_time_cost'][0]),
        task_running_mean_ms=float(profile['TaskRunningTime'][0]),
        console_periodic_average_ms=float(profile['average_latency'][0]))
    log=next((p for p in (root/'profile.log',root.parent/'profile.log') if p.exists()),None)
    if log:
        match=re.search(r'Frame totally latency is: ([0-9.]+) ms',log.read_text())
        if match:
            cumulative=float(match.group(1))
            result['official_profile'].update(cumulative_latency_ms=cumulative,
                cumulative_mean_ms=cumulative/result['official_profile']['frames'])
    result['failures']=sum(json.loads(p.read_text())['failures']
                           for glob in ('round_*/summary.json','interleaved_*/summary.json')
                           for p in root.glob(glob))
    result['timeouts']=sum(json.loads(p.read_text())['timeouts']
                           for glob in ('round_*/summary.json','interleaved_*/summary.json')
                           for p in root.glob(glob))
    return result


if __name__ == '__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--root',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args()
    args.output.write_text(json.dumps(aggregate(args.root),indent=2)+'\n')
