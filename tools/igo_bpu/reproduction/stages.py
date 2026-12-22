#!/usr/bin/env python3
"""Diagnostic build's API stages; not substituted into primary benchmarks."""
import argparse,csv,ctypes as C,json,time
from pathlib import Path
import numpy as np
from native_tensor import TensorEngine
from board_experiment import PIN,cases,stats
ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);a=ap.parse_args()
x=list(cases())[4][1];rows=[]
with TensorEngine(a.root/'instrumented_executor.so',a.root/'model.hbm','igo_cost_probe',PIN) as e:
    f=e.library.j6m_tensor_stage_times;f.argtypes=[C.c_void_p,C.c_void_p];f.restype=None
    stages=np.zeros(5,np.float64)
    for i in range(-50,1000):
        start=time.perf_counter_ns();y,p=e.infer([x]);total=(time.perf_counter_ns()-start)/1e6
        f(e.context,stages.ctypes.data)
        if i>=0:rows.append(dict(index=i,total_ms=total,**p,**dict(zip(
            ['create_task_ms','submit_task_ms','wait_task_ms','release_task_ms','invalidate_output_ms'],map(float,stages)))))
with (a.root/'stage_timings.csv').open('w',newline='',encoding='utf-8-sig') as file:
    w=csv.DictWriter(file,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
(a.root/'stage_summary.json').write_text(json.dumps({k:stats([r[k] for r in rows]) for k in rows[0] if k!='index'},indent=2))
print('Diagnostic stage calls: 1000, warmup: 50')
