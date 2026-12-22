#!/usr/bin/env python3
"""Keep the previous article's BPU-then-NumPy timing order exactly."""
import argparse,csv,json,time
from pathlib import Path
import numpy as np
from native_tensor import TensorEngine
from board_experiment import PIN,WEIGHTS,cases,environment,stats

ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--round',type=int,required=True)
a=ap.parse_args();out=a.root/('interleaved_%02d'%a.round);out.mkdir()
(out/'environment_before.json').write_text(json.dumps(environment(),indent=2))
x=list(cases())[4][1];rows=[]
with TensorEngine(a.root/'tensor_executor.so',a.root/'model.hbm','igo_cost_probe',PIN) as engine:
    for i in range(-50,1000):
        start=time.perf_counter();outputs,parts=engine.infer([x]);bpu=1000*(time.perf_counter()-start)
        start=time.perf_counter();ref=np.sum(x*x*WEIGHTS,axis=(2,3));cpu=1000*(time.perf_counter()-start)
        if i>=0:rows.append(dict(round=a.round,index=i,python_bpu_ms=bpu,numpy_ms=cpu,**parts))
    np.testing.assert_allclose(outputs[0],ref,rtol=5e-5,atol=1e-5)
    summary=dict(round=a.round,order='BPU then NumPy inside each iteration; previous article order',
        warmup=50,samples=1000,engine_load_ms=engine.load_ms,metadata=engine.metadata,failures=0,timeouts=0,
        timing_ms={k:stats([r[k] for r in rows]) for k in rows[0] if k.endswith('_ms')})
with (out/'timings.csv').open('w',newline='',encoding='utf-8-sig') as f:
    w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
(out/'summary.json').write_text(json.dumps(summary,indent=2))
(out/'environment_after.json').write_text(json.dumps(environment(),indent=2))
print(json.dumps(summary['timing_ms']),flush=True)
