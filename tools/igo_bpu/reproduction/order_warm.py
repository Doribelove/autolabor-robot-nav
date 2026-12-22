#!/usr/bin/env python3
"""Separate code/data preparation controls; warmup work is explicitly timed."""
import argparse,csv,ctypes as C,json,os,time
from pathlib import Path
import numpy as np
from board_experiment import PIN,WEIGHTS,cases,environment,stats
from native_tensor import TensorEngine
ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True)
ap.add_argument('--out',type=Path,required=True);ap.add_argument('--round',type=int,default=0)
ap.add_argument('--samples',type=int,default=1000);a=ap.parse_args()
os.sched_setaffinity(0,{2});a.out.mkdir(parents=True)
(a.out/'environment_before.json').write_text(json.dumps(environment(),indent=2))
h=C.CDLL(str(a.root/'order_probe_v2.so'))
h.touch_input.argtypes=[C.c_void_p];h.touch_input.restype=C.c_float
h.timed_cpu_cost.argtypes=[C.c_void_p,C.c_void_p];h.timed_cpu_cost.restype=C.c_double
x=list(cases())[4][1];x_other=x.copy();assert not np.shares_memory(x,x_other)
ref=np.sum(x*x*WEIGHTS,axis=(2,3));tmp0=np.empty_like(x);tmp1=np.empty_like(x);y_fixed=np.empty((1,48),np.float32)
xp=x.ctypes.data;yp=y_fixed.ctypes.data;rows=[]
conditions=['none','bpu','bpu_touch_input','bpu_warm_other','none_noalloc','bpu_noalloc','none_cpp','bpu_cpp']
shift=a.round%len(conditions);conditions=conditions[shift:]+conditions[:shift]
with TensorEngine(a.root/'tensor_executor.so',a.root/'model.hbm','igo_cost_probe',PIN) as engine:
 for c in conditions:
  for i in range(-50,a.samples):
   if c.startswith('bpu'):outputs,parts=engine.infer([x])
   t0=time.perf_counter_ns()
   if c=='bpu_touch_input':touch_result=h.touch_input(xp)
   elif c=='bpu_warm_other':other_result=np.sum(x_other*x_other*WEIGHTS,axis=(2,3))
   t1=time.perf_counter_ns()
   if c.endswith('_noalloc'):
    np.multiply(x,x,out=tmp0);np.multiply(tmp0,WEIGHTS,out=tmp1);np.sum(tmp1,axis=(2,3),out=y_fixed)
    internal=-1.
   elif c.endswith('_cpp'):internal=h.timed_cpu_cost(xp,yp)
   else:y=np.sum(x*x*WEIGHTS,axis=(2,3));internal=-1.
   t2=time.perf_counter_ns()
   if i>=0:rows.append(dict(round=a.round,condition=c,index=i,prepare_us=(t1-t0)/1000.,
          numpy_or_ctypes_us=(t2-t1)/1000.,cpp_internal_us=internal,combined_us=(t2-t0)/1000.))
  if c.endswith(('_cpp','_noalloc')):
   result=y_fixed
  else:result=y
  np.testing.assert_allclose(result,ref,rtol=5e-5,atol=1e-5)
  print(c,{k:round(stats([r[k] for r in rows if r['condition']==c])['p50'],3)
      for k in ['prepare_us','numpy_or_ctypes_us','cpp_internal_us','combined_us']},flush=True)
with (a.out/'timings.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
summary={c:{k:stats([r[k] for r in rows if r['condition']==c]) for k in ['prepare_us','numpy_or_ctypes_us','cpp_internal_us','combined_us']} for c in conditions}
(a.out/'summary.json').write_text(json.dumps(summary,indent=2))
(a.out/'environment_after.json').write_text(json.dumps(environment(),indent=2))
