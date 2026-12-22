#!/usr/bin/env python3
"""Separate instrumented experiment; not a replacement for uninstrumented timings."""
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
h=C.CDLL(str(a.root/'order_probe.so'));h.busy_us.argtypes=[C.c_double];h.busy_us.restype=None
m=C.CDLL(str(a.root/'order_metrics.so'))
m.metrics_init.argtypes=[];m.metrics_init.restype=C.c_int
m.metrics_start.argtypes=[];m.metrics_start.restype=C.c_int
m.metrics_stop.argtypes=[C.c_void_p];m.metrics_stop.restype=C.c_int
m.metrics_close.argtypes=[];m.metrics_close.restype=None
rc=m.metrics_init()
if rc:raise RuntimeError('perf event initialization: '+str(rc))
x=list(cases())[4][1];buf=np.zeros(12,np.float64);scratch=np.zeros((1,48,24,8),np.float32)
keys=['wall_us','thread_cpu_us','cycles','instructions','l1d_load_misses','l1i_load_misses',
      'branch_misses','cache_misses','enabled_ns','running_ns','voluntary_switches','involuntary_switches']
conditions=['none','bpu','sleep350','spin350','input_only','mock'];shift=a.round%len(conditions)
conditions=conditions[shift:]+conditions[:shift];rows=[]
try:
 with TensorEngine(a.root/'tensor_executor.so',a.root/'model.hbm','igo_cost_probe',PIN) as e:
  for c in conditions:
   for i in range(-50,a.samples):
    if c=='bpu':outputs,parts=e.infer([x])
    elif c=='sleep350':time.sleep(.000350)
    elif c=='spin350':h.busy_us(350.)
    elif c=='input_only':e._check(e.library.j6m_tensor_input(e.context,0,x.ctypes.data,x.nbytes,e.error,len(e.error)))
    elif c=='mock':
     assert np.isfinite(x).all()
     scratch.fill(0);scratch[:,:,:21,:5]=x
     outputs=[np.empty((1,48),np.float32)]
    rc=m.metrics_start()
    if rc:raise RuntimeError('counter start '+str(rc))
    y=np.sum(x*x*WEIGHTS,axis=(2,3))
    rc=m.metrics_stop(buf.ctypes.data)
    if rc:raise RuntimeError('counter stop '+str(rc))
    if i>=0:rows.append(dict(round=a.round,condition=c,index=i,**dict(zip(keys,map(float,buf)))))
   np.testing.assert_allclose(y,np.sum(x*x*WEIGHTS,axis=(2,3)),rtol=0,atol=0)
   current=[r for r in rows if r['condition']==c]
   print(c,{k:round(stats([r[k] for r in current])['p50'],3) for k in ['wall_us','thread_cpu_us','cycles','instructions','l1d_load_misses','l1i_load_misses']},flush=True)
finally:m.metrics_close()
with (a.out/'timings.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
summary={c:{k:stats([r[k] for r in rows if r['condition']==c]) for k in keys} for c in conditions}
(a.out/'summary.json').write_text(json.dumps(summary,indent=2))
(a.out/'environment_after.json').write_text(json.dumps(environment(),indent=2))
