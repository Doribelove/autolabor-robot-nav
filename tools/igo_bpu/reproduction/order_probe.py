#!/usr/bin/env python3
"""Controlled predecessor experiments. Each measured NumPy expression is identical."""
import argparse,csv,ctypes as C,gc,json,os,time
from pathlib import Path
import numpy as np
from board_experiment import PIN,WEIGHTS,cases,environment,stats
from native_tensor import TensorEngine

ap=argparse.ArgumentParser()
ap.add_argument('--root',type=Path,required=True)
ap.add_argument('--out',type=Path,required=True)
ap.add_argument('--round',type=int,default=0)
ap.add_argument('--cpu',type=int,default=-1)
ap.add_argument('--samples',type=int,default=1000)
ap.add_argument('--conditions',default='none,bpu,sleep350,spin350,input_only,output_only,native_bpu,mock,cache4m,bpu_gc_off')
a=ap.parse_args()
if a.cpu>=0:os.sched_setaffinity(0,{a.cpu})
a.out.mkdir(parents=True)
(a.out/'environment_before.json').write_text(json.dumps(environment(),indent=2))
helper=C.CDLL(str(a.root/'order_probe.so'))
helper.busy_us.argtypes=[C.c_double];helper.busy_us.restype=None
helper.current_cpu.argtypes=[];helper.current_cpu.restype=C.c_int
x=list(cases())[4][1];reference=np.sum(x*x*WEIGHTS,axis=(2,3))
cache=np.ones((1024*1024,),np.float32)
scratch=np.zeros((1,48,24,8),np.float32)
rows=[];summary={};warmup=50
conditions=a.conditions.split(',');shift=a.round%len(conditions)
conditions=conditions[shift:]+conditions[:shift]
with TensorEngine(a.root/'tensor_executor.so',a.root/'model.hbm','igo_cost_probe',PIN) as engine:
    outputs,parts=engine.infer([x]);np.testing.assert_allclose(outputs[0],reference,rtol=5e-5,atol=1e-5)
    device_ms=C.c_double();output=np.empty((1,48),np.float32)
    for condition in conditions:
        engine.infer([x])
        if condition=='bpu_gc_off':gc.disable()
        else:gc.enable()
        for i in range(-warmup,a.samples):
            cpu_before=helper.current_cpu();t0=time.perf_counter_ns()
            if condition in ('bpu','bpu_gc_off'):outputs,parts=engine.infer([x])
            elif condition=='sleep350':time.sleep(.000350)
            elif condition=='spin350':helper.busy_us(350.)
            elif condition=='input_only':
                engine._check(engine.library.j6m_tensor_input(engine.context,0,x.ctypes.data,x.nbytes,engine.error,len(engine.error)))
            elif condition=='output_only':
                engine._check(engine.library.j6m_tensor_output(engine.context,0,output.ctypes.data,output.size,engine.error,len(engine.error)))
            elif condition=='native_bpu':
                engine._check(engine.library.j6m_tensor_input(engine.context,0,x.ctypes.data,x.nbytes,engine.error,len(engine.error)))
                engine._check(engine.library.j6m_tensor_infer(engine.context,2000,C.byref(device_ms),engine.error,len(engine.error)))
                engine._check(engine.library.j6m_tensor_output(engine.context,0,output.ctypes.data,output.size,engine.error,len(engine.error)))
            elif condition=='mock':
                assert np.isfinite(x).all()
                scratch.fill(0);scratch[:,:,:21,:5]=x
                outputs=[np.empty((1,48),np.float32)]
                parts={'input_copy_ms':0.,'vendor_infer_ms':0.,'output_copy_ms':0.}
            elif condition=='cache4m':cache_total=cache.sum()
            elif condition!='none':raise ValueError(condition)
            t1=time.perf_counter_ns()
            y0=np.sum(x*x*WEIGHTS,axis=(2,3));t2=time.perf_counter_ns()
            y1=np.sum(x*x*WEIGHTS,axis=(2,3));t3=time.perf_counter_ns()
            y2=np.sum(x*x*WEIGHTS,axis=(2,3));t4=time.perf_counter_ns()
            y3=np.sum(x*x*WEIGHTS,axis=(2,3));t5=time.perf_counter_ns()
            cpu_after=helper.current_cpu()
            if i>=0:rows.append(dict(round=a.round,condition=condition,index=i,
                predecessor_us=(t1-t0)/1000.,numpy1_us=(t2-t1)/1000.,numpy2_us=(t3-t2)/1000.,
                numpy3_us=(t4-t3)/1000.,numpy4_us=(t5-t4)/1000.,cpu_before=cpu_before,cpu_after=cpu_after))
        np.testing.assert_array_equal(y0,reference)
        block=[r for r in rows if r['condition']==condition]
        summary[condition]={key:stats([r[key] for r in block]) for key in ('predecessor_us','numpy1_us','numpy2_us','numpy3_us','numpy4_us')}
        summary[condition]['cpu_migrations']=sum(r['cpu_before']!=r['cpu_after'] for r in block)
        print(condition,'first',round(summary[condition]['numpy1_us']['p50'],3),'second',round(summary[condition]['numpy2_us']['p50'],3),'us',flush=True)
gc.enable()
with (a.out/'timings.csv').open('w',newline='',encoding='utf-8-sig') as f:
    w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
(a.out/'summary.json').write_text(json.dumps(dict(round=a.round,cpu=a.cpu,samples=a.samples,warmup=warmup,
    conditions=conditions,results=summary,failures=0),indent=2))
(a.out/'environment_after.json').write_text(json.dumps(environment(),indent=2))
