#!/usr/bin/env python3
"""Fixed-shape first-group reproduction; no ROS, cameras or vehicle commands."""
import argparse
import csv
import ctypes as C
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import time
import numpy as np
from native_tensor import TensorEngine

SHAPE=(1,48,21,5)
WEIGHTS=np.array([5.,1.,5.,.04,.02],np.float32)
PIN='e05478662868041db6299ca83c40a23d33bc7ac7abd60ddd56d77789af691908'

def stats(values):
    x=np.asarray(values,float)
    return dict(n=len(x),mean=float(x.mean()),p50=float(np.percentile(x,50)),
                p95=float(np.percentile(x,95)),min=float(x.min()),max=float(x.max()))

def environment():
    def read(p):
        try:return Path(p).read_text().replace('\0','').strip()
        except OSError:return None
    freq={str(p):read(p) for glob in ['cpufreq/policy*/scaling_*freq','cpufreq/policy*/scaling_governor']
          for p in Path('/sys/devices/system/cpu').glob(glob)}
    return dict(time_epoch_s=time.time(),uname=list(platform.uname()),python=platform.python_version(),
        numpy=np.__version__,board_device_tree=read('/proc/device-tree/model'),os_release=read('/etc/os-release'),
        bsp=read('/etc/version'),loadavg=read('/proc/loadavg'),cpu_frequency=freq,
        bpu_frequency={str(p):read(p) for p in Path('/sys/class/devfreq/28108000.bpu').glob('*freq') if p.is_file()},
        thermal={str(p):read(p) for p in Path('/sys/class/thermal').glob('thermal_zone*/temp')},
        thermal_types={str(p):read(p) for p in Path('/sys/class/thermal').glob('thermal_zone*/type')},
        cooling={str(p):read(p) for p in Path('/sys/class/thermal').glob('cooling_device*/cur_state')},
        background=subprocess.check_output(['ps','-eo','pid,pcpu,pmem,args','--sort=-pcpu'],text=True).splitlines()[:20],
        affinity=sorted(os.sched_getaffinity(0)),threads={k:os.environ.get(k) for k in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS']},
        power_supply='existing vehicle-board supply; voltage/current not independently measured',
        cooling_policy='existing cooling unchanged; physical fan operation not independently inspected')

def cases():
    rng=np.random.default_rng(20261107)
    yield 'zero',np.zeros(SHAPE,np.float32)
    yield 'one',np.ones(SHAPE,np.float32)
    for scale in (.001,.1,1.,10.,100.):
        yield 'normal_'+str(scale),(rng.normal(size=SHAPE)*scale).astype(np.float32)
    for name,index in [('first_impulse',(0,0,0,0)),('last_impulse',(0,47,20,4))]:
        x=np.zeros(SHAPE,np.float32);x[index]=1.;yield name,x
    # Physically scaled synthetic features, not reconstructed recorded rollouts.
    for seed in range(32):
        r=np.random.default_rng(20261111+seed);x=np.empty(SHAPE,np.float32)
        x[...,0]=r.uniform(0,1.2,(1,48,21));x[...,1]=r.uniform(-.6,.6,(1,48,21))
        x[...,2]=r.uniform(0,1,(1,48,21));x[...,3]=r.uniform(-.6,.6,(1,48,21))
        x[...,4]=r.uniform(-.2,.2,(1,48,21));yield 'business_synthetic_%02d'%seed,x
    for seed in range(16):
        r=np.random.default_rng(20261200+seed)
        base=r.normal(size=(1,1,21,5)).astype(np.float32)
        x=np.repeat(base,48,axis=1)
        x*=r.uniform(1-2e-7,1+2e-7,(1,48,1,1)).astype(np.float32)
        yield 'near_tie_%02d'%seed,x

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True)
    ap.add_argument('--round',type=int,required=True);args=ap.parse_args()
    root=args.root;out=root/('round_%02d'%args.round);out.mkdir()
    (out/'environment_before.json').write_text(json.dumps(environment(),indent=2))
    lib=C.CDLL(str(root/'bench.so'));ptr=C.c_void_p
    lib.bench_loop.argtypes=[ptr,ptr,ptr,ptr,C.c_int,C.c_int,C.c_int,ptr,C.c_size_t];lib.bench_loop.restype=C.c_int
    lib.cpu_cost.argtypes=[ptr,ptr];lib.cpu_cost.restype=None
    started=time.perf_counter_ns()
    engine=TensorEngine(root/'tensor_executor.so',root/'model.hbm','igo_cost_probe',PIN)
    constructor_ms=(time.perf_counter_ns()-started)/1e6
    accuracy=[];timings=[];error=C.create_string_buffer(1024)
    try:
        fixture=list(cases());x=fixture[4][1]
        if args.round==0:
            folder=out/'correctness';folder.mkdir()
            for name,value in fixture:
                bpu=engine.infer([value])[0][0]
                ref=np.sum(value*value*WEIGHTS,axis=(2,3))
                truth=np.sum(value.astype(np.float64)**2*WEIGHTS.astype(np.float64),axis=(2,3))
                cpu=np.empty((1,48),np.float32);lib.cpu_cost(value.ctypes.data,cpu.ctypes.data)
                direct=np.empty((1,48),np.float32);record=np.empty((1,5),np.float64)
                code=lib.bench_loop(engine.context,value.ctypes.data,direct.ctypes.data,record.ctypes.data,1,0,1,error,len(error))
                if code:raise RuntimeError(error.value.decode())
                delta=bpu.astype(float)-ref.astype(float);worst=int(np.argmax(np.abs(delta)))
                absolute=np.abs(delta)
                row=dict(case=name,max_abs=float(absolute.max()),rmse=float(np.sqrt(np.mean(delta**2))),
                    max_relative=float((absolute/np.maximum(np.abs(ref),1e-12)).max()),
                    max_abs_vs_float64=float(np.abs(bpu-truth).max()),
                    cpp_cpu_max_abs_vs_f32=float(np.abs(cpu-ref).max()),
                    worst_candidate=worst,cpu_at_worst=float(ref.flat[worst]),bpu_at_worst=float(bpu.flat[worst]),
                    argmin_cpu=int(np.argmin(ref)),argmin_bpu=int(np.argmin(bpu)),argmin_float64=int(np.argmin(truth)),
                    cpu_best_gap=float(np.sort(ref.ravel())[1]-np.sort(ref.ravel())[0]),
                    chosen_cost_regret_f64=float(truth.flat[int(np.argmin(bpu))]-truth.min()),
                    numerical_pass=bool(np.allclose(bpu,ref,rtol=5e-5,atol=1e-5)),
                    cpp_bpu_bit_exact=bool(np.array_equal(bpu,direct)))
                row['argmin_equal']=row['argmin_cpu']==row['argmin_bpu'];accuracy.append(row)
                np.savez_compressed(folder/(name+'.npz'),input=value,reference_f32=ref,reference_f64=truth,
                                    bpu=bpu,cpp_cpu=cpu,cpp_bpu=direct)
            (out/'accuracy.json').write_text(json.dumps(accuracy,indent=2))
            if not all(r['numerical_pass'] and r['cpp_bpu_bit_exact'] for r in accuracy):
                raise RuntimeError('Correctness failure; timings skipped')
            x.tofile(root/'input_dense.bin');np.save(root/'input.npy',x)
        order=['numpy','python_bpu','cpp_bpu','cpp_cpu'];shift=args.round%len(order);order=order[shift:]+order[:shift]
        for method in order:
            if method in ('cpp_cpu','cpp_bpu'):
                y=np.empty((1,48),np.float32);records=np.empty((1000,5),np.float64)
                code=lib.bench_loop(engine.context,x.ctypes.data,y.ctypes.data,records.ctypes.data,1000,50,
                                    int(method=='cpp_bpu'),error,len(error))
                if code:raise RuntimeError(error.value.decode())
                for i,row in enumerate(records):
                    timings.append(dict(round=args.round,path=method,index=i,total_ms=row[0],input_ms=row[1],
                        infer_api_ms=row[2],output_ms=row[3],vendor_task_ms=row[4]))
            else:
                for i in range(-50,1000):
                    start=time.perf_counter_ns()
                    if method=='numpy':y=np.sum(x*x*WEIGHTS,axis=(2,3));parts={}
                    else:outputs,parts=engine.infer([x]);y=outputs[0]
                    elapsed=(time.perf_counter_ns()-start)/1e6
                    if i>=0:timings.append(dict(round=args.round,path=method,index=i,total_ms=elapsed,
                        input_ms=parts.get('input_copy_ms',0),infer_api_ms=0,
                        output_ms=parts.get('output_copy_ms',0),vendor_task_ms=parts.get('vendor_infer_ms',0)))
            np.testing.assert_allclose(y,np.sum(x*x*WEIGHTS,axis=(2,3)),rtol=5e-5,atol=1e-5)
        with (out/'timings.csv').open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,fieldnames=list(timings[0]));writer.writeheader();writer.writerows(timings)
        summary=dict(round=args.round,order=order,warmup_per_path=50,samples_per_path=1000,
            input_sha256=hashlib.sha256(x.tobytes()).hexdigest(),model_sha256=PIN,
            engine_load_ms=engine.load_ms,python_constructor_ms=constructor_ms,metadata=engine.metadata,
            timing_ms={p:stats([r['total_ms'] for r in timings if r['path']==p]) for p in order},
            failures=0,timeouts=0,correctness_cases=len(accuracy))
        (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary['timing_ms']),flush=True)
    finally:engine.close()
    (out/'environment_after.json').write_text(json.dumps(environment(),indent=2))

if __name__=='__main__':main()
