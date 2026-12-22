#!/usr/bin/env python3
"""Same-board residual MLP correctness/scaling; explicitly not full IGO timing."""
import argparse,ctypes as C,hashlib,json,os,time
from pathlib import Path
import numpy as np
from native_tensor import TensorEngine
from board_experiment import environment,stats

def model(weights,x):
    total=np.zeros((*x.shape[:-1],2),np.float32)
    for m in weights:
        h=x
        for j in range(3):
            h=h@m['w'+str(j)]+m['b'+str(j)]
            if j<2:h=np.maximum(h,0)
        total+=np.clip(h,-1,1)*np.array([.5/3,.25/3],np.float32)
    return total

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--rows',type=int,nargs='+',required=True);a=p.parse_args();root=a.root.resolve()
    lib=C.CDLL(str(root/'bench.so'));lib.bench_response.argtypes=[C.c_void_p,C.c_void_p,C.c_int,C.c_void_p,C.c_void_p,C.c_int,C.c_int,C.c_int,C.c_void_p,C.c_size_t]
    lib.residual_batch.argtypes=[C.c_void_p,C.c_int,C.c_void_p];err=C.create_string_buffer(1024)
    # np.load(.npz) is lazy: materialize each array once, before ANY timing.
    # Repeated archive indexing would benchmark decompression/file IO as well.
    weights=[dict(np.load(root/f'member{i}.npz'))for i in range(3)];real=np.load(root/'heldout.npz')['features']
    (root/'environment_before.json').write_text(json.dumps(environment(),indent=2));results=[]
    for n in a.rows:
        folder=root/f'hbm_int16_{n}';out=folder/'results';out.mkdir(exist_ok=True);model_path=folder/'model.hbm'
        engine=TensorEngine(root/'tensor_executor.so',model_path,'igo_response_residual',hashlib.sha256(model_path.read_bytes()).hexdigest())
        accuracy=[];rng=np.random.default_rng(20261111)
        cases=[('zero',np.zeros((n,8),np.float32)),('one',np.ones((n,8),np.float32))]
        for name,index in [('first',0),('last',n*8-1)]:
            x=np.zeros((n,8),np.float32);x.flat[index]=1;cases.append((name,x))
        for k in range(12):cases.append((f'real_{k}',real[rng.integers(0,len(real),size=n)]))
        for k in range(12):
            v=rng.uniform(-.8,1.6,n);d=rng.uniform(-.49,.49,n);u=rng.uniform(-.8,1.6,n);ang=rng.uniform(-.49,.49,n);dt=rng.uniform(.001,.2,n)
            x=np.stack([v,d,u,ang,u-v,ang-d,dt,abs(v)],-1)/np.array([1.6,.49,1.6,.49,1.6,.49,.2,1.6])
            cases.append((f'domain_{k}',x.astype(np.float32)))
        try:
            for name,x in cases:
                x=np.ascontiguousarray(x.reshape(1,1,n,8));ref=model(weights,x);bpu=engine.infer([x])[0][0];cpp=np.empty_like(ref)
                lib.residual_batch(x.ctypes.data,n,cpp.ctypes.data);error=(bpu-ref).reshape(-1,2)
                row=dict(name=name,max_abs=np.max(abs(error),0).tolist(),rmse=np.sqrt(np.mean(error**2,0)).tolist(),cpp_numpy_max_abs=float(np.max(abs(cpp-ref))),passed=bool(np.all(np.max(abs(error),0)<[.02,.01])))
                accuracy.append(row);np.savez_compressed(out/(name+'.npz'),input=x,float_ref=ref,bpu=bpu,cpp=cpp)
            (out/'accuracy.json').write_text(json.dumps(accuracy,indent=2));assert all(r['passed']for r in accuracy),accuracy
            records=[];x=np.ascontiguousarray(real[rng.integers(0,len(real),size=n)].reshape(1,1,n,8));y=np.empty((1,1,n,2),np.float32)
            for repeat in range(5):
                methods=['numpy','cpp_cpu','cpp_bpu','python_bpu'];methods=methods[repeat%4:]+methods[:repeat%4]
                for method in methods:
                    if method.startswith('cpp'):
                        timing=np.empty((1000,5));code=lib.bench_response(engine.context,x.ctypes.data,n,y.ctypes.data,timing.ctypes.data,1000,50,int(method=='cpp_bpu'),err,len(err))
                        if code:raise RuntimeError(err.value.decode())
                    else:
                        timing=np.zeros((1000,5))
                        for i in range(-50,1000):
                            t=time.perf_counter_ns()
                            if method=='numpy':y=model(weights,x)
                            else:y=engine.infer([x])[0][0]
                            elapsed=(time.perf_counter_ns()-t)*1e-6
                            if i>=0:timing[i,0]=elapsed
                    np.save(out/f'{method}_{repeat}.npy',timing)
                    records.append(dict(method=method,repeat=repeat,timing_ms=stats(timing[:,0])))
            summary=dict(rows=n,load_ms=engine.load_ms,metadata=engine.metadata,model_sha256=engine.model_sha256,accuracy_cases=len(accuracy),failures=0,timeouts=0,scope='normalized features to residual rates; packing/submission/wait/output included in BPU complete call; no IGO rollout',timings={m:stats(np.concatenate([np.load(out/f'{m}_{r}.npy')[:,0]for r in range(5)]))for m in methods},rounds=records)
            (out/'summary.json').write_text(json.dumps(summary,indent=2));results.append(summary);print(json.dumps(dict(rows=n,timings=summary['timings'])),flush=True)
        finally:engine.close()
    (root/'board_summary.json').write_text(json.dumps(results,indent=2));(root/'environment_after.json').write_text(json.dumps(environment(),indent=2))
if __name__=='__main__':main()
