#!/usr/bin/env python3
"""Real frozen planner inputs on J6; standalone solver only, no ROS publishers."""
import argparse,ctypes as C,hashlib,json,struct,time
from pathlib import Path
import numpy as np
from native_tensor import TensorEngine

def fixtures(root):
    data=(root/'fixtures.bin').read_bytes();count=struct.unpack_from('<I',data)[0];offset=4;rows=[]
    names=json.loads((root/'fixture_names.json').read_text())
    for index in range(count):
        w,h,n,nv,terminal=struct.unpack_from('<5I',data,offset);offset+=20;parts=[]
        for size in [32,6,3,n*6,nv*2]:
            parts.append(np.frombuffer(data,dtype='<f8',count=size,offset=offset).copy());offset+=8*size
        costs=np.frombuffer(data,dtype=np.uint8,count=w*h,offset=offset).copy();offset+=w*h
        cfg,state,geo,ref,fp=parts;cfg[11]=.05
        rows.append(dict(name=names[index],width=w,height=h,n=n,nv=nv,terminal=terminal,config=cfg,state=state,geo=geo,ref=ref,fp=fp,costs=costs))
    assert offset==len(data)
    return rows

def binding(path):
    lib=C.CDLL(str(path.resolve()));dp=np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS');bp=np.ctypeslib.ndpointer(np.uint8,flags='C_CONTIGUOUS')
    lib.igo_create.argtypes=[C.c_uint];lib.igo_create.restype=C.c_void_p;lib.igo_destroy.argtypes=[C.c_void_p]
    lib.igo_solve.argtypes=[C.c_void_p,dp,dp,C.c_int,bp,C.c_int,C.c_int,dp,dp,C.c_int,dp,C.c_int,dp,dp,C.c_int]
    lib.residual_calls.argtypes=[C.c_int];lib.residual_calls.restype=C.c_ulong
    return lib

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--bpu',action='store_true');a=p.parse_args();r=a.root.resolve()
    base=binding(r/'baseline.so');full=binding(r/'full.so');speed=binding(r/'speed.so');bench=C.CDLL(str(r/'bench.so'));bench.bind_residual_bpu.argtypes=[C.c_void_p]
    report=[];cases=fixtures(r);engine=None
    if a.bpu:
        model=r/'hbm_int16_1/model.hbm';engine=TensorEngine(r/'tensor_executor.so',model,'igo_response_residual',hashlib.sha256(model.read_bytes()).hexdigest())
    try:
        for name in ['straight7_0','leg2_stall_0','yaw90_stall_0']:
            case=next(c for c in cases if c['name']==name)
            for mode,lib in [('baseline_cpu',base),('enhanced_cpu',full),('speed_cpu',speed)]+([('enhanced_bpu',full)]if engine else []):
                bench.bind_residual_bpu(engine.context if mode=='enhanced_bpu'else None)
                for repeat in range(3):
                    handle=lib.igo_create(17);lib.residual_calls(1);out=np.zeros(8);path=np.zeros((256,6));t=time.perf_counter_ns()
                    code=lib.igo_solve(handle,case['state'],case['ref'],case['n'],case['costs'],case['width'],case['height'],case['geo'],case['fp'],case['nv'],case['config'],case['terminal'],out,path,256)
                    elapsed=(time.perf_counter_ns()-t)*1e-6;calls=int(lib.residual_calls(0));lib.igo_destroy(handle)
                    record=dict(case=name,mode=mode,repeat=repeat,code=code,valid=bool(out[0]),command=out[1:3].tolist(),solver_ms=float(out[3]),wall_ms=elapsed,cost=float(out[4]),evaluations=int(out[5]),residual_calls=calls)
                    if code:raise RuntimeError(record)
                    np.save(r/f'{name}_{mode}_{repeat}_path.npy',path[:int(out[7])]);report.append(record)
                    (r/'solver_results.json').write_text(json.dumps(report,indent=2));print(json.dumps(record),flush=True)
    finally:
        bench.bind_residual_bpu(None)
        if engine:engine.close()
if __name__=='__main__':main()
