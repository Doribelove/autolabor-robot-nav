#!/usr/bin/env python3
"""Direct HBIR export of the trained response residual ensemble, not full IGO."""
import argparse, ctypes, hashlib, json, os, time
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--opt',type=int,default=0);p.add_argument('--jobs',type=int,default=1)
    p.add_argument('--max-time-per-fc',type=float,default=0);p.add_argument('--graph',default='probe')
    a=p.parse_args();o=a.output;o.mkdir(parents=True,exist_ok=True)
    config=json.loads((o/'request.json').read_text());site=Path(os.environ['IGO_COMPILER_SITE'])
    ctypes.CDLL(str(site/'hbdk4/compiler/_mlir_libs/libhbtl.so'),mode=ctypes.RTLD_GLOBAL)
    if os.environ.get('IGO_EXECUTION_MODE','').startswith('box64'):
        for n in ['libhbmarch_clib.so','libhbdk_numba.so','libHBDKPythonCAPI.so']:
            ctypes.CDLL(str(site/'hbdk4/compiler/_mlir_libs'/n),mode=ctypes.RTLD_GLOBAL)
    import numpy as np
    from hbdk4.compiler import ir,Module,convert,compile,save,link,statistics
    from hbdk4.compiler.dialects.func import FuncOp,ReturnOp
    from hbdk4.compiler.ops import hbir,qnt
    import hbdk4.compiler.apis as api
    original=api.run_program_redirect_realtime
    api.run_program_redirect_realtime=lambda command,**kw: original([os.environ['IGO_QEMU'],'-L',os.environ['IGO_X86_SYSROOT'],*command],**kw)
    weights=[np.load(Path(config['weights'])/f'member{i}.npz')for i in range(3)]
    n=config['rows'];quant=config.get('quantized',False);start=time.monotonic()
    # Frozen calibration from training inputs, never a random-input perf run.
    X=np.load(Path(config['weights'])/'heldout.npz')['features'];cal=[]
    # Quantization must cover the solver's allowed domain, including steering
    # differences absent from the four logs. Synthetic calibration is recorded
    # separately from real training and has a disjoint correctness-test seed.
    rng=np.random.default_rng(20261112);k=8192
    v=rng.uniform(-.8,1.6,k);d=rng.uniform(-.49,.49,k)
    u=rng.uniform(-.8,1.6,k);ang=rng.uniform(-.49,.49,k);dt=rng.uniform(.001,.2,k)
    domain=np.stack([v,d,u,ang,u-v,ang-d,dt,abs(v)],-1)/np.array([1.6,.49,1.6,.49,1.6,.49,.2,1.6])
    X=np.concatenate((X,domain.astype(np.float32)))
    for m in weights:
        h=X;bounds=[float(np.max(np.abs(h)))*1.05]
        for j in range(3):
            h=h@m['w'+str(j)]+m['b'+str(j)]
            if j<2:h=np.maximum(h,0)
            bounds.append(max(.01,float(np.max(np.abs(h)))*1.05))
        cal.append(bounds)
    def fq(v,bits,maximum):
        return qnt.const_fake_quant(v,min=[-maximum],max=[maximum],bits=bits,narrowRange=True,illegal=False)
    module=ir.Module.create();inp=ir.RankedTensorType.get([1,1,n,8],ir.F32Type.get());out=ir.RankedTensorType.get([1,1,n,2],ir.F32Type.get())
    with ir.InsertionPoint(module.body):
        fn=FuncOp('igo_response_residual',ir.FunctionType.get([inp],[out]))
        with ir.InsertionPoint(fn.add_entry_block()):
            x=fn.entry_block.arguments[0];members=[]
            for i,m in enumerate(weights):
                h=fq(x,16,cal[i][0])if quant else x
                for j in range(3):
                    # 4.11.11's actual verifier expects [Cout,Cin], despite the
                    # generated Python docstring claiming [Cin,Cout].
                    w=np.ascontiguousarray(m['w'+str(j)].T);b=np.ascontiguousarray(m['b'+str(j)])
                    weight=fq(w,config.get('weight_bits',8),float(np.max(np.abs(w))))if quant else w
                    h=hbir.linear(h,weight,bias=b)
                    if j<2:h=hbir.relu(h)
                    if quant:h=fq(h,16,cal[i][j+1])
                h=hbir.max(np.array(-1.,np.float32),hbir.min(np.array(1.,np.float32),h));members.append(h)
            y=hbir.mul(hbir.add(hbir.add(members[0],members[1]),members[2]),np.array([.5/3,.25/3],np.float32))
            ReturnOp([y])
    m=Module(module,is_export=True);m.functions[0].inputs[0].name='normalized_state_command';m.functions[0].outputs[0].name='residual_rates'
    save(m,str(o/'float_or_fakequant.bc'))
    m=convert(m,march='nash-m');save(m,str(o/'converted.bc'))
    (o/'operator_statistics.json').write_text(json.dumps(statistics(m),indent=2))
    hbo=compile(m,str(o/'model.hbo'),march='nash-m',opt=a.opt,jobs=a.jobs,debug=True,max_time_per_fc=a.max_time_per_fc,progress_bar=True)
    link([hbo],str(o/'model.hbm'))
    report=dict(config=config,calibration=cal,synthetic_calibration=dict(seed=20261112,rows=8192,scope='allowed state-command domain, no extra learned targets'),elapsed_s=time.monotonic()-start,sha256=hashlib.sha256((o/'model.hbm').read_bytes()).hexdigest(),scope='3-member response residual only; no sequential trajectory integration, collision checking or IGO update in this HBM')
    (o/'compile.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)

if __name__=='__main__':main()
