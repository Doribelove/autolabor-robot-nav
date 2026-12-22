#!/usr/bin/env python3
"""Official profiling with fixed inputs packed from each model's real strides."""
import argparse,hashlib,json,subprocess
from pathlib import Path
import numpy as np
from native_tensor import TensorEngine
def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--tool',required=True);p.add_argument('--rows',nargs='+',type=int,required=True);a=p.parse_args();r=a.root.resolve()
    for n in a.rows:
        folder=r/f'hbm_int16_{n}';model=folder/'model.hbm'
        with TensorEngine(r/'tensor_executor.so',model,'igo_response_residual',hashlib.sha256(model.read_bytes()).hexdigest())as engine:
            spec=engine.metadata['inputs'][0];x=np.load(folder/'results/real_0.npz')['input'];buffer=np.zeros(spec['bytes'],np.uint8)
            view=np.ndarray(spec['shape'],np.float32,buffer=buffer,strides=spec['strides']);view[:]=x;buffer.tofile(folder/'input_aligned.bin')
        commands=[('tool_version',[a.tool,'--version']),('model_info',[a.tool,'model_info','--model_file',str(model)]),('profile',[a.tool,'perf','--model_file',str(model),'--input_file',str(folder/'input_aligned.bin'),'--core_id','1','--thread_num','1','--frame_count','1050','--profile_path',str(folder/'official_profile')])]
        records=[]
        for label,cmd in commands:
            with (folder/(label+'.log')).open('w')as f:code=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,timeout=60).returncode
            records.append(dict(name=label,command=cmd,code=code))
        (folder/'profile_commands.json').write_text(json.dumps(records,indent=2));print(n,records,flush=True)
if __name__=='__main__':main()
