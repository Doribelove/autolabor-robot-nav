#!/usr/bin/env python3
"""Held-out entire-run, recursive 2 s forecasts with the actual C++ model."""
import argparse,ctypes as C,json,subprocess
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
def bind(path):
    lib=C.CDLL(str(path));arr=np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS');lib.predict_rows.argtypes=[arr,C.c_int,arr]
    def predict(x):
        x=np.ascontiguousarray(x,np.float64);y=np.empty((len(x),2));lib.predict_rows(x,len(x),y);return y
    return predict
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);a=ap.parse_args();r=a.root.resolve()
    train=json.loads((r/'training.json').read_text());z=np.load(r/'heldout.npz');reports=[]
    for group,name in enumerate(train['runs']):
        subprocess.run(['python3',str(Path(__file__).with_name('build_candidate.py')),'--root',str(r),'--weights',str(r/'folds'/name),'--name','validation_'+name],check=True)
        row=dict(run=name,heldout=True,one_step={},recursive={})
        data=np.genfromtxt(ROOT/'validation/igo_vehicle_model_20261111/dynamics'/(name+'_aligned.csv'),delimiter=',',names=True)
        starts=[k for k in range(4,len(data)-58,10)if max(abs(data['cmd_v'][k:k+40]))>=.12]
        records={}
        for mode in ['baseline','full','speed']:
            predict=bind(r/('validation_'+name)/(mode+'.so'));mask=z['group']==group
            yp=predict(z['inputs'][mask]);e=yp-z['target'][mask]
            row['one_step'][mode]=dict(n=int(mask.sum()),rmse=np.sqrt(np.mean(e*e,0)).tolist(),max_abs=np.max(abs(e),0).tolist())
            state=np.column_stack((data['odom_v'][starts],data['wheel_angle'][starts]));future=[]
            for t in range(40):
                j=np.array(starts)+t-3
                inputs=np.column_stack((state,data['cmd_v'][j],data['command_wheel'][j],np.full(len(j),.05)))
                state=predict(inputs);future.append(state.copy())
            pred=np.asarray(future).transpose(1,0,2)
            truth=np.asarray([[ [data['odom_v'][k+t+1],data['wheel_angle'][k+t+1]]for t in range(40)]for k in starts])
            error=pred-truth;records[mode]=pred
            row['recursive'][mode]=dict(windows=len(starts),rmse=np.sqrt(np.mean(error**2,axis=(0,1))).tolist(),final_rmse=np.sqrt(np.mean(error[:,-1]**2,axis=0)).tolist(),max_abs=abs(error).max(axis=(0,1)).tolist())
        records['target']=truth;records['starts']=np.asarray(starts)
        np.savez_compressed(r/(name+'_recursive.npz'),**records);reports.append(row)
        (r/'prediction_validation.json').write_text(json.dumps(reports,indent=2));print(json.dumps(row),flush=True)
if __name__=='__main__':main()
