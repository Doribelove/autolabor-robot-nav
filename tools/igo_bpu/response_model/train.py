#!/usr/bin/env python3
"""Grouped real-log residual experiment. Only local files; no ROS or actuation."""
import argparse, ctypes as C, hashlib, json, subprocess
from pathlib import Path
import numpy as np
import torch
from torch import nn

ROOT = Path(__file__).resolve().parents[3]
torch.set_num_threads(2)
SCALE = np.array([1.6,.49,1.6,.49,1.6,.49,.2,1.6], np.float32)

def features(v,d,u,a,dt):
    return np.stack([v,d,u,a,u-v,a-d,dt,np.abs(v)],-1)/SCALE

def build_reference(out):
    source=out/'snapshot'
    cpp='''#include "igo_local_planner/core.h"
using namespace igo_local_planner;
extern "C" void predict_rows(const double* x,int n,double* y) {
 Parameters p;p.forward=1.6;p.reverse=.8;p.angular=1.4;p.angular_acceleration=1.;
 p.radius=1.23;p.speed_time_constant=.5;p.steering_time_constant=.2;
 p.yaw_response=.75;p.speed_deadband=.12;
 for(int i=0;i<n;++i) {const double* r=x+5*i;
 State s{0,0,0,r[0],r[0]*tan(r[1])/.65,r[1]};
 auto v=Optimizer::predict(s,{r[2],tan(r[3])/.65},r[4],p);
 y[2*i]=v.v;y[2*i+1]=v.steering;
 }}'''
    (out/'predict.cpp').write_text('#include <cmath>\n'+cpp)
    cmd=['g++','-std=c++14','-O3','-fopenmp','-shared','-fPIC','-I'+str(source/'include'),str(out/'predict.cpp')]+[str(source/'src'/x)for x in ['core.cpp','terminal_reference.cpp','reeds_shepp.cpp']]+['-o',str(out/'predict.so')]
    subprocess.run(cmd,check=True)
    lib=C.CDLL(str((out/'predict.so').resolve()));arr=np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS')
    lib.predict_rows.argtypes=[arr,C.c_int,arr]
    def predict(x):
        x=np.ascontiguousarray(x,np.float64);y=np.zeros((len(x),2));lib.predict_rows(x,len(x),y);return y
    return predict

def network(seed):
    torch.manual_seed(seed)
    return nn.Sequential(nn.Linear(8,32),nn.ReLU(),nn.Linear(32,32),nn.ReLU(),nn.Linear(32,2))

def fit(X,Y,groups,seed,epochs=600):
    model=network(seed);x=torch.tensor(X,dtype=torch.float32);y=torch.tensor(Y,dtype=torch.float32)
    # Each entire run has equal weight; long stationary tails do not dominate.
    w=np.array([1/np.sum(groups==i)for i in groups]);w=w/w.mean()
    w=torch.tensor(w[:,None],dtype=torch.float32)
    opt=torch.optim.AdamW(model.parameters(),lr=.003,weight_decay=.02)
    for _ in range(epochs):
        loss=(w*(model(x)-y).square()).mean();opt.zero_grad();loss.backward();opt.step()
    return model.eval()

def numpy_model(m,x):
    with torch.no_grad():return m(torch.tensor(x,dtype=torch.float32)).numpy()

def save_model(model,path):
    weights={}
    for i,j in enumerate([0,2,4]):
        weights['w'+str(i)]=model[j].weight.detach().numpy().T
        weights['b'+str(i)]=model[j].bias.detach().numpy()
    np.savez(path,**weights)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();o=a.output.resolve();o.mkdir(parents=True,exist_ok=True)
    base=build_reference(o);sources=ROOT/'validation/igo_vehicle_model_20261111/dynamics'
    arrays=[];names=[];manifest=[]
    for f in sorted(sources.glob('*_aligned.csv')):
        z=np.genfromtxt(f,delimiter=',',names=True);n=len(z);rows=[]
        for step in [1,2,4]:
            # Drop interpolation after the last trial state and the delay prefix.
            for k in range(4,n-step-17):
                # Actual applied command estimated by fixed pre-existing .15 s delay.
                # Retain only commands held for this window: this is a one-step model,
                # not a claim that later command changes were already applied.
                j=k-3
                if np.ptp(z['cmd_v'][j:j+step+1])>.03 or np.ptp(z['command_wheel'][j:j+step+1])>.03:continue
                v,d,u,ang=z['odom_v'][k],z['wheel_angle'][k],z['cmd_v'][j],z['command_wheel'][j]
                if not np.all(np.isfinite([v,d,u,ang])) or abs(u)<.12 or v*u<0:continue
                # Learn only driven motion; original zero/gear-transition handling stays.
                rows.append([v,d,u,ang,.05*step,z['odom_v'][k+step],z['wheel_angle'][k+step]])
        if rows:
            arrays.append(np.asarray(rows));names.append(f.stem.replace('_aligned',''))
            manifest.append(dict(path=str(f.relative_to(ROOT)),sha256=hashlib.sha256(f.read_bytes()).hexdigest(),samples=len(rows)))
    data=np.concatenate(arrays);group=np.concatenate([np.full(len(v),i)for i,v in enumerate(arrays)])
    x=data[:,:5];nominal=base(x);dt=x[:,4,None];raw_y=(data[:,5:]-nominal)/dt
    scales=np.array([.5,.25]);Y=np.clip(raw_y/scales,-1,1).astype(np.float32)
    X=features(*x.T).astype(np.float32)
    # Every trial is excluded once. Network size/epochs/clips fixed before folds.
    reports=[];pred=np.zeros_like(nominal)
    for i,name in enumerate(names):
        train=group!=i;test=~train
        members=[fit(X[train],Y[train],group[train],s)for s in [17,31,101]]
        r=np.mean([np.clip(numpy_model(m,X[test]),-1,1)for m in members],axis=0)
        pred[test]=nominal[test]+dt[test]*r*scales
        # Match deployment envelope: no new speed/sign/steering-rate permissions.
        pred[test,0]=np.clip(pred[test,0],np.minimum(x[test,0],nominal[test,0]),np.maximum(x[test,0],nominal[test,0]))
        pred[test,1]=np.clip(pred[test,1],x[test,1]-.6*x[test,4],x[test,1]+.6*x[test,4])
        e0=nominal[test]-data[test,5:];e1=pred[test]-data[test,5:]
        report=dict(run=name,n=int(test.sum()),baseline_rmse=np.sqrt(np.mean(e0**2,axis=0)).tolist(),enhanced_rmse=np.sqrt(np.mean(e1**2,axis=0)).tolist(),baseline_max_abs=np.abs(e0).max(0).tolist(),enhanced_max_abs=np.abs(e1).max(0).tolist())
        reports.append(report);print(json.dumps(report),flush=True)
        fold=o/'folds'/name;fold.mkdir(parents=True,exist_ok=True)
        for k,m in enumerate(members):save_model(m,fold/f'member{k}.npz')
    # Deployment/throughput candidate trained on all logs, never called held-out.
    for k,seed in enumerate([17,31,101]):save_model(fit(X,Y,group,seed),o/f'member{k}.npz')
    np.savez_compressed(o/'heldout.npz',features=X,inputs=x,target=data[:,5:],nominal=nominal,enhanced=pred,group=group)
    summary=dict(scope='leave-one-entire-trial-out, receipt-clock .15s delay, driven-motion only',features=8,hidden=[32,32],members=3,steps_s=[.05,.1,.2],rows=len(data),runs=names,sources=manifest,folds=reports,baseline_rmse=np.sqrt(np.mean((nominal-data[:,5:])**2,0)).tolist(),enhanced_rmse=np.sqrt(np.mean((pred-data[:,5:])**2,0)).tolist(),residual_scale=scales.tolist(),feature_scale=SCALE.tolist())
    (o/'training.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps({k:v for k,v in summary.items()if k not in ['sources','folds']},ensure_ascii=False),flush=True)

if __name__=='__main__':main()
