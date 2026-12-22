#!/usr/bin/env python3
"""Frozen no-ROS C++ experiment, explicit learned-model ablations."""
import argparse,json,subprocess
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--weights',type=Path);ap.add_argument('--name',default='candidate');a=ap.parse_args();r=a.root.resolve();o=r/a.name;o.mkdir(parents=True,exist_ok=True);w=a.weights.resolve()if a.weights else r
    header='''#include <atomic>
#include <mutex>
namespace residual {
using Callback=int(*)(const float*,float*);
Callback callback=nullptr;std::mutex lock;
std::atomic<unsigned long> calls{0};
'''
    for member in range(3):
        z=np.load(w/f'member{member}.npz')
        for key in z.files:
            values=','.join(format(float(x),'.9e')+'f'for x in z[key].ravel())
            header+=f'static const float m{member}_{key}[]={{'+values+'};\n'
    header+='''inline void dense(const float* x,const float* w,const float* b,int ni,int no,float* y,bool relu) {
 for(int j=0;j<no;++j)y[j]=b[j];
 for(int i=0;i<ni;++i)for(int j=0;j<no;++j)y[j]+=x[i]*w[i*no+j];
 if(relu)for(int j=0;j<no;++j)y[j]=std::max(0.f,y[j]);
}
inline void infer(const float* x,float* y) {
 y[0]=y[1]=0;float h[32],q[32],z[2];
'''
    for i in range(3):
        header+=f''' dense(x,m{i}_w0,m{i}_b0,8,32,h,true);
 dense(h,m{i}_w1,m{i}_b1,32,32,q,true);
 dense(q,m{i}_w2,m{i}_b2,32,2,z,false);
 y[0]+=std::max(-1.f,std::min(1.f,z[0]))*(.5f/3.f);
 y[1]+=std::max(-1.f,std::min(1.f,z[1]))*(.25f/3.f);
'''
    header+='''}
inline void apply(const float* x,float* y) {
 ++calls;
 if(callback){std::lock_guard<std::mutex> guard(lock);if(callback(x,y))throw std::runtime_error("BPU residual failure");}
 else infer(x,y);
}
}
extern "C" void residual_batch(const float* x,int n,float* y) {for(int i=0;i<n;++i)residual::infer(x+8*i,y+2*i);}
extern "C" void residual_callback(residual::Callback f) {residual::callback=f;}
extern "C" unsigned long residual_calls(int reset) {return reset?residual::calls.exchange(0):residual::calls.load();}
'''
    (o/'residual.h').write_text(header)
    original=(r/'snapshot/src/core.cpp').read_text()
    insert='''
#ifdef IGO_LEARNED_RESIDUAL
  // Corrections describe driven actuator response; original stopping/gear logic
  // and the original complete swept-footprint tests remain in use.
  if(dt<=.2+1e-9 && std::abs(command.v)>=p.speed_deadband && std::abs(command.v)>=.12 && s.v*command.v>=0) {
    const float input[]={float(s.v/1.6),float(measured_angle/.49),float(command.v/1.6),
      float(requested_angle/.49),float((command.v-s.v)/1.6),float((requested_angle-measured_angle)/.49),
      float(dt/.2),float(std::abs(s.v)/1.6)};
    float correction[2];residual::apply(input,correction);
    const double corrected_v=clamp(next.v+dt*correction[0],std::min(s.v,next.v),std::max(s.v,next.v));
    double corrected_angle=next.steering;
#ifndef IGO_SPEED_ONLY
    corrected_angle=clamp(next.steering+dt*correction[1],measured_angle-p.steering_rate*dt,measured_angle+p.steering_rate*dt);
#endif
    // Reproject BOTH outputs through the original coupled Ackermann envelope.
    next=advance(actuator,{corrected_v,std::tan(corrected_angle)/p.wheelbase},dt,physical);
  }
#endif
'''
    assert original.count('  next.omega*=p.yaw_response;')==1
    changed=original.replace('  next.omega*=p.yaw_response;',insert+'  next.omega*=p.yaw_response;')
    (o/'core.cpp').write_text('#include <stdexcept>\n#include <algorithm>\n#include "residual.h"\n'+changed)
    bridge=(ROOT/'validation/igo_frequency_20261111/response_bridge.cpp').read_text()
    (o/'bridge.cpp').write_text(bridge)
    # Step probe shares the identical learned correction and constraint projection.
    probe=(r/'predict.cpp').read_text();(o/'predict.cpp').write_text(probe)
    common=['g++','-std=c++14','-O3','-fopenmp','-ffp-contract=off','-shared','-fPIC','-DIGO_RESPONSE_MODEL','-I'+str(r/'snapshot/include'),str(o/'core.cpp'),str(o/'bridge.cpp'),str(o/'predict.cpp')]+[str(r/'snapshot/src'/x)for x in ['terminal_reference.cpp','reeds_shepp.cpp']]
    cmds=[]
    for mode,flags in [('baseline',[]),('full',['-DIGO_LEARNED_RESIDUAL']),('speed',['-DIGO_LEARNED_RESIDUAL','-DIGO_SPEED_ONLY'])]:
        cmd=common+flags+['-o',str(o/(mode+'.so'))];subprocess.run(cmd,check=True);cmds.append(cmd)
    (o/'build.json').write_text(json.dumps(dict(commands=cmds,weights=str(w),production_changed=False),indent=2))

if __name__=='__main__':main()
