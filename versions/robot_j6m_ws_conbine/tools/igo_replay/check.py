#!/usr/bin/env python3
"""Evaluate extracted recorded snapshots, entirely offline through the C++ core."""
import argparse,ctypes as C,gzip,json,math
from pathlib import Path
import numpy as np

def main():
    ap=argparse.ArgumentParser();ap.add_argument('dataset',type=Path);ap.add_argument('library',type=Path);ap.add_argument('report',type=Path);a=ap.parse_args()
    lib=C.CDLL(str(a.library.resolve()));dp=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS');bp=np.ctypeslib.ndpointer(dtype=np.uint8,flags='C_CONTIGUOUS')
    lib.igo_create.argtypes=[C.c_uint];lib.igo_create.restype=C.c_void_p;lib.igo_destroy.argtypes=[C.c_void_p]
    lib.igo_solve.argtypes=[C.c_void_p,dp,dp,C.c_int,bp,C.c_int,C.c_int,dp,dp,C.c_int,dp,C.c_int,dp,dp,C.c_int]
    keys=[('max_vel_x',.8),('max_vel_x_backwards',.3),('max_vel_theta',.6),('acc_lim_x',2),('acc_lim_theta',.5),('wheelbase',.65),('min_turning_radius',1.35),('xy_goal_tolerance',.5),('yaw_goal_tolerance',.3),('max_global_plan_lookahead_dist',12),('horizon',4),('period',.1),('decel_lim_x',.18),('stopping_delay',1.2),('max_steering_rate',.6),('steering_change_weight',.5),('motion_direction_mode',0),('samples',48),('iterations',4),('knots',10),('allow_init_with_backwards_motion',True),('global_plan_overwrite_orientation',True),('goal_yaw_required',True),('path_weight',5),('heading_weight',1),('obstacle_weight',5),('progress_weight',5)]
    with gzip.open(a.dataset/'snapshots.json.gz','rt') as f:snapshots=json.load(f)
    rows=[];cache={}
    for i,s in enumerate(snapshots):
        params=s['parameters'];g=s['grid'];file=g['file']
        if file not in cache:cache[file]=np.load(a.dataset/file)
        state=np.array(s['state'],dtype=np.float64);ref=np.array(s['reference'],dtype=np.float64);fp=np.array(s['footprint'],dtype=np.float64);config=np.array([params.get(k,v) for k,v in keys],dtype=np.float64)
        grid_info=np.array([g['resolution'],g['origin_x'],g['origin_y']],dtype=np.float64);out=np.zeros(8);path=np.zeros((256,6));handle=lib.igo_create(17)
        try:code=lib.igo_solve(handle,state,ref,len(ref),cache[file],g['width'],g['height'],grid_info,fp,len(fp),config,s['terminal'],out,path,256)
        finally:lib.igo_destroy(handle)
        assert code==0
        valid=bool(out[0]);checks=[]
        if valid:
            v,w=out[1:3];p=params
            checks=[abs(w)<=abs(v)/p['min_turning_radius']+1e-6,abs(v-state[3])<=p['acc_lim_x']*.1+1e-6,abs(w-state[4])<=p['acc_lim_theta']*.1+1e-6]
            # Actual wheel feedback occasionally exceeds configured curvature.
            if abs(state[5])<=math.atan(p['wheelbase']/p['min_turning_radius'])+1e-6 and abs(v)>1e-8:
                checks.append(abs(math.atan(p['wheelbase']*w/v)-state[5])<=p['max_steering_rate']*.1+1e-6)
        rows.append({'index':i,'time':s['time'],'recorded_valid':s['recorded']['valid'],'valid':valid,'initial_footprint_clear':bool(out[6]),'v':out[1],'omega':out[2],'ms':out[3],'constraints_ok':all(checks),'deceleration':config[12],'delay':config[13]})
    timings=[r['ms'] for r in rows];summary={'snapshots':len(rows),'valid':sum(r['valid'] for r in rows),'invalid':sum(not r['valid'] for r in rows),'initial_footprint_occupied':sum(not r['initial_footprint_clear'] for r in rows),'constraint_failures':sum(not r['constraints_ok'] for r in rows),'p95_ms':float(np.percentile(timings,95)),'max_ms':max(timings),'rows':rows,'mode':'Independent solves of recorded input snapshots, no ROS publishing or closed-loop claim'}
    a.report.write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps({k:v for k,v in summary.items() if k!='rows'},indent=2))
if __name__=='__main__':main()
