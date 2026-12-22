#!/usr/bin/env python3
"""Extract offline IGO inputs from bags. Does not initialize a ROS node/publish."""
import argparse, ast, gzip, hashlib, json, math
from pathlib import Path
import numpy as np
import rosbag

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def poses(msg):
    return [[p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation),0,0,0] for p in msg.poses]

def main():
    parser=argparse.ArgumentParser();parser.add_argument('recording',type=Path);parser.add_argument('output',type=Path);parser.add_argument('--interval',type=float,default=.5);a=parser.parse_args()
    a.output.mkdir(parents=True,exist_ok=True);(a.output/'grids').mkdir(exist_ok=True)
    parameters=json.loads((a.recording/'parameters_start.json').read_text())['move_base']
    config=parameters['IGOLocalPlannerROS'].copy();base=ast.literal_eval(parameters['local_costmap']['footprint']);padding=parameters['local_costmap'].get('footprint_padding',0)
    footprint=[[x+math.copysign(padding,x),y+math.copysign(padding,y)] for x,y in base]
    # costmap_2d publishes a lossy cost percentage. Hard occupied/unknown cells
    # are exact; intermediate inflation costs are reconstructed approximately.
    translation=np.zeros(101,dtype=np.uint8);translation[1:99]=np.rint(1+(np.arange(1,99)-1)*251/97).astype(np.uint8);translation[99]=253;translation[100]=254
    grid=None;info=None;local=None;reference=None;active_goal=None;wheel=0.;odom=0.;omega=0.;last=-1e99;rows=[];trace=[];counts={};grid_ids=set()
    prefix='/move_base/IGOLocalPlannerROS';cost='/move_base/local_costmap/costmap'
    topics=[prefix+'/global_plan',prefix+'/local_plan',prefix+'/status',prefix+'/parameter_updates',cost,cost+'_updates','/odom','/m2_driver/wheel_angle','/cmd_vel','/move_base/goal','/move_base/status','/navigation_pause/status']
    for bag in sorted(a.recording.glob('*.bag')):
        with rosbag.Bag(str(bag)) as source:
            for topic,m,t in source.read_messages(topics=topics):
                ts=t.to_sec();counts[topic]=counts.get(topic,0)+1
                if topic==cost:
                    grid=np.asarray(m.data,dtype=np.int16).reshape(m.info.height,m.info.width).copy();info={'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,'origin_x':m.info.origin.position.x,'origin_y':m.info.origin.position.y,'frame':m.header.frame_id,'stamp':m.header.stamp.to_sec()}
                elif topic==cost+'_updates' and grid is not None:
                    if m.y+m.height<=grid.shape[0] and m.x+m.width<=grid.shape[1]:grid[m.y:m.y+m.height,m.x:m.x+m.width]=np.asarray(m.data,dtype=np.int16).reshape(m.height,m.width)
                elif topic==prefix+'/parameter_updates':
                    for field in ['bools','ints','doubles','strs']:
                        config.update({v.name:v.value for v in getattr(m,field)})
                elif topic=='/m2_driver/wheel_angle':wheel=m.data
                elif topic=='/odom':odom=m.twist.twist.linear.x;omega=m.twist.twist.angular.z;trace.append([ts,'odom',odom,omega])
                elif topic=='/cmd_vel':trace.append([ts,'cmd',m.linear.x,m.angular.z])
                elif topic==prefix+'/local_plan':local=m
                elif topic==prefix+'/global_plan':reference=m
                elif topic=='/move_base/goal':
                    active_goal=m
                    p=m.goal.target_pose.pose;trace.append([ts,'goal',m.goal_id.id,m.goal.target_pose.header.frame_id,p.position.x,p.position.y,yaw(p.orientation)])
                elif topic=='/move_base/status':trace.append([ts,'actions',[[s.goal_id.id,s.status,s.text] for s in m.status_list]])
                elif topic=='/navigation_pause/status':trace.append([ts,'pause',json.loads(m.data)])
                elif topic==prefix+'/status':
                    status=json.loads(m.data)
                    if local is not None and local.poses:
                        p=local.poses[0].pose;trace.append([ts,'pose',p.position.x,p.position.y,yaw(p.orientation)])
                    trace.append([ts,'igo',status])
                    if status.get('evaluations',0)==0 or local is None or reference is None or grid is None or active_goal is None or not local.poses or not reference.poses:continue
                    if local.header.stamp!=reference.header.stamp:continue
                    if status.get('valid',False) and ts-last<a.interval:continue
                    assert local.header.frame_id==reference.header.frame_id==info['frame']
                    raw=np.where(grid<0,255,translation[np.clip(grid,0,100)]).astype(np.uint8)
                    digest=hashlib.sha256(raw.tobytes()).hexdigest();filename=digest+'.npy'
                    if digest not in grid_ids:np.save(a.output/'grids'/filename,raw);grid_ids.add(digest)
                    state=poses(local)[0];state[3]=status.get('input_v',odom);state[5]=wheel;state[4]=state[3]*math.tan(wheel)/config.get('wheelbase',.65)
                    cfg=config.copy()
                    if status.get('goal_braking'):cfg['max_vel_x']=cfg['max_vel_x_backwards']=0.
                    # This recording uses planar camera_init goals. Compare the
                    # endpoint to distinguish clipped references from full ones.
                    assert active_goal.goal.target_pose.header.frame_id==info['frame']
                    target=active_goal.goal.target_pose.pose.position;end=reference.poses[-1].pose.position
                    terminal=math.hypot(end.x-target.x,end.y-target.y)<1e-3
                    rows.append({'time':ts,'goal_id':active_goal.goal_id.id,'state':state,'reference':poses(reference),'grid':dict(info,file='grids/'+filename),'footprint':footprint,'parameters':cfg,'recorded':status,'terminal':terminal})
                    last=ts
    with gzip.open(a.output/'snapshots.json.gz','wt') as f:json.dump(rows,f)
    with gzip.open(a.output/'trace.json.gz','wt') as f:json.dump(trace,f)
    summary={'recording':str(a.recording.resolve()),'snapshots':len(rows),'terminal_snapshots':sum(r['terminal'] for r in rows),'unique_grids':len(grid_ids),'counts':counts,'interval':a.interval,'limitations':['Inflation costs reconstructed from OccupancyGrid percentages; hard occupancy/unknown exact.','Start pose and transformed reference come from paired IGO paths; wheel angle is latest recorded feedback.','Only supports this recording with goals already in the costmap frame; no inferred TF transforms.','Snapshots test compatibility and feasibility, not counterfactual closed-loop vehicle motion.']}
    (a.output/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(summary,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
