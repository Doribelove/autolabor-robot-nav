"""Read the Dec 2026 scalar bag cache without ROS transport. Print observations as CSV.

Usage: python3 replay_week_pickup.py /path/to/trusted/复现实验
The archive includes local Python modules and local pickle caches. Use the
original trusted analysis directory only. No raw ROS topics are published.
"""
import csv
import math
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock
from dataclasses import replace

import test_goal_target_matching as fixture
from autolabor_fod_control.pickup_review import GROUP_VERIFICATION_ROI, approach_view, loss_warning
from autolabor_fod_control.recovery_verification import RecoveryVerification
from autolabor_fod_msgs.msg import FodDetection
from geometry_msgs.msg import TransformStamped

V, M = fixture.VISUAL, fixture.MODE


def transform(x=0., y=0., yaw=0., *_):
    tf = TransformStamped()
    t, q = tf.transform.translation, tf.transform.rotation
    t.x, t.y, t.z = x+.96*math.cos(yaw), y+.96*math.sin(yaw), .07
    c, s = .5*math.cos(yaw/2), .5*math.sin(yaw/2)
    q.x, q.y, q.z, q.w = c+s, -c+s, c-s, -c-s
    return tf


def select(w, ctx, s, e):
    a = e['acq']
    ref = w.goal(s,e,a)
    if not ref:
        raise ValueError('no frozen point for '+e['tag'])
    params = dict(group_profile=True, preferred_track_id=e['seed_id'] or 0,
                  recovery_reference_goal=dict(frame_id='camera_init', route_id=e['tag'],
                                               x=ref[0], y=ref[1], vehicle_footprint=[
                                                   [1.22,.4],[1.22,-.4],[-.52,-.4],[-.52,.4]]))
    seed = w.event_frame(s,e['seed'],e['seed_id'],e['range'])
    if seed:
        params['preferred_target'] = vars(w.pixel(seed[1]))
    n = ctx.handoff_servo({'/fod_visual_servo/'+k:v for k,v in params.items()})
    n.target_u_px = s['cx']
    n.max_runtime_horizontal_error = .90
    n.operator_disable_requested = threading.Event()
    # No actuation: record only the servo request, not a hypothetical new path.
    n.recovery_reference_goal['allow_group_search'] = bool(w.near(s['route'],a)[1].get('active'))
    n.machine_config = replace(n.machine.config, recovery_loss_grace_sec=1., roi_top_fraction=.47,
                               recovery_region_top_fraction=0., recovery_region_width_fraction=.66)
    n.machine = V.TargetPhaseMachine(n.machine_config)
    n._hard_stop = n._publish_status = mock.Mock()

    def lookup(frame, camera, stamp, *args):
        if frame == 'base_link':
            return transform()
        p = w.pose(s,stamp.to_sec())
        if not p:
            raise V.tf2_ros.TransformException('no interpolated GPS pose')
        return transform(*p)

    n.steering_tf_buffer = Obj(lookup_transform=lookup)
    n.odom_history = [Obj(stamp_sec=t,x=x,y=y,yaw=yaw,frame_id='odom',child_frame_id='base_link')
                      for t,x,y,yaw,v in w.rows(s['odom_pose'],a-1.5,a+.5)]
    n.pickup_frames = []
    rejected = set()
    first_lock, decision_at = '-', None
    for i,(time, stamp, _, boxes) in enumerate(w.rows(s['det'],a-1,min(a+2.5,e['abort'] or e['end']))):
        obs = tuple(w.pixel(r) for r in boxes if r[1] in w.ALLOWED and w.recovery_depth_allowed(w.pixel(r)))
        frame = V.DetectionFrame(i,time,stamp,1280,720,obs,tuple(x for x in obs if x.confidence>=.12))
        n.pickup_frames.append(frame)
        if time < a:
            continue
        n._take_detection_events = lambda:[frame]
        with mock.patch.object(V.rospy.Time,'now',return_value=V.rospy.Time.from_sec(time)), \
                mock.patch.object(V.time,'monotonic',return_value=time):
            n._process_detection_events()
        rejected.update(r['track_id'] for r in n.pickup_rejections)
        if n.phase != 'ACQUIRE':
            decision_at = round(time-a,3)
            if time < a+.50 and n.machine.locked:
                first_lock = n.machine.locked.track_id
            break
    return first_lock,'|'.join(map(str,sorted(rejected))),bool(seed),n.phase,decision_at


def detection(r):
    d = FodDetection()
    d.track_id,d.class_name,d.confidence,d.anchor_px.x,d.anchor_px.y = r[:5]
    d.bbox.x_offset,d.bbox.y_offset,d.bbox.width,d.bbox.height = r[5:9]
    d.depth_valid,d.depth_m,d.range_m = r[9:]
    return d


def postcheck(w, ctx, s, e, shift):
    # Reconstruct ROI evidence only. Never pretend that alternative steering
    # or a different pickup would have produced the same post-check image.
    t, mode = w.near(s['mode'],e['done'])
    v = mode['verification']
    if v['result'] not in ('PASSED','FOD_REMAINS') or not v['detection_frames']:
        return None
    seq = w.rows(s['det'],t-2,t+shift)[-v['detection_frames']:]
    n = ctx.node
    n.verification = c = RecoveryVerification()
    n.gps_fallback_enabled = False
    n.group_profile,n.allowed_class_names = True,w.ALLOWED
    n.verification_roi = GROUP_VERIFICATION_ROI
    c.phase,c.observe_ros_started = 'OBSERVING',seq[0][1]-.01
    for time,stamp,_,boxes in seq:
        with mock.patch.object(M.rospy.Time,'now',return_value=M.rospy.Time.from_sec(time)), \
                mock.patch.object(M.time,'monotonic',return_value=time):
            ctx.feed([detection(r) for r in boxes],stamp)
    if c.review_required:
        source = c.side if c.side.residual_detected else c.uncertain
        return ('side' if source is c.side else 'uncertain')+'#'+str(source.stable_track_id)
    return 'FOD_REMAINS' if c.residual_detected else 'clear'


def alignment(w,s,e):
    # Independent of post-stop selection. Use the latest messages that had
    # reached the controller at the recorded handoff, not the later lock.
    t = e['seed']
    if not t:
        return [None]*5
    g = w.before(s['gps'],t)
    odom = w.before(s['odom'],t)
    cmd = w.before(s['gc'],t)
    goal = w.goal(s,e,t) or (w.goal(s,e,e['acq']) if e['acq'] else None)
    if not g or not odom or not goal or t-g[0]>.6 or t-odom[0]>.6:
        return [None]*5
    x,y,yaw = g[3:6]
    requested = cmd[1] if cmd and t-cmd[0] <= .5 else 0.
    a = approach_view(x,y,yaw,*goal,odom[1],requested)
    outcome = 'gps' if a.hold_reason else 'frontal_only' if a.central_only else 'eligible'
    return [round(math.dist((x,y),goal),3), round(a.error_deg,2),round(odom[1],3),round(requested,3),outcome]


def audit(w):
    out = csv.writer(sys.stdout,lineterminator='\n')
    out.writerow(['attempt','actual_lock','original_0.5s','new_0.5s','last_z_m','loss_gate',
                  'reported','roi_minus100ms','roi','roi_plus100ms','rejected_ids','seed_matched',
                  'approach_messages','max_gap_ms','max_receipt_age_ms','servo_2.5s','decision_at_s',
                  'seed_distance_m','heading_error_deg','speed_mps','gps_cmd_mps','handoff_view'])
    for _,s,events in w.sessions():
        if not events:
            continue
        w.prepare(s)
        for e in events:
            ctx = fixture.GoalMatchingTest()
            ctx.setUp()
            try:
                ctx.node.camera_info.P = list(s['calib'][0][3:9])+[0.,0.,0.,0.,1.,0.]
                old,new,z,gate,rejected,matched,state,at = [None]*8
                if e['frames']==1:
                    old = w.choose(s,e,'一帧')[0] or '-'
                    new,rejected,matched,state,at = select(w,ctx,s,e)
                if e['blind']:
                    _,(last,r),_ = w.pair(s,e)
                    recent = [(d[1],x[10]) for d in w.rows(s['det'],e['app']-.15,last[0]+1e-5)
                              for x in d[3] if x[0]==r[0] and x[9]]
                    last_valid,z = recent[-1] if recent else (None,None)
                    gate = 'review' if loss_warning(z,last_valid,last[1]) else 'near'
                checks = [postcheck(w,ctx,s,e,shift) if e['done'] else None for shift in (-.1,0.,.1)]
                stream = w.rows(s['det'],e['app'],e['blind'] or e['end']) if e['app'] else []
                gap = max((b[0]-a[0] for a,b in zip(stream,stream[1:])),default=0.)
                age = max((d[0]-d[1] for d in stream),default=0.)
                out.writerow([e['tag'],e['lock_id'],old,new,z,gate,e['result'],*checks,rejected,matched,
                              len(stream),round(gap*1000,2),round(age*1000,2),state,at,*alignment(w,s,e)])
            finally:
                ctx.doCleanups()


if __name__ == '__main__':
    sys.path.insert(0,str(Path(sys.argv[1]).resolve(strict=True)))
    import choice
    with mock.patch.object(V.rospy,'logwarn_throttle'), mock.patch.object(V.rospy,'logwarn'):
        audit(choice)
