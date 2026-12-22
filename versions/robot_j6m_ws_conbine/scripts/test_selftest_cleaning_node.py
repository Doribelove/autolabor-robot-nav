#!/usr/bin/env python3
"""3.1 task handover/cancel checks with real messages and no ROS master."""
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import selftest_cleaning_node as module
from actionlib_msgs.msg import GoalID, GoalStatus
from move_base_msgs.msg import MoveBaseActionGoal
from autolabor_fod_control.front_visual_servo import FrontVisualServo, ObservedTargetMemory
from test_rectangle_track import FakeProfile, FakePublisher

TEST_SOURCE = Path(__file__).resolve().parents[1]/'src/application/autolabor_fod_control/test'
sys.path.insert(0, str(TEST_SOURCE))
from test_front_visual_servo import frame, obj, locked


class StepEvent(threading.Event):
    def __init__(self, limit=1):
        super().__init__();self.remaining=limit
    def wait(self, timeout=None):
        self.remaining-=1
        if self.remaining <= 0:self.set()
        return self.is_set()


class Client:
    def __init__(self, node=None):
        self.node=node;self.sent=[];self.canceled=[];self.state=GoalStatus.ACTIVE
        self.gh=None
    def set_goal_id(self, name):
        self.gh=SimpleNamespace(comm_state_machine=SimpleNamespace(action_goal=SimpleNamespace(goal_id=GoalID(id=name))))
    def send_goal(self, goal):
        self.sent.append(goal);self.set_goal_id('/selftest_cleaning-'+str(len(self.sent)))
    def cancel_goal(self):
        goal=self.gh.comm_state_machine.action_goal.goal_id
        self.canceled.append(goal.id)
        if self.node:self.node.cancel_seen(goal)
    def get_state(self):return self.state
    def wait_for_server(self, timeout):return True


class Orchestration(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.patches=[patch.object(module.rospy,'is_shutdown',return_value=False),
                      patch.object(module.rospy,'get_name',return_value='/selftest_cleaning'),
                      patch.object(module.rospy.Time,'now',return_value=module.rospy.Time.from_sec(100)),
                      patch.object(module.time,'time',return_value=100.1)]
        for p in self.patches:p.start();self.addCleanup(p.stop)

    def node(self):
        node=object.__new__(module.SelftestCleaning)
        node.lock=threading.RLock();node.stop=StepEvent();node.active=True
        node.data=dict(run_id='test',state='PREPARING',completed_targets=0)
        node.run_dir=Path(self.temp.name);node.output=node.run_dir
        node.frame='camera_init';node.reason='test loop complete';node.enforced=None
        node.worker=None;node.children=[];node.goal_active=False;node.other_goal_active=False
        node.begin_startup_obstacle_window=lambda:None
        node.profile_client=FakeProfile();node.original_profile=None
        node.last_applied_profile={}
        node.costmap=None;node.footprint=[(1.32,.5),(1.32,-.5),(-.62,-.5),(-.62,.5)]
        node.route_pub=FakePublisher();node.marker_pub=FakePublisher();node.status_pub=FakePublisher();node.refresh_pub=FakePublisher()
        node.latest_frame=None;node.latest_capture_pose=None;node.perception_detail='test'
        node.intentional_cancels=set();node.last_command=None;node.last_command_at=0.
        node.client=Client(node);node.client.set_goal_id('/selftest_cleaning-initial')
        node.pose=lambda:(0.,0.,0.);node.servo=FrontVisualServo();node.last_preview=0.
        node.memory=ObservedTargetMemory()
        node.path_requests=[]
        node.set_path=lambda request:(node.path_requests.append(request) or SimpleNamespace(success=True))
        node.set_reference_path=node.set_path
        node.begin_profile()
        return node

    def run_once(self,node):
        with self.assertRaises(RuntimeError):
            node.run_patrol([(0.,0.,0.),(8.,0.,0.),(16.,0.,0.)],io.StringIO())

    def test_constructor_publishes_idle_but_no_motion_or_planner_requests(self):
        client=Client();publishers={};calls=[]
        def param(name,default=None):
            return self.temp.name if name=='~output' else default
        def pub(name,*args,**kwargs):
            publishers[name]=FakePublisher();return publishers[name]
        fake_thread=SimpleNamespace(start=lambda:None,is_alive=lambda:False)
        with patch.object(module.rospy,'get_param',side_effect=param), \
             patch.object(module.rospy,'Publisher',side_effect=pub), \
             patch.object(module.rospy,'Subscriber',return_value=None), \
             patch.object(module.rospy,'Service',return_value=None), \
             patch.object(module.rospy,'ServiceProxy',return_value=lambda request:calls.append(request)), \
             patch.object(module.rospy,'Timer',return_value=None), \
             patch.object(module.rospy,'on_shutdown',return_value=None), \
             patch.object(module.RectangleTrack.__init__.__globals__['actionlib'],'SimpleActionClient',return_value=client), \
             patch.object(module.RectangleTrack.__init__.__globals__['tf2_ros'],'Buffer',return_value=SimpleNamespace()), \
             patch.object(module.RectangleTrack.__init__.__globals__['tf2_ros'],'TransformListener',return_value=None), \
             patch.object(module.threading,'Thread',return_value=fake_thread):
            node=module.SelftestCleaning()
        self.assertFalse(node.active);self.assertEqual(node.data['state'],'IDLE')
        self.assertEqual(client.sent,[]);self.assertEqual(client.canceled,[]);self.assertEqual(calls,[])
        self.assertNotIn('/cmd_vel',publishers)
        self.assertTrue(publishers['/selftest_cleaning/status'].messages)

    def test_exact_own_cancel_is_ignored_but_external_cancel_all_ends_task(self):
        node=self.node();node.goal_active=True
        node.cancel_own()
        self.assertEqual(node.client.canceled,['/selftest_cleaning-initial'])
        self.assertFalse(node.stop.is_set())
        node.cancel_seen(GoalID(id='another-client-goal'))
        self.assertFalse(node.stop.is_set())
        node.cancel_seen(GoalID())
        self.assertTrue(node.stop.is_set())

    def test_external_goal_cannot_be_canceled_by_cleanup_and_does_not_clear_its_path(self):
        node=self.node();node.reason=''
        def external(_points,_log,*args,**kwargs):
            node.command_goal((2.,0.,0.),force=True)
            incoming=MoveBaseActionGoal();incoming.goal_id.id='/external_client-42'
            node.goal_seen(incoming)
            raise RuntimeError('external goal')
        node.run_patrol=external;node.show_plan=lambda plan:None
        node.execute_plan(dict(points=[(0.,0.,0.),(8.,0.,0.)]))
        self.assertEqual(node.data['state'],'CANCELLED')
        self.assertEqual(node.client.canceled,['/selftest_cleaning-1'])
        self.assertEqual(len(node.client.sent),1)
        self.assertEqual(len(node.path_requests),1,'cleanup changed the external task planner mode')

    def test_near_delayed_target_already_under_brush_cancels_without_new_goal(self):
        node=self.node();node.servo=locked(x=1.5,y=0)
        node.pose=lambda:(.5,0.,0.);node.latest_frame=frame(1,100.,[obj(1.5,0.)]);node.latest_capture_pose=(0.,0.,0.)
        node.goal_active=True;node.last_command=(1.,0.,0.)
        self.run_once(node)
        self.assertEqual(node.client.sent,[])
        self.assertEqual(node.client.canceled,['/selftest_cleaning-initial'])
        self.assertEqual(node.data['completed_targets'],0)

    def test_stale_locked_camera_cancels_and_fails_without_pickup_count(self):
        node=self.node();node.servo=locked();node.goal_active=True
        with patch.object(module.time,'time',return_value=103.):
            with self.assertRaisesRegex(RuntimeError,'前视伺服中断'):
                node.run_patrol([(0.,0.,0.),(8.,0.,0.)],io.StringIO())
        self.assertEqual(node.client.sent,[])
        self.assertEqual(node.client.canceled,['/selftest_cleaning-initial'])
        self.assertEqual(node.data['completed_targets'],0)

    def test_far_missing_target_stops_approach_without_blind_advance(self):
        node=self.node();node.servo=locked(x=4.,y=0,bottom=450.);node.goal_active=True
        node.latest_frame=frame(2,100.1,[]);node.latest_capture_pose=(0.,0.,0.)
        self.run_once(node)
        self.assertEqual(node.servo.state,'LOSS_CONFIRM');self.assertFalse(node.servo.near_armed)
        self.assertEqual(node.client.sent,[]);self.assertEqual(node.client.canceled,['/selftest_cleaning-initial'])
        self.assertEqual(node.data['completed_targets'],0)

    def test_failed_task_restores_original_tolerances_and_direction(self):
        node=self.node();original=dict(node.profile_client.values)
        def failed(_points,_log):
            node.direction(1,precise=True)
            node.apply_profile_fields(dict(xy_goal_tolerance=.04))
            node.command_goal((.9,0.,0.),force=True)
            raise RuntimeError('obstacle encountered before completing measured pass')
        node.run_patrol=failed;node.show_plan=lambda plan:None
        node.execute_plan(dict(points=[(0.,0.,0.),(8.,0.,0.)]))
        self.assertEqual(node.data['state'],'FAILED');self.assertFalse(node.active)
        self.assertEqual(node.profile_client.values,original)
        self.assertEqual(node.data['completed_targets'],0)
        self.assertEqual(len(node.path_requests),1)

    def test_preparing_cancel_does_not_clear_external_path_or_apply_direction(self):
        node=self.node();original=dict(node.profile_client.values)
        node.stop.set();node.reason='external goal during preparation'
        node.execute_plan(dict(points=[(0.,0.,0.),(8.,0.,0.)]))
        self.assertEqual(node.data['state'],'CANCELLED')
        self.assertEqual(node.path_requests,[]);self.assertEqual(node.client.sent,[])
        self.assertEqual(node.profile_client.values,original)
        self.assertEqual(node.profile_client.updates,[])

    def test_cleanup_preserves_changed_external_profile_fields(self):
        node=self.node()
        def external(_points,_log,*args,**kwargs):
            node.direction(1,precise=True)
            node.apply_profile_fields(dict(xy_goal_tolerance=.04))
            node.profile_client.update_configuration(dict(motion_direction_mode=-1,xy_goal_tolerance=.12))
            incoming=MoveBaseActionGoal();incoming.goal_id.id='/external_client-43'
            node.goal_seen(incoming)
            raise RuntimeError('external task with its own parameters')
        node.run_patrol=external;node.show_plan=lambda plan:None
        node.execute_plan(dict(points=[(0.,0.,0.),(8.,0.,0.)]))
        self.assertEqual(node.data['state'],'CANCELLED')
        self.assertEqual(node.profile_client.values['motion_direction_mode'],-1)
        self.assertEqual(node.profile_client.values['xy_goal_tolerance'],.12)
        self.assertEqual(node.profile_client.values['yaw_goal_tolerance'],.3)
        self.assertTrue(node.profile_client.values['global_plan_overwrite_orientation'])
        self.assertEqual(node.last_applied_profile,{})

    def test_pickup_count_uses_measured_point_eight_and_restores_patrol_tolerance(self):
        node=self.node();node.stop=StepEvent(limit=6)
        steps=iter([(100.,(0.,0.,0.),[obj(1.6,0.)]),
                    (100.1,(0.,0.,0.),[]),
                    (100.21,(0.,0.,0.),[]),
                    (100.32,(.79,0.,0.),[]),
                    (100.43,(.81,0.,0.),[]),
                    (100.54,(.81,0.,0.),[])])
        clock=[100.];sequence=[0]
        def pose():
            stamp,current,objects=next(steps);clock[0]=stamp+.01;sequence[0]+=1
            node.latest_frame=frame(sequence[0],stamp,objects)
            node.latest_capture_pose=current
            return current
        node.pose=pose
        log=io.StringIO()
        with patch.object(module.time,'time',side_effect=lambda:clock[0]):
            with self.assertRaises(RuntimeError):
                node.run_patrol([(0.,0.,0.),(8.,0.,0.),(16.,0.,0.)],log)
        self.assertEqual(node.data['completed_targets'],1)
        entries=[json.loads(line) for line in log.getvalue().splitlines()]
        blind=[entry for entry in entries if entry['state']=='BLIND_ADVANCE']
        self.assertEqual(len(blind),1)
        self.assertEqual(blind[0]['completed_targets'],0)
        self.assertAlmostEqual(blind[0]['blind_forward_m'],.79)
        self.assertEqual(entries[-1]['state'],'PATROL')
        self.assertEqual(entries[-1]['completed_targets'],1)
        self.assertAlmostEqual(node.client.sent[1].target_pose.pose.position.x,.9)
        self.assertEqual(node.client.canceled,['/selftest_cleaning-1','/selftest_cleaning-2'])
        self.assertEqual(node.profile_client.values['xy_goal_tolerance'],.5)

    def test_memory_observation_pose_needs_new_front_frame_before_servo(self):
        node=self.node();node.stop=StepEvent(limit=3)
        cached=frame(1,100.,[obj(4.,0.,bottom=450.)])
        updated=frame(2,100.3,[obj(3.5,0.,bottom=450.)])
        pi=3.141592653589793
        steps=iter([(100.1,(5.,0.,0.),cached,(0.,0.,0.)),
                    (100.2,(7.5,0.,pi),cached,(0.,0.,0.)),
                    (100.31,(7.5,0.,pi),updated,(7.5,0.,pi))])
        clock=[100.1]
        def pose():
            now,current,image,capture=next(steps);clock[0]=now
            node.latest_frame=image;node.latest_capture_pose=capture
            return current
        node.pose=pose;log=io.StringIO()
        with patch.object(module.time,'time',side_effect=lambda:clock[0]):
            with self.assertRaises(RuntimeError):
                node.run_patrol([(0.,0.,0.),(8.,0.,0.),(16.,0.,0.)],log)
        entries=[json.loads(line) for line in log.getvalue().splitlines()]
        self.assertEqual([entry['state'] for entry in entries],['REACQUIRE','REACQUIRE','SERVO'])
        self.assertTrue(all(entry['completed_targets']==0 for entry in entries))
        self.assertEqual(node.data['completed_targets'],0)
        self.assertEqual(node.memory.pending_count,1)
        self.assertEqual(node.servo.selected.observed,100.3)
        first=node.client.sent[0].target_pose.pose.position
        self.assertAlmostEqual(first.x,7.5);self.assertAlmostEqual(first.y,0)
        self.assertEqual(node.client.canceled,['/selftest_cleaning-1'])

    def test_failed_reobservation_does_not_retry_without_new_detection(self):
        node=self.node();node.stop=StepEvent(limit=4);node.client.state=GoalStatus.SUCCEEDED
        positions=iter([(100.1,(5.,0.,0.),frame(1,100.,[obj(4.,0.,bottom=450.)]),(0.,0.,0.)),
                        (100.2,(7.5,0.,3.141592653589793),frame(2,100.2,[]),(7.5,0.,3.141592653589793)),
                        (102.2,(7.5,0.,3.141592653589793),frame(3,102.2,[]),(7.5,0.,3.141592653589793)),
                        (102.3,(7.5,0.,3.141592653589793),frame(4,102.3,[]),(7.5,0.,3.141592653589793))])
        clock=[100.1]
        def pose():
            now,current,image,capture=next(positions);clock[0]=now
            node.latest_frame=image;node.latest_capture_pose=capture
            return current
        node.pose=pose;log=io.StringIO()
        with patch.object(module.time,'time',side_effect=lambda:clock[0]):
            with self.assertRaises(RuntimeError):
                node.run_patrol([(0.,0.,0.),(8.,0.,0.),(16.,0.,0.)],log)
        entries=[json.loads(line) for line in log.getvalue().splitlines()]
        self.assertEqual([entry['state'] for entry in entries],['REACQUIRE','REACQUIRE','PATROL','PATROL'])
        self.assertEqual(node.data['completed_targets'],0)
        self.assertEqual(node.memory.pending_count,1)
        events=[json.loads(line)['event'] for line in (node.run_dir/'target_events.jsonl').read_text().splitlines()]
        self.assertEqual(events,['reacquire_start','reacquire_no_visual_confirmation'])

    def test_reacquire_preempt_does_not_publish_patrol_before_external_callback(self):
        node=self.node();node.client.state=GoalStatus.PREEMPTED
        node.pose=lambda:(5.,0.,0.)
        node.latest_frame=frame(1,100.,[obj(4.,0.,bottom=450.)])
        node.latest_capture_pose=(0.,0.,0.)
        self.run_once(node)
        self.assertEqual(len(node.client.sent),1,'preempted observation must not reclaim navigation with a patrol goal')
        self.assertEqual(node.data['completed_targets'],0)

    def test_near_start_without_lap_progress_cannot_finish(self):
        node=self.node();node.stop=StepEvent(limit=3)
        points=module.build_plan(origin=(0.,0.,0.))['points']
        node.pose=lambda:(.1,.1,0.)
        with self.assertRaises(RuntimeError):
            node.run_patrol(points,io.StringIO())
        self.assertLess(node.data['route_progress_m'],1.)
        self.assertGreater(node.data['route_length_m'],50.)
        self.assertGreater(len(node.client.sent),0)
        self.assertEqual(node.data['state'],'PATROL')

    def patrol_pose_sequence(self,node,final_pose,final_action_state=GoalStatus.ACTIVE):
        points=module.build_plan(origin=(0.,0.,0.))['points']
        lengths=module.distances(points)
        route_samples=[points[i] for i in range(0,len(points),8) if lengths[-1]-lengths[i]>1.]
        poses=iter(route_samples+[final_pose]);node.stop=StepEvent(limit=len(route_samples)+1)
        index=[0]
        def pose():
            current=next(poses);index[0]+=1
            if index[0]==len(route_samples)+1:node.client.state=final_action_state
            return current
        node.pose=pose
        return points

    def test_completed_lap_finishes_with_actual_position_without_heading_alignment(self):
        node=self.node()
        points=self.patrol_pose_sequence(node,(.3,.1,0.))
        # The final route heading is -pi/2; a different heading must not request
        # an additional parking manoeuvre once the original XY tolerance holds.
        node.run_patrol(points,io.StringIO())
        self.assertLessEqual(node.data['route_length_m']-node.data['route_progress_m'],.65)
        self.assertFalse(node.goal_active)
        self.assertGreater(len(node.client.canceled),0)
        self.assertEqual(node.client.state,GoalStatus.ACTIVE)
        self.assertTrue(all(values.get('motion_direction_mode',0)==0 for values in node.profile_client.updates))
        node.restore_profile()
        self.assertEqual(node.profile_client.values['motion_direction_mode'],0)
        self.assertEqual(node.profile_client.values['xy_goal_tolerance'],.5)

    def test_completed_progress_far_from_endpoint_does_not_finish_even_on_action_success(self):
        for result in (GoalStatus.ACTIVE,GoalStatus.SUCCEEDED):
            with self.subTest(action_state=result):
                node=self.node()
                points=self.patrol_pose_sequence(node,(.7,.1,0.),result)
                with self.assertRaises(RuntimeError):
                    node.run_patrol(points,io.StringIO())
                self.assertLessEqual(node.data['route_length_m']-node.data['route_progress_m'],.65)
                self.assertNotEqual(node.data['state'],'COMPLETE')

    def progress_for_samples(self,samples):
        node=self.node();node.stop=StepEvent(limit=len(samples))
        poses=iter(samples);node.pose=lambda:next(poses)
        points=module.build_plan(origin=(0.,0.,0.))['points'];log=io.StringIO()
        with self.assertRaises(RuntimeError):
            node.run_patrol(points,log)
        entries=[json.loads(line) for line in log.getvalue().splitlines()]
        self.assertEqual(len(entries),len(samples))
        return node,entries

    def test_repeated_far_off_reference_observations_do_not_advance_progress(self):
        node,entries=self.progress_for_samples([(0.,0.,0.)]+[(18.,-4.,0.)]*25)
        self.assertEqual([entry['reference_index'] for entry in entries],[0]*26)
        self.assertEqual(node.data['route_progress_m'],0.)
        self.assertEqual(node.data['state'],'PATROL')

    def test_progress_resumes_only_after_returning_to_reference_corridor(self):
        far=[(4.,-3.,0.),(8.,-3.,0.),(12.,-3.,0.),(18.,-3.,0.)]*5
        samples=[(0.,0.,0.),(2.,0.,0.)]+far+[(4.,1.5,0.),(6.,1.5,0.),(8.,1.5,0.)]
        node,entries=self.progress_for_samples(samples)
        frozen=entries[1]['route_progress_m']
        self.assertAlmostEqual(frozen,2.,delta=.15)
        self.assertTrue(all(entry['route_progress_m']==frozen for entry in entries[2:2+len(far)]))
        self.assertGreater(entries[2+len(far)]['route_progress_m'],frozen+1.)
        self.assertGreater(node.data['route_progress_m'],7.8)
        self.assertLess(node.data['route_progress_m'],8.2)

    def test_repeated_coincident_start_end_pose_never_skips_whole_lap(self):
        node,entries=self.progress_for_samples([(0.,0.,0.)]*30)
        self.assertEqual([entry['reference_index'] for entry in entries],[0]*30)
        self.assertEqual(node.data['route_progress_m'],0.)
        self.assertGreater(node.data['route_length_m'],50.)
        self.assertNotEqual(node.data['state'],'COMPLETE')

    def test_actual_arrival_at_sent_reference_endpoint_recovers_after_long_detour(self):
        node=self.node();node.stop=StepEvent(limit=2);ticks=[0]
        points=module.build_plan(origin=(0.,0.,0.))['points'];log=io.StringIO()
        def pose():
            ticks[0]+=1
            if ticks[0]==1:return (0.,0.,0.)
            endpoint=node.client.sent[0].target_pose.pose.position
            return (endpoint.x,endpoint.y,0.)
        node.pose=pose
        with self.assertRaises(RuntimeError):node.run_patrol(points,log)
        entries=[json.loads(line) for line in log.getvalue().splitlines()]
        self.assertEqual(entries[0]['route_progress_m'],0.)
        self.assertGreaterEqual(entries[1]['route_progress_m'],8.)
        self.assertLess(entries[1]['route_progress_m'],8.2)
        self.assertEqual(node.client.state,GoalStatus.ACTIVE,'action success is not the arrival proof')

    def test_unreached_reference_endpoint_cannot_advance_progress_by_action_success(self):
        for state in (GoalStatus.ACTIVE,GoalStatus.SUCCEEDED):
            with self.subTest(action_state=state):
                node=self.node();node.stop=StepEvent(limit=12);ticks=[0]
                points=module.build_plan(origin=(0.,0.,0.))['points'];log=io.StringIO()
                def pose():
                    ticks[0]+=1
                    if ticks[0]==1:return (0.,0.,0.)
                    endpoint=node.client.sent[0].target_pose.pose.position
                    node.client.state=state
                    return (endpoint.x-.7,endpoint.y-3.,0.)
                node.pose=pose
                with self.assertRaises(RuntimeError):node.run_patrol(points,log)
                entries=[json.loads(line) for line in log.getvalue().splitlines()]
                self.assertEqual(len(entries),12)
                self.assertTrue(all(entry['reference_index']==0 for entry in entries))
                self.assertEqual(node.data['route_progress_m'],0.)


if __name__=='__main__':unittest.main(verbosity=2)
