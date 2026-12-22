#!/usr/bin/env python3
"""Task state-machine checks without a ROS master or hardware interfaces."""
import copy
import io
import json
import math
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_rectangle_track import FakeProfile
from selftest_experiment_geometry import build_plan
from selftest_experiment_node import SelftestExperiments
from precision_route_anchor import PrecisionRouteAnchors
from actionlib_msgs.msg import GoalStatus


class ExperimentStateMachine(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.ros=patch('rospy.is_shutdown',return_value=False);self.ros.start();self.addCleanup(self.ros.stop)
        self.name=patch('rospy.get_name',return_value='/rectangle_track');self.name.start();self.addCleanup(self.name.stop)
        self.node=object.__new__(SelftestExperiments)
        n=self.node;n.run_dir=Path(self.tmp.name);n.lock=threading.RLock();n.stop=threading.Event()
        n.continue_event=threading.Event();n.intentional_cancels=set();n.last_applied_profile={}
        n.active=True;n.goal_active=False;n.enforced=None;n.reason='';n.worker=None;n.children=[]
        n.frame='camera_init';n.experiment='3.5';n.costmap=None
        n.footprint=[(1.32,.5),(1.32,-.5),(-.62,-.5),(-.62,.5)]
        n.profile_client=FakeProfile();n.original_profile=None
        n.data=dict(state='PREPARING',active=True,experiment='3.5',run_id='unit-test',
            checkpoints_completed=[],gates_completed=[],loop_length_m=57.423,automatic_lap_completed=False)
        n.published=[];n.publish=lambda event:n.published.append(copy.deepcopy(n.data))
        n.begin_startup_obstacle_window=lambda:None
        n.show_plan=lambda plan:None;n.arm=lambda *args,**kwargs:None
        self.map_calls=[];n.mapping_start=lambda:self.map_calls.append('start')
        n.mapping_stop=lambda:self.map_calls.append('stop')
        n.client=SimpleNamespace(gh=None,cancel_goal=lambda:None)
        self.sections=[]
        def follow(section,log,progress):
            self.sections.append(section['id'])
            return section['target']
        n.follow_section=follow

    def launch(self,mode='3.5'):
        self.node.experiment=mode
        self.node.worker=threading.Thread(target=self.node.execute_plan,args=(build_plan(mode),),daemon=True)
        self.node.worker.start()
        self.addCleanup(self.stop_worker)

    def stop_worker(self):
        self.node.stop.set();self.node.continue_event.set()
        if self.node.worker:self.node.worker.join(timeout=2)

    def await_state(self,state,checkpoint=None):
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            with self.node.lock:data=dict(self.node.data)
            if data.get('state')==state and (checkpoint is None or data.get('checkpoint_id')==checkpoint):return data
            time.sleep(.005)
        self.fail('state not reached: '+repr((state,checkpoint,self.node.data)))

    def test_four_measurement_waits_require_four_distinct_manual_continues(self):
        self.launch()
        for index,checkpoint in enumerate(('P1','P2','P3','P4')):
            data=self.await_state('WAITING_MEASUREMENT',checkpoint)
            self.assertTrue(self.node.active)
            before=list(self.sections);time.sleep(.03)
            self.assertEqual(self.sections,before,'waiting advanced without operator')
            self.assertEqual(len(self.sections),index+1)
            self.assertEqual(data['next_checkpoint_id'],('P2','P3','P4','finish')[index])
            self.assertTrue(self.node.continue_task(None).success)
            self.assertFalse(self.node.continue_task(None).success,'repeated click consumed next checkpoint')
        self.node.worker.join(timeout=2)
        self.assertEqual(self.node.data['state'],'COMPLETE')
        self.assertEqual(self.sections,[s['id'] for s in build_plan('3.5')['sections']])
        records=[json.loads(line) for line in (self.node.run_dir/'measurements.jsonl').read_text().splitlines()]
        self.assertEqual([r['checkpoint_id'] for r in records],['P1','P2','P3','P4'])
        self.assertTrue(all(r['ground_truth_error_m'] is None for r in records))
        self.assertNotIn('start',self.map_calls)

    def test_active_preview_cannot_reanchor_or_change_experiment(self):
        self.node.experiment='3.5'
        self.node.pose=lambda:(_ for _ in ()).throw(AssertionError('active route was re-anchored'))
        self.node.show_plan=lambda plan:(_ for _ in ()).throw(AssertionError('active plan was replaced'))
        self.assertFalse(self.node.select_preview('3.9').success)
        self.assertEqual(self.node.experiment,'3.5')

    def test_precision_preview_and_restart_keep_map_coordinates(self):
        n=self.node;n.frame='map';n.precision_map_id='garage_test'
        path=Path(self.tmp.name)/'fixed_route.json';n.precision_anchors=PrecisionRouteAnchors(path)
        n.pose=lambda:(7.,-3.,.6)
        origin=n.route_origin('3.5')
        expected=build_plan('3.5',origin)
        n.pose=lambda:(25.,8.,1.2)
        self.assertEqual(n.route_origin('3.5'),origin)
        self.assertEqual(n.route_origin('3.9'),(25.,8.,1.2))
        n.precision_anchors=PrecisionRouteAnchors(path)
        self.assertEqual(n.route_origin('3.5'),origin)
        n.pose=lambda:(_ for _ in ()).throw(AssertionError('fixed preview sampled vehicle pose'))
        n.tf=SimpleNamespace(can_transform=lambda *args:True)
        plans=[];n.show_plan=lambda plan,**kw:plans.append(plan)
        n.idle_preview();n.idle_preview()
        self.assertEqual([p['checkpoints'] for p in plans],[expected['checkpoints']]*2)

    def test_precision_start_uses_saved_anchor_without_sampling_vehicle(self):
        n=self.node;n.frame='map';n.precision_map_id='garage_test'
        n.precision_anchors=PrecisionRouteAnchors(Path(self.tmp.name)/'fixed_route.json')
        origin=n.precision_anchors.freeze(n.frame,n.precision_map_id,(7.,-3.,.6))
        n.pose=lambda:(_ for _ in ()).throw(AssertionError('start moved the fixed route'))
        n.active=False;n.other_goal_active=False;n.output=Path(self.tmp.name)
        n.client.wait_for_server=lambda *args:True
        with patch('rospy.wait_for_service'),patch('selftest_experiment_node.threading.Thread') as worker:
            response=n.start_mode('3.5')
            self.assertTrue(response.success,response.message)
            plan=worker.call_args.kwargs['args'][0]
            self.assertEqual(plan['metadata']['origin'],list(origin))
            self.assertEqual(n.data['origin'],list(origin))

    def test_fixed_tracking_uses_saved_route_without_measurement_stops(self):
        n=self.node;n.frame='map';n.precision_map_id='garage_test'
        n.precision_anchors=PrecisionRouteAnchors(Path(self.tmp.name)/'fixed_route.json')
        origin=n.precision_anchors.freeze(n.frame,n.precision_map_id,(39.94,12.07,1.56))
        n.pose=lambda:(_ for _ in ()).throw(AssertionError('fixed lap sampled current vehicle origin'))
        n.active=False;n.other_goal_active=False;n.output=Path(self.tmp.name)
        n.client.wait_for_server=lambda *args:True
        with patch('rospy.wait_for_service'),patch('selftest_experiment_node.threading.Thread') as worker:
            response=n.start_mode('fixed_tracking')
            self.assertTrue(response.success,response.message)
            plan=worker.call_args.kwargs['args'][0]
        self.assertEqual(plan['points'],build_plan('3.5',origin)['points'])
        self.assertEqual(len(plan['sections']),1)
        self.assertFalse(plan['checkpoints'])
        self.assertFalse(plan['sections'][0]['stop_required'])
        self.assertEqual(plan['sections'][0]['target'][:2],list(origin[:2]))

    def test_fixed_tracking_finishes_without_waiting_for_measurement(self):
        self.node.wait_measurement=lambda *args: self.fail('fixed continuous lap waited at P point')
        self.launch('fixed_tracking')
        self.node.worker.join(timeout=2)
        self.assertFalse(self.node.worker.is_alive())
        self.assertEqual(self.sections,['reference_lap'])
        self.assertEqual(self.node.data['state'],'COMPLETE')
        self.assertFalse(self.node.data['checkpoints_completed'])
        self.assertNotIn('start',self.map_calls)

    def test_straight20_samples_current_heading_and_stops_at_forward_endpoint(self):
        n=self.node;n.frame='map';n.precision_map_id='garage_test'
        n.precision_anchors=PrecisionRouteAnchors(Path(self.tmp.name)/'fixed_route.json')
        n.precision_anchors.freeze(n.frame,n.precision_map_id,(39.,12.,1.56))
        origin=(7.,-3.,.63);n.pose=lambda:origin
        n.active=False;n.other_goal_active=False;n.output=Path(self.tmp.name)
        n.client.wait_for_server=lambda *args:True
        with patch('rospy.wait_for_service'),patch('selftest_experiment_node.threading.Thread') as worker:
            response=n.start_mode('straight20')
            self.assertTrue(response.success,response.message)
            plan=worker.call_args.kwargs['args'][0]
        c,s=math.cos(origin[2]),math.sin(origin[2])
        for p in plan['points']:
            dx,dy=p[0]-origin[0],p[1]-origin[1]
            self.assertAlmostEqual(-s*dx+c*dy,0.)
            self.assertGreaterEqual(c*dx+s*dy,-1e-10)
            self.assertAlmostEqual(p[2],origin[2])
        self.assertAlmostEqual(math.dist(plan['points'][0][:2],plan['points'][-1][:2]),20.)
        self.assertEqual(len(plan['sections']),1)
        self.assertEqual(plan['sections'][0]['target'],plan['points'][-1])
        self.assertFalse(plan['checkpoints']);self.assertFalse(plan['gates'])
        self.assertEqual(n.precision_anchors.origin(n.frame,n.precision_map_id),(39.,12.,1.56))

    def test_straight20_finishes_without_return_or_measurement(self):
        n=self.node
        n.wait_measurement=lambda *args:self.fail('straight route waited at a P point')
        n.begin_startup_obstacle_window=lambda:self.fail('straight route disabled obstacles')
        self.launch('straight20');n.worker.join(timeout=2)
        self.assertFalse(n.worker.is_alive());self.assertEqual(self.sections,['straight20'])
        self.assertEqual(n.data['state'],'COMPLETE')
        self.assertTrue(n.data['reference_route_completed']);self.assertFalse(n.data['automatic_lap_completed'])
        self.assertIsNone(n.data['return_position_error_m']);self.assertAlmostEqual(n.data['final_position_error_m'],0.)
        self.assertNotIn('start',self.map_calls)

    def test_cancel_while_measuring_never_sends_the_next_leg(self):
        self.launch();self.await_state('WAITING_MEASUREMENT','P1')
        self.assertTrue(self.node.cancel(None).success)
        self.node.worker.join(timeout=2)
        self.assertEqual(self.node.data['state'],'CANCELED')
        self.assertEqual(self.sections,['to_P1'])
        self.assertFalse(self.node.continue_task(None).success)

    def test_external_goal_while_measuring_never_resumes_original_task(self):
        self.launch();self.await_state('WAITING_MEASUREMENT','P1')
        self.node.goal_seen(SimpleNamespace(goal_id=SimpleNamespace(id='operator-other-goal')))
        self.node.worker.join(timeout=2)
        self.assertEqual(self.node.data['state'],'CANCELED')
        self.assertEqual(self.sections,['to_P1'])
        self.assertFalse(self.node.continue_task(None).success)

    def test_only_mapping_mode_starts_mapping(self):
        for mode in ('3.3','3.9'):
            with self.subTest(mode=mode):
                self.node.stop.clear();self.node.active=True;self.node.experiment=mode
                self.node.data.update(state='PREPARING',gates_completed=[])
                self.sections.clear();self.map_calls.clear()
                self.node.execute_plan(build_plan(mode))
                self.assertEqual(self.node.data['state'],'COMPLETE')
                self.assertEqual(self.map_calls.count('start'),1 if mode=='3.3' else 0)
                self.assertFalse(any(p['state']=='WAITING_MEASUREMENT' for p in self.node.published))

    def test_restore_preserves_external_parameter_edits(self):
        self.node.begin_profile();self.node.apply_direction(precise=True)
        self.node.profile_client.values['yaw_goal_tolerance']=.45
        self.node.restore_profile()
        self.assertEqual(self.node.profile_client.values['yaw_goal_tolerance'],.45)
        self.assertEqual(self.node.profile_client.values['xy_goal_tolerance'],.5)
        self.assertEqual(self.node.profile_client.values['motion_direction_mode'],0)
        self.assertTrue(self.node.profile_client.values['global_plan_overwrite_orientation'])

    def test_precision15_straight_arc_profiles_and_restore(self):
        original=dict(self.node.profile_client.values)
        self.node.begin_profile()
        self.node.apply_direction(precise=True,allow_reverse=True,curve=False)
        values=self.node.profile_client.values
        self.assertAlmostEqual(values['yaw_goal_tolerance'],math.pi/12)
        self.assertAlmostEqual(values['xy_goal_tolerance'],.08)
        self.assertEqual(values['motion_direction_mode'],0)
        self.assertEqual(values['path_weight'],8.)
        self.assertEqual(values['heading_weight'],2.)
        self.assertEqual(values['max_global_plan_lookahead_dist'],8.)
        self.node.apply_direction(precise=False,allow_reverse=True,curve=True)
        self.assertEqual(values['path_weight'],6.5)
        self.assertEqual(values['heading_weight'],1.5)
        self.assertEqual(values['max_global_plan_lookahead_dist'],2.8)
        self.node.restore_profile()
        self.assertEqual(self.node.profile_client.values,original)

    def test_near_point_waits_for_planner_stopped_acknowledgement(self):
        self.node.follow_section=SelftestExperiments.follow_section.__get__(self.node)
        self.node.begin_profile();self.node.data['loop_length_m']=12.
        self.node.pose=lambda:(12.,0.,0.)
        sent=[];self.node.send=lambda p:sent.append(p)
        states=[GoalStatus.ACTIVE,GoalStatus.ACTIVE,GoalStatus.SUCCEEDED]
        calls=[]
        def action_state():
            calls.append(True);return states[min(len(calls)-1,2)]
        self.node.client.get_state=action_state
        section=dict(id='to_P1',kind='measurement_leg',points=[(0.,0.,0.),(12.,0.,0.)],stop_required=True)
        self.assertEqual(self.node.follow_section(section,io.StringIO(),0.),(12.,0.,0.))
        self.assertEqual(len(calls),3)
        self.assertEqual(self.node.profile_client.values['xy_goal_tolerance'],.08)

    def test_continue_while_driving_cannot_queue_a_future_skip(self):
        self.node.data['state']='TRACKING'
        self.assertFalse(self.node.continue_task(None).success)
        self.assertFalse(self.node.continue_event.is_set())

    def test_cancel_during_profile_update_prevents_following_goal_send(self):
        self.node.follow_section=SelftestExperiments.follow_section.__get__(self.node)
        self.node.begin_profile();sent=[]
        self.node.pose=lambda:(0.,0.,0.)
        self.node.client.send_goal=lambda goal:sent.append(goal)
        original=self.node.profile_client.update_configuration
        def cancel_during_update(values):
            result=original(values);self.node.stop.set();return result
        self.node.profile_client.update_configuration=cancel_during_update
        section=dict(id='to_P1',kind='measurement_leg',points=[(0.,0.,0.),(12.,0.,0.)],stop_required=True)
        with self.assertRaises(RuntimeError):
            self.node.follow_section(section,io.StringIO(),0.)
        self.assertEqual(sent,[])

    def cone_grid(self,x,y):
        from nav_msgs.msg import OccupancyGrid
        grid=OccupancyGrid();grid.header.frame_id='camera_init';grid.info.resolution=.1
        grid.info.width=400;grid.info.height=200;grid.info.origin.position.x=-10
        grid.info.origin.position.y=-10;grid.info.origin.orientation.w=1.;grid.data=[0]*80000
        for row in range(round((y-.2+10)*10),round((y+.2+10)*10)):
            for col in range(round((x-.2+10)*10),round((x+.2+10)*10)):
                grid.data[row*400+col]=100
        return grid

    def test_s_transit_allows_obstructed_reference_and_sends_clear_exit(self):
        self.node.experiment='3.9'
        from rectangle_track_geometry import distances
        from reference_navigation import reference_goal
        section=next(s for s in build_plan('3.9')['sections'] if s['kind']=='physical_s_transit')
        self.node.costmap=self.cone_grid(4.,4.)
        self.assertIsNone(reference_goal(section['points'],distances(section['points']),0,
            self.node.costmap,self.node.footprint),'fixture must obstruct original straight-approach selector')
        self.node.follow_section=SelftestExperiments.follow_section.__get__(self.node)
        self.node.begin_profile();self.node.pose=lambda:tuple(section['target'])
        sent=[];self.node.send=lambda point:sent.append(point)
        self.node.client.get_state=lambda:GoalStatus.SUCCEEDED
        self.node.follow_section(section,io.StringIO(),0.)
        self.assertEqual(sent,[section['target']])

    def test_s_transit_does_not_send_a_goal_inside_a_cone(self):
        self.node.experiment='3.9'
        section=next(s for s in build_plan('3.9')['sections'] if s['kind']=='physical_s_transit')
        self.node.costmap=self.cone_grid(2.,4.)
        self.node.follow_section=SelftestExperiments.follow_section.__get__(self.node)
        self.node.begin_profile();sent=[];self.node.send=lambda point:sent.append(point)
        with self.assertRaises(RuntimeError):
            self.node.follow_section(section,io.StringIO(),0.)
        self.assertEqual(sent,[])

    def test_precision_target_is_reached_through_ordered_lookahead(self):
        section=build_plan('3.5')['sections'][0]
        self.node.follow_section=SelftestExperiments.follow_section.__get__(self.node)
        self.node.begin_profile();pose=[(0.,0.,0.)]
        self.node.pose=lambda:pose[0]
        sent=[]
        def send(point):sent.append(point);pose[0]=tuple(point)
        self.node.send=send;self.node.client.get_state=lambda:GoalStatus.SUCCEEDED
        self.node.follow_section(section,io.StringIO(),0.)
        self.assertGreater(len(sent),1)
        self.assertLess(sent[0][0],9.)
        self.assertEqual(sent[-1],section['target'])
        self.assertEqual(self.node.profile_client.values['motion_direction_mode'],0)

    def test_precision_occupied_checkpoint_is_not_counted(self):
        section=build_plan('3.5')['sections'][0]
        self.node.costmap=self.cone_grid(12.,0.)
        self.node.follow_section=SelftestExperiments.follow_section.__get__(self.node)
        self.node.begin_profile();self.node.pose=lambda:(10.,0.,0.)
        self.node.reference_endpoint=lambda *args:len(section['points'])-1
        self.node.send=lambda point:None;self.node.client.get_state=lambda:GoalStatus.ACTIVE
        with self.assertRaisesRegex(RuntimeError,'目标点'):
            self.node.follow_section(section,io.StringIO(),0.)
        self.assertEqual(self.node.data['checkpoints_completed'],[])

    def test_precision_tolerance_is_only_tight_in_final_approach(self):
        section=build_plan('3.5')['sections'][0]
        self.node.follow_section=SelftestExperiments.follow_section.__get__(self.node)
        section['points']=[section['points'][0],section['points'][-1]]
        self.node.begin_profile();poses=iter([(0.,0.,0.),(5.,0.,0.),(11.,0.,0.),(8.,0.,0.),(12.,0.,0.)])
        self.node.pose=lambda:next(poses)
        sent=[];self.node.send=lambda point:sent.append(point)
        seen=[]
        def state():
            seen.append(self.node.profile_client.values['xy_goal_tolerance'])
            return GoalStatus.SUCCEEDED if len(seen)==4 else GoalStatus.ACTIVE
        self.node.client.get_state=state
        self.node.follow_section(section,io.StringIO(),0.)
        self.assertEqual(seen,[.5,.08,.5,.08])
        self.assertEqual(sent,[section['target']])

    def test_reference_rejoin_does_not_require_clear_straight_approach(self):
        from rectangle_track_geometry import distances
        from reference_navigation import reference_goal
        points=build_plan('3.5')['sections'][0]['points']
        self.node.costmap=self.cone_grid(9.,0.)
        self.assertIsNone(reference_goal(points,distances(points),0,self.node.costmap,self.node.footprint))
        from reference_navigation import pose_clear
        candidate=self.node.reference_endpoint(points,distances(points),0)
        self.assertIsNotNone(candidate)
        self.assertGreaterEqual(distances(points)[candidate],8.)
        self.assertTrue(pose_clear(points[candidate],self.node.costmap,self.node.footprint))


if __name__=='__main__':unittest.main(verbosity=2)
