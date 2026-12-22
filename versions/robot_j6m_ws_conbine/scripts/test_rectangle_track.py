#!/usr/bin/env python3
"""Geometry and task orchestration checks; no ROS master or real motion."""
import copy
import json
import math
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from rectangle_track_geometry import rounded_rectangle, transform, distances, progress_index, chunk_end


class Geometry(unittest.TestCase):
    def test_metric_curve_and_forward_tangents(self):
        route=rounded_rectangle(); arc=distances(route)
        self.assertEqual(route[0][:2],route[-1][:2])
        self.assertAlmostEqual(route[-1][2],-math.pi/2)
        self.assertEqual(route[0],(0,0,0))
        self.assertAlmostEqual(arc[-1],60-12+3*math.pi,delta=.003)
        self.assertAlmostEqual(min(p[0] for p in route),0)
        self.assertAlmostEqual(max(p[0] for p in route),24)
        self.assertAlmostEqual(min(p[1] for p in route),0)
        self.assertAlmostEqual(max(p[1] for p in route),6)
        for a,b in zip(route,route[1:]):
            distance=math.hypot(b[0]-a[0],b[1]-a[1])
            dyaw=math.atan2(math.sin(b[2]-a[2]),math.cos(b[2]-a[2]))
            self.assertLessEqual(abs(dyaw)/distance,1/2+.0002)
            mid=a[2]+dyaw/2
            self.assertGreater(((b[0]-a[0])*math.cos(mid)+(b[1]-a[1])*math.sin(mid))/distance,.999)

    def test_origin_rotates_and_scales_in_metres(self):
        points=transform([(0,0,0),(30,6,0)],(12,-4,math.pi/2))
        self.assertEqual(points[0],(12,-4,math.pi/2))
        self.assertAlmostEqual(points[1][0],6)
        self.assertAlmostEqual(points[1][1],26)

    def test_closed_loop_progress_cannot_skip(self):
        points=rounded_rectangle(); arc=distances(points)
        self.assertEqual(progress_index(points,arc,0,*points[-1][:2]),0)
        self.assertLess(arc[progress_index(points,arc,0,*points[150][:2])],3.01)
        for i in range(len(points)-1):
            end=chunk_end(arc,i)
            self.assertGreater(end,i)
            self.assertLessEqual(arc[end]-arc[i],12.151)

    def test_invalid_geometry_rejected(self):
        for args in [(30,6,3.1),(30,10,5.1),(0,10,3),(30,float('nan'),3)]:
            with self.assertRaises(ValueError):rounded_rectangle(*args)


class NoWaitEvent(threading.Event):
    def wait(self, timeout=None):return self.is_set()


class FakePublisher:
    def __init__(self):self.messages=[]
    def publish(self,value):self.messages.append(copy.deepcopy(value))


class FakeProfile:
    def __init__(self):
        self.values=dict(motion_direction_mode=0,global_plan_overwrite_orientation=True,
                         xy_goal_tolerance=.5,yaw_goal_tolerance=.3,
                         cusp_xy_tolerance=.2,cusp_yaw_tolerance=.15,
                         max_global_plan_lookahead_dist=8.,path_weight=5.,heading_weight=1.)
        self.updates=[]
    def get_configuration(self,**kw):return dict(self.values)
    def update_configuration(self,values):
        self.updates.append(dict(values));self.values.update(values);return dict(self.values)


class Orchestration(unittest.TestCase):
    def run_mission(self, interrupt_at=None, fail_at=None):
        import rectangle_track_node as module
        from types import SimpleNamespace
        from actionlib_msgs.msg import GoalStatus
        node=object.__new__(module.RectangleTrack)
        tmp=tempfile.TemporaryDirectory();node.run_dir=Path(tmp.name)
        node.lock=threading.RLock();node.stop=NoWaitEvent();node.active=True
        node.data=dict(run_id='test',state='PREPARING',automatic_lap_completed=False)
        node.frame='camera_init';node.reason='';node.enforced=None
        node.goal_active=False;node.children=[]
        node.profile_client=FakeProfile();node.original_profile=None;node.costmap=None
        node.footprint=[(1.32,.5),(1.32,-.5),(-.62,-.5),(-.62,.5)]
        node.route_pub=FakePublisher();node.marker_pub=FakePublisher()
        node.status_pub=FakePublisher();node.refresh_pub=FakePublisher()
        node.mapping_start=lambda:None;node.mapping_stop=lambda:{'test':'mapping_stub'}
        commands=[];requests=[];current=[0.,0.,0.];target=[0.,0.,0.];ticks=[0]
        def set_path(request):
            requests.append(copy.deepcopy(request));return SimpleNamespace(success=True)
        node.set_path=set_path
        def send(goal):
            p=goal.target_pose.pose
            target[:]=[p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)]
            commands.append(target[:])
        def pose():
            ticks[0]+=1
            if ticks[0]==interrupt_at:
                node.reason='模拟外部取消';node.stop.set()
            if node.enforced:
                points=node.enforced.path.poses
                nearest=min(range(len(points)),key=lambda i:math.hypot(
                    points[i].pose.position.x-current[0],points[i].pose.position.y-current[1]))
                p=points[min(nearest+3,len(points)-1)].pose
                current[:]=[p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)]
            else:
                d=math.hypot(target[0]-current[0],target[1]-current[1]);t=min(1,.45/max(d,1e-9))
                current[:]=[current[0]+t*(target[0]-current[0]),current[1]+t*(target[1]-current[1]),target[2]]
            return current[:]
        def get_state():
            if ticks[0]==fail_at:return GoalStatus.ABORTED
            return GoalStatus.SUCCEEDED if math.hypot(current[0]-target[0],current[1]-target[1])<.01 else GoalStatus.ACTIVE
        canceled=[]
        node.pose=pose
        node.client=SimpleNamespace(send_goal=send,get_state=get_state,cancel_goal=lambda:canceled.append(True))
        with patch.object(module.rospy.Time,'now',return_value=module.rospy.Time.from_sec(1)), \
             patch.object(module.rospy,'is_shutdown',return_value=False):
            node.execute((0,0,0))
        result=copy.deepcopy(node.data)
        result['commands']=commands;result['requests']=requests
        result['profile']=dict(node.profile_client.values)
        result['trajectory']=[json.loads(s) for s in (node.run_dir/'trajectory.jsonl').read_text().splitlines()]
        tmp.cleanup();return result

    def test_incremental_costmap_changes_endpoint_availability(self):
        from rectangle_track_node import RectangleTrack
        from nav_msgs.msg import OccupancyGrid
        from map_msgs.msg import OccupancyGridUpdate
        from reference_navigation import pose_clear
        node=object.__new__(RectangleTrack);node.frame='camera_init';node.lock=threading.RLock();node.costmap=None
        grid=OccupancyGrid();grid.header.frame_id=node.frame
        grid.info.resolution=1.;grid.info.width=20;grid.info.height=20
        grid.info.origin.orientation.w=1.;grid.data=[0]*400
        node.map_seen(grid)
        footprint=[(1.,.4),(1.,-.4),(-.5,-.4),(-.5,.4)]
        self.assertTrue(pose_clear((10,10,0),node.costmap,footprint))
        update=OccupancyGridUpdate();update.header.frame_id=node.frame
        update.x=10;update.y=10;update.width=1;update.height=1;update.data=[100]
        node.map_updated(update)
        self.assertFalse(pose_clear((10,10,0),node.costmap,footprint))
        self.assertEqual(grid.data[210],0)  # No mutation of the previous snapshot.
        update.data=[0];node.map_updated(update)
        self.assertTrue(pose_clear((10,10,0),node.costmap,footprint))

    def test_one_lap_has_no_initial_finish_and_returns_to_click_pose(self):
        r=self.run_mission()
        self.assertEqual(r['state'],'COMPLETE');self.assertTrue(r['automatic_lap_completed'])
        self.assertGreater(r['commands'][0][0],7.9)
        self.assertEqual(r['commands'][0][1:], [0,0])
        self.assertEqual(r['commands'][-1],[0,0,-math.pi/2])
        self.assertGreater(len(r['commands']),5)
        track=[x for x in r['trajectory'] if x['state']=='TRACKING']
        self.assertLess(track[0]['progress_m'],1)
        self.assertGreater(track[-1]['progress_m'],56)
        self.assertTrue(all(a['progress_m']<=b['progress_m'] for a,b in zip(track,track[1:])))
        self.assertFalse(r['requests'][-1].coverage_active)
        self.assertTrue(all(not r.coverage_active and not r.enforced_path.active for r in r['requests']))
        self.assertEqual(r['profile']['motion_direction_mode'],0)
        self.assertTrue(r['profile']['global_plan_overwrite_orientation'])

    def test_cancel_does_not_send_return_or_complete(self):
        r=self.run_mission(interrupt_at=40)
        self.assertEqual(r['state'],'CANCELED')
        self.assertFalse(r['automatic_lap_completed'])
        self.assertNotEqual(r['commands'][-1],[0,0,-math.pi/2])
        self.assertFalse(r['requests'][-1].coverage_active)

    def test_navigation_failure_keeps_failed_result(self):
        r=self.run_mission(fail_at=30)
        self.assertEqual(r['state'],'FAILED')
        self.assertFalse(r['automatic_lap_completed'])
        self.assertFalse(r['requests'][-1].coverage_active)


if __name__=='__main__':unittest.main(verbosity=2)
