#!/usr/bin/env python3
"""Independent geometric coverage and task-sequencing checks; no real robot I/O."""
import copy,json,math,sys,tempfile,threading,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/sweeper_mcp/scripts'))
from relative_coverage_geometry import front_swaths
from test_rectangle_track import FakePublisher,NoWaitEvent,FakeProfile
from test_agent_planning import FakeLLM,LocalMCP
from sweeper_mcp.agent import AgentRunner,AgentError
from sweeper_mcp.mock_backend import MockBackend
from sweeper_mcp.relative_coverage_semantics import front_request

PLAN={'steps':[{'tool':'start_relative_coverage','arguments':{'width_m':3.,'length_m':10.},'description':'清扫前方3×10米'},
               {'tool':'return_to_coverage_start','arguments':{},'description':'返回本次起点'}],'answer':'','needs_clarification':False}

class RelativeGeometry(unittest.TestCase):
    def test_corner_pitch_assigns_one_metre_bands_and_forward_headings(self):
        p=front_swaths(10,3)
        self.assertEqual(len(p['swaths']),3)
        self.assertEqual(p['region'],[(0.,0.,0.),(10,0.,0.),(10,3,0.),(0.,3,0.)])
        self.assertEqual(p['swaths'][0][0],(0.,0.,0.))
        for iy in range(301):
            self.assertTrue(any(lo-1e-9<=iy*.01<=hi+1e-9 for lo,hi in p['assigned_bands_m']))
        for lane in p['swaths']:
            self.assertTrue(all((b[0]-a[0])*math.cos(a[2])>0 and a[1]==b[1] for a,b in zip(lane,lane[1:])))
        for a,b in zip(p['swaths'],p['swaths'][1:]):
            self.assertAlmostEqual(b[0][1]-a[0][1],1.)
            self.assertAlmostEqual(a[-1][0],b[0][0])
            self.assertAlmostEqual(abs(a[-1][2]-b[0][2]),math.pi)
        q=front_swaths(10,2)
        self.assertEqual(len(q['swaths']),2)
        self.assertGreaterEqual(q['headland_depth_m'],2*1.64+1.32)
        one=front_swaths(10,1)
        self.assertEqual(one['width_m'],1.)
        self.assertEqual([lane[0][1] for lane in one['swaths']],[0.])
        self.assertEqual(one['planning_width_m'],1.)
    def test_spoken_dimensions_and_invalid_geometry(self):
        for text in ['清扫前方3×10米区域','清扫前方三米乘十米区域','清扫前面长十米宽三米的区域']:
            self.assertEqual(front_request(text),dict(width_m=3,length_m=10))
        self.assertEqual(front_request('请清扫车头正前方宽一米、长十米的区域，完成后返回本次起点'),
                         dict(width_m=1,length_m=10))
        for length,width in [(0,3),(10,float('nan')),(-2,3)]:
            with self.assertRaises(ValueError):front_swaths(length,width)

class Sequencing(unittest.TestCase):
    def test_cancel_while_covering_never_dispatches_return(self):
        class RunningBackend(MockBackend):
            def start_relative_coverage(self,width_m,length_m):
                super().start_relative_coverage(width_m,length_m)
                self.relative.update(state='SWEEPING',active=True)
                return self._result(self.relative)
        mcp=LocalMCP(RunningBackend())
        runner=AgentRunner(local=True,llm=FakeLLM(PLAN),mcp=mcp,authorization_checker=lambda:True,poll_interval=.001)
        timer=threading.Timer(.05,runner.cancel);timer.start()
        r=runner.run('清扫前方3×10米，然后返回起点',execute=True);timer.join()
        self.assertEqual(r['state'],'CANCELLED');self.assertFalse(mcp.backend.relative['active'])
        self.assertNotIn('return_to_coverage_start',[x[0] for x in mcp.backend.calls])
    def test_two_steps_execute_in_order(self):
        mcp=LocalMCP();runner=AgentRunner(local=True,llm=FakeLLM(PLAN),mcp=mcp,
            authorization_checker=lambda:True,poll_interval=.001)
        r=runner.run('清扫前方三米乘十米的区域，然后返回起点',execute=True)
        self.assertEqual(r['state'],'SUCCEEDED')
        self.assertEqual([x[0] for x in mcp.backend.calls],['start_relative_coverage','return_to_coverage_start'])
    def test_failure_does_not_return(self):
        mcp=LocalMCP(MockBackend(fail_tool='start_relative_coverage'))
        runner=AgentRunner(local=True,llm=FakeLLM(PLAN),mcp=mcp,authorization_checker=lambda:True)
        r=runner.run('清扫前方3×10米，然后返回起点',execute=True)
        self.assertEqual(r['state'],'FAILED')
        self.assertNotIn('return_to_coverage_start',[x[0] for x in mcp.backend.calls])
    def test_mismatched_dimensions_or_missing_return_rejected(self):
        for plan in [dict(PLAN,steps=PLAN['steps'][:1]),dict(PLAN,steps=list(reversed(PLAN['steps']))),
                     dict(PLAN,steps=[dict(PLAN['steps'][0],arguments={'width_m':10,'length_m':3}),PLAN['steps'][1]])]:
            runner=AgentRunner(local=True,llm=FakeLLM(plan),mcp=LocalMCP())
            with self.assertRaises(AgentError):runner.plan('清扫前方3×10米区域，然后返回起点')

class Orchestration(unittest.TestCase):
    def make(self,tmp,fail=False,cancel=False):
        import relative_coverage_node as module
        from actionlib_msgs.msg import GoalStatus
        node=object.__new__(module.RelativeCoverage)
        node.lock=threading.RLock();node.stop=NoWaitEvent();node.active=True
        node.data=dict(run_id='a'*32,state='PREPARING',completed_swaths=0)
        node.frame='camera_init';node.reason='';node.enforced=None
        node.profile_client=FakeProfile();node.original_profile=None;node.costmap=None
        node.footprint=[(1.32,.5),(1.32,-.5),(-.62,-.5),(-.62,.5)]
        node.goal_active=False;node.run_dir=Path(tmp);node.origin=(4.,-2.,math.pi/3)
        for name in ('route_pub','marker_pub','ui_marker_pub','status_pub','refresh_pub'):setattr(node,name,FakePublisher())
        node.path_requests=[];node.reference_requests=[]
        def ordinary(r):
            node.path_requests.append(r);return SimpleNamespace(success=True)
        def reference(r):
            node.reference_requests.append(r);return SimpleNamespace(success=True)
        node.set_path=ordinary;node.set_reference_path=reference
        node.commands=[];current=list(node.origin);target=list(node.origin);ticks=[0]
        def send(goal):
            p=goal.target_pose.pose;target[:]=[p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)]
            node.commands.append(list(target))
        def pose():
            ticks[0]+=1
            if cancel and ticks[0]==25:node.reason='external cancel';node.stop.set()
            if node.enforced:
                points=node.enforced.path.poses
                i=min(range(len(points)),key=lambda i:math.hypot(points[i].pose.position.x-current[0],points[i].pose.position.y-current[1]))
                p=points[min(i+3,len(points)-1)].pose
                current[:]=[p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)]
            else:
                d=math.hypot(target[0]-current[0],target[1]-current[1]);f=min(1.,.4/max(d,1e-9))
                current[:]=[current[0]+f*(target[0]-current[0]),current[1]+f*(target[1]-current[1]),target[2]]
            return current[:]
        node.pose=pose
        def state():
            if fail and ticks[0]>25:return GoalStatus.ABORTED
            return GoalStatus.SUCCEEDED if math.hypot(current[0]-target[0],current[1]-target[1])<.001 else GoalStatus.ACTIVE
        node.client=SimpleNamespace(send_goal=send,get_state=state,cancel_goal=lambda:None)
        return node,module
    def test_swaths_transfers_and_return_all_use_ordinary_auto_direction(self):
        with tempfile.TemporaryDirectory() as tmp:
            node,m=self.make(tmp)
            with patch.object(m.rospy.Time,'now',return_value=m.rospy.Time.from_sec(1)),patch.object(m.rospy,'is_shutdown',return_value=False):
                node.execute_coverage(front_swaths(10,3))
                self.assertEqual(node.data['state'],'COVERED');self.assertEqual(node.data['completed_swaths'],3)
                self.assertEqual(node.data['completed_transits'],2)
                self.assertGreaterEqual(len(node.commands),5)
                dx=node.commands[0][0]-node.origin[0];dy=node.commands[0][1]-node.origin[1]
                # Rolling navigation may use a shorter lookahead than the old
                # 8 m setting. The first goal must be ahead on the first swath,
                # not behind the vehicle or beyond the requested sweep.
                forward=dx*math.cos(node.origin[2])+dy*math.sin(node.origin[2])
                self.assertGreater(forward,0.)
                self.assertLessEqual(forward,front_swaths(10,3)['swaths'][0][-1][0])
                self.assertAlmostEqual(-dx*math.sin(node.origin[2])+dy*math.cos(node.origin[2]),0)
                self.assertEqual(node.profile_client.values['motion_direction_mode'],0)
                node.active=True;node.data['state']='RETURNING';node.execute_return()
                self.assertEqual(node.data['state'],'COMPLETE')
                for a,b in zip(node.commands[-1],node.origin):self.assertAlmostEqual(a,b)
                self.assertTrue(node.profile_client.updates)
                self.assertTrue(all(u['motion_direction_mode']==0 for u in node.profile_client.updates))
                self.assertFalse(any(getattr(x,'active',False) for x in node.refresh_pub.messages))
                self.assertTrue(node.path_requests)
                self.assertTrue(all(not r.coverage_active and not r.enforced_path.active for r in node.path_requests))
                self.assertFalse(node.reference_requests)
    def test_failed_or_canceled_swath_does_not_finish_or_return(self):
        for fail,cancel in [(True,False),(False,True)]:
            with tempfile.TemporaryDirectory() as tmp:
                node,m=self.make(tmp,fail,cancel)
                with patch.object(m.rospy.Time,'now',return_value=m.rospy.Time.from_sec(1)),patch.object(m.rospy,'is_shutdown',return_value=False):
                    node.execute_coverage(front_swaths(10,3))
                self.assertEqual(node.data['state'],'FAILED' if fail else 'CANCELED')
                self.assertLess(node.data['completed_swaths'],3);self.assertFalse(node.active)
                self.assertIsNone(node.enforced)

    def test_recorded_turn_residual_is_accepted_and_profile_restored(self):
        with tempfile.TemporaryDirectory() as tmp:
            node,m=self.make(tmp)
            node.begin_profile();before=dict(node.original_profile)
            node.direction(0,precise=True)
            # Real last turn sample: 0.04867 m / 20.8057 deg. The old cusp
            # yaw gate rejected it; the new navigation gate accepts it.
            xy,yaw=node.applied_goal_tolerances
            self.assertGreater( math.radians(20.8057334), .15)
            self.assertLess(.0486692,xy);self.assertLess(math.radians(20.8057334),yaw)
            self.assertAlmostEqual(xy,.30);self.assertAlmostEqual(yaw,math.radians(30))
            node.direction(0)
            self.assertEqual(node.applied_goal_tolerances[0],before['xy_goal_tolerance'])
            node.restore_profile()
            for key,value in before.items():self.assertEqual(node.profile_client.values[key],value)

    def test_one_metre_region_has_one_pass_and_no_lane_transfer(self):
        with tempfile.TemporaryDirectory() as tmp:
            node,m=self.make(tmp)
            with patch.object(m.rospy.Time,'now',return_value=m.rospy.Time.from_sec(1)),patch.object(m.rospy,'is_shutdown',return_value=False):
                node.execute_coverage(front_swaths(10,1))
            self.assertEqual(node.data['state'],'COVERED')
            self.assertEqual(node.data['completed_swaths'],1)
            self.assertEqual(node.data.get('completed_transits',0),0)
            for x,y,yaw in node.commands:
                lateral=-(x-node.origin[0])*math.sin(node.origin[2])+(y-node.origin[1])*math.cos(node.origin[2])
                self.assertAlmostEqual(lateral,0.)
                self.assertAlmostEqual(yaw,node.origin[2])

if __name__=='__main__':unittest.main(verbosity=2)
