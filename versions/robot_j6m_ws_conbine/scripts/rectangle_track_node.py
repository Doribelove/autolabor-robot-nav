#!/usr/bin/env python3
"""User-triggered rectangle lap using the existing move_base/enforced-path API.

Idle at startup. No velocity publisher; speed/geometry limits are unchanged.
Task direction and arrival tolerances are restored on exit. Mapping
is saved per click. A cancel or a different navigation goal ends this task.
"""
import copy
import ast
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid

import actionlib
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalID, GoalStatus, GoalStatusArray
from autolabor_coverage.msg import EnforcedPath
from autolabor_coverage.srv import SetEnforcedPath, SetEnforcedPathRequest, SetOrdinaryGoalPolicy
from geometry_msgs.msg import Point, PoseStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseActionGoal, MoveBaseGoal
from nav_msgs.msg import Path as RosPath, OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

from rectangle_track_geometry import rounded_rectangle, transform, distances, progress_index, chunk_end
from selftest_precision_points import build_layout as precision_layout
from selftest_route_geometry import field_reference, guide_layout, route_index
from reference_navigation import reference_goal, pose_clear, tracking_destination, tracking_corner_profile
from startup_obstacle_window import StartupObstacleWindow

WS = Path(__file__).resolve().parents[1]
TERMINAL_BAD = (GoalStatus.PREEMPTED, GoalStatus.ABORTED, GoalStatus.REJECTED,
                GoalStatus.RECALLED, GoalStatus.LOST)


class RectangleTrack:
    def __init__(self, namespace='/selftest/rectangle', create_services=True):
        # In mapped mode move_base is launched after ICP initialization. Its
        # parameters may not exist when these idle task nodes start. The
        # session is published before leaf startup and supplies the same frame.
        session = rospy.get_param('/conbine/session', {})
        initial_frame = 'camera_init' if session.get('mapping_mode', True) else 'map'
        self.frame = rospy.get_param('/move_base/global_costmap/global_frame', initial_frame)
        self.output = Path(rospy.get_param('~output'))
        self.output.mkdir(parents=True, exist_ok=True)
        self.tf = tf2_ros.Buffer(rospy.Duration(15))
        self.listener = tf2_ros.TransformListener(self.tf)
        self.client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
        self.set_path = rospy.ServiceProxy('/move_base/CoverageGlobalPlanner/set_enforced_path', SetEnforcedPath)
        self.set_reference_path = rospy.ServiceProxy('/move_base/CoverageGlobalPlanner/set_reference_path', SetEnforcedPath)
        self.reference_only = False
        self.reference_generation = 0
        self.refresh_pub = rospy.Publisher('/coverage/enforced_path', EnforcedPath, queue_size=1)
        self.route_pub = rospy.Publisher(namespace+'/path', RosPath, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(namespace+'/markers', MarkerArray, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(namespace+'/status', String, queue_size=1, latch=True)
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.active = False
        self.enforced = None
        self.worker = None
        self.goal_active = False
        self.profile_client = None
        self.original_profile = None
        self.startup_obstacles = None
        self.costmap = None
        footprint = rospy.get_param('/move_base/global_costmap/footprint',
                                   [[1.22,.35],[1.22,-.35],[-.52,-.35],[-.52,.35]])
        if isinstance(footprint, str):
            footprint = ast.literal_eval(footprint)
        padding = rospy.get_param('/move_base/global_costmap/footprint_padding', .1)
        self.footprint = [(x+math.copysign(padding,x),y+math.copysign(padding,y)) for x,y in footprint]
        self.other_goal_active = False
        self.reason = ''
        self.run_dir = None
        self.data = dict(state='IDLE', active=False, detail='待点击循迹覆盖；当前位置为顶点，前方32m、左侧3.6m，圆角1.8m，最后一边回到顶点，朝向沿最后一边',
                         frame_id=self.frame, dimensions_m=[32., 3.6], radius_m=1.8,
                         start_anchor='rectangle_vertex', lateral_side='left',
                         nominal_rectangle_perimeter_m=71.2,
                         includes_s_bend=False, starts_motion_on_click=True)
        self.children = []
        self.last_preview = 0.0
        self.preview_has_localization = False
        self.subscribers = [
            rospy.Subscriber('/move_base/goal', MoveBaseActionGoal, self.goal_seen, queue_size=10),
            rospy.Subscriber('/move_base/cancel', GoalID, self.cancel_seen, queue_size=10),
            rospy.Subscriber('/move_base/status', GoalStatusArray, self.status_seen, queue_size=5),
            rospy.Subscriber('/move_base/global_costmap/costmap', OccupancyGrid, self.map_seen, queue_size=1),
            rospy.Subscriber('/move_base/global_costmap/costmap_updates', OccupancyGridUpdate, self.map_updated, queue_size=5)]
        if create_services:
            self.start_service = rospy.Service(namespace+'/start', Trigger, self.start)
            self.cancel_service = rospy.Service(namespace+'/cancel', Trigger, self.cancel)
        self.timer = rospy.Timer(rospy.Duration(.2), self.publish)
        rospy.on_shutdown(self.shutdown)
        self.publish(None)

    def pose(self):
        t = self.tf.lookup_transform(self.frame, 'base_link', rospy.Time(0), rospy.Duration(1))
        p, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return (p.x, p.y, yaw)

    def map_seen(self, message):
        if message.header.frame_id == self.frame:
            with self.lock:
                self.costmap = message

    def map_updated(self, update):
        with self.lock:
            grid = self.costmap
            if grid is None or update.header.frame_id != self.frame:
                return
            if (update.x+update.width > grid.info.width or update.y+update.height > grid.info.height
                    or len(update.data) != update.width*update.height):
                return
            grid = copy.copy(grid)
            grid.data = list(grid.data)
            for row in range(update.height):
                start = (update.y+row)*grid.info.width+update.x
                grid.data[start:start+update.width] = update.data[row*update.width:(row+1)*update.width]
            self.costmap = grid

    def begin_startup_obstacle_window(self):
        if not getattr(self, 'use_direct_reference', True):
            return
        def notify(**values):
            with self.lock:
                self.data.update(values)
        self.startup_obstacles = StartupObstacleWindow(notify)
        self.startup_obstacles.start()

    def restore_startup_obstacles(self):
        window = getattr(self, 'startup_obstacles', None)
        if window is not None:
            try:
                window.restore()
            except Exception as exc:
                rospy.logerr('恢复启动点云障碍失败：%s', exc)

    def begin_profile(self):
        import dynamic_reconfigure.client
        if self.profile_client is None:
            ns = rospy.get_param('/move_base/local_planner_namespace', '/move_base/IGOLocalPlannerROS')
            self.profile_client = dynamic_reconfigure.client.Client(ns, timeout=3)
        config = self.profile_client.get_configuration(timeout=3)
        self.original_profile = {k: config[k] for k in ('motion_direction_mode',
            'global_plan_overwrite_orientation', 'xy_goal_tolerance', 'yaw_goal_tolerance')}
        self.transit_tolerances = (config.get('cusp_xy_tolerance', .2), config.get('cusp_yaw_tolerance', .15))

    def direction(self, value, precise=False):
        target = dict(self.original_profile)
        target.update(motion_direction_mode=value, global_plan_overwrite_orientation=False)
        if precise:
            target.update(xy_goal_tolerance=min(target['xy_goal_tolerance'],self.transit_tolerances[0]),
                          yaw_goal_tolerance=min(target['yaw_goal_tolerance'],self.transit_tolerances[1]))
        self.profile_client.update_configuration(target)

    def restore_profile(self):
        if self.original_profile is not None:
            self.profile_client.update_configuration(self.original_profile)
            self.original_profile = None

    def return_to_pose(self, target, log):
        p = self.pose()
        along = (target[0]-p[0])*math.cos(p[2])+(target[1]-p[1])*math.sin(p[2])
        self.arm()
        self.direction(-1 if along < -.2 else 0)
        self.send(target)
        self.wait_goal(log)
        p = self.pose()
        error = math.hypot(p[0]-target[0],p[1]-target[1])
        yaw_error = abs(math.atan2(math.sin(p[2]-target[2]),math.cos(p[2]-target[2])))
        with self.lock:
            self.data.update(return_position_error_m=error,return_yaw_error_rad=yaw_error)
        if error > self.original_profile['xy_goal_tolerance'] or yaw_error > self.original_profile['yaw_goal_tolerance']:
            raise RuntimeError('返回动作结束，但未进入原始起点位置/朝向容差')

    def follow_reference(self, points, log, state='TRACKING', direction=1, strict_progress=True, profile_callback=None):
        """Follow a rolling free destination while preserving the anchored guide."""
        lengths=distances(points);index=0
        self.arm();self.direction(direction)

        def select(after=None):
            if not strict_progress:
                return tracking_destination(points,lengths,index,self.costmap,
                                            self.footprint,self.pose(),after)
            end=reference_goal(points,lengths,index,self.costmap,self.footprint,
                               horizon=5.,maximum=5.5)
            return (end,tuple(points[end]),0.) if end is not None else None

        def install(destination):
            end,target,offset=destination
            if profile_callback:
                profile_callback(tracking_corner_profile(points,lengths,index)['turn'],end==len(points)-1)
            if offset:
                self.release_reference();self.arm()
                self.data.update(global_route_source='hybrid_to_free_rejoin',hybrid_search=True)
            else:
                self.arm_reference(points,index,end)
            self.data.update(rolling_goal=list(target),rolling_goal_offset_m=offset)
            self.send(target,yaw_free=not strict_progress and end<len(points)-1)

        destination=select()
        if destination is None:
            raise RuntimeError('前方感知范围内没有净空参考目标或侧向绕行目标')
        install(destination)
        while not rospy.is_shutdown() and not self.stop.is_set():
            end,target,offset=destination
            p=self.pose();index=progress_index(points,lengths,index,*p[:2])
            action_state=self.client.get_state()
            if action_state==GoalStatus.SUCCEEDED and end<len(points)-1:
                index=max(index,end)
            error=math.hypot(points[index][0]-p[0],points[index][1]-p[1])
            corner=tracking_corner_profile(points,lengths,index) if not strict_progress else dict(turn=False,rearm=3.)
            if profile_callback:
                profile_callback(corner['turn'],end==len(points)-1)
            log.write(json.dumps(dict(time=time.time(),state=state,pose=p,index=index,
                progress_m=lengths[index],cross_track_m=error,target_index=end,
                rolling_goal=target,rolling_goal_offset_m=offset,reference_only=True))+'\n');log.flush()
            with self.lock:
                self.data.update(progress_m=lengths[index],loop_length_m=lengths[-1],
                    progress_percent=100*lengths[index]/lengths[-1],cross_track_m=error,
                    target_index=end,reference_only=True)
            if end==len(points)-1 and action_state==GoalStatus.SUCCEEDED:
                self.goal_active=False
                if strict_progress and lengths[-1]-lengths[index]>.65:
                    raise RuntimeError('终点动作完成但参考路线进度未完成')
                if math.hypot(p[0]-points[-1][0],p[1]-points[-1][1])>self.original_profile['xy_goal_tolerance']:
                    raise RuntimeError('返回动作未进入原始起点位置容差')
                self.data['reference_remaining_on_return_m']=lengths[-1]-lengths[index]
                return
            blocked=not pose_clear(target,self.costmap,self.footprint)
            if end<len(points)-1 and (lengths[end]-lengths[index]<=corner['rearm'] or
                                      action_state==GoalStatus.SUCCEEDED or blocked):
                candidate=select()
                if candidate is not None and candidate[0]>index and candidate!=destination:
                    destination=candidate;install(destination)
                    self.stop.wait(.1);continue
            if action_state in TERMINAL_BAD:
                if not strict_progress and action_state in (GoalStatus.ABORTED,GoalStatus.REJECTED) and end<len(points)-1:
                    candidate=select(after=end)
                    if candidate is not None:
                        destination=candidate;install(destination)
                        self.stop.wait(.1);continue
                raise RuntimeError('避障导航无法继续：'+str(action_state))
            self.stop.wait(.1)
        raise RuntimeError(self.reason or '导航会话结束')

    def status_seen(self, msg):
        own = rospy.get_name()+'-'
        self.other_goal_active = any(s.status in (0, 1, 6, 7) and not s.goal_id.id.startswith(own)
                                     for s in msg.status_list)

    def goal_seen(self, msg):
        if self.active and not msg.goal_id.id.startswith(rospy.get_name()+'-'):
            self.reason = '收到其他导航目标，本轮终止；已记录人工/外部介入'
            self.stop.set()

    def cancel_seen(self, msg):
        if not self.active or self.stop.is_set():
            return
        own_id = ''
        if self.client.gh:
            own_id = self.client.gh.comm_state_machine.action_goal.goal_id.id
        if not msg.id or msg.id == own_id:
            self.reason = '收到取消导航，本轮终止；已记录取消介入'
            self.stop.set()

    def start(self, _request):
        with self.lock:
            if self.active:
                return TriggerResponse(False, '本轮正在执行，未重复创建任务；需要结束请点停止循迹')
            if self.other_goal_active:
                return TriggerResponse(False, '已有导航目标正在执行；请先结束该任务')
            if not self.client.wait_for_server(rospy.Duration(2)):
                return TriggerResponse(False, 'move_base未连接')
            try:
                origin = self.pose()
                rospy.wait_for_service('/move_base/CoverageGlobalPlanner/set_enforced_path', timeout=2)
            except Exception as exc:
                return TriggerResponse(False, '循迹初始化失败：'+str(exc))
            self.stop.clear(); self.reason = ''; self.active = True
            name = time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
            self.run_dir = self.output/name
            self.run_dir.mkdir()
            self.data = dict(state='PREPARING', active=True, detail='正在生成路线和启动本轮建图',
                             run_id=name, frame_id=self.frame, origin=list(origin),
                             dimensions_m=[32., 3.6], radius_m=1.8, nominal_rectangle_perimeter_m=71.2,
                             start_anchor='rectangle_vertex', lateral_side='left',
                             includes_s_bend=False, started_at=time.time(), progress_m=0.,
                             automatic_lap_completed=False, operator_or_external_cancel=False,
                             formal_3_9_result='not_evaluated', output=str(self.run_dir))
            self.worker = threading.Thread(target=self.execute, args=(origin,), daemon=True)
            self.worker.start()
            return TriggerResponse(True, '已开始3.6×32m矩形循迹建图：从当前顶点沿车头方向出发，矩形向左展开，最后一边回到顶点，朝向沿最后一边')

    def cancel(self, _request):
        if self.active:
            self.reason = '操作者点击停止循迹'
            self.stop.set()
            if self.goal_active:
                self.client.cancel_goal()
            return TriggerResponse(True, '本轮已请求停止，正在保存地图与记录')
        return TriggerResponse(True, '当前没有执行中的矩形循迹')

    def state(self, value, detail, **values):
        with self.lock:
            self.data.update(state=value, detail=detail, **values)
        self.publish(None)

    def publish(self, _event):
        with self.lock:
            data = dict(self.data, active=self.active)
            request = copy.deepcopy(self.enforced)
            dest = self.run_dir
        if request is not None:
            request.header.stamp = request.path.header.stamp = rospy.Time.now()
            self.refresh_pub.publish(request)
        self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))
        if data['state']=='IDLE' and time.monotonic()-self.last_preview > 1.0:
            self.last_preview=time.monotonic()
            self.idle_preview()
        if dest:
            # Timer and state updates may run together; serialize their atomic write.
            with self.lock:
                tmp = dest/'status.json.tmp'
                tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')
                tmp.replace(dest/'status.json')

    def idle_preview(self):
        try:
            if self.tf.can_transform(self.frame,'base_link',rospy.Time(0),rospy.Duration(0)):
                origin=self.pose()
                self.preview(transform(field_reference(),origin),origin)
                self.preview_has_localization = True
            elif not self.preview_has_localization:
                # User-defined starting-body coordinates: drawing only, with
                # an explicit label. Never publish a synthetic robot TF/pose.
                self.preview(field_reference(), (0., 0., 0.), relative_preview=True)
        except tf2_ros.TransformException:
            pass

    def stamped(self, point):
        p = PoseStamped(); p.header.frame_id = self.frame; p.header.stamp = rospy.Time.now()
        p.pose.position.x, p.pose.position.y = point[:2]
        p.pose.orientation.z = math.sin(point[2]/2); p.pose.orientation.w = math.cos(point[2]/2)
        return p

    def path(self, points):
        msg = RosPath(); msg.header.frame_id = self.frame; msg.header.stamp = rospy.Time.now()
        msg.poses = [self.stamped(p) for p in points]
        return msg

    def arm(self, points=None, generation=0, gear=EnforcedPath.GEAR_AUTO, reference=False):
        request = SetEnforcedPathRequest()
        e = request.enforced_path
        e.header.frame_id = self.frame; e.header.stamp = rospy.Time.now()
        e.plan_id = self.data.get('reference_plan_id',self.data['run_id']); e.path_generation = generation
        e.segment_index = generation; e.expected_gear = gear
        request.coverage_active = points is not None
        e.active = points is not None
        e.planner_mode = EnforcedPath.MODE_ENFORCED_SWEEP if points is not None else EnforcedPath.MODE_ORDINARY_NAVFN
        if points is not None:
            e.path = self.path(points)
        with self.lock:
            response = (self.set_reference_path if reference else self.set_path)(request)
            if not response.success:
                raise RuntimeError(response.message)
            self.enforced = e if points is not None else None
            self.reference_only = reference and points is not None

    def arm_reference(self, points, index, end):
        if self.stop.is_set() or rospy.is_shutdown():
            raise RuntimeError(self.reason or '任务已停止')
        if not getattr(self, 'use_direct_reference', True):
            return
        self.reference_generation = getattr(self, 'reference_generation', 0)+1
        first = min(index, max(0, end-1))
        self.arm(points[first:end+1], generation=self.reference_generation, reference=True)
        self.data.update(global_route_source='reference_with_global_detour', local_planner='IGO',
                         hybrid_search=True, hybrid_search_policy='when_reference_blocked_or_deviated')

    def release_reference(self):
        if getattr(self, 'reference_only', False):
            self.arm(reference=True)

    def send(self, point, yaw_free=False):
        if self.stop.is_set() or rospy.is_shutdown():
            raise RuntimeError(self.reason or '任务已停止')
        target=self.stamped(point)
        if yaw_free:
            policy=rospy.ServiceProxy('/move_base/CoverageGlobalPlanner/set_ordinary_goal_policy',SetOrdinaryGoalPolicy)
            identity=self.data['run_id'] if self.reference_only else 'tracking-'+uuid.uuid4().hex
            response=policy(identity,target,True)
            if not response.success:
                raise RuntimeError('滚动目标航向策略未受理：'+response.message)
        self.client.send_goal(MoveBaseGoal(target_pose=target))
        self.goal_active = True

    def wait_goal(self, log):
        while not rospy.is_shutdown() and not self.stop.is_set():
            p = self.pose()
            log.write(json.dumps(dict(time=time.time(), state=self.data['state'], pose=p))+'\n'); log.flush()
            state = self.client.get_state()
            if state == GoalStatus.SUCCEEDED:
                self.goal_active = False
                return
            if state in TERMINAL_BAD:
                raise RuntimeError('导航动作结束：'+str(state))
            self.stop.wait(.1)
        raise RuntimeError(self.reason or '导航会话结束')

    def mapping_start(self):
        output = self.run_dir/'mapping'; output.mkdir()
        commands = [
            ('occupancy', ['python3','-B',str(WS/'src/scripts/robot_bringup/scripts/online_coverage_mapper.py'),
                '--output-dir',str(output), '__name:=rectangle_online_mapper', '_fixed_frame:='+self.frame]),
            ('cloud', [str(WS/'devel/lib/robot_bringup/voxel_cloud_mapper'),
                '__name:=rectangle_voxel_mapper','_output_file:='+str(output/'map.pcd'),
                '_body_to_base_x:=-0.011','_body_to_base_y:=-0.02329','_body_to_base_z:=-0.60588',
                '_slice_self_crop_min_x:=-0.52','_slice_self_crop_max_x:=1.22',
                '_slice_self_crop_min_y:=-0.35','_slice_self_crop_max_y:=0.35',
                '_slice_sweep_front:=1.22','_slice_sweep_rear:=0.52','_slice_sweep_half_width:=0.35'])]
        for name, command in commands:
            stream=(output/(name+'.log')).open('a')
            process=subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stream,
                                     stderr=subprocess.STDOUT, start_new_session=True)
            self.children.append((name, process, stream))

    def mapping_stop(self):
        result = {}
        for name, process, stream in self.children:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                result[name] = process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                result[name] = 'save_timeout'
                os.killpg(process.pid, signal.SIGTERM)
                try: process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
            stream.close()
        self.children = []
        return result

    def preview(self, points, origin, relative_preview=False):
        self.route_pub.publish(self.path(points))
        local_reference = field_reference()
        corners = transform(local_reference, origin)
        m = Marker(); m.header.frame_id=self.frame; m.header.stamp=rospy.Time.now()
        m.ns='rectangle_boundary'; m.id=0; m.type=Marker.LINE_STRIP; m.action=Marker.ADD
        m.pose.orientation.w=1; m.scale.x=.08
        m.color.r=1; m.color.g=.65; m.color.a=1
        m.points=[Point(x=p[0],y=p[1],z=.04) for p in corners]
        start = Marker(); start.header=m.header
        start.ns='rectangle_start'; start.id=0; start.type=Marker.ARROW; start.action=Marker.ADD
        start.pose.orientation.w=1; start.scale.x=.12; start.scale.y=.3; start.scale.z=.4
        start.color.g=1; start.color.a=1
        start.points=[Point(x=p[0],y=p[1],z=.10) for p in transform([(0,0,0),(1.5,0,0)],origin)]
        markers = [m, start]
        detour=copy.deepcopy(m);detour.ns='field_detour';detour.scale.x=.15
        detour.color.r=1.;detour.color.g=.75;detour.color.b=.1
        first = route_index(local_reference, (32.,1.8,0.))
        last = route_index(local_reference, (1.8,3.6,0.))
        detour.points=[Point(x=p[0],y=p[1],z=.09)for p in corners[first:last+1]]
        markers.append(detour)
        for i,guide in enumerate(guide_layout(origin)):
            x,y,yaw=guide['point'];local=guide['local_point']
            arrow=copy.deepcopy(start);arrow.ns='field_stage_direction';arrow.id=i
            arrow.scale.x=.06;arrow.scale.y=.17;arrow.scale.z=.22
            arrow.color.r=.2;arrow.color.g=1.;arrow.color.b=1.
            arrow.points=[Point(x=x,y=y,z=.16),Point(x=x+.7*math.cos(yaw),y=y+.7*math.sin(yaw),z=.16)]
            markers.append(arrow)
            if guide['id'] in ('TURN','JOIN','ARC_IN','ARC_OUT','LEFT_OUT'):
                label=copy.deepcopy(arrow);label.ns='field_stage_labels';label.type=Marker.TEXT_VIEW_FACING
                label.points=[];label.pose.position=Point(x=x,y=y,z=.5);label.scale.z=.32
                label.text=guide['id']+' ({:g}, {:g})'.format(*local[:2]);markers.append(label)
        anchor=copy.deepcopy(m);anchor.ns='field_origin';anchor.type=Marker.TEXT_VIEW_FACING
        anchor.points=[];anchor.scale.z=.45;anchor.pose.position=Point(x=origin[0],y=origin[1],z=.6)
        anchor.text='O (0,0) / START';markers.append(anchor)
        layout = precision_layout(origin)
        for index, checkpoint in enumerate(layout):
            x, y, yaw = checkpoint['navigation_pose']
            cross = Marker(); cross.header = m.header
            cross.ns = 'precision35_cross'; cross.id = index
            cross.type = Marker.LINE_LIST; cross.action = Marker.ADD
            cross.pose.orientation.w = 1.; cross.scale.x = .055
            cross.color.r = 1.; cross.color.g = .15; cross.color.b = .8; cross.color.a = 1.
            cross.points = [Point(x=x+dx,y=y+dy,z=.12)
                            for dx,dy in ((-.35,0),(.35,0),(0,-.35),(0,.35))]
            markers.append(cross)
            ring = copy.deepcopy(cross); ring.ns = 'precision35_100mm'; ring.type = Marker.LINE_STRIP
            ring.scale.x = .025
            ring.points = [Point(x=x+.1*math.cos(i*math.pi/24),
                                 y=y+.1*math.sin(i*math.pi/24),z=.13) for i in range(49)]
            markers.append(ring)
            arrow = copy.deepcopy(start); arrow.ns = 'precision35_heading'; arrow.id = index
            arrow.scale.x = .07; arrow.scale.y = .18; arrow.scale.z = .25
            arrow.color = cross.color
            arrow.points = [Point(x=x,y=y,z=.14),
                            Point(x=x+.8*math.cos(yaw),y=y+.8*math.sin(yaw),z=.14)]
            markers.append(arrow)
            label = copy.deepcopy(cross); label.ns = 'precision35_label'
            label.type = Marker.TEXT_VIEW_FACING; label.points = []
            label.scale.z = .5; label.pose.position = Point(x=x,y=y,z=.7)
            label.color.r = label.color.g = label.color.b = 1.
            label.text = '{} ({:g}, {:g}) m'.format(checkpoint['id'],checkpoint['x'],checkpoint['y'])
            markers.append(label)
        caption = Marker(); caption.header = m.header
        caption.ns = 'precision35_anchor'; caption.id = 0
        caption.type = Marker.TEXT_VIEW_FACING; caption.action = Marker.ADD
        caption.pose.orientation.w = 1.; caption.scale.z = .42
        caption.color.r = 1.; caption.color.g = .85; caption.color.b = .15; caption.color.a = 1.
        tx,ty,_ = transform([(12.,-1.5,0.)],origin)[0]
        caption.pose.position = Point(x=tx,y=ty,z=.1)
        caption.text = ('RELATIVE PREVIEW - WAITING FOR LOCALIZATION\n' if relative_preview else '') + \
                       '3.5: start=(0,0), X=forward, Y=left; marks only'
        markers.append(caption)
        with self.lock:
            self.data.update(precision35_points=layout, precision35_origin=list(origin),
                precision35_anchor='relative_preview' if relative_preview else 'navigation_tf',
                precision35_measurement_reference='base_link_ground_projection',
                precision35_acceptance_mm=100, precision35_automatic_stops=False)
        self.marker_pub.publish(MarkerArray(markers=markers))
        return markers

    def execute(self, origin):
        success = False
        try:
            self.begin_profile()
            points = transform(field_reference(), origin)
            lengths = distances(points)
            (self.run_dir/'route.json').write_text(json.dumps(dict(origin=origin, frame_id=self.frame,
                centerline_bounds_local=[0,32,0,3.6], start_anchor='rectangle_vertex', lateral_side='left',
                radius_m=1.8, points=points, length_m=lengths[-1],
                precision35_points=precision_layout(origin),
                precision35_measurement_reference='base_link_ground_projection',
                phases=['three_rounded_corners','finish_at_start_vertex'],
                final_heading_relative_rad=-math.pi/2),indent=2)+'\n')
            self.preview(points, origin)
            self.mapping_start()
            self.begin_startup_obstacle_window()
            with (self.run_dir/'trajectory.jsonl').open('w') as log:
                self.state('TRACKING', '沿3.6×32米参考环线导航，实时避障后接回路线', reference_only=True)
                self.follow_reference(points,log)
                p=self.pose()
                error=math.hypot(p[0]-origin[0],p[1]-origin[1])
                if error > self.original_profile['xy_goal_tolerance']:
                    raise RuntimeError('环线终点尚未回到出发顶点容差内')
                with self.lock:
                    self.data.update(automatic_lap_completed=True,return_position_error_m=error,
                        final_heading_relative_rad=-math.pi/2)
                success=True
        except Exception as exc:
            self.state('CANCELED' if self.stop.is_set() else 'FAILED', self.reason or str(exc),
                       operator_or_external_cancel=bool(self.stop.is_set()))
        finally:
            self.restore_startup_obstacles()
            if self.goal_active:
                self.client.cancel_goal(); self.goal_active=False
            try:
                self.arm()
            except Exception as exc:
                rospy.logwarn('rectangle planner release: %s', exc)
            try:
                self.restore_profile()
            except Exception as exc:
                success=False;self.state('FAILED','恢复导航参数失败：'+str(exc))
            saved=self.mapping_stop()
            with self.lock:
                self.active=False
                self.data.update(active=False,finished_at=time.time(),mapping_exit=saved)
                if success:
                    self.data.update(state='COMPLETE',detail='环线已回到出发顶点，地图已保存；现场结果待核对')
            self.publish(None)

    def shutdown(self):
        self.reason='导航会话关闭'; self.stop.set()
        self.restore_startup_obstacles()
        if self.goal_active:
            self.client.cancel_goal()
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=23)


if __name__ == '__main__':
    rospy.init_node('rectangle_track')
    RectangleTrack()
    rospy.spin()
