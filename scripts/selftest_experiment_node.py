#!/usr/bin/env python3
"""Operator-started 3.3 mapping, 3.5 measurement and 3.9 obstacle laps.

All motion goes through ordinary move_base / Hybrid A* / IGO. References and
markers never create costmap obstacles. Measurement continuation is local to
this mission; it does not intercept other navigation goals.
"""
import copy
import bisect
import json
import math
import threading
import time
import uuid

import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

from rectangle_track_node import RectangleTrack, TERMINAL_BAD, WS
from rectangle_track_geometry import distances, progress_index
from reference_navigation import reference_goal, pose_clear, tracking_corner_profile
from selftest_experiment_geometry import build_plan
from precision_route_anchor import PrecisionRouteAnchors

PRECISION_YAW_TOLERANCE_RAD = math.radians(15.)
CONTINUOUS_MODES = ('tracking', 'fixed_tracking', 'straight20')
FIXED_ROUTE_MODES = ('3.5', 'fixed_tracking')

def mode_label(mode):
    return {'tracking': '连续循迹', 'fixed_tracking': '固定路线连续循迹', 'straight20': '前方20米直线'}.get(mode, mode)


class SelftestExperiments(RectangleTrack):
    def __init__(self):
        self.experiment = str(rospy.get_param('~default_experiment', '3.3'))
        self.continue_event = threading.Event()
        self.intentional_cancels = set()
        self.last_applied_profile = {}
        self.precision_anchors = PrecisionRouteAnchors(rospy.get_param(
            '~precision_anchor_file', str(WS/'config/selftest_precision_fixed_route.json')))
        self.precision_map_id = str(rospy.get_param('/conbine/session', {}).get('map_id', 'current_session'))
        super().__init__(create_services=False)
        self.services = [
            rospy.Service('/selftest/rectangle/start', Trigger, self.start),
            rospy.Service('/selftest/rectangle/cancel', Trigger, self.cancel),
            rospy.Service('/selftest/rectangle/continue', Trigger, self.continue_task)]
        for name, mode in (('straight20', 'straight20'), ('tracking', 'tracking'), ('fixed_tracking', 'fixed_tracking'), ('mapping', '3.3'), ('precision', '3.5'), ('s_bend', '3.9')):
            self.services.append(rospy.Service('/selftest/rectangle/start_'+name, Trigger,
                lambda request, mode=mode: self.start_mode(mode)))
            self.services.append(rospy.Service('/selftest/rectangle/preview_'+name, Trigger,
                lambda request, mode=mode: self.select_preview(mode)))

    def fixed_precision_origin(self):
        anchors = getattr(self, 'precision_anchors', None)
        return anchors.origin(self.frame, self.precision_map_id) if anchors is not None else None

    def route_origin(self, mode):
        if mode in FIXED_ROUTE_MODES:
            fixed = self.fixed_precision_origin()
            if fixed is not None:
                return fixed
            if mode == 'fixed_tracking':
                raise RuntimeError('当前地图尚未保存固定路线，请先在3.5中保存路线')
        origin = self.pose()
        if mode == '3.5' and getattr(self, 'precision_anchors', None) is not None:
            return self.precision_anchors.freeze(self.frame, self.precision_map_id, origin)
        return origin

    def idle_preview(self):
        try:
            localized = self.tf.can_transform(self.frame, 'base_link', rospy.Time(0), rospy.Duration(0))
            fixed = self.fixed_precision_origin() if self.experiment in FIXED_ROUTE_MODES else None
            if fixed is not None:
                # A surveyed map route is meaningful even before the robot's
                # new pose is localized. Never attach it to the moving robot.
                origin = fixed
            elif localized:
                origin = self.route_origin(self.experiment)
                self.preview_has_localization = True
            elif self.preview_has_localization:
                return
            else:
                origin = (0., 0., 0.)
            self.show_plan(build_plan(self.experiment, origin), relative=not localized and fixed is None)
        except Exception as exc:
            rospy.logwarn_throttle(10., 'selftest preview: %s', exc)

    def select_preview(self, mode):
        label = mode_label(mode)
        with self.lock:
            if self.active:
                return TriggerResponse(False, '任务执行中，保留当前路线；结束后可切换预览')
            self.experiment = mode
            self.run_dir = None
            detail = (label+'地图固定路线；开始沿用此路线，不随车体变化'
                      if mode in FIXED_ROUTE_MODES else '预览 '+label+'；点击开始才发车')
            self.data.update(state='IDLE', experiment=mode, detail=detail,
                checkpoint_id='', next_checkpoint_id='', current_stage_index=0)
            self.idle_preview()
        self.publish(None)
        message = (label+'已标注；开始沿用已保存的地图坐标'
                   if mode in FIXED_ROUTE_MODES else label+'路线已标注；坐标相对当前车头，开始时固定起点')
        return TriggerResponse(True, message)

    def straight_markers(self, plan, relative):
        points=plan['points'];origin=plan['metadata']['origin']
        self.route_pub.publish(self.path(points))
        line=Marker();line.header.frame_id=self.frame;line.header.stamp=rospy.Time.now()
        line.ns='straight20_line';line.id=0;line.type=Marker.LINE_STRIP;line.action=Marker.ADD
        line.pose.orientation.w=1.;line.scale.x=.10
        line.color.r=1.;line.color.g=.7;line.color.a=1.
        line.points=[Point(x=p[0],y=p[1],z=.08) for p in points]
        markers=[line]
        for i,(p,text) in enumerate(((points[0],'START (0, 0)'),(points[-1],'FINISH (20, 0) m'))):
            label=copy.deepcopy(line);label.ns='straight20_label';label.id=i
            label.type=Marker.TEXT_VIEW_FACING;label.points=[];label.scale.z=.45
            label.pose.position=Point(x=p[0],y=p[1],z=.7);label.text=text
            if relative:label.text='RELATIVE PREVIEW\n'+text
            markers.append(label)
        for i,distance in enumerate((0.,5.,10.,15.)):
            arrow=copy.deepcopy(line);arrow.ns='straight20_direction';arrow.id=i
            arrow.type=Marker.ARROW;arrow.scale.x=.10;arrow.scale.y=.25;arrow.scale.z=.3
            arrow.color.r=.2;arrow.color.g=1.;arrow.color.b=1.
            arrow.points=[Point(x=origin[0]+d*math.cos(origin[2]),
                                y=origin[1]+d*math.sin(origin[2]),z=.15) for d in (distance,distance+1.)]
            markers.append(arrow)
        return markers

    def show_plan(self, plan, relative=False):
        origin = plan['metadata']['origin']
        fixed = self.experiment in FIXED_ROUTE_MODES and self.fixed_precision_origin() is not None
        if fixed:
            plan['metadata'].update(anchor_policy='persisted fixed map origin; preview and start never reanchor',
                                    fixed_anchor_file=str(self.precision_anchors.path))
        previous=getattr(self,'route_markers',[])
        markers = (self.straight_markers(plan,relative) if self.experiment=='straight20'
                   else super().preview(plan['points'], origin, relative_preview=relative))
        captions = {'fixed_tracking': 'FIXED MAP LAP / P1-P4 PASS THROUGH / ONE LAP',
                    'tracking': 'CONTINUOUS LAP: 3.6 x 32 m / GLOBAL OBSTACLE DETOUR',
                    '3.3': '3.3 MAPPING LAP: 3.6 x 32 m',
                    '3.5': '3.5 FIXED MAP ROUTE / STOP P1-P4 / yaw +/-15 deg',
                    '3.9': '3.9 S ENTRY (16,3.6) -> EXIT (1.8,3.6)'}
        for marker in markers:
            if marker.ns == 'precision35_anchor':
                marker.text = ('RELATIVE PREVIEW - WAITING FOR LOCALIZATION\n' if relative else '')+captions[self.experiment]
        # Remove only this node's previous gate markers when switching modes.
        for i in range(2):
            for namespace in ('selftest39_gate', 'selftest39_gate_label'):
                m = Marker(); m.header.frame_id = self.frame
                m.ns = namespace; m.id = i; m.action = Marker.DELETE
                markers.append(m)
        for i, gate in enumerate(plan['gates']):
            x, y, yaw = gate['point']
            m = Marker(); m.header.frame_id = self.frame; m.header.stamp = rospy.Time.now()
            m.ns = 'selftest39_gate'; m.id = i; m.type = Marker.ARROW; m.action = Marker.ADD
            m.pose.orientation.w = 1.; m.scale.x = .12; m.scale.y = .3; m.scale.z = .35
            m.color.r = .2; m.color.g = 1.; m.color.b = 1.; m.color.a = 1.
            m.points = [Point(x=x,y=y,z=.2), Point(x=x+math.cos(yaw),y=y+math.sin(yaw),z=.2)]
            markers.append(m)
            label = copy.deepcopy(m); label.ns = 'selftest39_gate_label'
            label.type = Marker.TEXT_VIEW_FACING; label.points = []; label.scale.z = .5
            # Separate gate captions from P3/JOIN in a top-down map.
            label.pose.position = Point(x=x-.8*math.sin(origin[2]),
                                        y=y+.8*math.cos(origin[2]),z=1.)
            label.text = ('ENTRY' if i == 0 else 'EXIT')+' ({:g}, {:g})'.format(*gate['local_point'][:2])
            markers.append(label)
        keys={(m.ns,m.id) for m in markers}
        for old in previous:
            if (old.ns,old.id) not in keys and old.action==Marker.ADD:
                deleted=Marker();deleted.header.frame_id=self.frame
                deleted.ns=old.ns;deleted.id=old.id;deleted.action=Marker.DELETE;markers.append(deleted)
        self.marker_pub.publish(MarkerArray(markers=markers))
        self.route_markers = markers
        with self.lock:
            self.data.update(experiment=self.experiment, reference_only=True,
                start_anchor='fixed_map_origin' if fixed else 'current_body_pose' if self.experiment=='straight20' else 'rectangle_vertex',
                dimensions_m=[20.,0.] if self.experiment=='straight20' else [32.,3.6],
                route_shape='straight' if self.experiment=='straight20' else 'rounded_rectangle',
                returns_to_origin=self.experiment!='straight20',
                origin=list(origin),radius_m=plan['metadata']['corner_radius_m'],
                nominal_rectangle_perimeter_m=None if self.experiment=='straight20' else 71.2,
                goal_pose=list(plan['points'][-1]),
                precision35_route_fixed=fixed,
                precision35_anchor='fixed_map' if fixed else self.data.get('precision35_anchor'),
                precision35_fixed_anchor_file=str(self.precision_anchors.path) if fixed else None,
                precision35_automatic_stops=self.experiment == '3.5',
                precision35_yaw_tolerance_deg=15. if self.experiment == '3.5' else None,
                global_route_source='reference_with_global_detour',
                hybrid_search_policy='when_reference_blocked_or_deviated',
                destination_priority=True,
                tracking_uses_fixed_measurement_points=False if self.experiment in CONTINUOUS_MODES else None,
                tracking_final_yaw_tolerance_deg=45. if self.experiment in CONTINUOUS_MODES else None,
                includes_s_bend=self.experiment == '3.9',
                s_reference_is_straight=True, mandatory_gates=plan['gates'],
                route_revision=plan['metadata']['route_revision'], route_guides=plan['guides'],
                loop_length_m=plan['metadata']['reference_length_m'])
            if self.experiment=='straight20':
                self.data.update(precision35_points=[],precision35_origin=None,
                    precision35_anchor=None)

    def start(self, _request):
        return self.start_mode('3.3')

    def start_mode(self, mode):
        label = mode_label(mode)
        with self.lock:
            if self.active:
                return TriggerResponse(False, '已有自测任务；3.5到点后请点继续，其余请先停止')
            if self.other_goal_active:
                return TriggerResponse(False, '已有导航目标正在执行；请先结束该任务')
            if not self.client.wait_for_server(rospy.Duration(2)):
                return TriggerResponse(False, 'move_base未连接')
            try:
                origin = self.route_origin(mode)
                rospy.wait_for_service('/move_base/CoverageGlobalPlanner/set_enforced_path', timeout=2)
                plan = build_plan(mode, origin)
            except Exception as exc:
                return TriggerResponse(False, '初始化失败：'+str(exc))
            self.experiment = mode
            self.stop.clear(); self.continue_event.clear(); self.intentional_cancels.clear()
            self.reason = ''; self.active = True
            name = time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
            self.run_dir = self.output/name; self.run_dir.mkdir()
            self.data = dict(state='PREPARING', active=True, experiment=mode,
                reference_plan_id=('precision35-'+name) if mode=='3.5' else name,
                detail='准备'+label+'路线', run_id=name, frame_id=self.frame, origin=list(origin),
                started_at=time.time(), output=str(self.run_dir), dimensions_m=[20.,0.] if mode=='straight20' else [32.,3.6],
                progress_m=0., loop_length_m=plan['metadata']['reference_length_m'],
                current_stage_index=0, checkpoint_id='', next_checkpoint_id='',
                checkpoints_completed=[], gates_completed=[], automatic_lap_completed=False,
                operator_or_external_cancel=False, formal_result='not_evaluated',
                reference_only=True, physical_measurement_reference='base_link_ground_projection')
            self.worker = threading.Thread(target=self.execute_plan, args=(plan,), daemon=True)
            self.worker.start()
        if mode=='straight20':
            return TriggerResponse(True, '前方20米直线已开始；沿参考线实时避障，到终点停车结束')
        if mode in CONTINUOUS_MODES:
            return TriggerResponse(True, label+'已开始；参考线引导、遇障全局绕行，一圈后返回起点结束')
        return TriggerResponse(True, mode+'已开始；3.5在P1～P4停车等待人工继续，其他模式连续导航')

    def cancel_seen(self, msg):
        if msg.id and msg.id in self.intentional_cancels:
            return
        super().cancel_seen(msg)
        if self.stop.is_set():
            self.continue_event.set()

    def goal_seen(self, msg):
        super().goal_seen(msg)
        if self.stop.is_set():
            self.continue_event.set()

    def cancel_own(self):
        if self.goal_active:
            gh = self.client.gh
            if gh:
                self.intentional_cancels.add(gh.comm_state_machine.action_goal.goal_id.id)
            self.client.cancel_goal()
            self.goal_active = False
        self.release_reference()

    def cancel(self, _request):
        with self.lock:
            if not self.active:
                return TriggerResponse(True, '当前没有执行中的自测环线')
            self.reason = '操作者停止自测任务'; self.stop.set(); self.continue_event.set()
            self.cancel_own()
        return TriggerResponse(True, '已请求停止，正在保存本轮记录')

    def continue_task(self, _request):
        with self.lock:
            if (not self.active or self.experiment != '3.5' or self.stop.is_set()
                    or self.data['state'] != 'WAITING_MEASUREMENT'):
                return TriggerResponse(False, '当前没有等待继续的3.5测量点')
            self.data.update(state='RESUMING', detail='人工测量结束，继续下一段', continued_at=time.time())
            self.continue_event.set()
        self.publish(None)
        return TriggerResponse(True, '已确认继续；重复点击不会跳过下一测量点')

    def begin_profile(self):
        super().begin_profile()
        if self.experiment in CONTINUOUS_MODES or self.experiment=='3.5':
            config=self.profile_client.get_configuration(timeout=3)
            for key in ('max_global_plan_lookahead_dist','path_weight','heading_weight'):
                self.original_profile[key]=config[key]
            self.tracking_profile_state=None
            self.precision35_turn=False

    def configure_tracking_profile(self, turn, final):
        state=(turn,final)
        if getattr(self,'tracking_profile_state',None)==state:
            return
        target=dict(self.original_profile)
        target.update(motion_direction_mode=0,global_plan_overwrite_orientation=False)
        target['yaw_goal_tolerance']=math.radians(45.) if final else self.original_profile['yaw_goal_tolerance']
        if turn:
            target['max_global_plan_lookahead_dist']=min(target['max_global_plan_lookahead_dist'],2.8)
            target['path_weight']*=1.3
            target['heading_weight']*=1.5
        self.profile_client.update_configuration(target)
        self.last_applied_profile.update(target)
        self.tracking_profile_state=state
        self.data.update(tracking_turn_profile=turn,tracking_final_approach=final)

    def apply_direction(self, precise=False, allow_reverse=False, curve=None):
        if self.stop.is_set() or rospy.is_shutdown():
            raise RuntimeError(self.reason or '任务已停止')
        # AUTO permits the existing Ackermann planner to make a short reverse
        # correction at an exact measurement point; speed limits stay unchanged.
        target = dict(self.original_profile)
        target.update(motion_direction_mode=0 if precise or allow_reverse else 1,
                      global_plan_overwrite_orientation=False)
        if self.experiment=='3.5':
            if curve is not None:
                self.precision35_turn=curve
            turn=getattr(self,'precision35_turn',False)
            target['path_weight']*=1.3 if turn else 1.6
            target['heading_weight']*=1.5 if turn else 2.
            if turn:
                target['max_global_plan_lookahead_dist']=min(target['max_global_plan_lookahead_dist'],2.8)
            self.data.update(precision35_turn_profile=turn,
                             precision35_path_preference='continuous_R1p8_arc' if turn else 'straight_reference')
        if precise:
            target['xy_goal_tolerance'] = min(target['xy_goal_tolerance'], .08)
            if self.experiment == '3.5':
                target['yaw_goal_tolerance'] = PRECISION_YAW_TOLERANCE_RAD
        self.profile_client.update_configuration(target)
        self.last_applied_profile.update(target)

    def restore_profile(self):
        if self.original_profile is not None:
            current = self.profile_client.get_configuration(timeout=3)
            restore = {k: self.original_profile[k] for k, value in self.last_applied_profile.items()
                       if k in self.original_profile and current.get(k) == value}
            if restore:
                self.profile_client.update_configuration(restore)
            self.original_profile = None
            self.last_applied_profile.clear()

    def reference_endpoint(self, points, lengths, index):
        """Prefer a clean reference approach, but let Hybrid plan around it.

        A blocked straight reference is not evidence that the real free space
        is impassable. The selected pose still checks the complete vehicle;
        the existing global/local planners check the route to it.
        """
        candidate = reference_goal(points, lengths, index, self.costmap, self.footprint, horizon=8.)
        if candidate is not None:
            return candidate
        first = min(len(points)-1, bisect.bisect_left(lengths, lengths[index]+8.))
        last = min(len(points)-1, bisect.bisect_left(lengths, lengths[index]+18.))
        for candidate in range(last, first-1, -1):
            if pose_clear(points[candidate], self.costmap, self.footprint):
                return candidate
        return None

    def skip_reference_guide(self, section, reason):
        self.cancel_own()
        with self.lock:
            self.data.setdefault('skipped_reference_guides', []).append(
                dict(id=section['guide_id'], reason=reason, time=time.time()))
            self.data['detail'] = '辅助参考点不可用，转向下一目的点：'+section['guide_id']
        rospy.logwarn('Skipped auxiliary reference %s: %s', section['guide_id'], reason)
        return None

    def follow_section(self, section, log, base_progress):
        points = section['points']; lengths = distances(points); index = 0
        if self.experiment in CONTINUOUS_MODES:
            self.apply_direction(False, allow_reverse=True)
            self.data.update(target_policy='rolling_free_reference_goal',
                             detail='连续循迹：自动选择前方净空目标，遇障全局绕行')
            self.follow_reference(points, log, direction=0, strict_progress=False,
                                  profile_callback=self.configure_tracking_profile)
            return self.pose()
        precise = section['stop_required']
        required = (precise or bool(section.get('gate_id')) or section['kind'] == 'return_origin'
                    or section.get('guide_id') in ('P1','P2','P3','P4'))
        end = len(points)-1
        if not pose_clear(points[end], self.costmap, self.footprint):
            if required:
                raise RuntimeError(section['id']+'：必达目的点的整车范围被占用或超出地图；保留真实测点，不改点计为到达')
            return self.skip_reference_guide(section, '辅助点被占用或超出地图')
        # Use the normal transit tolerance while detouring. Applying .08 m to
        # an entire long Hybrid path also tightened every intermediate cusp.
        p = self.pose()
        precision_enabled = precise and end == len(points)-1 and math.hypot(p[0]-points[-1][0],p[1]-points[-1][1]) <= 2.
        curve=(tracking_corner_profile(points,lengths,index)['turn']
               if self.experiment=='3.5' else None)
        self.apply_direction(precision_enabled, allow_reverse=True, curve=curve)
        with self.lock:
            self.data.update(environment_aware=True, target_policy='reference_destination_with_global_detour',
                precision_approach=precision_enabled, detail=(
                    '以本段终点为目标：'+section['id']+'；参考线被挡时全局绕障到达'))
        if hasattr(self, 'route_markers'):
            m=Marker();m.header.frame_id=self.frame;m.header.stamp=rospy.Time.now()
            m.ns='selftest_active_stage';m.id=0;m.type=Marker.LINE_STRIP;m.action=Marker.ADD
            m.pose.orientation.w=1.;m.scale.x=.12;m.color.r=1.;m.color.b=.8;m.color.a=1.
            m.points=[Point(x=q[0],y=q[1],z=.2)for q in points]
            self.marker_pub.publish(MarkerArray(markers=self.route_markers+[m]))
        self.arm_reference(points,index,end)
        self.send(points[end])
        while not rospy.is_shutdown() and not self.stop.is_set():
            p = self.pose()
            distance_to_target = math.hypot(p[0]-points[end][0], p[1]-points[end][1])
            if precise and end == len(points)-1 and not precision_enabled and distance_to_target <= 2.:
                self.apply_direction(True, allow_reverse=True)
                precision_enabled = True
                self.data['precision_approach'] = True
            elif precise and precision_enabled and distance_to_target > 3.:
                self.apply_direction(False, allow_reverse=True)
                precision_enabled = False
                self.data['precision_approach'] = False
            if distance_to_target <= self.original_profile['xy_goal_tolerance']:
                index = max(index, end)
            candidate = progress_index(points, lengths, index, *p[:2])
            if math.hypot(p[0]-points[candidate][0], p[1]-points[candidate][1]) <= 2.:
                index = candidate
            if self.experiment=='3.5':
                curve=tracking_corner_profile(points,lengths,index)['turn']
                if curve!=self.precision35_turn:
                    self.apply_direction(precision_enabled, allow_reverse=True, curve=curve)
            error = math.hypot(p[0]-points[index][0], p[1]-points[index][1])
            log.write(json.dumps(dict(time=time.time(), state=self.data['state'], pose=p,
                section_id=section['id'], index=index, target_index=end,
                progress_m=base_progress+lengths[index], cross_track_m=error,
                reference_only=True))+'\n'); log.flush()
            with self.lock:
                self.data.update(progress_m=base_progress+lengths[index],
                    progress_percent=100*(base_progress+lengths[index])/self.data['loop_length_m'],
                    cross_track_m=error, target_index=end)
            action_state = self.client.get_state()
            if end == len(points)-1 and not pose_clear(points[end], self.costmap, self.footprint):
                if required:
                    raise RuntimeError(section['id']+'：必达目的点被障碍占用或移出地图；不能计为到达')
                return self.skip_reference_guide(section, '行驶期间辅助点被障碍占用')
            yaw_error=abs(math.atan2(math.sin(p[2]-points[-1][2]),math.cos(p[2]-points[-1][2])))
            if (action_state in (GoalStatus.ACTIVE, GoalStatus.SUCCEEDED) and
                    section.get('pass_through',False) and end == len(points)-1 and
                    distance_to_target <= (section.get('pass_radius_m') or self.original_profile['xy_goal_tolerance']) and
                    yaw_error <= self.original_profile['yaw_goal_tolerance']):
                # Only this physically reached guide can release the next
                # stage. A later checkpoint can never shortcut a route corner.
                return p
            if end == len(points)-1 and action_state == GoalStatus.SUCCEEDED:
                self.goal_active = False
                tolerance = min(.08,self.original_profile['xy_goal_tolerance']) if precise else self.original_profile['xy_goal_tolerance']
                # Completion comes from the real local planner's stopped-goal
                # acknowledgement, not from a transient closest-distance sample.
                if distance_to_target > tolerance+.02:
                    raise RuntimeError('到达回执后位置超出本段容差，请核对定位')
                return p
            if action_state in TERMINAL_BAD:
                if not required and action_state in (GoalStatus.ABORTED, GoalStatus.REJECTED):
                    return self.skip_reference_guide(section, '规划器无法到达辅助点：'+str(action_state))
                raise RuntimeError('避障导航无法继续：'+str(action_state))
            self.stop.wait(.1)
        raise RuntimeError(self.reason or '导航会话结束')

    def wait_measurement(self, checkpoint, target, pose, next_id):
        self.release_reference()
        record = dict(time=time.time(), checkpoint_id=checkpoint, target=target, navigation_pose=pose,
            estimated_position_error_m=math.hypot(pose[0]-target[0],pose[1]-target[1]),
            ground_truth_error_m=None, physical_measurement_reference='base_link_ground_projection')
        with (self.run_dir/'measurements.jsonl').open('a') as stream:
            stream.write(json.dumps(record, ensure_ascii=False)+'\n')
        with self.lock:
            self.continue_event.clear()
            self.data['checkpoints_completed'].append(checkpoint)
            self.data.update(state='WAITING_MEASUREMENT', checkpoint_id=checkpoint,
                next_checkpoint_id=next_id, detail=checkpoint+'已停车；量取实物偏差后点击继续',
                last_measurement=record)
        self.publish(None)
        while not rospy.is_shutdown() and not self.stop.is_set():
            if self.continue_event.wait(.1):
                if self.stop.is_set():
                    break
                return
        raise RuntimeError(self.reason or '导航会话结束')

    def execute_plan(self, plan):
        success = False
        try:
            self.begin_profile()
            if self.stop.is_set():
                raise RuntimeError(self.reason or '任务已停止')
            self.arm()
            self.show_plan(plan)
            (self.run_dir/'route.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2)+'\n')
            if self.experiment == '3.3':
                self.mapping_start()
            if self.experiment!='straight20':
                self.begin_startup_obstacle_window()
            total = 0.
            with (self.run_dir/'trajectory.jsonl').open('w') as log:
                for index, section in enumerate(plan['sections']):
                    if self.stop.is_set():
                        raise RuntimeError(self.reason or '任务已停止')
                    self.state('TRACKING', '沿参考路线避障导航：'+section['id'],
                        current_stage_index=index, checkpoint_id='', next_checkpoint_id='',
                        current_section_id=section['id'])
                    p = self.follow_section(section, log, total)
                    total += distances(section['points'])[-1]
                    with (self.run_dir/'guides.jsonl').open('a') as stream:
                        stream.write(json.dumps(dict(time=time.time(), section_id=section['id'],
                            target=section['target'], navigation_pose=p, reached=p is not None))+'\n')
                    if p is None:
                        # Skipping a virtual guide is never a measurement or
                        # gate arrival; the next destination is planned from
                        # the actual live vehicle pose by the global planner.
                        continue
                    if section.get('gate_id'):
                        event = dict(time=time.time(), gate_id=section['gate_id'],
                                     target=section['target'], navigation_pose=p)
                        with (self.run_dir/'gates.jsonl').open('a') as stream:
                            stream.write(json.dumps(event)+'\n')
                        with self.lock:
                            self.data['gates_completed'].append(section['gate_id'])
                    if section['stop_required']:
                        checkpoint = section['checkpoint_id']
                        checkpoint_index=next(i for i,cp in enumerate(plan['checkpoints'])if cp['id']==checkpoint)
                        next_id = plan['checkpoints'][checkpoint_index+1]['id'] if checkpoint_index+1 < len(plan['checkpoints']) else 'finish'
                        self.wait_measurement(checkpoint, section['target'], p, next_id)
                self.data.update(automatic_lap_completed=self.experiment!='straight20',
                    reference_route_completed=True,progress_m=total,progress_percent=100.,
                    final_position_error_m=math.hypot(p[0]-plan['points'][-1][0],p[1]-plan['points'][-1][1]),
                    return_position_error_m=None if self.experiment=='straight20' else
                        math.hypot(p[0]-plan['points'][0][0],p[1]-plan['points'][0][1]))
                success = True
        except Exception as exc:
            self.state('CANCELED' if self.stop.is_set() else 'FAILED', self.reason or str(exc),
                operator_or_external_cancel=bool(self.stop.is_set()))
        finally:
            self.restore_startup_obstacles()
            self.cancel_own()
            # Do not clear an enforced path or goal belonging to a newer task.
            try:
                self.restore_profile()
            except Exception as exc:
                success = False; self.state('FAILED', '恢复导航参数失败：'+str(exc))
            saved = self.mapping_stop()
            with self.lock:
                self.active = False
                self.data.update(active=False, finished_at=time.time(), mapping_exit=saved)
                if success:
                    label = mode_label(self.experiment)
                    skipped = len(self.data.get('skipped_reference_guides', []))
                    self.data.update(state='COMPLETE', required_destinations_reached=True,
                        detail=('前方20米直线已到达终点，任务结束' if self.experiment=='straight20' else
                            label+'目的点已完成并返回起点；跳过{}个辅助参考点，现场结果待核对'.format(skipped)))
            self.publish(None)


if __name__ == '__main__':
    rospy.init_node('rectangle_track')
    SelftestExperiments()
    rospy.spin()
