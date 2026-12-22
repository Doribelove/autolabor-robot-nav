#!/usr/bin/env python3
"""3.1 reference patrol with front-ZED closed-loop target collection.

The existing move_base action remains the only motion interface. Image targets
come from the running front BPU detector; layout markers are never detections.
"""
import copy
import bisect
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import threading
import time
import urllib.request
import uuid

WS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WS/'src/application/autolabor_fod_control/src'))

import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

from rectangle_track_node import RectangleTrack, TERMINAL_BAD
from rectangle_track_geometry import distances, progress_index, transform
from reference_navigation import reference_goal, pose_clear
from selftest_cleaning_geometry import build_plan
from autolabor_fod_control.front_visual_servo import (
    FrontVisualServo, FrontServoConfig, ObservedTargetMemory, local_point, observation_stamp,
)


class SelftestCleaning(RectangleTrack):
    # Half of the reference layout's 4 m corridor. A visual detour may leave
    # this corridor, but it cannot consume unseen reference segments there.
    reference_progress_distance_m = 2.0

    def __init__(self):
        self.intentional_cancels = set()
        self.latest_frame = None
        self.latest_capture_pose = None
        self.perception_detail = '等待前视 ZED 检测'
        self.perception_stop = threading.Event()
        self.last_command = None
        self.last_command_at = 0.0
        self.last_applied_profile = {}
        super().__init__('/selftest_cleaning', create_services=False)
        self.route_pub = rospy.Publisher('/selftest_cleaning/reference_path', RosPath,
                                         queue_size=1, latch=True)
        self.observations_pub = rospy.Publisher('/selftest_cleaning/observations', String, queue_size=2)
        self.url = rospy.get_param('~detections_url', 'http://127.0.0.1:18884/detections')
        self.servo = FrontVisualServo(FrontServoConfig())
        self.memory = ObservedTargetMemory()
        self.data = dict(state='IDLE', active=False, detail='预览布点后，先开启清扫盘，再点击开始3.1',
                         frame_id=self.frame, dimensions_m=[32., 3.6], lateral_limit_m=3.,
                         blind_advance_m=.8, completed_targets=0, formal_3_1_result='not_evaluated')
        self.start_service = rospy.Service('/selftest_cleaning/start', Trigger, self.start)
        self.cancel_service = rospy.Service('/selftest_cleaning/stop', Trigger, self.cancel)
        self.preview_service = rospy.Service('/selftest_cleaning/preview', Trigger, self.preview_request)
        self.perception_thread = threading.Thread(target=self.perception, daemon=True)
        self.perception_thread.start()
        self.publish(None)

    def idle_preview(self):
        # A preview is explicitly requested; idle camera updates do not move it.
        pass

    def preview_request(self, _request):
        with self.lock:
            if self.active:
                return TriggerResponse(False, '任务执行中，沿用本轮参考路线')
        try:
            origin = self.pose()
            self.show_plan(build_plan(origin=origin))
            self.state('IDLE', '已预览3.6×32米回形及20米布点段；点位仅为实物摆放示意')
            return TriggerResponse(True, '路线前方32米、左侧3.6米；开始时以当时车位重新生成')
        except Exception as exc:
            return TriggerResponse(False, '预览失败：'+str(exc))

    def show_plan(self, plan):
        self.route_pub.publish(self.path(plan['points']))
        markers = super().preview(plan['points'], plan['metadata']['origin'])
        for marker in markers:
            if marker.ns == 'precision35_anchor':
                marker.text = '3.1: START ANCHORED / ORDERED ROUTE / ZED PICKUP'
        for i, obj in enumerate(plan['layout']):
            m = Marker(); m.header.frame_id = self.frame; m.header.stamp = rospy.Time.now()
            m.ns = 'selftest31_layout'; m.id = i; m.type = Marker.SPHERE; m.action = Marker.ADD
            m.pose.position.x = obj['x']; m.pose.position.y = obj['y']; m.pose.position.z = .12
            m.pose.orientation.w = 1.; m.scale.x = m.scale.y = m.scale.z = .16
            m.color.r = 1.; m.color.g = .7; m.color.a = .8
            markers.append(m)
            label = copy.deepcopy(m); label.ns = 'selftest31_labels'; label.type = Marker.TEXT_VIEW_FACING
            label.pose.position.z = .4; label.scale.z = .24; label.text = obj['id']
            markers.append(label)
        self.marker_pub.publish(MarkerArray(markers=markers))

    def perception(self):
        last = None
        while not self.perception_stop.is_set() and not rospy.is_shutdown():
            try:
                with urllib.request.urlopen(self.url, timeout=.7) as response:
                    raw = response.read(512*1024+1)
                if len(raw) > 512*1024:
                    raise ValueError('检测数据过大')
                frame = json.loads(raw)
                if frame.get('schema') != 'conbine.bev.cleaning.observations.v1':
                    raise ValueError('前视检测协议不匹配')
                source = frame.get('front_source_id', frame['source_id'])
                identity = (source['session'], source['sequence'], frame.get('config_sha256'))
                if identity != last:
                    stamp = rospy.Time.from_sec(observation_stamp(frame))
                    tf = self.tf.lookup_transform(self.frame, 'base_link', stamp, rospy.Duration(.2))
                    p, q = tf.transform.translation, tf.transform.rotation
                    pose = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
                    with self.lock:
                        self.latest_frame = frame
                        self.latest_capture_pose = pose
                        self.perception_detail = '前视ZED检测在线'
                    self.observations_pub.publish(String(data=json.dumps(dict(
                        frame, navigation_frame=self.frame, capture_base_pose=pose), ensure_ascii=False)))
                    last = identity
            except Exception as exc:
                with self.lock:
                    self.perception_detail = str(exc)
            self.perception_stop.wait(.1)

    def start(self, _request):
        with self.lock:
            if self.active:
                return TriggerResponse(False, '3.1任务已在执行')
            if self.other_goal_active:
                return TriggerResponse(False, '已有导航任务，请先结束该任务')
            if not self.client.wait_for_server(rospy.Duration(2)):
                return TriggerResponse(False, 'move_base未连接')
            try:
                origin = self.pose()
                rospy.wait_for_service('/move_base/CoverageGlobalPlanner/set_enforced_path', timeout=2)
                plan = build_plan(origin=origin)
            except Exception as exc:
                return TriggerResponse(False, '3.1初始化失败：'+str(exc))
            self.stop.clear(); self.reason = ''; self.active = True
            self.servo = FrontVisualServo(FrontServoConfig())
            self.memory = ObservedTargetMemory()
            self.last_command = None; self.intentional_cancels.clear()
            run_id = time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
            self.run_dir = self.output/run_id; self.run_dir.mkdir()
            self.data = dict(state='PREPARING', active=True, detail='准备参考巡线和前视视觉回收',
                run_id=run_id, frame_id=self.frame, origin=list(origin), dimensions_m=[32.,3.6],
                started_at=time.time(), route_progress_m=0., route_length_m=distances(plan['points'])[-1],
                completed_targets=0, formal_3_1_result='not_evaluated', output=str(self.run_dir),
                cleaning_device_control='operator', camera='front', lateral_limit_m=3., blind_advance_m=.8)
            self.worker = threading.Thread(target=self.execute_plan, args=(plan,), daemon=True)
            self.worker.start()
            return TriggerResponse(True, '已开始3.1巡线与ZED视觉回收；清扫盘由操作者开启')

    def cancel_seen(self, msg):
        if msg.id and msg.id in self.intentional_cancels:
            return
        super().cancel_seen(msg)

    def cancel_own(self):
        if self.goal_active:
            gh = self.client.gh
            if gh:
                self.intentional_cancels.add(gh.comm_state_machine.action_goal.goal_id.id)
            self.client.cancel_goal()
            self.goal_active = False
        self.release_reference()
        self.last_command = None

    def cancel(self, _request):
        if self.active:
            self.reason = '操作者停止3.1任务'; self.stop.set(); self.cancel_own()
            return TriggerResponse(True, '已请求停止3.1巡线及回收')
        return TriggerResponse(True, '当前没有执行中的3.1任务')

    def command_goal(self, goal, force=False):
        if not force and self.last_command is not None:
            distance = math.hypot(goal[0]-self.last_command[0], goal[1]-self.last_command[1])
            angle = abs(math.atan2(math.sin(goal[2]-self.last_command[2]), math.cos(goal[2]-self.last_command[2])))
            # Replan from changed camera geometry; stable frames do not reset the
            # local controller or repeatedly publish an identical endpoint.
            if distance < .18 and angle < .15:
                return
            if time.monotonic()-self.last_command_at < .35:
                return
        self.send(goal)
        self.last_command = tuple(goal); self.last_command_at = time.monotonic()

    def direction(self, value, precise=False):
        target = dict(self.original_profile)
        target.update(motion_direction_mode=value, global_plan_overwrite_orientation=False)
        if precise:
            target.update(xy_goal_tolerance=min(target['xy_goal_tolerance'], self.transit_tolerances[0]),
                          yaw_goal_tolerance=min(target['yaw_goal_tolerance'], self.transit_tolerances[1]))
        self.apply_profile_fields(target)

    def apply_profile_fields(self, values):
        self.profile_client.update_configuration(values)
        self.last_applied_profile.update(values)

    def restore_profile(self):
        if self.original_profile is not None:
            current = self.profile_client.get_configuration(timeout=3)
            restore = {k: self.original_profile[k] for k, value in self.last_applied_profile.items()
                       if k in self.original_profile and current.get(k) == value}
            if restore:
                self.profile_client.update_configuration(restore)
            self.original_profile = None
            self.last_applied_profile.clear()

    def execute_plan(self, plan):
        success = False
        try:
            self.begin_profile()
            if self.stop.is_set():
                raise RuntimeError(self.reason or '任务已停止')
            self.arm(); self.direction(0)
            self.show_plan(plan)
            plan['front_servo_config'] = asdict(self.servo.config)
            plan['initial_navigation_profile'] = dict(self.original_profile)
            plan['completion_policy'] = 'full_reference_then_original_xy_tolerance_no_final_heading'
            plan['reference_progress_distance_m'] = self.reference_progress_distance_m
            (self.run_dir/'route.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2)+'\n')
            self.begin_startup_obstacle_window()
            with (self.run_dir/'trajectory.jsonl').open('w') as log:
                progress = 0.
                sections = plan.get('patrol_sections', [dict(id='full_loop', points=plan['points'])])
                for stage_index, section in enumerate(sections):
                    self.data.update(current_stage_index=stage_index, current_section_id=section['id'])
                    self.run_patrol(section['points'], log, progress, distances(plan['points'])[-1],
                                    final_stage=stage_index == len(sections)-1, pass_radius=section.get('pass_radius_m'))
                    progress += distances(section['points'])[-1]
            success = True
        except Exception as exc:
            self.state('CANCELLED' if self.stop.is_set() else 'FAILED', self.reason or str(exc))
        finally:
            self.restore_startup_obstacles()
            self.cancel_own()
            try:
                self.restore_profile()
            except Exception as exc:
                success = False; self.state('FAILED', '恢复导航参数失败：'+str(exc))
            with self.lock:
                self.active = False
                self.data.update(active=False, finished_at=time.time())
                if success:
                    self.data.update(state='COMPLETE', pending_targets=self.memory.pending_count,
                        detail='巡线和回收动作结束，已见待核对目标{}个；请现场清点常规12件的清除数量'.format(
                            self.memory.pending_count))
            self.publish(None)

    def run_patrol(self, points, log, progress_offset=0., total_length=None, final_stage=True, pass_radius=None):
        lengths = distances(points)
        index, endpoint = 0, None
        previous_mode = ''
        target_number = self.data.get("last_target_number", 0)
        visual_profile = False
        reacquire = None
        reacquire_arrived_at = None
        reacquire_started_at = None
        while not rospy.is_shutdown() and not self.stop.is_set():
            pose = self.pose()
            index = self.reference_progress(points, lengths, index, pose, endpoint)
            with self.lock:
                self.data.update(route_progress_m=progress_offset+lengths[index],
                                 route_length_m=total_length if total_length is not None else lengths[-1])
            now = time.time()
            with self.lock:
                frame, capture = self.latest_frame, self.latest_capture_pose
                perception_detail = self.perception_detail
            decision = (self.servo.observe(frame, capture, pose, now) if frame is not None
                        else self.servo.tick(pose, now))
            if decision.new_frame and decision.state != 'STALE':
                self.memory.update(decision.candidates, pose, now)
            if decision.state == 'SEARCH':
                candidates = decision.candidates
                if reacquire is not None:
                    candidates = tuple(item for item in candidates if decision.new_frame and
                                       item.observed > reacquire_started_at)
                if self.servo.lock_nearest(candidates, pose, now) is not None:
                    target_number += 1
                    self.data["last_target_number"] = target_number
                    self.cancel_own()
                    reacquire = None
                    reacquire_arrived_at = None
                    reacquire_started_at = None
                    # The global planner may use short reverse manoeuvres to
                    # align the front brush, retaining its normal reverse cost.
                    self.direction(0, precise=True)
                    visual_profile = True
                    decision = self.servo.tick(pose, now)
            mode = decision.state
            target = decision.selected
            target_xy = list(local_point(pose, target.world)) if target else None
            with self.lock:
                self.data.update(perception_detail=perception_detail, visual_state=mode,
                    target_id=target_number if target else None, target_base_xy=target_xy,
                    target_class=target.label if target else None,
                    blind_forward_m=decision.forward_m, near_armed=decision.near_armed,
                    remembered_target=False, pending_targets=self.memory.pending_count)

            if mode == 'COMPLETE':
                self.cancel_own()
                self.data['completed_targets'] += 1
                self.record_event('pickup_pass', pose, decision)
                self.memory.finish(target.world)
                self.servo.mark_finished(now)
                endpoint = None
                self.state('RESUME', '0.8米回收动作结束，继续选择前视目标或接回参考线')
                previous_mode = 'RESUME'
                self.stop.wait(.1)
                continue
            if mode == 'LOST':
                self.cancel_own()
                self.record_event('target_lost', pose, decision)
                self.servo.clear_target(now)
                endpoint = None
                self.state('RESUME', decision.reason+'；保留记录，继续巡线')
                previous_mode = 'RESUME'
                self.stop.wait(.1)
                continue
            if mode == 'STALE' and target is not None:
                self.cancel_own()
                raise RuntimeError('前视伺服中断：'+decision.reason)

            if mode == 'SEARCH' and target is None:
                if reacquire is None:
                    candidate = self.memory.nearest_pending(pose, self.servo.completed)
                    if candidate is not None:
                        goal = self.memory.reacquire_goal(candidate, pose)
                        self.memory.mark_attempt(candidate, now)
                        if pose_clear(goal, self.costmap, self.footprint):
                            self.cancel_own()
                            self.direction(0)
                            visual_profile = True
                            self.command_goal(goal, force=True)
                            reacquire = candidate
                            reacquire_arrived_at = None
                            reacquire_started_at = now
                            endpoint = None
                            self.record_memory_event('reacquire_start', candidate, pose, goal)
                        else:
                            self.record_memory_event('reacquire_pose_blocked', candidate, pose, goal)
                if reacquire is not None:
                    action_state = self.client.get_state()
                    if action_state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED, GoalStatus.LOST):
                        self.reason = '重新观察导航被取消或中断，本轮结束'
                        self.stop.set()
                        self.cancel_own()
                        raise RuntimeError(self.reason)
                    if action_state == GoalStatus.SUCCEEDED:
                        self.goal_active = False
                        if reacquire_arrived_at is None:
                            reacquire_arrived_at = now
                    if (action_state in TERMINAL_BAD or
                            (reacquire_arrived_at is not None and now-reacquire_arrived_at >= 2.)):
                        self.record_memory_event('reacquire_no_visual_confirmation', reacquire, pose,
                                                 self.last_command)
                        self.memory.mark_attempt(reacquire, now)
                        self.cancel_own()
                        reacquire = None
                        reacquire_arrived_at = None
                        reacquire_started_at = None
                        endpoint = None
                    else:
                        self.state('REACQUIRE', '调整观察位置，重新寻找本轮ZED已见但暂时出视野的垃圾',
                            target_base_xy=list(local_point(pose, reacquire.world)),
                            target_class=reacquire.label, remembered_target=True)
                        log.write(json.dumps(dict(time=now, state='REACQUIRE', pose=pose,
                            reference_index=index, route_progress_m=progress_offset+lengths[index],
                            target_world=list(reacquire.world), commanded_goal=self.last_command,
                            completed_targets=self.data['completed_targets']), ensure_ascii=False)+'\n')
                        log.flush()
                        previous_mode = 'REACQUIRE'
                        self.stop.wait(.1)
                        continue
            elif reacquire is not None and mode == 'STALE':
                self.cancel_own()
                raise RuntimeError('重新观察目标时前视图像不可用：'+decision.reason)

            if mode in ('APPROACH', 'LOSS_CONFIRM', 'BLIND_ADVANCE'):
                endpoint = None
                if mode == 'BLIND_ADVANCE':
                    if previous_mode != mode:
                        self.cancel_own()
                        self.direction(1, precise=True)
                        # This is a task-specific 0.8 m measurement, not a change
                        # to ordinary navigation arrival tolerances.
                        self.apply_profile_fields(dict(xy_goal_tolerance=.04))
                    goal = decision.goal
                    distance = math.hypot(goal[0]-pose[0], goal[1]-pose[1])
                    samples = max(1, math.ceil(distance/.1))
                    for sample in range(samples+1):
                        fraction = sample/samples
                        p = (pose[0]+fraction*(goal[0]-pose[0]),
                             pose[1]+fraction*(goal[1]-pose[1]), goal[2])
                        if not pose_clear(p, self.costmap, self.footprint):
                            self.cancel_own()
                            raise RuntimeError('0.8米收尾通道出现障碍，未记作回收完成')
                    self.command_goal(goal, force=previous_mode != mode)
                    self.state('BLIND_ADVANCE', decision.reason)
                elif mode == 'APPROACH':
                    if previous_mode == 'LOSS_CONFIRM' and not self.goal_active:
                        self.direction(0, precise=True)
                    if decision.goal is None:
                        self.cancel_own()
                    else:
                        self.command_goal(decision.goal)
                    self.state('SERVO', decision.reason)
                else:
                    if not decision.near_armed:
                        self.cancel_own()
                    self.state('SERVO', decision.reason)
                if self.goal_active and self.client.get_state() in TERMINAL_BAD:
                    raise RuntimeError('视觉回收导航无法继续：'+str(self.client.get_state()))
            else:
                if visual_profile:
                    self.direction(0)
                    visual_profile = False
                # Preserve monotonic reference progress through pickup detours;
                # never jump from the first vertex to the coincident last one.
                reached = self.patrol_complete(points, lengths, index, pose)
                if not final_stage and pass_radius is not None:
                    reached = (math.hypot(pose[0]-points[-1][0],pose[1]-points[-1][1]) <= pass_radius
                               and lengths[-1]-lengths[index] <= pass_radius+.15)
                yaw_error = abs(math.atan2(math.sin(pose[2]-points[-1][2]), math.cos(pose[2]-points[-1][2])))
                if reached and (final_stage or yaw_error <= self.original_profile['yaw_goal_tolerance']):
                    if final_stage:
                        self.cancel_own()
                    return
                action_state = self.client.get_state() if self.goal_active else None
                if endpoint == len(points)-1 and action_state == GoalStatus.SUCCEEDED:
                    raise RuntimeError('终点导航已返回完成，但参考环线或实际返回位置未达标')
                blocked = endpoint is not None and not pose_clear(points[endpoint], self.costmap, self.footprint)
                if (endpoint is None or action_state == GoalStatus.SUCCEEDED or blocked or
                        (endpoint < len(points)-1 and lengths[endpoint]-lengths[index] <= 3.)):
                    candidate = reference_goal(points, lengths, index, self.costmap, self.footprint, horizon=8.)
                    if candidate is None:
                        # A blocked straight approach can still have a feasible
                        # obstacle-avoiding Hybrid route to a clear endpoint.
                        first=min(len(points)-1,bisect.bisect_left(lengths,lengths[index]+8.))
                        last=min(len(points)-1,bisect.bisect_left(lengths,lengths[index]+18.))
                        candidate=next((i for i in range(last,first-1,-1)
                            if pose_clear(points[i],self.costmap,self.footprint)),None)
                    if candidate is None:
                        raise RuntimeError('参考线前方无可达的车体接回点')
                    if endpoint is None or candidate > endpoint or blocked:
                        endpoint = candidate
                        self.direction(0)
                        self.arm_reference(points,index,endpoint)
                        self.command_goal(points[endpoint], force=True)
                if self.goal_active and self.client.get_state() in TERMINAL_BAD:
                    raise RuntimeError('参考巡线导航无法继续：'+str(self.client.get_state()))
                detail = '沿参考环线巡航；发现前视可回收目标后切换视觉伺服'
                if mode == 'STALE':
                    detail += '；当前相机观测不可用：'+decision.reason
                self.state('PATROL', detail)
            log.write(json.dumps(dict(time=now, state=self.data['state'], visual_state=mode,
                pose=pose, reference_index=index, route_progress_m=progress_offset+lengths[index],
                target_id=target_number if target else None, target_base_xy=target_xy,
                target_world=list(target.world) if target else None,
                commanded_goal=self.last_command, blind_forward_m=decision.forward_m,
                completed_targets=self.data['completed_targets']), ensure_ascii=False)+'\n')
            log.flush()
            previous_mode = mode
            self.stop.wait(.1)
        raise RuntimeError(self.reason or '导航会话结束')

    def patrol_complete(self, points, lengths, index, pose):
        return (lengths[-1]-lengths[index] <= .65 and
                math.hypot(pose[0]-points[-1][0], pose[1]-points[-1][1]) <=
                self.original_profile['xy_goal_tolerance'])

    def reference_progress(self, points, lengths, index, pose, endpoint=None):
        # An actual return to the explicitly commanded reference endpoint can
        # bridge a detour longer than the small nearest-point search window.
        if (endpoint is not None and
                math.hypot(pose[0]-points[endpoint][0], pose[1]-points[endpoint][1]) <=
                self.original_profile['xy_goal_tolerance']):
            index = max(index, endpoint)
        candidate = progress_index(points, lengths, index, *pose[:2])
        if math.hypot(pose[0]-points[candidate][0], pose[1]-points[candidate][1]) <= self.reference_progress_distance_m:
            return candidate
        return index

    def record_event(self, event, pose, decision):
        with (self.run_dir/'target_events.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(time=time.time(), event=event, pose=pose,
                target_world=list(decision.selected.world) if decision.selected else None,
                label=decision.selected.label if decision.selected else None,
                forward_m=decision.forward_m, lateral_m=decision.lateral_m,
                reason=decision.reason, physical_collection_verified=False), ensure_ascii=False)+'\n')

    def record_memory_event(self, event, target, pose, goal):
        with (self.run_dir/'target_events.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(time=time.time(), event=event, pose=pose,
                target_world=list(target.world), label=target.label, commanded_goal=goal,
                original_observed_time=target.observed, physical_collection_verified=False),
                ensure_ascii=False)+'\n')

    def shutdown(self):
        self.perception_stop.set()
        super().shutdown()


if __name__ == '__main__':
    rospy.init_node('selftest_cleaning')
    SelftestCleaning()
    rospy.spin()
