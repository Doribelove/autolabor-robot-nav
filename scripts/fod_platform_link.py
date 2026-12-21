#!/usr/bin/env python3
"""FOD-102 position heartbeat and addressed tasks via existing GPS/FOD APIs.

Based on the existing robot_ws fod_cloud_pose_reporter. No cmd_vel publisher.
A broker ACK is not a platform UI acknowledgement or physical pickup proof.
"""

import json
import math
import os
import threading
import time
import base64
from pathlib import Path
import uuid

import pika
import rospy
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from autolabor_canbus_driver.msg import ChassisStatusInfo
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64, String
from platform_credentials import rabbitmq_credentials
from fod_platform_protocol import decode_incoming
from fod_platform_tasks import MissionRunner, RosNavigationBackend


STATUS_RUNNING = 1
STATUS_COMPLETE = 6
STATUS_FAILED = 7
STATUS_IDLE = 9

ERROR_GPS = 1
ERROR_HEADING = 2
ERROR_ODOMETRY = 4
ERROR_BATTERY = 8

RUNNING_ACTION_STATES = frozenset(
    (GoalStatus.PENDING, GoalStatus.ACTIVE, GoalStatus.PREEMPTING, GoalStatus.RECALLING)
)
FAILED_ACTION_STATES = frozenset(
    (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.LOST)
)


def environment(primary, fallback, default):
    return os.environ.get(primary, os.environ.get(fallback, default))


def environment_bool(primary, default=False):
    value = os.environ.get(primary)
    if value is None:
        return bool(default)
    return value.strip().lower() in ("1", "true", "yes", "on")


def normalize_heading_degrees(value):
    value = float(value)
    if not math.isfinite(value):
        return 0.0
    return value % 360.0


def quaternion_roll_pitch_degrees(quaternion):
    x = float(quaternion.x)
    y = float(quaternion.y)
    z = float(quaternion.z)
    w = float(quaternion.w)
    sin_roll_cos_pitch = 2.0 * (w * x + y * z)
    cos_roll_cos_pitch = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll_cos_pitch, cos_roll_cos_pitch)
    sin_pitch = 2.0 * (w * y - z * x)
    if abs(sin_pitch) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sin_pitch)
    else:
        pitch = math.asin(sin_pitch)
    return math.degrees(roll), math.degrees(pitch)


def route_status_code(payload):
    if not isinstance(payload, dict):
        return None
    if bool(payload.get("active", False)):
        return STATUS_RUNNING
    state = str(payload.get("state", "")).strip().upper()
    if state == "COMPLETE":
        return STATUS_COMPLETE
    if state in ("ABORTED", "CANCELED", "REJECTED_NEW_GOAL", "FAULT_STOP"):
        return STATUS_FAILED
    if state.startswith("ACTIVE") or state in ("ADVANCING", "PAUSED"):
        return STATUS_RUNNING
    if state.startswith("IDLE") or not state:
        return STATUS_IDLE
    return STATUS_IDLE


def action_status_code(message):
    if message is None or not message.status_list:
        return None
    states = [int(item.status) for item in message.status_list]
    if any(state in RUNNING_ACTION_STATES for state in states):
        return STATUS_RUNNING
    latest = states[-1]
    if latest == GoalStatus.SUCCEEDED:
        return STATUS_COMPLETE
    if latest in FAILED_ACTION_STATES:
        return STATUS_FAILED
    return STATUS_IDLE


def fod_mode_status_code(state, details=None):
    """Map recovery feedback to the existing wire status, not just parked state."""
    state = str(state or "").strip().upper()
    has_details = isinstance(details, dict) and details.get('state') == state
    details = details if has_details else {}
    if state in ("ENTERING_FOD", "FOD_ACTIVE", "FOD_VERIFY", "RETURNING_GPS",
                 "ENTERING_GPS_RECOVERY", "GPS_FOD_RECOVERY"):
        return STATUS_RUNNING
    if state == 'GPS_ACTIVE' and details.get('recovery_armed') is True:
        return STATUS_RUNNING
    if state == "FOD_COMPLETE_STOP":
        if not has_details:
            return STATUS_RUNNING  # Wait for the matching result-bearing status.
        if details.get('pickup_review_required') is True:
            return STATUS_FAILED
        verification = details.get('verification')
        if (isinstance(verification, dict) and verification.get('result') == 'PASSED'
                and details.get('sweep_cleanup_confirmed') is True
                and details.get('sweep_cleanup_pending') is False):
            return STATUS_COMPLETE
        # This state also means FOD_REMAINS, INCONCLUSIVE, CANCELED or no check.
        # The protocol has no separate unknown code; never label those success.
        return STATUS_FAILED
    if state in ("FOD_ABORTED", "FAULT_STOP"):
        return STATUS_FAILED
    return None


def make_heartbeat(data, command="1008"):
    """Build the compact JSON-compatible document shown in the field spec."""
    document = {
        "CMD": str(command),
        "DATA": [
            {
                "timestamp": int(data["timestamp_ms"]),
                "localtimestamp": int(data["local_timestamp_ms"]),
                "DEVICE": str(data["device"]),
                "LON": float(data["longitude"]),
                "LAT": float(data["latitude"]),
                "COURSE_ANGLE": float(data["course_angle"]),
                "ROLL": float(data["roll"]),
                "PITCH": float(data["pitch"]),
                "STATUS": int(data["status"]),
                "ERRORCODE": int(data["error_code"]),
                "SPEED": float(data["speed"]),
                "MODE": int(data["mode"]),
                "SOC": float(data["soc"]),
            }
        ],
        "CHECK": "0",
        "RESERVED": "0",
    }
    if 'brake' in data:
        document['DATA'][0]['BRAKE'] = bool(data['brake'])
    if data.get('simulated') and data.get('simulation_wire_profile') != 'legacy_20261103':
        tags = dict(NAME=data['vehicle_name'], SIMULATED=True, TEST_ONLY=True,
                    POSITION_SOURCE='SIMULATED', TEST_ID=data['test_id'])
        document.update(tags)
        document['DATA'][0].update(tags)
    return document


class VehicleState:
    def __init__(self, device, mode, gps_timeout, heading_timeout, odom_timeout,
                 battery_timeout):
        self.device = str(device)
        self.mode = int(mode)
        self.gps_timeout = float(gps_timeout)
        self.heading_timeout = float(heading_timeout)
        self.odom_timeout = float(odom_timeout)
        self.battery_timeout = float(battery_timeout)
        self.lock = threading.RLock()
        self.fix = None
        self.fix_received = None
        self.heading = None
        self.heading_received = None
        self.odom = None
        self.odom_received = None
        self.battery = None
        self.battery_received = None
        self.route_status = None
        self.action_status = None
        self.fod_mode_state = None
        self.fod_mode_details = None

    def fix_callback(self, message):
        with self.lock:
            self.fix = message
            self.fix_received = time.monotonic()

    def heading_callback(self, message):
        with self.lock:
            self.heading = float(message.data)
            self.heading_received = time.monotonic()

    def odom_callback(self, message):
        with self.lock:
            self.odom = message
            self.odom_received = time.monotonic()

    def battery_callback(self, message):
        with self.lock:
            self.battery = float(message.battery_percent)
            self.battery_received = time.monotonic()

    def route_status_callback(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            rospy.logwarn_throttle(10.0, "cloud pose reporter received invalid route status JSON")
            return
        with self.lock:
            self.route_status = payload

    def action_status_callback(self, message):
        with self.lock:
            self.action_status = message

    def fod_mode_state_callback(self, message):
        with self.lock:
            # The JSON topic contains state and result atomically. Once seen,
            # a racing state-only message must not report premature completion.
            if self.fod_mode_details is None:
                self.fod_mode_state = message.data

    def update_fod_mode_status(self, payload):
        if not isinstance(payload, dict) or not isinstance(payload.get('state'), str):
            return
        with self.lock:
            self.fod_mode_state = payload['state']
            self.fod_mode_details = dict(payload)

    @staticmethod
    def _fresh(received, now, timeout):
        return received is not None and 0.0 <= now - received <= timeout

    def snapshot(self):
        now_monotonic = time.monotonic()
        local_timestamp_ms = int(time.time() * 1000.0)
        with self.lock:
            fix = self.fix
            if (fix is None or not math.isfinite(fix.latitude) or not math.isfinite(fix.longitude)
                    or not (-90 <= fix.latitude <= 90 and -180 <= fix.longitude <= 180)
                    or fix.status.status < NavSatStatus.STATUS_FIX
                    or not self._fresh(self.fix_received, now_monotonic, self.gps_timeout)
                    or fix.header.stamp.to_sec() <= 0
                    or abs(local_timestamp_ms/1000.0-fix.header.stamp.to_sec()) > self.gps_timeout):
                return None

            error_code = 0
            if (not self._fresh(self.fix_received, now_monotonic, self.gps_timeout) or
                    fix.status.status < NavSatStatus.STATUS_FIX):
                error_code |= ERROR_GPS

            course_angle = 0.0
            if (self.heading is not None and math.isfinite(self.heading) and
                    self._fresh(self.heading_received, now_monotonic, self.heading_timeout)):
                course_angle = normalize_heading_degrees(self.heading)
            else:
                error_code |= ERROR_HEADING

            roll = 0.0
            pitch = 0.0
            speed = 0.0
            if self.odom is not None and self._fresh(
                    self.odom_received, now_monotonic, self.odom_timeout):
                roll, pitch = quaternion_roll_pitch_degrees(self.odom.pose.pose.orientation)
                linear = self.odom.twist.twist.linear
                speed = math.hypot(float(linear.x), float(linear.y))
                if not all(math.isfinite(value) for value in (roll, pitch, speed)):
                    roll = pitch = speed = 0.0
                    error_code |= ERROR_ODOMETRY
            else:
                error_code |= ERROR_ODOMETRY

            soc = 0.0
            if (self.battery is not None and math.isfinite(self.battery) and
                    self._fresh(self.battery_received, now_monotonic, self.battery_timeout)):
                soc = max(0.0, min(100.0, self.battery))
            else:
                error_code |= ERROR_BATTERY

            action_code = action_status_code(self.action_status)
            route_code = route_status_code(self.route_status)
            fod_mode_code = fod_mode_status_code(self.fod_mode_state, self.fod_mode_details)
            if fod_mode_code == STATUS_FAILED:
                status = STATUS_FAILED
            elif fod_mode_code == STATUS_RUNNING:
                status = STATUS_RUNNING
            elif fod_mode_code == STATUS_COMPLETE:
                status = STATUS_COMPLETE
            elif action_code == STATUS_RUNNING or route_code == STATUS_RUNNING:
                status = STATUS_RUNNING
            elif route_code in (STATUS_COMPLETE, STATUS_FAILED):
                status = route_code
            elif action_code in (STATUS_COMPLETE, STATUS_FAILED):
                status = action_code
            else:
                status = STATUS_IDLE

            stamp = fix.header.stamp.to_sec()
            timestamp_ms = int(stamp * 1000.0) if stamp > 0.0 else local_timestamp_ms
            return {
                "timestamp_ms": timestamp_ms,
                "local_timestamp_ms": local_timestamp_ms,
                "device": self.device,
                "longitude": fix.longitude,
                "latitude": fix.latitude,
                "course_angle": course_angle,
                "roll": roll,
                "pitch": pitch,
                "status": status,
                "brake": (self.fod_mode_details or {}).get('remote_paused') is True,
                "recovery_status": fod_mode_code,
                "error_code": error_code,
                "speed": speed,
                "mode": self.mode,
                "soc": soc,
            }


class CloudPoseReporter:
    def __init__(self):
        config_path = rospy.get_param('~config', str(Path(__file__).resolve().parents[1]/'config/fod_platform_link.json'))
        config = json.loads(Path(config_path).read_text())
        self.host = rospy.get_param(
            "~rabbitmq_host", environment("FOD_CLOUD_RABBITMQ_HOST", "RABBITMQ_HOST", "39.98.47.163"))
        self.port = int(rospy.get_param(
            "~rabbitmq_port", environment("FOD_CLOUD_RABBITMQ_PORT", "RABBITMQ_PORT", "5672")))
        local_user, local_password = rabbitmq_credentials()
        self.user = rospy.get_param(
            "~rabbitmq_user", environment("FOD_CLOUD_RABBITMQ_USER", "RABBITMQ_USER", local_user))
        self.password = rospy.get_param(
            "~rabbitmq_password", environment("FOD_CLOUD_RABBITMQ_PASSWORD", "RABBITMQ_PWD", local_password))
        self.virtual_host = rospy.get_param(
            "~rabbitmq_virtual_host", environment("FOD_CLOUD_RABBITMQ_VHOST", "RABBITMQ_VHOST", "/"))
        self.exchange = rospy.get_param(
            "~exchange", os.environ.get("FOD_HEARTBEAT_EXCHANGE", config['heartbeat_exchange']))
        self.exchange_type = rospy.get_param(
            "~exchange_type", os.environ.get("FOD_HEARTBEAT_EXCHANGE_TYPE", "fanout"))
        self.routing_key = rospy.get_param(
            "~routing_key", os.environ.get("FOD_HEARTBEAT_ROUTING_KEY", ""))
        self.declare_exchange = bool(rospy.get_param(
            "~declare_exchange", environment_bool("FOD_HEARTBEAT_DECLARE_EXCHANGE", False)))
        self.publish_rate = float(rospy.get_param("~publish_rate", config['publish_rate_hz']))
        self.retry_delay = float(rospy.get_param("~retry_delay", 5.0))
        self.command = str(rospy.get_param("~command", "1008"))
        self.device = str(rospy.get_param(
            "~device", os.environ.get("FOD_CLOUD_DEVICE", config['device'])))
        self.vehicle_id = str(rospy.get_param('~vehicle_id', config['vehicle_id']))
        self.receive_exchanges = list(config['receive_exchanges'])
        self.inbox_queue = str(config['inbox_queue'])
        self.log_directory = Path(rospy.get_param('~log_directory', config['log_directory']))
        self.log_directory.mkdir(parents=True, exist_ok=True)
        self.inbox_log = (self.log_directory/'received.jsonl').open('a', buffering=1)
        self.outbox_log = (self.log_directory/'published.jsonl').open('a', buffering=1)
        self.received_count, self.valid_count, self.rejected_count = 0, 0, 0
        self.last_received = None
        self.remote_execution = bool(rospy.get_param('~remote_execution', config.get('remote_execution', False)))
        self.message_mode = config.get('message_mode', 'legacy_auto')
        self.remote_control = bool(rospy.get_param('~remote_control', config.get('remote_control', False)))
        self.remote_inbox = None
        self.group_runner = None
        self.detector_queue = None
        self.group_sync_waypoint = config.get('group_sync_waypoint')
        self.route_runner = None
        self.task_start_lock = threading.RLock()
        self.heartbeat_event = threading.Event()
        self.link_status = {}
        self.remote_navigation = {}
        if self.message_mode == 'targets_and_control':
            self.remote_execution = False
        self.task_status = {}
        self.task_pub = rospy.Publisher('/fod_platform/task_status', String, queue_size=10, latch=True)
        self.task_runner = None
        self.task_thread = None
        self.inbox_pub = rospy.Publisher('/fod_platform/inbox', String, queue_size=20, latch=True)
        self.mode = int(rospy.get_param("~mode", 1))
        if not self.exchange or not math.isfinite(self.publish_rate) or self.publish_rate <= 0.0:
            raise ValueError("exchange must be non-empty and publish_rate must be positive")

        self.state = VehicleState(
            self.device,
            self.mode,
            rospy.get_param("~gps_timeout", 2.0),
            rospy.get_param("~heading_timeout", 2.0),
            rospy.get_param("~odom_timeout", 2.0),
            rospy.get_param("~battery_timeout", 5.0),
        )
        self.status_publisher = rospy.Publisher(
            "/fod_platform/status", String, queue_size=1, latch=True)
        self.published_count = 0
        self.connection = None
        self.channel = None

        if self.message_mode == 'targets_and_control':
            from fod_platform_inbox import RemoteInbox, RosInboxBackend
            def inbox_update(value):
                self.link_status = value
                self.task_pub.publish(String(data=json.dumps(value, ensure_ascii=False)))
                with (self.log_directory/'inbox_actions.jsonl').open('a') as stream:
                    stream.write(json.dumps(value, ensure_ascii=False)+'\n')
            self.remote_inbox = RemoteInbox(RosInboxBackend(),
                rospy.get_param('~inbox_state_file', config['inbox_state_file']),
                inbox_update, self.remote_control, self.vehicle_id, self.inbox_queue)
            self.remote_inbox.start()
            self.link_status = self.remote_inbox.latest
            rospy.on_shutdown(self.remote_inbox.close)
            from autolabor_gps_keepout.srv import KeepoutCommand, KeepoutCommandResponse
            if self.remote_control:
                from fod_platform_groups import GroupRunner, RosGroupBackend
                from fod_detector_queue import DetectorRecoveryQueue
                self.detector_queue = DetectorRecoveryQueue(
                    self.remote_inbox.path.with_suffix('.detector100.sqlite'), self.task_start_lock)
                if rospy.get_param('~listen_for_assignments', rospy.get_param('~detector_auto_start', False)):
                    self.detector_queue.set_enabled(True)
                self.remote_inbox.detector_reports = self.detector_queue.receive
                group_backend = RosGroupBackend()
                def group_update(value):
                    self.detector_queue.finished(value)
                    marker = (value.get('status'), value.get('owns_status'), value.get('point_report'))
                    if marker != getattr(self, '_last_group_report', None):
                        self._last_group_report = marker
                        self.heartbeat_event.set()
                    self.task_pub.publish(String(data=json.dumps(value, ensure_ascii=False)))
                self.group_runner = GroupRunner(group_backend,
                    rospy.get_param('~group_state_file', str(Path.home()/'.config/autolabor/platform_group.json')),
                    group_update, restore_result=self.detector_queue.remember_result)
                group_backend.foreign_callback = lambda:self.group_runner.cancel('手动目标已接管', takeover=True)
                group_backend.cancel_callback = lambda:self.group_runner.cancel('操作员取消导航')
                rospy.on_shutdown(self.group_runner.close)
                from fod_platform_routes import RouteRunner, RosRouteBackend
                route_backend = RosRouteBackend()
                def route_update(value):
                    marker = (value.get('status'), value.get('owns_status'))
                    if marker != getattr(self, '_last_route_report', None):
                        self._last_route_report = marker
                        self.heartbeat_event.set()
                    self.task_pub.publish(String(data=json.dumps(value, ensure_ascii=False)))
                self.route_runner = RouteRunner(route_backend,
                    rospy.get_param('~route_state_file', str(Path.home()/'.config/autolabor/platform_route.json')),
                    route_update)
                route_backend.foreign_callback = lambda:self.route_runner.cancel('手动目标已接管', takeover=True)
                route_backend.cancel_callback = lambda:self.route_runner.cancel('操作员取消导航')
                rospy.on_shutdown(self.route_runner.close)
                def guidance_takeover():
                    runners = (self.group_runner, self.route_runner)
                    for runner in runners:
                        runner.cancel('新引导路线接管，保留旧任务记录', takeover=True)
                    for runner in runners:
                        worker = runner.thread
                        if worker and worker.is_alive():
                            worker.join(timeout=2.)
                            if worker.is_alive():
                                raise RuntimeError('旧任务尚未结束，未发送引导点')
                self.remote_inbox.backend.guidance_backend = route_backend
                self.remote_inbox.backend.guidance_runner = self.route_runner
                self.remote_inbox.backend.guidance_route_start = (
                    lambda route: self.route_runner.start(route, prepared=True))
                self.remote_inbox.backend.guidance_takeover = guidance_takeover
                self.remote_inbox.backend.guidance_lock = self.task_start_lock
            def busy(runner):
                return runner is not None and (runner.snapshot().get('active') or
                    (runner.thread is not None and runner.thread.is_alive()))
            if self.detector_queue is not None:
                def detector_ready():
                    return (not rospy.is_shutdown() and not self.remote_inbox.backend.remote_paused
                            and not self.remote_inbox.brake_pending() and not group_backend.mode.get('remote_paused')
                            and self.state.action_status is not None and bool(group_backend.route)
                            and not busy(self.group_runner) and not busy(self.route_runner)
                            and group_backend.idle())
                self._detector_ready = detector_ready
                def start_detector_point(group):
                    self.route_runner.cancel('已开始平台派单回收', takeover=True)
                    self.group_runner.start(group, return_to_origin=False)
                self.detector_timer = rospy.Timer(rospy.Duration(.25), lambda _:
                    self.detector_queue.dispatch(detector_ready, start_detector_point))
                rospy.on_shutdown(self.detector_timer.shutdown)
            def group_command(request):
                try:
                    if request.command == 'list':
                        return KeepoutCommandResponse(True, '已解析的 FOD 组', json.dumps(self.remote_inbox.groups(), ensure_ascii=False))
                    if self.group_runner is None:
                        raise ValueError('当前为离车通信演示，分组回收按钮不执行车辆动作')
                    if request.command in ('detector_on', 'detector_off'):
                        message = self.detector_queue.set_enabled(request.command == 'detector_on')
                    elif request.command == 'return_home':
                        message = self._start_return()
                    elif request.command == 'cancel_fod':
                        message = self._cancel_fod(json.loads(request.payload))
                    elif request.command == 'start_first':
                        message = self._start_first(json.loads(request.payload)['report_id'])
                    elif request.command == 'edit_pending':
                        selection = json.loads(request.payload)
                        message = self.detector_queue.edit_pending(selection['original_ids'], selection['ordered_ids'])
                    elif request.command in ('start', 'start_sync', 'start_target'):
                        selection = json.loads(request.payload)
                        local_target = request.command == 'start_target'
                        if local_target:
                            point = self.group_runner.backend.saved_target(selection)
                            selected = dict(key='qt:'+point['name'], identifier=point['name'],
                                            source='qt_fod_target', points=[point])
                        else:
                            key = selection['key']
                            selected = next((g for g in self.remote_inbox.groups() if g['key'] == key), None)
                            if selected is None:
                                raise ValueError('所选组不存在，请刷新已接收消息')
                            selected = dict(selected, source='platform_group')
                        sync_waypoint = self.group_sync_waypoint if request.command == 'start_sync' else None
                        if request.command == 'start_sync' and not sync_waypoint:
                            raise ValueError('尚未记录同步导航点')
                        with self.task_start_lock:
                            if not local_target and self.detector_queue.snapshot()['pending']:
                                raise ValueError('已有待收的平台派单，请从联调队首启动。手动选组可先关闭联调。')
                            if busy(self.route_runner):
                                raise ValueError('路由测试正在执行，请先停止路由测试')
                            self.group_runner.start(selected, sync_waypoint=sync_waypoint, return_to_origin=not local_target)
                            if self.route_runner:
                                self.route_runner.cancel('已开始分组回收', takeover=True)
                        if local_target:
                            message = '已启动 '+point['name']+' 的导航与相机回收'
                        else:
                            message = ('已启动同步回收，先前往记录的导航点' if sync_waypoint else
                                       '已启动所选组；最多尝试两次，两次失败后继续下一点')
                    elif request.command == 'cancel':
                        with self.task_start_lock:
                            self.group_runner.cancel()
                        message = '已请求停止本组，保留执行记录'
                    else:
                        raise ValueError('未知分组操作')
                    return KeepoutCommandResponse(True, message, json.dumps(self.group_runner.snapshot(), ensure_ascii=False))
                except (ValueError, KeyError, TypeError, rospy.ROSException, rospy.ServiceException) as exc:
                    return KeepoutCommandResponse(False, str(exc), '{}')
            self.group_service = rospy.Service('/fod_platform/group_command', KeepoutCommand, group_command)
            def route_command(request):
                try:
                    routes = self.remote_inbox.routes()
                    if request.command == 'list':
                        return KeepoutCommandResponse(True, '已接收路由；点击启动后只导航', json.dumps(routes, ensure_ascii=False))
                    if self.route_runner is None:
                        raise ValueError('当前为离车通信演示，不执行车辆路由')
                    if request.command == 'start':
                        key = json.loads(request.payload)['key']
                        selected = next((r for r in routes if r['key'] == key), None)
                        if selected is None:
                            raise ValueError('所选路由不存在，请先接收有效路由消息')
                        with self.task_start_lock:
                            if busy(self.group_runner):
                                raise ValueError('分组回收正在执行，请先停止本组')
                            self.route_runner.start(selected)
                            if self.group_runner:
                                self.group_runner.cancel('已开始路由测试', takeover=True)
                        message = '已启动路由测试；按接收顺序逐点行驶，不执行清扫回收'
                    elif request.command == 'cancel':
                        self.route_runner.cancel()
                        message = '已请求停止路由测试'
                    else:
                        raise ValueError('未知路由操作')
                    return KeepoutCommandResponse(True, message, json.dumps(self.route_runner.snapshot(), ensure_ascii=False))
                except (ValueError, KeyError, TypeError) as exc:
                    return KeepoutCommandResponse(False, str(exc), '{}')
            self.route_service = rospy.Service('/fod_platform/route_command', KeepoutCommand, route_command)

        if self.remote_execution:
            from std_srvs.srv import Trigger, TriggerResponse
            backend = RosNavigationBackend()
            def task_update(value):
                self.task_status = value
                self.task_pub.publish(String(data=json.dumps(value, ensure_ascii=False)))
                with (self.log_directory/'tasks.jsonl').open('a') as stream:
                    stream.write(json.dumps(dict(system_ns=time.time_ns(), task=value), ensure_ascii=False)+'\n')
            self.task_runner = MissionRunner(backend, self.vehicle_id,
                config.get('mission_state_file', str(Path.home()/'.config/autolabor/platform_tasks.json')),
                task_update, inbox_queue=self.inbox_queue)
            backend.foreign_callback = lambda:self.task_runner.cancel('本地发送了新的 GPS 目标', takeover=True)
            backend.cancel_callback = lambda:self.task_runner.cancel('操作员取消导航')
            def cancel_task(_request):
                self.task_runner.cancel()
                return TriggerResponse(success=True, message='已取消排队任务，并请求当前远端任务停车收尾')
            self.cancel_task_service = rospy.Service('/fod_platform/cancel_task', Trigger, cancel_task)
            self.task_thread = threading.Thread(target=self.task_runner.run, daemon=True, name='remote-task-worker')
            self.task_thread.start()
            rospy.on_shutdown(self.stop_task_worker)
            task_update(self.task_runner.snapshot())

        rospy.Subscriber(rospy.get_param("~fix_topic", "/gps/fix"), NavSatFix,
                         self.state.fix_callback, queue_size=10)
        rospy.Subscriber(rospy.get_param("~heading_topic", "/gps/heading"), Float64,
                         self.state.heading_callback, queue_size=10)
        rospy.Subscriber(rospy.get_param("~odom_topic", "/odom"), Odometry,
                         self.state.odom_callback, queue_size=20)
        rospy.Subscriber(rospy.get_param("~battery_topic", "/m2_driver/chassis_info"),
                         ChassisStatusInfo, self.state.battery_callback, queue_size=10)
        rospy.Subscriber(rospy.get_param("~route_status_topic", "/gps/long_range/status"),
                         String, self.state.route_status_callback, queue_size=10)
        rospy.Subscriber(rospy.get_param("~move_base_status_topic", "/move_base/status"),
                         GoalStatusArray, self.state.action_status_callback, queue_size=10)
        rospy.Subscriber(rospy.get_param(
            "~fod_mode_state_topic", "/fod_navigation_mode/state"),
            String, self.state.fod_mode_state_callback, queue_size=10)
        rospy.Subscriber('/fod_navigation_mode/status', String,
                         self.remote_navigation_callback, queue_size=1)
        self.publish_status(False, "waiting for RabbitMQ connection")

    def _return_home_status(self):
        if not getattr(self, 'group_runner', None) or getattr(self.state, 'simulated', False):
            return dict(available=False, active=False, reason='当前未启用实车回收')
        home = self.group_runner.home_status()
        if home['available']:
            if (not self._detector_ready() or
                    action_status_code(self.state.action_status) == STATUS_RUNNING):
                home.update(available=False, reason='等待当前任务结束或解除制动')
            elif self.group_runner.backend.departure() is None:
                home.update(available=False, reason='等待有效 GPS 定位')
        return home

    def _start_return(self):
        # Serialized with automatic dispatch, route takeover and the Qt first click.
        # No coordinates from the command payload or a previous session are used.
        with self.task_start_lock:
            home = self._return_home_status()
            if not home['available']:
                raise ValueError(home['reason'])
            self.group_runner.start_return()
            self.detector_queue.hold_for_return()
            self.route_runner.cancel('已开始手动返航', takeover=True)
            return '已启动返航，待收点保留，到达后停车等待手动启动'

    def _cancel_fod(self, selection):
        if getattr(self.state, 'simulated', False) or not isinstance(selection, dict):
            raise ValueError('需要当前实车 FOD 任务的执行编号和队列编号')
        with self.task_start_lock:
            self.group_runner.cancel_fod(selection.get('run_id'), selection.get('report_id'))
            return '已请求取消当前 FOD，保留后续派单，收尾后请重新点击「启动首个回收任务」'

    def _start_first(self, report_id):
        with self.task_start_lock:
            if self.group_runner.home_status()['active']:
                raise ValueError('正在返航，请停车后再启动回收')
            task = self.group_runner.snapshot()
            worker = self.group_runner.thread
            if task.get('cancel_fod_requested') and (task.get('active') or (worker and worker.is_alive())):
                raise ValueError('当前 FOD 正在取消，请等待收尾结束')
            return self.detector_queue.start_first(report_id)

    def remote_navigation_callback(self, message):
        try:
            value = json.loads(message.data)
            previous_pause = getattr(self, 'remote_navigation', {}).get('remote_paused')
            self.remote_navigation = {k:value.get(k) for k in ('state','remote_paused','reason')}
            update_recovery = getattr(self.state, 'update_fod_mode_status', None)
            if update_recovery is not None:
                update_recovery(value)
            paused = value.get('remote_paused')
            if isinstance(paused, bool):
                inbox = getattr(self, 'remote_inbox', None)
                if inbox is not None:
                    inbox.backend.remote_paused = paused
                if previous_pause != paused:
                    self.heartbeat_event.set()
            route_runner = getattr(self, 'route_runner', None)
            if route_runner and (value.get('recovery_armed') or value.get('state') in
                    ('ENTERING_FOD', 'FOD_ACTIVE', 'FOD_VERIFY', 'ENTERING_GPS_RECOVERY', 'GPS_FOD_RECOVERY')):
                route_runner.cancel('已切入相机回收，退出路由测试', takeover=True)
            runner = getattr(self, 'group_runner', None)
            if runner:
                group = runner.snapshot()
                if (group.get('owns_status') and not group.get('active') and
                        (value.get('recovery_armed') or value.get('state') in
                         ('ENTERING_FOD', 'FOD_ACTIVE', 'FOD_VERIFY', 'ENTERING_GPS_RECOVERY', 'GPS_FOD_RECOVERY'))):
                    runner.cancel('已开始新的单点回收，释放上一组上报状态', takeover=True)
        except (ValueError, TypeError, AttributeError):
            pass

    def publish_status(self, connected, message, last_payload=None):
        position_available = self.state.snapshot() is not None
        simulated = bool(getattr(self.state, 'simulated', False))
        gps_available = position_available and not simulated
        last_confirmed_ms = getattr(self, 'last_confirmed_ms', 0)
        status = {
            "connected": bool(connected),
            "message": str(message),
            "exchange": self.exchange,
            "routing_key": self.routing_key,
            "publish_rate_hz": self.publish_rate,
            "published_count": self.published_count,
            "device": self.device,
            "vehicle_id": self.vehicle_id,
            "inbox_queue": self.inbox_queue,
            "receive_exchanges": self.receive_exchanges,
            "received_count": self.received_count,
            "valid_count": self.valid_count,
            "rejected_count": self.rejected_count,
            "last_received": self.last_received,
            "remote_execution": getattr(self, 'remote_execution', False),
            "message_mode": getattr(self, 'message_mode', 'legacy_auto'),
            "remote_control": getattr(self, 'remote_control', False),
            "link": getattr(self, 'link_status', {}),
            "navigation": getattr(self, 'remote_navigation', {}),
            "task": getattr(self, 'task_status', {}),
            "groups": self.remote_inbox.groups() if getattr(self, 'remote_inbox', None) else [],
            "latest_fod": self.remote_inbox.target_status() if getattr(self, 'remote_inbox', None) else {},
            "group_task": self.group_runner.snapshot(for_operator=True) if getattr(self, 'group_runner', None) else {},
            "group_execution_available": getattr(self, 'group_runner', None) is not None,
            "return_home": self._return_home_status(),
            "detector_queue": self.detector_queue.snapshot() if getattr(self, 'detector_queue', None) else {},
            "group_sync_waypoint": getattr(self, 'group_sync_waypoint', None),
            "routes": self.remote_inbox.routes() if getattr(self, 'remote_inbox', None) else [],
            "route_task": self.route_runner.snapshot() if getattr(self, 'route_runner', None) else {},
            "route_execution_available": getattr(self, 'route_runner', None) is not None,
            "gps_available": gps_available,
            "simulation": simulated,
            "vehicle_name": getattr(self.state, 'display_name', ''),
            "simulation_test_id": getattr(self.state, 'test_id', ''),
            "last_confirmed_ms": last_confirmed_ms,
            "confirmed_heartbeat": getattr(self, 'confirmed_heartbeat', {}),
            "last_fod_result": getattr(self, 'last_fod_result', {}),
            "position_publishing": bool(connected and position_available and last_confirmed_ms
                                         and 0 <= time.time()*1000-last_confirmed_ms < 3000),
            "delivery_meaning": "broker confirmation; platform application receipt unconfirmed",
        }
        if last_payload is not None:
            status["last_publish_ms"] = last_payload["local_timestamp_ms"]
            status["last_error_code"] = last_payload["error_code"]
            status["last_task_status"] = last_payload["status"]
        self.status_publisher.publish(String(data=json.dumps(status, sort_keys=True)))

    def connect(self):
        credentials = pika.PlainCredentials(self.user, self.password)
        parameters = pika.ConnectionParameters(
            host=self.host,
            port=self.port,
            virtual_host=self.virtual_host,
            credentials=credentials,
            heartbeat=60,
            blocked_connection_timeout=10,
            connection_attempts=2,
            retry_delay=max(0.1, self.retry_delay),
            socket_timeout=5,
        )
        self.connection = pika.BlockingConnection(parameters)
        self.channel = self.connection.channel()
        if self.declare_exchange:
            self.channel.exchange_declare(
                exchange=self.exchange,
                exchange_type=self.exchange_type,
                durable=True,
            )
        else:
            self.channel.exchange_declare(exchange=self.exchange, passive=True)
        self.channel.confirm_delivery()
        # Dedicated queue: do not compete with collection_vehicle or consume its
        # backlog. Existing platform exchanges are fanout, despite 'direct' in
        # the mission exchange name. New exchanges use durable storage.
        self.channel.queue_declare(queue=self.inbox_queue, durable=True)
        for exchange in self.receive_exchanges:
            self.channel.exchange_declare(exchange=exchange, exchange_type='fanout', durable=True)
            self.channel.queue_bind(queue=self.inbox_queue, exchange=exchange)
        self.channel.basic_qos(prefetch_count=20)
        self.channel.basic_consume(queue=self.inbox_queue, on_message_callback=self.receive, auto_ack=False)
        rospy.loginfo(
            "FOD cloud pose reporter connected to %s:%d%s, exchange=%s, rate=%.1f Hz",
            self.host, self.port, self.virtual_host, self.exchange, self.publish_rate)
        self.publish_status(True, "connected")

    def disconnect(self):
        try:
            if self.connection is not None and self.connection.is_open:
                self.connection.close()
        except Exception:
            pass
        self.connection = None
        self.channel = None

    def publish_once(self, snapshot):
        snapshot = dict(snapshot)
        task = getattr(self, 'task_status', {})
        if task.get('active'):
            snapshot['status'] = STATUS_RUNNING
        elif (task.get('owns_task_status') and snapshot['status'] != STATUS_RUNNING
                and task.get('state') in ('COMPLETED', 'FAILED', 'CANCELED')):
            snapshot['status'] = STATUS_COMPLETE if task['state'] == 'COMPLETED' else STATUS_FAILED
        if snapshot.get('recovery_status') == STATUS_FAILED:
            snapshot['status'] = STATUS_FAILED
        runner = getattr(self, 'group_runner', None)
        group = runner.snapshot() if runner else {}
        if group.get('owns_status') and not snapshot.get('simulated'):
            # Per-target result is held for one second, then 1 for the next
            # recovery/return. A partial group can never be overwritten by
            # the ordinary GPS return-arrival STATUS=6.
            snapshot['status'] = group['status']
        route_runner = getattr(self, 'route_runner', None)
        route = route_runner.snapshot() if route_runner else {}
        if route.get('owns_status') and not snapshot.get('simulated'):
            # Same CMD1008 contract: 6 means ROUTE completion here, not pickup.
            snapshot['status'] = route['status']
        # A pending terminal result owns both wire fields for this heartbeat,
        # even if the vehicle has already started another point during a link outage.
        queue = getattr(self, 'detector_queue', None) if not snapshot.get('simulated') else None
        pending = queue.pending_result() if queue is not None else None
        device_error = snapshot['error_code']
        if device_error and getattr(self, '_report_device_error_next', False):
            pending = None
        report = pending
        if not report and not device_error and group.get('owns_status') and not route.get('owns_status') and not snapshot.get('simulated'):
            report = group.get('point_report')
        if report:
            snapshot['status'] = report['status']
            snapshot['error_code'] = report['fod_id'] * 100 + report['reason_code']
        document = make_heartbeat(snapshot, self.command)
        body = json.dumps(document, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        message_id = str(uuid.uuid4())
        properties = pika.BasicProperties(
            content_type="application/json",
            content_encoding="utf-8",
            delivery_mode=2,
            timestamp=int(time.time()),
            message_id=message_id,
            app_id='autolabor-'+self.device,
            headers={'simulation': True, 'test_only': True,
                     'SIMULATED': True, 'TEST_ONLY': True,
                     'NAME': snapshot.get('vehicle_name', '回收车'),
                     'TEST_ID': snapshot.get('test_id', ''),
                     'POSITION_SOURCE': 'SIMULATED'} if snapshot.get('simulated') else None,
        )
        accepted = self.channel.basic_publish(
            exchange=self.exchange,
            routing_key=self.routing_key,
            body=body,
            properties=properties,
            mandatory=True,
        )
        if accepted is False:
            raise RuntimeError('RabbitMQ 未确认本次心跳')
        record = dict(system_ns=time.time_ns(), exchange=self.exchange, routing_key=self.routing_key,
                      message_id=message_id, broker_confirmed=True, payload=document)
        if snapshot.get('simulated'):
            record.update(simulated=True, simulation_headers=properties.headers,
                          simulation_wire_profile=snapshot.get('simulation_wire_profile', 'marked_json'))
        self.outbox_log.write(json.dumps(record, ensure_ascii=False)+'\n')
        self.last_confirmed_ms = int(time.time()*1000)
        self._report_device_error_next = bool(pending and device_error)
        self.confirmed_heartbeat = dict(status=snapshot['status'], error_code=snapshot['error_code'],
                                        confirmed_ms=self.last_confirmed_ms)
        if report:
            self.confirmed_heartbeat.update(fod_id=report['fod_id'], reason_code=report['reason_code'])
        if pending:
            queue.confirm_result(pending['seq'])
            self.last_fod_result = dict(self.confirmed_heartbeat)
        self.connection.process_data_events()
        self.published_count += 1
        self.publish_status(True, "publishing", snapshot)

    def receive(self, channel, method, properties, body):
        ignore_detector_100 = self.vehicle_id == 'FOD-102'
        try:
            # Fanout sends a private copy to our queue. Acknowledging it has no
            # effect on delivery to the detector car's own queue.
            if ignore_detector_100 and method.exchange == 'FOD_CAR_TARGET_CLIENT':
                decoded = None
            else:
                decoded = decode_incoming(body, self.vehicle_id, ignore_detector_100=ignore_detector_100)
            if decoded is None:
                channel.basic_ack(delivery_tag=method.delivery_tag)
                return
            payload = dict(decoded, valid=True)
            self.valid_count += 1
        except (ValueError, TypeError, KeyError, UnicodeError) as exc:
            payload = dict(valid=False, error=str(exc), executed=False,
                           task_handling='消息不符合 FOD / 启停格式，已保存原文，未执行')
            self.rejected_count += 1
        record = dict(system_ns=time.time_ns(), ros_ns=rospy.Time.now().to_nsec(),
                      exchange=method.exchange, routing_key=method.routing_key,
                      message_id=properties.message_id, redelivered=method.redelivered,
                      published_at=getattr(properties, 'timestamp', None),
                      amqp_headers=json.loads(json.dumps(getattr(properties, 'headers', None) or {}, default=str)),
                      raw_base64=base64.b64encode(body).decode('ascii'), **payload)
        self.received_count += 1
        if record.get('valid') and (getattr(self, 'task_runner', None) is not None
                                   or getattr(self, 'remote_inbox', None) is not None):
            # Preserve the full request before the worker can issue a goal.
            with (self.log_directory/'received_raw.jsonl').open('a') as raw_stream:
                raw_stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False)+'\n')
                raw_stream.flush()
                os.fsync(raw_stream.fileno())
            try:
                handler = getattr(self, 'remote_inbox', None) or self.task_runner
                record['task_handling'] = handler.submit(record)
            except ValueError as error:
                record['task_handling'] = str(error)
        elif record.get('valid'):
            record['task_handling'] = '通信模拟：已接收，不执行车辆动作' if getattr(self.state, 'simulated', False) else '只接收模式：已保存消息'
        # Acknowledge only this private copy after preserving the original body.
        text = json.dumps(record, ensure_ascii=False, allow_nan=False)
        self.inbox_log.write(text+'\n')
        self.inbox_log.flush()
        self.inbox_pub.publish(String(data=text))
        channel.basic_ack(delivery_tag=method.delivery_tag)
        self.last_received = {k:record.get(k) for k in ('system_ns','exchange','kind','valid','message_id','mission_id','addressed_to_this_vehicle','task_handling')}
        self.publish_status(True, record.get('task_handling', 'remote packet saved'))

    def stop_task_worker(self):
        if self.task_runner is not None:
            self.task_runner.cancel('平台通信节点结束')
            self.task_runner.shutdown.set()
            if self.task_thread is not threading.current_thread():
                self.task_thread.join(timeout=12)

    def run(self):
        next_publish = 0.0
        while not rospy.is_shutdown():
            if self.connection is None or not self.connection.is_open:
                try:
                    self.connect()
                except Exception as error:
                    self.disconnect()
                    message = "RabbitMQ connection failed: {}".format(error)
                    rospy.logwarn_throttle(10.0, message)
                    self.publish_status(False, message)
                    rospy.sleep(max(0.1, self.retry_delay))
                    continue

            if self.heartbeat_event.is_set():
                self.heartbeat_event.clear()
                next_publish = 0.
            remaining = next_publish-time.monotonic()
            if remaining > 0:
                try:
                    self.connection.process_data_events(time_limit=min(.25, remaining))
                except Exception as error:
                    self.publish_status(False, 'RabbitMQ receive failed: '+str(error))
                    self.disconnect()
                continue

            snapshot = self.state.snapshot()
            if snapshot is None:
                rospy.logwarn_throttle(10.0, "cloud pose reporter is waiting for /gps/fix")
                self.publish_status(True, "connected; waiting for a finite GPS position")
            else:
                try:
                    self.publish_once(snapshot)
                except Exception as error:
                    message = "RabbitMQ publish failed: {}".format(error)
                    rospy.logwarn(message)
                    self.publish_status(False, message, snapshot)
                    self.disconnect()
            # Receiving a busy burst must not accelerate the heartbeat rate.
            next_publish = time.monotonic()+1.0/self.publish_rate
        self.disconnect()
        self.inbox_log.close()
        self.outbox_log.close()


def main():
    rospy.init_node("fod_platform_link")
    try:
        CloudPoseReporter().run()
    except (TypeError, ValueError) as error:
        rospy.logfatal("Invalid FOD cloud pose reporter configuration: %s", error)
        raise


if __name__ == "__main__":
    main()
