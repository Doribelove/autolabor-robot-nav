# -*- coding: utf-8 -*-
"""Deterministic offline backend used by MCP and agent tests."""

import json
import threading
import time
import uuid

from sweeper_mcp.tools import ToolResult


class MockBackend:
    name = "mock"

    def __init__(self, delay=0.05, fail_tool=""):
        self.delay = delay
        self.fail_tool = fail_tool
        self.calls = []
        self.nav = {"state": "idle", "goal_id": ""}
        self.coverage = {"state": "IDLE", "batch_id": "", "ai_owned": False}
        self.visual = {"state": "RELATIVE_NAV_ACTIVE", "ai_owned": False}
        self.relative = {'state':'IDLE','run_id':'','active':False}
        self.sweep_device = {"state": "UNKNOWN", "run_id": "", "active": False,
                             "command_result": {}}
        self._sweep_lock = threading.Lock()
        self._sweep_done = threading.Event()
        self._sweep_done.set()

    @staticmethod
    def _result(value, error=False):
        return ToolResult(json.dumps(value, ensure_ascii=False, sort_keys=True), error)

    def _record(self, name, arguments=None):
        self.calls.append((name, arguments or {}))
        if self.fail_tool == name:
            return ToolResult("mock failure: %s" % name, True)
        return None

    def _finish(self, target, terminal):
        def worker():
            time.sleep(self.delay)
            target["state"] = terminal
        threading.Thread(target=worker, daemon=True).start()

    def get_robot_status(self, capture_map_pose=False):
        if not capture_map_pose:
            self._record("get_robot_status")
        return self._result({"battery_percent": 86, "position": {"x": 0, "y": 0}})

    def prepare_relative_coverage(self,width_m,length_m):
        failed=self._record('prepare_relative_coverage',dict(width_m=width_m,length_m=length_m))
        if failed:return failed
        self.relative=dict(state='PREPARED',run_id=uuid.uuid4().hex,active=False,origin=[0.,0.,0.])
        return self._result(self.relative)

    def start_relative_coverage(self,width_m,length_m):
        failed=self._record('start_relative_coverage',dict(width_m=width_m,length_m=length_m))
        if failed:return failed
        self.relative=dict(state='COVERED',run_id=self.relative['run_id'] if self.relative['state']=='PREPARED' else uuid.uuid4().hex,active=False)
        return self._result(self.relative)

    def return_to_coverage_start(self):
        failed=self._record('return_to_coverage_start')
        if failed:return failed
        if self.relative['state']!='COVERED':return self._result({'error':'not covered'},True)
        self.relative['state']='COMPLETE';return self._result(self.relative)

    def get_relative_coverage_status(self):
        return self._result(self.relative)

    def cancel_relative_coverage(self):
        self.relative.update(state='CANCELED',active=False);return self._result(self.relative)

    def get_navigation_status(self):
        return self._result(self.nav)

    def _queue_sweep_device(self, on, duration_s=3):
        with self._sweep_lock:
            previous = self._sweep_done
            done = threading.Event()
            self._sweep_done = done
            operation = {"run_id": uuid.uuid4().hex,
                         "state": "STARTING" if on else "STOPPING",
                         "active": True, "command_result": {}}
            self.sweep_device = operation
            initial = self._result(operation)

        def worker():
            previous.wait()
            time.sleep(self.delay)
            with self._sweep_lock:
                command = {"motor_confirmed": True, "state": int(on),
                           "position_confirmed": False,
                           "hydraulic_sent": bool(on), "acknowledged": bool(on),
                           "duration_s": duration_s if on else 0}
                operation.update(state="ON" if on else "OFF", active=False,
                                 command_result=command)
            done.set()
        threading.Thread(target=worker, daemon=True).start()
        return initial

    def start_sweep_device(self, extend_seconds=3):
        failed = self._record("start_sweep_device",{'extend_seconds':extend_seconds} if extend_seconds!=3 else {})
        return failed if failed else self._queue_sweep_device(True,extend_seconds)

    def retract_sweep_device(self,duration_s):
        failed=self._record('retract_sweep_device',{'duration_s':duration_s})
        if failed:return failed
        self.sweep_device=dict(state='ROD_DONE',run_id=uuid.uuid4().hex,active=False,
            command_result=dict(duration_s=duration_s,action='retract',hydraulic_sent=True,acknowledged=True,
                motor_command_sent=False,position_confirmed=False))
        return self._result(self.sweep_device)

    def stop_sweep_device(self):
        failed = self._record("stop_sweep_device")
        return failed if failed else self._queue_sweep_device(False)

    def get_sweep_device_status(self):
        with self._sweep_lock:
            return self._result(self.sweep_device)

    def list_saved_coverage_regions(self):
        return self._result({
            "map_digest": "mock-map",
            "regions": [{"id": "region-a", "name": "A区"},
                        {"id": "region-b", "name": "B区"}],
        })

    def get_coverage_status(self):
        return self._result(self.coverage)

    def get_visual_servo_status(self):
        return self._result(self.visual)

    def navigate_relative(self, forward_m, left_m, delta_yaw_deg=None):
        failed = self._record("navigate_relative", locals())
        if failed:
            return failed
        self.nav = {"state": "active", "goal_id": "mock-relative"}
        self._finish(self.nav, "succeeded")
        return self._result(self.nav)

    def navigate_map_pose(self, x_m, y_m, yaw_deg=None, expected_map_digest=""):
        failed = self._record("navigate_map_pose", locals())
        if failed:
            return failed
        self.nav = {"state": "active", "goal_id": "mock-map-goal"}
        self._finish(self.nav, "succeeded")
        return self._result(self.nav)

    def cancel_navigation(self):
        self.nav["state"] = "preempted"
        return self._result({"canceled": True, "goal_id": self.nav["goal_id"]})

    def start_spot_cleaning(self):
        failed = self._record("start_spot_cleaning")
        if failed:
            return failed
        session_id = uuid.uuid4().hex
        self.visual = {"state": "FOD_ACTIVE", "ai_owned": True,
                       "ai_completion_protocol": 1, "visual_session_id": session_id,
                       "visual_result": "RUNNING", "visual_active": True, "visual_state": "ACQUIRE",
                       "completion_baseline": 0, "completion": {}}
        def finish():
            time.sleep(self.delay)
            if self.visual.get("visual_session_id") == session_id and self.visual.get("visual_result") == "RUNNING":
                self.visual.update(state="RELATIVE_NAV_ACTIVE", visual_result="COMPLETE", visual_active=False, visual_state="DISABLED",
                                   completion=dict(session_id=session_id, sequence=1, stopped=True, result="COMPLETE"))
        threading.Thread(target=finish, daemon=True).start()
        return self._result(self.visual)

    def stop_spot_cleaning(self):
        self.visual.update(state="RELATIVE_NAV_ACTIVE", ai_owned=False,
                           visual_result="CANCELLED", visual_active=False, visual_state="DISABLED")
        return self._result(self.visual)

    def start_coverage_cleaning(self, regions, operation_width_m=None,
                                overlap_percent=None, max_speed_mps=None,
                                allow_reverse_transit=None,
                                reverse_speed_mps=None,
                                max_angular_speed_rps=None,
                                linear_accel_mps2=None,
                                angular_accel_rps2=None,
                                direction_change_penalty_sec=None,
                                segment_handoff_penalty_sec=None,
                                transit_replan_period_sec=None):
        failed = self._record("start_coverage_cleaning", locals())
        if failed:
            return failed
        self.coverage = {
            "state": "SWEEPING", "batch_active": True,
            "batch_id": "mock-batch", "ai_owned": True,
        }

        def finish():
            time.sleep(self.delay)
            self.coverage.update(state="COMPLETED", batch_active=False)
        threading.Thread(target=finish, daemon=True).start()
        return self._result(self.coverage)

    def pause_coverage(self):
        self.coverage["state"] = "PAUSED"
        return self._result(self.coverage)

    def resume_coverage(self):
        self.coverage["state"] = "SWEEPING"
        return self._result(self.coverage)

    def skip_coverage_region(self):
        return self._result({"skipped": True})

    def cancel_coverage(self):
        self.coverage.update(state="CANCELED", batch_active=False)
        return self._result(self.coverage)
