#!/usr/bin/env python3
"""Physical-device plan, queue and cancellation tests using in-process mocks."""
import json
import os
import sys
import threading
import time

THIS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, THIS)
sys.path.insert(0, os.path.join(THIS, "..", "src"))

from test_agent_planning import FakeLLM, LocalMCP, _step
from sweeper_mcp.agent import AgentError, AgentRunner
from sweeper_mcp.mock_backend import MockBackend
from sweeper_mcp.tools import build_registry


START = _step("start_sweep_device", {})
STOP = _step("stop_sweep_device", {})
NAV = _step("navigate_relative", {"forward_m": 2, "left_m": 0})
COVER = _step("start_relative_coverage", {"width_m": 3, "length_m": 10})
RETURN = _step("return_to_coverage_start", {})


def runner(steps, backend=None, **kwargs):
    return AgentRunner(llm=FakeLLM({"steps": steps}), mcp=LocalMCP(backend),
                       local=True, poll_interval=.002,
                       sweep_device_wait_timeout=.3, sweep_device_cleanup_timeout=.3,
                       **kwargs)


def test_supported_device_start_phrases_preserve_raw_receipt():
    for text in ("启动清扫装置", "开启清扫装置", "转动清扫盘并拉杆伸出3秒",
                 "清扫盘转动，拉杆伸出三秒", "拉杆伸出3s并转动清扫盘"):
        agent = runner([START])
        result = agent.run(text, execute=True)
        assert result["state"] == "SUCCEEDED", (text, result)
        receipt = json.loads(result["results"][0]["detail"])
        assert receipt["state"] == "ON"
        assert receipt["command_result"] == agent.mcp.backend.sweep_device["command_result"]
        assert receipt["command_result"]["position_confirmed"] is False
        assert receipt["command_result"]["duration_s"] == 3
        assert [c[0] for c in agent.mcp.backend.calls] == ["start_sweep_device"]


def test_unsupported_or_implicit_device_plan_never_dispatches():
    for text in ("只转动清扫盘", "启动清扫装置但不要伸杆", "启动清扫装置，不用拉杆伸出",
                 "转动清扫盘并拉杆伸出5秒", "转动清扫盘并拉杆伸出半分钟",
                 "清扫盘转动2秒，拉杆伸出3秒",
                 "启动清扫装置，再收杆", "清扫周围垃圾", "前进两米", "不要启动清扫装置"):
        agent = runner([START])
        try:
            agent.run(text, execute=True)
            assert False, text
        except AgentError:
            pass
        assert agent.mcp.backend.calls == [], text


def test_unsupported_action_cannot_be_omitted_from_plan():
    agent = runner([NAV])
    try:
        agent.run("只转动清扫盘，然后前进两米", execute=True)
        assert False
    except AgentError:
        pass
    assert agent.mcp.backend.calls == []


def test_unsupported_action_can_be_clarified_without_partial_execution():
    agent = runner([])
    agent.llm.document = {"steps": [], "needs_clarification": True,
                          "answer": "当前组合启动同时伸杆3秒，不支持只转盘。"}
    result = agent.run("只转动清扫盘，然后前进两米", execute=True)
    assert result["state"] == "NEEDS_CLARIFICATION"
    assert agent.mcp.backend.calls == []


def test_ordinary_visual_cleaning_does_not_start_hardware():
    agent = runner([_step("start_spot_cleaning", {})])
    result = agent.run("清扫周围垃圾", execute=True)
    assert result["state"] == "SUCCEEDED"
    assert [c[0] for c in agent.mcp.backend.calls] == ["start_spot_cleaning"]


def test_device_start_and_stop_steps_cannot_be_reordered_or_omitted():
    for steps in ([STOP, START], [START], [STOP], []):
        agent = runner(steps)
        try:
            agent.run("启动清扫装置，然后关闭清扫装置", execute=True)
            assert False, steps
        except AgentError:
            pass
        assert agent.mcp.backend.calls == []


class ReceiptBeforeNavigation(MockBackend):
    expected_state = "ON"

    def navigate_relative(self, forward_m, left_m, delta_yaw_deg=None):
        assert self.sweep_device["state"] == self.expected_state
        assert self.sweep_device["active"] is False
        return super().navigate_relative(forward_m, left_m, delta_yaw_deg)


def test_navigation_waits_for_completed_device_start():
    backend = ReceiptBeforeNavigation(delay=.03)
    result = runner([START, NAV], backend).run("启动清扫装置，然后前进两米", execute=True)
    assert result["state"] == "SUCCEEDED"
    assert [c[0] for c in backend.calls] == ["start_sweep_device", "navigate_relative"]


def test_device_and_navigation_order_is_grounded_in_user_instruction():
    for text, steps in (("启动清扫装置，然后前进两米", [NAV, START]),
                        ("前进两米，然后启动清扫装置", [START, NAV])):
        agent = runner(steps)
        try:
            agent.run(text, execute=True)
            assert False
        except AgentError:
            pass
        assert agent.mcp.backend.calls == []


class DeviceCoverageSequence(MockBackend):
    def start_relative_coverage(self, width_m, length_m):
        assert self.sweep_device["state"] == "ON"
        return super().start_relative_coverage(width_m, length_m)

    def return_to_coverage_start(self):
        assert self.sweep_device["state"] == "OFF"
        return super().return_to_coverage_start()


def test_four_step_device_coverage_off_and_return_complete_in_order():
    backend = DeviceCoverageSequence(delay=.01)
    result = runner([START, COVER, STOP, RETURN], backend).run(
        "启动清扫装置，清扫前方宽三米长十米，完成后停止清扫装置，再返回起点", execute=True)
    assert result["state"] == "SUCCEEDED", result
    assert [c[0] for c in backend.calls] == ["start_sweep_device", "start_relative_coverage",
                                            "stop_sweep_device", "return_to_coverage_start"]
    assert backend.relative["state"] == "COMPLETE"
    assert backend.sweep_device["command_result"]["state"] == 0


def test_status_query_can_follow_requested_device_stop_before_return():
    agent = runner([START, COVER, STOP, _step("get_sweep_device_status", {}), RETURN])
    result = agent.run("启动清扫装置，清扫前方宽三米长十米，停止清扫装置，查询装置状态，再返回起点", execute=True)
    assert result["state"] == "SUCCEEDED", result


def test_stop_and_return_cannot_be_swapped_in_either_direction():
    for text, steps in (
            ("启动清扫装置，清扫前方宽三米长十米，完成后停止清扫装置，再返回起点", [START, COVER, RETURN, STOP]),
            ("启动清扫装置，清扫前方宽三米长十米，完成后返回起点，再停止清扫装置", [START, COVER, STOP, RETURN])):
        agent = runner(steps)
        try:
            agent.run(text, execute=True)
            assert False
        except AgentError:
            pass
        assert agent.mcp.backend.calls == []


def test_explicit_return_then_stop_remains_supported():
    agent = runner([START, COVER, RETURN, STOP])
    result = agent.run("启动清扫装置，清扫前方宽三米长十米，完成后返回起点，再停止清扫装置", execute=True)
    assert result["state"] == "SUCCEEDED", result
    assert [c[0] for c in agent.mcp.backend.calls] == ["start_sweep_device", "start_relative_coverage",
                                                     "return_to_coverage_start", "stop_sweep_device"]


def test_extra_motion_between_coverage_and_return_is_not_inserted():
    for text, steps in (
            ("启动清扫装置，清扫前方宽三米长十米，前进两米，停止清扫装置，再返回起点",
             [START, COVER, NAV, STOP, RETURN]),
            ("启动清扫装置，清扫前方宽三米长十米，返回起点",
             [START, COVER, STOP, RETURN])):
        agent = runner(steps)
        try:
            agent.run(text, execute=True)
            assert False
        except AgentError:
            pass
        assert agent.mcp.backend.calls == []


def test_explicit_stop_waits_for_queued_start_then_off_without_retraction():
    backend = ReceiptBeforeNavigation(delay=.03)
    backend.expected_state = "OFF"
    first = json.loads(backend.start_sweep_device().text)
    result = runner([STOP, NAV], backend).run("停止清扫装置，然后前进两米", execute=True)
    assert result["state"] == "SUCCEEDED"
    receipt = json.loads(result["results"][0]["detail"])
    assert receipt["run_id"] != first["run_id"]
    assert receipt["command_result"]["state"] == 0
    assert receipt["command_result"]["hydraulic_sent"] is False


class FailingStartup(MockBackend):
    def start_sweep_device(self):
        self._record("start_sweep_device")
        self.sweep_device = {"run_id": "failed-start", "state": "FAILED", "active": False,
                             "command_result": {"motor_confirmed": False, "state": 1,
                                                "hydraulic_sent": True, "acknowledged": False,
                                                "duration_s": 3, "position_confirmed": False},
                             "error": "motor reply unavailable"}
        return self._result(self.sweep_device)


def test_partial_failure_queues_off_and_never_runs_navigation():
    backend = FailingStartup(delay=.002)
    result = runner([START, NAV], backend).run("启动清扫装置，然后前进两米", execute=True)
    assert result["state"] == "FAILED"
    assert [c[0] for c in backend.calls] == ["start_sweep_device", "stop_sweep_device"]
    detail = json.loads(result["results"][0]["detail"])
    assert detail["cleanup_state"] == "OFF"
    assert detail["operation"]["command_result"]["acknowledged"] is False
    assert detail["cleanup_operation"]["command_result"]["state"] == 0


class ChangedIdentity(MockBackend):
    def get_sweep_device_status(self):
        return self._result({"run_id": "someone-elses-operation", "state": "ON", "active": False})


class RejectedWhileStopping(MockBackend):
    def start_sweep_device(self):
        self._record("start_sweep_device")
        return self._result({"request_accepted": False, "run_id": "existing-stop",
                             "action": "stop", "state": "STOPPING", "active": True,
                             "command_result": None, "message": "正在停止清扫装置"}, error=True)

    def get_sweep_device_status(self):
        assert False, "a rejected start must not poll a pre-existing stop operation"


def test_rejected_start_does_not_own_or_cleanup_existing_stop():
    backend = RejectedWhileStopping()
    result = runner([START, NAV], backend).run("启动清扫装置，然后前进两米", execute=True)
    assert result["state"] == "FAILED"
    assert [c[0] for c in backend.calls] == ["start_sweep_device"]
    detail = json.loads(result["results"][0]["detail"])
    assert detail["request_accepted"] is False
    assert detail["run_id"] == "existing-stop"
    assert "cleanup_state" not in detail


def test_foreign_run_id_does_not_complete_or_stop_another_operation():
    backend = ChangedIdentity(delay=.03)
    result = runner([START, NAV], backend).run("启动清扫装置，然后前进两米", execute=True)
    assert result["state"] == "FAILED"
    assert [c[0] for c in backend.calls] == ["start_sweep_device"]


class HeldStartReceipt(MockBackend):
    def __init__(self):
        super().__init__(delay=.035)
        self.submitted = threading.Event()
        self.release_reply = threading.Event()

    def start_sweep_device(self):
        reply = super().start_sweep_device()
        self.submitted.set()
        assert self.release_reply.wait(1.)
        return reply

    def stop_sweep_device(self):
        assert self.release_reply.is_set(), "stop must not overtake start dispatch"
        return super().stop_sweep_device()


def _interrupt_start(revoke):
    backend = HeldStartReceipt()
    authorised = [True]
    agent = runner([START, NAV], backend, authorization_checker=lambda: authorised[0])
    results = []
    thread = threading.Thread(target=lambda: results.append(agent.run(
        "启动清扫装置，然后前进两米", execute=True)))
    thread.start()
    assert backend.submitted.wait(1.)
    if revoke:
        authorised[0] = False
    else:
        agent.cancel()
    backend.release_reply.set()
    thread.join(2.)
    assert not thread.is_alive()
    assert results[0]["state"] == "CANCELLED", results
    detail = json.loads(results[0]["results"][0]["detail"])
    assert detail["cleanup_state"] == "OFF", detail
    assert [c[0] for c in backend.calls] == ["start_sweep_device", "stop_sweep_device"]
    assert backend.sweep_device["command_result"]["hydraulic_sent"] is False


def test_cancel_during_start_awaits_queued_off():
    _interrupt_start(False)


def test_revoke_during_start_awaits_queued_off():
    _interrupt_start(True)


def test_completed_start_is_not_reversed_by_later_idle_cancel():
    agent = runner([START])
    assert agent.run("启动清扫装置", execute=True)["state"] == "SUCCEEDED"
    agent.cancel()
    assert agent.mcp.backend.sweep_device["state"] == "ON"
    assert [c[0] for c in agent.mcp.backend.calls] == ["start_sweep_device"]


def test_status_read_only_and_mutation_use_existing_authorization():
    backend = MockBackend()
    registry = build_registry(backend, control_token="existing-capability")
    assert not registry.get("get_sweep_device_status").run({}).is_error
    for name in ("start_sweep_device", "stop_sweep_device"):
        assert registry.get(name).run({}, authorised=False).is_error
        assert registry.get(name).run({"duration_s": 5}, authorised=True).is_error
    assert backend.calls == []
    agent = runner([START], backend)
    assert agent.run("启动清扫装置", execute=False)["state"] == "PREVIEW"
    assert backend.calls == []
    agent = runner([START], backend, authorization_checker=lambda: False)
    assert agent.run("启动清扫装置", execute=True)["state"] == "CANCELLED"
    assert backend.calls == []


class StopSubmitted(MockBackend):
    def __init__(self):
        super().__init__(delay=.04)
        self.submitted = threading.Event()

    def stop_sweep_device(self):
        reply = super().stop_sweep_device()
        self.submitted.set()
        return reply


def test_cancel_while_stopping_still_waits_for_original_off():
    backend = StopSubmitted()
    agent = runner([STOP, NAV], backend)
    results = []
    thread = threading.Thread(target=lambda: results.append(agent.run(
        "关闭清扫装置，然后前进两米", execute=True)))
    thread.start()
    assert backend.submitted.wait(1.)
    agent.cancel()
    thread.join(1.)
    assert not thread.is_alive()
    assert results[0]["state"] == "CANCELLED"
    assert results[0]["results"][0]["ok"] is True
    assert json.loads(results[0]["results"][0]["detail"])["state"] == "OFF"
    assert [c[0] for c in backend.calls] == ["stop_sweep_device"]


class HangingOff(FailingStartup):
    def stop_sweep_device(self):
        self._record("stop_sweep_device")
        self.sweep_device = {"run_id": "off-hangs", "state": "STOPPING", "active": True}
        return self._result(self.sweep_device)


def test_cleanup_timeout_is_reported_and_navigation_remains_unexecuted():
    backend = HangingOff()
    agent = runner([START, NAV], backend)
    agent.sweep_device_cleanup_timeout = .02
    before = time.monotonic()
    result = agent.run("启动清扫装置，然后前进两米", execute=True)
    assert time.monotonic() - before < 1.
    assert result["state"] == "FAILED"
    detail = json.loads(result["results"][0]["detail"])
    assert detail["cleanup_state"] == "OFF_UNCONFIRMED"
    assert "超时" in detail["cleanup_error"]
    assert [c[0] for c in backend.calls] == ["start_sweep_device", "stop_sweep_device"]


if __name__ == "__main__":
    tests = [value for name, value in sorted(globals().items()) if name.startswith("test_")]
    for test in tests:
        test()
        print("PASS", test.__name__)
    print("%d sweep-device agent tests passed" % len(tests))
