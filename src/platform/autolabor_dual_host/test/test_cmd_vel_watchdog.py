#!/usr/bin/env python3

import os
import sys
import threading
import unittest
from unittest import mock

from geometry_msgs.msg import Twist


SCRIPT_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "scripts")
sys.path.insert(0, SCRIPT_DIR)

from cmd_vel_watchdog import CommandWatchdog, evaluate_twist_values  # noqa: E402


class CommandValidationTest(unittest.TestCase):
    def test_accepts_bounded_planar_command(self):
        accepted, reason = evaluate_twist_values(
            (0.3, 0.0, 0.0, 0.0, 0.0, -0.6), 0.3, 0.6
        )
        self.assertTrue(accepted, reason)

    def test_rejects_nonfinite_command(self):
        accepted, _reason = evaluate_twist_values(
            (float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0), 0.3, 0.6
        )
        self.assertFalse(accepted)

    def test_rejects_speed_above_cap_instead_of_clamping(self):
        accepted, reason = evaluate_twist_values(
            (0.301, 0.0, 0.0, 0.0, 0.0, 0.0), 0.3, 0.6
        )
        self.assertFalse(accepted)
        self.assertIn("linear speed", reason)

    def test_rejects_nonplanar_component(self):
        accepted, reason = evaluate_twist_values(
            (0.1, 0.01, 0.0, 0.0, 0.0, 0.0), 0.3, 0.6
        )
        self.assertFalse(accepted)
        self.assertIn("unsupported", reason)

    def test_accepts_chassis_hard_limit_and_rejects_above_it(self):
        accepted, reason = evaluate_twist_values(
            (1.7, 0.0, 0.0, 0.0, 0.0, 0.0), 1.7, 0.6
        )
        self.assertTrue(accepted, reason)
        accepted, reason = evaluate_twist_values(
            (1.701, 0.0, 0.0, 0.0, 0.0, 0.0), 1.7, 0.6
        )
        self.assertFalse(accepted)
        self.assertIn("linear speed", reason)


class CommandLeaseTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        clock = mock.patch("cmd_vel_watchdog.time.monotonic", lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        watchdog = CommandWatchdog.__new__(CommandWatchdog)
        watchdog.lock = threading.RLock()
        watchdog.latest_receipt = None
        watchdog.motion_enabled = True
        watchdog.max_linear_speed = 1.7
        watchdog.max_angular_speed = 0.6
        watchdog.command_timeout_sec = 0.25
        watchdog.shutdown_zero_sec = 0.25
        watchdog.graph_check_rate_hz = 5.0
        watchdog.last_graph_check = self.now
        watchdog.graph_error = ""
        watchdog._inspect_graph = mock.Mock(return_value="")
        watchdog._publish_status = mock.Mock()
        watchdog.output_pub = mock.Mock()
        self.watchdog = watchdog
        self.forward = Twist()
        self.forward.linear.x = 0.35

    def test_expired_command_stops_without_waiting_for_master(self):
        self.watchdog._command_callback(self.forward)
        self.now += 0.31
        self.watchdog._inspect_graph.side_effect = AssertionError("blocking master RPC on output timer")
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(Twist())
        self.assertEqual(self.watchdog.output_reason, "input command lease expired")

    def test_fresh_input_cannot_extend_an_overdue_graph_check(self):
        self.now += 0.5
        self.watchdog._command_callback(self.forward)
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(Twist())
        self.assertFalse(self.watchdog.output_active)
        self.assertEqual(self.watchdog.output_reason, "ROS graph check overdue")
        self.watchdog._refresh_graph()
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_with(self.forward)
        self.assertTrue(self.watchdog.output_active)

    def test_late_graph_reply_does_not_renew_authorization(self):
        def stalled_check():
            self.now += 0.6
            self.watchdog._command_callback(self.forward)
            return ""

        self.watchdog._inspect_graph.side_effect = stalled_check
        self.watchdog._refresh_graph()
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(Twist())
        self.assertEqual(self.watchdog.output_reason, "ROS graph check overdue")

    def test_ownership_error_blocks_fresh_input_immediately(self):
        self.watchdog._command_callback(self.forward)
        self.watchdog._inspect_graph.return_value = "conflicting publishers"
        self.watchdog._refresh_graph()
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(Twist())
        self.assertEqual(self.watchdog.output_reason, "conflicting publishers")

    def test_command_expires_during_successful_graph_check(self):
        def slow_check():
            self.now += 0.30
            return ""

        self.watchdog._command_callback(self.forward)
        self.now += 0.01
        self.watchdog._inspect_graph.side_effect = slow_check
        self.watchdog._refresh_graph()
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(Twist())
        self.assertFalse(self.watchdog.output_active)
        self.assertEqual(self.watchdog.output_reason, "input command lease expired")

    def test_waiting_for_lock_does_not_renew_command(self):
        def delayed_lock():
            self.now += 0.30

        with mock.patch.object(self.watchdog, "lock", new_callable=mock.MagicMock) as lock:
            lock.__enter__.side_effect = delayed_lock
            self.watchdog._command_callback(self.forward)
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(Twist())
        self.assertFalse(self.watchdog.output_active)

    def test_new_stop_takes_precedence_over_delayed_callback(self):
        def validate(values, *limits):
            if values[0] > 0.0:
                self.now += 0.01
                self.watchdog._command_callback(Twist())
            return evaluate_twist_values(values, *limits)

        with mock.patch("cmd_vel_watchdog.evaluate_twist_values", side_effect=validate):
            self.watchdog._command_callback(self.forward)
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(Twist())

    def test_fresh_command_available_after_graph_check(self):
        self.watchdog._command_callback(self.forward)
        self.now += 0.10
        self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_once_with(self.forward)
        self.assertTrue(self.watchdog.output_active)

    def test_shutdown_during_graph_check_keeps_output_stopped(self):
        def advance_clock(duration):
            self.now += duration

        def shutdown_during_check():
            self.watchdog._shutdown()
            self.watchdog._command_callback(self.forward)
            return ""

        self.watchdog._inspect_graph.side_effect = shutdown_during_check
        with mock.patch("cmd_vel_watchdog.time.sleep", side_effect=advance_clock):
            self.watchdog._refresh_graph()
            self.watchdog._tick()
        self.watchdog.output_pub.publish.assert_called_with(Twist())
        self.assertFalse(self.watchdog.output_active)


if __name__ == "__main__":
    unittest.main()
