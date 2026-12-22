#!/usr/bin/env python3

import os
import sys
import unittest
from types import SimpleNamespace


SCRIPT_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "scripts")
sys.path.insert(0, SCRIPT_DIR)

from cmd_vel_watchdog import evaluate_twist_values, CommandWatchdog  # noqa: E402


class CommandValidationTest(unittest.TestCase):
    def test_high_speed_profile_initializes_without_starting_ros(self):
        values = SimpleNamespace(input_topic='/input', output_topic='/output',
            expected_input_publisher='/publisher', expected_output_subscriber='/driver',
            command_timeout_sec=.25, publish_rate_hz=50., graph_check_rate_hz=5.,
            status_rate_hz=2., max_linear_speed=1.7, max_angular_speed=1.4,
            shutdown_zero_sec=.5)
        CommandWatchdog._validate_parameters(values)
        values.max_angular_speed = 1.501
        with self.assertRaises(ValueError):
            CommandWatchdog._validate_parameters(values)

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

    def test_igo_full_steering_and_reverse_use_selected_caps(self):
        for velocity in (1.6, -0.8):
            accepted, reason = evaluate_twist_values(
                (velocity, 0., 0., 0., 0., velocity / 1.23), 1.7, 1.4)
            self.assertTrue(accepted, reason)
        accepted, reason = evaluate_twist_values((1.6, 0., 0., 0., 0., 1.401), 1.7, 1.4)
        self.assertFalse(accepted)
        self.assertIn('angular speed', reason)
        # The original TEB profile still rejects requests outside its own cap.
        self.assertFalse(evaluate_twist_values((.8, 0., 0., 0., 0., .7), 1.7, .6)[0])


if __name__ == "__main__":
    unittest.main()
