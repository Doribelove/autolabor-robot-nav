#!/usr/bin/env python3

import importlib.util
import json
import math
import pathlib
from types import SimpleNamespace
import unittest
from unittest import mock


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "scripts"
    / "gps_localization_node.py"
)
SPEC = importlib.util.spec_from_file_location("gps_localization_node", MODULE_PATH)
GPS_LOCALIZATION = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GPS_LOCALIZATION)


class MotionSampleFreshnessTest(unittest.TestCase):
    def test_sample_expires_at_configured_timeout(self):
        self.assertTrue(GPS_LOCALIZATION.motion_sample_is_fresh(10.0, 9.1, 1.0))
        self.assertFalse(GPS_LOCALIZATION.motion_sample_is_fresh(10.0, 8.9, 1.0))

    def test_future_or_missing_sample_is_not_fresh(self):
        self.assertFalse(GPS_LOCALIZATION.motion_sample_is_fresh(10.0, 10.1, 1.0))
        self.assertFalse(GPS_LOCALIZATION.motion_sample_is_fresh(10.0, None, 1.0))


class HeadingPolicyTest(unittest.TestCase):
    @staticmethod
    def valid_heading():
        return {
            "solution_status": "SOL_COMPUTED",
            "position_type": "NARROW_INT",
            "heading_deg": 90.0,
        }

    def evaluate(self, heading, now_sec=10.0, sample_sec=9.8):
        return GPS_LOCALIZATION.evaluate_dual_antenna_heading(
            heading,
            now_sec,
            sample_sec,
            0.5,
            "SOL_COMPUTED",
            {"NARROW_INT"},
        )

    def test_strict_sources_block_missing_heading(self):
        yaw, state = self.evaluate(None, sample_sec=None)

        self.assertIsNone(yaw)
        self.assertEqual(state, "missing")
        for source in ("dual_antenna", "uniheading", "heading"):
            self.assertFalse(
                GPS_LOCALIZATION.navigation_heading_is_ready(source, yaw)
            )

    def test_stale_heading_is_rejected(self):
        yaw, state = self.evaluate(self.valid_heading(), sample_sec=9.0)

        self.assertIsNone(yaw)
        self.assertEqual(state, "stale")
        self.assertFalse(
            GPS_LOCALIZATION.navigation_heading_is_ready("dual_antenna", yaw)
        )

    def test_fresh_valid_heading_opens_strict_source(self):
        yaw, state = self.evaluate(self.valid_heading())

        self.assertEqual(state, "ok")
        self.assertAlmostEqual(yaw, 0.0)
        self.assertTrue(
            GPS_LOCALIZATION.navigation_heading_is_ready("dual_antenna", yaw)
        )

    def test_invalid_heading_quality_is_rejected(self):
        heading = self.valid_heading()
        heading["position_type"] = "SINGLE"

        yaw, state = self.evaluate(heading)

        self.assertIsNone(yaw)
        self.assertEqual(state, "invalid")

    def test_auto_and_gps_course_keep_fallback(self):
        for source in ("auto", "gps_course"):
            self.assertTrue(
                GPS_LOCALIZATION.navigation_heading_is_ready(source, None)
            )

    def test_unknown_heading_source_is_rejected(self):
        with self.assertRaises(ValueError):
            GPS_LOCALIZATION.validate_heading_source("unknown")

    def test_navigation_uses_guarded_yaw_while_raw_heading_stays_fresh(self):
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode
        )
        node.latest_heading = self.valid_heading()
        node.latest_heading["heading_deg"] = 92.4
        node.latest_heading_stamp = GPS_LOCALIZATION.rospy.Time.from_sec(10.0)
        node.latest_navigation_heading_yaw = 0.0
        node.heading_timeout = 0.5
        node.heading_required_solution_status = "SOL_COMPUTED"
        node.heading_required_position_types = {"NARROW_INT"}
        node.heading_source = "dual_antenna"
        node.heading_continuation = GPS_LOCALIZATION.HeadingContinuation()

        yaw = node.latest_heading_yaw(
            GPS_LOCALIZATION.rospy.Time.from_sec(10.1)
        )

        self.assertAlmostEqual(yaw, 0.0)


class WheelOdomTimestampTest(unittest.TestCase):
    def test_callback_preserves_chassis_measurement_timestamp(self):
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode
        )
        source_stamp = GPS_LOCALIZATION.rospy.Time.from_sec(12.5)
        node.heading_continuation = GPS_LOCALIZATION.HeadingContinuation()
        message = GPS_LOCALIZATION.Odometry()
        message.header.stamp = source_stamp

        node.wheel_odom_cb(message)

        self.assertEqual(node.latest_wheel_odom_stamp, source_stamp)


class HeadingContinuationTest(unittest.TestCase):
    def anchored(self, yaw=0.0, rate=0.2):
        bridge = GPS_LOCALIZATION.HeadingContinuation(3.0, 0.5)
        bridge.observe_wheel(10.0, rate)
        bridge.observe_heading(10.0, yaw)
        return bridge

    def test_startup_still_requires_fixed_heading(self):
        bridge = GPS_LOCALIZATION.HeadingContinuation()
        bridge.observe_wheel(10.0, 0.2)
        self.assertIsNone(bridge.predict(10.1))

    def test_turning_during_dropout_integrates_until_anchor_deadline(self):
        for rate in (-0.2, 0.2):
            bridge = self.anchored(rate=rate)
            for tick in range(1, 32):
                stamp = 10.0 + tick * 0.1
                bridge.observe_wheel(stamp, rate)
                if tick <= 30:
                    self.assertAlmostEqual(bridge.predict(stamp), rate * tick * 0.1)
                else:
                    self.assertIsNone(bridge.predict(stamp))

    def test_pose_and_tf_queries_do_not_double_integrate(self):
        bridge = self.anchored()
        bridge.observe_wheel(10.2, 0.2)
        self.assertAlmostEqual(bridge.predict(10.3), 0.06)
        self.assertAlmostEqual(bridge.predict(10.3), 0.06)
        bridge.observe_wheel(10.4, 0.2)
        self.assertAlmostEqual(bridge.predict(10.4), 0.08)

    def test_stale_wheel_data_and_missing_interval_cannot_resume_prediction(self):
        bridge = self.anchored()
        self.assertIsNone(bridge.predict(10.51))
        bridge.observe_wheel(10.6, 0.2)
        bridge.observe_wheel(10.7, 0.2)
        self.assertIsNone(bridge.predict(10.7))
        bridge.observe_heading(10.7, 0.15)
        self.assertAlmostEqual(bridge.predict(10.8), 0.17)

    def test_repeated_wheel_stamp_does_not_renew_freshness(self):
        bridge = self.anchored()
        for _ in range(10):
            bridge.observe_wheel(10.0, 0.2)
        self.assertIsNone(bridge.predict(10.6))

    def test_invalid_or_backward_wheel_sample_breaks_continuity(self):
        for stamp, rate in ((10.2, float("nan")), (9.9, 0.2)):
            bridge = self.anchored()
            bridge.observe_wheel(stamp, rate)
            bridge.observe_wheel(10.3, 0.2)
            self.assertIsNone(bridge.predict(10.3))

    def test_invalid_wheel_data_cannot_reanchor_using_old_wheel_sample(self):
        bridge = self.anchored()
        bridge.observe_wheel(10.2, float("nan"))
        bridge.observe_heading(10.2, 0.04)
        self.assertIsNone(bridge.predict(10.3))

    def test_angle_wrap_and_new_fixed_heading(self):
        bridge = self.anchored(yaw=math.pi - 0.02)
        bridge.observe_wheel(10.2, 0.2)
        self.assertAlmostEqual(bridge.predict(10.2), -math.pi + 0.02)
        bridge.observe_heading(10.2, -math.pi + 0.01)
        self.assertAlmostEqual(bridge.predict(10.3), -math.pi + 0.03)

    def test_disabled_continuation_returns_no_prediction(self):
        bridge = self.anchored()
        bridge.timeout = 0.0
        self.assertIsNone(bridge.predict(10.1))

    @mock.patch.object(GPS_LOCALIZATION.rospy, "logwarn_throttle")
    def test_node_keeps_fixed_anchor_age_when_float_heading_arrives(self, _log):
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode)
        node.heading_source = "dual_antenna"
        node.heading_required_solution_status = "SOL_COMPUTED"
        node.heading_required_position_types = {"NARROW_INT"}
        node.heading_timeout = 1.0
        node.heading_continuation_timeout = 3.0
        node.heading_continuation = self.anchored()
        node.latest_heading = HeadingPolicyTest.valid_heading()
        node.latest_heading_stamp = GPS_LOCALIZATION.rospy.Time.from_sec(10.0)
        node.latest_navigation_heading_yaw = 0.0
        floating = dict(node.latest_heading, position_type="NARROW_FLOAT",
                        baseline_length_m=1.064)
        for tick in range(1, 32):
            stamp = GPS_LOCALIZATION.rospy.Time.from_sec(10.0 + tick * 0.1)
            node.heading_continuation.observe_wheel(stamp.to_sec(), 0.2)
            node.handle_heading(floating, stamp)
            yaw = node.latest_heading_yaw(stamp)
            if tick <= 30:
                self.assertAlmostEqual(yaw, 0.02 * tick)
            else:
                self.assertIsNone(yaw)
        self.assertEqual(node.latest_heading_stamp.to_sec(), 10.0)

    @mock.patch.object(GPS_LOCALIZATION.rospy, "logwarn_throttle")
    def test_losing_wheel_feedback_does_not_rewind_a_recent_heading(self, _log):
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode)
        node.heading_source = "dual_antenna"
        node.heading_required_solution_status = "SOL_COMPUTED"
        node.heading_required_position_types = {"NARROW_INT"}
        node.heading_timeout = 1.0
        node.heading_continuation_timeout = 3.0
        node.heading_continuation = self.anchored()
        node.latest_heading = HeadingPolicyTest.valid_heading()
        node.latest_heading_stamp = GPS_LOCALIZATION.rospy.Time.from_sec(10.0)
        node.latest_navigation_heading_yaw = 0.0
        stamp = GPS_LOCALIZATION.rospy.Time.from_sec
        self.assertAlmostEqual(node.latest_heading_yaw(stamp(10.4)), 0.08)
        self.assertAlmostEqual(node.latest_heading_yaw(stamp(10.7)), 0.08)
        self.assertIsNone(node.latest_heading_yaw(stamp(11.1)))


class ParameterValidationTest(unittest.TestCase):
    def test_finite_range_and_strict_minimum(self):
        self.assertEqual(
            GPS_LOCALIZATION.validate_float_parameter(
                "alpha", 1.0, minimum=0.0, maximum=1.0
            ),
            1.0,
        )
        with self.assertRaises(ValueError):
            GPS_LOCALIZATION.validate_float_parameter("timeout", float("nan"))
        with self.assertRaises(ValueError):
            GPS_LOCALIZATION.validate_float_parameter(
                "min_dt", 0.0, minimum=0.0, minimum_inclusive=False
            )
        with self.assertRaises(ValueError):
            GPS_LOCALIZATION.validate_float_parameter(
                "direction_threshold", 1.1, minimum=0.0, maximum=1.0
            )

    def test_boolean_and_integer_parameters_are_strict(self):
        self.assertTrue(GPS_LOCALIZATION.validate_bool_parameter("enabled", "true"))
        self.assertFalse(GPS_LOCALIZATION.validate_bool_parameter("enabled", False))
        self.assertEqual(
            GPS_LOCALIZATION.validate_int_parameter("samples", 3, minimum=1),
            3,
        )
        with self.assertRaises(ValueError):
            GPS_LOCALIZATION.validate_bool_parameter("enabled", "yes")
        with self.assertRaises(ValueError):
            GPS_LOCALIZATION.validate_int_parameter("samples", 1.5, minimum=1)


class SignedSpeedTest(unittest.TestCase):
    def test_forward_course_keeps_positive_speed(self):
        speed = GPS_LOCALIZATION.signed_speed_from_course(1.2, 0.1, 0.0)
        self.assertAlmostEqual(speed, 1.2)

    def test_reverse_course_makes_speed_negative(self):
        speed = GPS_LOCALIZATION.signed_speed_from_course(0.8, math.pi, 0.0)
        self.assertAlmostEqual(speed, -0.8)

    def test_ambiguous_sideways_course_is_rejected(self):
        speed = GPS_LOCALIZATION.signed_speed_from_course(0.8, math.pi / 2.0, 0.0)
        self.assertIsNone(speed)

    def test_stationary_noise_is_zero(self):
        speed = GPS_LOCALIZATION.signed_speed_from_course(0.03, math.pi, 0.0)
        self.assertEqual(speed, 0.0)


class HeadingRateTest(unittest.TestCase):
    def test_heading_wrap_is_continuous(self):
        rate = GPS_LOCALIZATION.heading_rate_from_samples(
            math.radians(179.0),
            math.radians(-179.0),
            0.1,
            3.0,
        )
        self.assertAlmostEqual(rate, math.radians(20.0), places=6)

    def test_implausible_heading_jump_is_rejected(self):
        rate = GPS_LOCALIZATION.heading_rate_from_samples(0.0, 1.0, 0.1, 3.0)
        self.assertIsNone(rate)


class HeadingJumpGuardTest(unittest.TestCase):
    @staticmethod
    def make_guard(enabled=True, recovery_samples=3):
        return GPS_LOCALIZATION.HeadingJumpGuard(
            enabled=enabled,
            jump_threshold_rad=math.radians(1.5),
            recovery_tolerance_rad=math.radians(0.8),
            recovery_samples=recovery_samples,
            max_prediction_dt=1.0,
        )

    def test_straight_line_heading_jump_is_held_without_losing_output(self):
        guard = self.make_guard()
        guard.update(0.0, 1.0, 0.0)

        yaw, state, innovation = guard.update(math.radians(2.4), 1.1, 0.0)

        self.assertEqual(state, "rejected")
        self.assertAlmostEqual(yaw, 0.0)
        self.assertAlmostEqual(math.degrees(innovation), 2.4)
        self.assertTrue(guard.holding)

    def test_live_heading_resumes_only_after_consecutive_stable_samples(self):
        guard = self.make_guard(recovery_samples=3)
        guard.update(0.0, 1.0, 0.0)
        guard.update(math.radians(2.4), 1.1, 0.0)

        for index, heading_deg in enumerate((0.2, 0.1), start=1):
            yaw, state, _ = guard.update(
                math.radians(heading_deg), 1.1 + 0.1 * index, 0.0
            )
            self.assertEqual(state, "holding")
            self.assertAlmostEqual(yaw, 0.0)

        yaw, state, _ = guard.update(math.radians(0.15), 1.4, 0.0)

        self.assertEqual(state, "recovered")
        self.assertAlmostEqual(yaw, math.radians(0.15))
        self.assertFalse(guard.holding)

    def test_real_turn_matching_chassis_yaw_rate_is_not_rejected(self):
        guard = self.make_guard()
        guard.update(0.0, 1.0, math.radians(20.0))

        yaw, state, innovation = guard.update(
            math.radians(2.0), 1.1, math.radians(20.0)
        )

        self.assertEqual(state, "accepted")
        self.assertAlmostEqual(yaw, math.radians(2.0))
        self.assertAlmostEqual(innovation, 0.0)

    def test_held_heading_follows_chassis_turn_until_gnss_recovers(self):
        guard = self.make_guard()
        guard.update(0.0, 1.0, 0.0)
        guard.update(math.radians(2.4), 1.1, 0.0)

        yaw, state, _ = guard.update(
            math.radians(5.0), 1.2, math.radians(10.0)
        )

        self.assertEqual(state, "holding")
        self.assertAlmostEqual(yaw, math.radians(1.0))

    def test_missing_wheel_feedback_fails_open_before_a_rejection(self):
        guard = self.make_guard()
        guard.update(0.0, 1.0, None)

        yaw, state, _ = guard.update(math.radians(3.0), 1.1, None)

        self.assertEqual(state, "unmonitored")
        self.assertAlmostEqual(yaw, math.radians(3.0))
        self.assertFalse(guard.holding)

    def test_disabled_guard_preserves_live_heading(self):
        guard = self.make_guard(enabled=False)
        guard.update(0.0, 1.0, 0.0)

        yaw, state, _ = guard.update(math.radians(3.0), 1.1, 0.0)

        self.assertEqual(state, "disabled")
        self.assertAlmostEqual(yaw, math.radians(3.0))


class PositionSpeedTest(unittest.TestCase):
    def test_projection_preserves_reverse_sign(self):
        speed = GPS_LOCALIZATION.longitudinal_speed_from_positions(
            1.0, 0.0, 0.8, 0.0, 0.0, 0.1
        )
        self.assertAlmostEqual(speed, -2.0)

    def test_tiny_interval_and_implausible_speed_are_rejected(self):
        self.assertIsNone(
            GPS_LOCALIZATION.longitudinal_speed_from_positions(
                0.0, 0.0, 0.1, 0.0, 0.0, 0.01
            )
        )
        self.assertIsNone(
            GPS_LOCALIZATION.longitudinal_speed_from_positions(
                0.0, 0.0, 1.0, 0.0, 0.0, 0.1, max_abs_speed=3.5
            )
        )


class AntennaOffsetTest(unittest.TestCase):
    @staticmethod
    def make_node():
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode
        )
        node.gps_antenna_offset_x = -0.3
        node.gps_antenna_offset_y = -0.05
        return node

    def test_rear_right_antenna_is_shifted_to_chassis_center(self):
        node = self.make_node()

        base_x, base_y = node.antenna_to_base_position(10.0, 20.0, 0.0)

        self.assertAlmostEqual(base_x, 10.3)
        self.assertAlmostEqual(base_y, 20.05)

    def test_offset_rotates_with_vehicle_yaw(self):
        node = self.make_node()

        base_x, base_y = node.antenna_to_base_position(
            10.0, 20.0, math.pi / 2.0
        )

        self.assertAlmostEqual(base_x, 9.95)
        self.assertAlmostEqual(base_y, 20.3)


class PositionFilterMotionTest(unittest.TestCase):
    @staticmethod
    def make_node():
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode
        )
        node.filtered_x = 0.0
        node.filtered_y = 0.0
        node.max_fix_jump = 5.0
        node.stationary_speed_threshold = 0.05
        node.stationary_hold_radius = 0.8
        node.stationary_filter_alpha = 0.05
        node.position_filter_alpha = 0.25
        return node

    def test_wheel_speed_takes_priority_over_zero_rmc_speed(self):
        speed = GPS_LOCALIZATION.position_filter_motion_speed((-0.4, 0.2), 0.0)
        self.assertAlmostEqual(speed, 0.4)

        node = self.make_node()
        x, _ = node.filter_position(0.5, 0.0, speed)
        self.assertAlmostEqual(x, 0.125)

    def test_missing_wheel_twist_keeps_stationary_rmc_hold(self):
        speed = GPS_LOCALIZATION.position_filter_motion_speed(None, 0.0)
        node = self.make_node()

        x, _ = node.filter_position(0.5, 0.0, speed)

        self.assertEqual(x, 0.0)


class PositionRecoveryTest(unittest.TestCase):
    def setUp(self):
        logger = mock.patch.object(GPS_LOCALIZATION.rospy, 'logwarn_throttle')
        logger.start()
        self.addCleanup(logger.stop)
        self.node = PositionFilterMotionTest.make_node()
        self.node.origin_lat, self.node.origin_lon = 30.33437445, 104.44729217

    def test_persistent_relocated_fix_recovers_without_changing_map_origin(self):
        self.node.last_x, self.node.last_y, self.node.last_stamp = 0., 0., object()
        for i in range(7):
            result = self.node.filter_position(-744.4, 122.5, 0., 10. + i * .1)
        self.assertEqual(result, (-744.4, 122.5))
        self.assertEqual((self.node.origin_lat, self.node.origin_lon),
                         (30.33437445, 104.44729217))
        self.assertIsNone(self.node.last_stamp)

    def test_moving_vehicle_recovers_then_keeps_tracking(self):
        for i in range(100):
            raw_x = 800. + 1.6 * i * .1
            x, _ = self.node.filter_position(raw_x, 0., 1.6, 10. + i * .1)
        self.assertLess(abs(x - raw_x), 1.)

    def test_single_outlier_is_rejected_and_normal_fixes_clear_candidate(self):
        self.assertEqual(self.node.filter_position(800., 0., 0., 10.), (0., 0.))
        self.assertEqual(self.node.filter_position(.1, 0., 0., 10.1), (0., 0.))
        self.assertIsNone(self.node.position_recovery)
        self.assertEqual(self.node.filter_position(800., 0., 0., 11.), (0., 0.))

    def test_short_burst_of_buffered_samples_does_not_reanchor(self):
        for i in range(30):
            result = self.node.filter_position(800., 0., 0., 10. + i * .001)
        self.assertEqual(result, (0., 0.))

    def test_repeated_timestamp_does_not_satisfy_recovery(self):
        for _ in range(20):
            result = self.node.filter_position(800., 0., 0., 10.)
        self.assertEqual(result, (0., 0.))

    def test_sparse_or_backwards_samples_restart_observation(self):
        for stamp in [10., 10.1, 10.2, 10.3, 20., 20.1, 20.2, 20.3,
                      5., 5.1, 5.2, 5.3]:
            result = self.node.filter_position(800., 0., 0., stamp)
        self.assertEqual(result, (0., 0.))

    def test_discontinuous_far_fixes_do_not_reanchor(self):
        for i in range(30):
            result = self.node.filter_position(800. if i % 2 else -800.,
                                               0., 0., 10. + i * .1)
        self.assertEqual(result, (0., 0.))

    def test_disabled_jump_filter_keeps_existing_alpha(self):
        self.node.max_fix_jump = 0.
        self.assertEqual(self.node.filter_position(800., 0., 1., 10.), (200., 0.))

    def test_actual_test_target_distance_is_66m_after_recovery(self):
        origin = (self.node.origin_lat, self.node.origin_lon)
        start = GPS_LOCALIZATION.gps_to_xy(30.335474590833336, 104.43954459, *origin)
        goal = GPS_LOCALIZATION.gps_to_xy(30.33548128441, 104.43885743005, *origin)
        self.node.filtered_x, self.node.filtered_y = -9.253, 3.722
        old_distance = math.hypot(goal[0] - self.node.filtered_x, goal[1] - self.node.filtered_y)
        for i in range(7):
            x, y = self.node.filter_position(*start, 0., 10. + i * .1)
        self.assertGreater(old_distance, 800.)
        self.assertAlmostEqual(math.hypot(goal[0] - x, goal[1] - y), 66.026, delta=.01)


class NodeMotionSelectionTest(unittest.TestCase):
    @staticmethod
    def make_node():
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode
        )
        node.last_yaw = 0.0
        node.last_x = None
        node.last_y = None
        node.last_stamp = None
        node.last_linear_speed = 0.0
        node.heading_source = "dual_antenna"
        node.heading_min_speed = 0.15
        node.min_course_distance = 0.5
        node.stationary_speed_threshold = 0.05
        node.rmc_direction_cos_threshold = 0.5
        node.position_speed_min_dt = 0.05
        node.position_speed_max_abs = 3.5
        return node

    def test_wheel_twist_does_not_replace_dual_antenna_pose_yaw(self):
        node = self.make_node()
        node.latest_heading_yaw = lambda _stamp: 0.7
        node.latest_wheel_twist = lambda _stamp: (-0.4, -0.2)

        yaw, linear_speed, angular_speed = node.update_motion(
            object(), 0.0, 0.0, 180.0, 0.4
        )

        self.assertAlmostEqual(yaw, 0.7)
        self.assertAlmostEqual(linear_speed, -0.4)
        self.assertAlmostEqual(angular_speed, -0.2)

    def test_gnss_fallback_recovers_reverse_and_heading_rate(self):
        node = self.make_node()
        node.latest_heading_yaw = lambda _stamp: 0.0
        node.latest_wheel_twist = lambda _stamp: None
        node.latest_heading_rate = lambda _stamp: 0.3

        _, linear_speed, angular_speed = node.update_motion(
            object(), 0.0, 0.0, 270.0, 0.8
        )

        self.assertAlmostEqual(linear_speed, -0.8)
        self.assertAlmostEqual(angular_speed, 0.3)


class SerialStreamCadenceTest(unittest.TestCase):
    GGA = "$GNGGA,120000.0,3000.0000,N,10400.0000,E,4,20,0.8,10.0,M,0.0,M,,*00"
    RMC = "$GNRMC,120000.0,A,3000.0000,N,10400.0000,E,1.0,90.0,010126,,,A*00"
    HEADING = "#UNIHEADINGA,COM1;SOL_COMPUTED,NARROW_INT,0.6,90.0,0.0,0.0,0.1,0.1*00"

    @staticmethod
    def gga(body):
        checksum = 0
        for byte in body.encode("ascii"):
            checksum ^= byte
        return "${}*{:02X}".format(body, checksum)

    def run_stream(self, events, heading_yaw=0.0):
        node = GPS_LOCALIZATION.GpsLocalizationNode.__new__(
            GPS_LOCALIZATION.GpsLocalizationNode
        )
        node.publish_rate = 10.0
        node.origin_lat, node.origin_lon = 30.0, 104.0
        node.last_altitude = 0.0
        node.last_gps_speed = node.last_gps_course_deg = node.last_rmc_stamp = None
        node.rmc_speed_timeout = 1.0
        node.heading_source = "dual_antenna"
        node.handle_heading = mock.Mock()
        node.publish_fix = mock.Mock()
        node.gga_quality_pub = mock.Mock()
        node.publish_pose_and_tf = mock.Mock()
        node.latest_wheel_twist = lambda _stamp: (0.5, 0.0)
        node.filter_position = lambda x, y, _speed: (x, y)
        node.latest_heading_yaw = lambda _stamp: heading_yaw
        node.update_motion = lambda *_args: (0.0, 0.5, 0.0)
        node.antenna_to_base_position = lambda x, y, _yaw: (x, y)
        node.update_local_pose_from_wheel_odom = lambda *_args: None
        clock = SimpleNamespace(now=0.0, index=0, ages=[])

        def readline():
            arrival, sentence = events[clock.index]
            clock.now = max(clock.now, arrival)
            clock.index += 1
            clock.ages.append(clock.now - arrival)
            return (sentence + "\r\n").encode("ascii")

        node.ser = SimpleNamespace(readline=readline)
        ros_time = GPS_LOCALIZATION.rospy.Time
        with mock.patch.object(GPS_LOCALIZATION, "rospy") as ros:
            ros.Time.now.side_effect = lambda: ros_time.from_sec(clock.now)
            ros.is_shutdown.side_effect = lambda: clock.index == len(events)
            # Emulate the former loop sleep so a regression would backlog input.
            ros.Rate.return_value.sleep.side_effect = lambda: setattr(
                clock, "now", clock.now + 1.0 / node.publish_rate
            )
            node.spin()
        return node, clock

    def test_gga_quality_is_per_sentence_and_independent_of_position_output(self):
        fixed = "$GNGGA,093942.70,3017.99534273,N,10423.19500868,E,4,33,0.5,436.5047,M,-42.9176,M,1.7,1943*7C"
        floating = self.gga("GPGGA,120001,3000.0,N,10400.0,E,5,,0.7,420,M,0,M,,")
        lost = self.gga("GNGGA,120002,,,,,0,00,99.9,,,,,,")
        node, _ = self.run_stream([
            (1.0, fixed), (1.01, self.RMC), (1.02, floating),
            (1.03, self.HEADING), (1.04, lost)
        ], heading_yaw=None)
        reports = [json.loads(call.args[0].data)
                   for call in node.gga_quality_pub.publish.call_args_list]
        self.assertEqual(reports, [
            dict(stamp=1.0, fix_quality=4, satellites=33, differential_age_s=1.7),
            dict(stamp=1.02, fix_quality=5, satellites=None, differential_age_s=None),
            dict(stamp=1.04, fix_quality=0, satellites=0, differential_age_s=None),
        ])
        self.assertEqual(node.publish_fix.call_count, 1)
        node.publish_pose_and_tf.assert_not_called()
        node.handle_heading.assert_called_once()

    def test_bad_checksum_clears_display_without_changing_fix_parser(self):
        fixed = self.gga("GNGGA,120000,3000.0,N,10400.0,E,4,31,0.7,420,M,0,M,0,")
        broken = fixed.replace(",31,", ",30,")
        node, _ = self.run_stream([(1.0, fixed), (1.1, broken)])
        first, second = [json.loads(call.args[0].data)
                         for call in node.gga_quality_pub.publish.call_args_list]
        self.assertEqual(first["fix_quality"], 4)
        self.assertEqual(first["differential_age_s"], 0.0)
        self.assertEqual(second, dict(stamp=1.1, fix_quality=None, satellites=None,
                                      differential_age_s=None))
        self.assertEqual(node.publish_pose_and_tf.call_count, 2)

    def test_damaged_gga_does_not_advertise_rtk(self):
        body = "GNGGA,120000,3000.0,N,10400.0,E,4,31,0.7,420,M,0,M,1.0,"
        valid = self.gga(body).encode("ascii")
        damaged = [
            valid.split(b"*")[0], valid[:-1], valid + b"0",
            valid.replace(b",31,", b",3\xff1,"),
            self.gga(body[:-1]).encode("ascii"),
        ]
        for old, new in (("3000.0", ""), ("3000.0", "3060.0"), ("10400.0", "19000.0"),
                         (",4,", ",?,"), (",31,", ",-1,"), (",1.0,", ",-1.0,"),
                         (",1.0,", ",NaN,"), (",1.0,", ",inf,"), ("420", "invalid")):
            damaged.append(self.gga(body.replace(old, new)).encode("ascii"))
        for sentence in damaged:
            with self.subTest(sentence=sentence):
                self.assertEqual(GPS_LOCALIZATION.parse_gga_quality(sentence),
                                 dict(fix_quality=None, satellites=None, differential_age_s=None))

    def test_gga_and_rmc_at_ten_hz_do_not_backlog_heading(self):
        events = []
        for index in range(50):
            events.extend([
                (index * 0.1, self.GGA),
                (index * 0.1 + 0.02, self.RMC),
                (index * 0.1 + 0.04, self.HEADING),
            ])
        node, clock = self.run_stream(events)

        self.assertEqual(clock.index, 150)
        self.assertLess(max(clock.ages), 0.001)
        self.assertEqual(node.handle_heading.call_count, 50)
        self.assertGreaterEqual(node.publish_pose_and_tf.call_count, 49)
        self.assertLessEqual(node.publish_pose_and_tf.call_count, 50)

    def test_throttled_rmc_still_updates_speed_course_and_timestamp(self):
        node, _ = self.run_stream([(0.0, self.GGA), (0.02, self.RMC)])

        self.assertEqual(node.publish_fix.call_count, 1)
        self.assertAlmostEqual(node.last_gps_speed, 0.514444)
        self.assertEqual(node.last_gps_course_deg, 90.0)
        self.assertAlmostEqual(node.last_rmc_stamp.to_sec(), 0.02)
        self.assertEqual(node.last_altitude, 10.0)

    def test_input_jitter_does_not_halve_position_output(self):
        events = [
            (index * 0.1 + (0.0001 if index % 2 == 0 else 0.0), self.GGA)
            for index in range(100)
        ]
        node, clock = self.run_stream(events)

        self.assertLess(max(clock.ages), 0.001)
        self.assertGreaterEqual(node.publish_pose_and_tf.call_count, 98)
        self.assertLessEqual(node.publish_pose_and_tf.call_count, 100)

    def test_bad_sentence_does_not_stop_following_positions(self):
        malformed = self.GGA.replace("3000.0000", "invalid")
        node, _ = self.run_stream([
            (0.0, self.GGA), (0.02, malformed), (0.1, self.GGA)
        ])

        self.assertEqual(node.publish_pose_and_tf.call_count, 2)

    def test_missing_heading_keeps_fix_output_without_blocking_serial(self):
        node, clock = self.run_stream([
            (0.0, self.GGA), (0.02, self.RMC), (0.04, self.HEADING),
            (0.1, self.GGA),
        ], heading_yaw=None)

        self.assertEqual(node.publish_fix.call_count, 2)
        node.publish_pose_and_tf.assert_not_called()
        node.handle_heading.assert_called_once()
        self.assertLess(max(clock.ages), 0.001)


class SerialReconnectTest(unittest.TestCase):
    def setUp(self):
        self.module = GPS_LOCALIZATION
        self.now = 1.0
        self.stopping = False
        self.port = "/dev/serial/by-id/test-gnss"
        ros_time = self.module.rospy.Time
        self.ros = self.patch(self.module, "rospy")
        self.ros.is_shutdown.side_effect = lambda: self.stopping
        self.ros.Time.now.side_effect = lambda: ros_time.from_sec(self.now)
        params = {"~port": self.port, "~heading_jump_guard_enabled": True}
        self.ros.get_param.side_effect = lambda name, default=None: params.get(name, default)
        self.ros.Publisher.side_effect = lambda *args, **kwargs: mock.Mock()
        self.patch(self.module.tf2_ros, "TransformBroadcaster")
        self.open = self.patch(self.module.serial, "Serial")
        self.sleep = self.patch(self.module.time, "sleep")
        self.node = self.module.GpsLocalizationNode()
        self.addCleanup(self.node.close)

    def patch(self, obj, name):
        patcher = mock.patch.object(obj, name)
        self.addCleanup(patcher.stop)
        return patcher.start()

    def stream(self, *events):
        lines = iter(events)

        def read():
            event = next(lines, None)
            if event is None:
                self.stopping = True
                return b""
            if isinstance(event, Exception):
                raise event
            self.now += 0.12
            return event.encode("ascii")

        port = mock.Mock()
        port.readline.side_effect = read
        return port

    def test_replug_keeps_origin_and_requires_new_fixed_heading(self):
        data = SerialStreamCadenceTest
        first = self.stream(data.HEADING, data.GGA, data.RMC,
                            self.module.serial.SerialException("USB disconnect"))
        moved = data.GGA.replace("3000.0000", "3000.0060")
        second = self.stream(moved, data.HEADING.replace("NARROW_INT", "NARROW_FLOAT"),
                             moved, data.HEADING.replace("90.0", "180.0"), moved)
        self.open.side_effect = [first, FileNotFoundError(), second]
        self.node.spin()
        first.close.assert_called_once()
        self.assertEqual(self.open.call_args_list, [
            mock.call(self.port, 115200, timeout=0.2)] * 3)
        self.assertEqual(self.sleep.call_count, 2)
        self.assertEqual(self.ros.set_param.call_args_list, [
            mock.call("/gps/origin_lat", 30.0), mock.call("/gps/origin_lon", 104.0)])
        self.assertEqual(self.node.fix_pub.publish.call_count, 5)
        self.assertEqual(self.node.heading_pub.publish.call_count, 2)
        self.assertEqual(self.node.odom_pub.publish.call_count, 3)
        self.assertEqual(self.node.tf_broadcaster.sendTransform.call_count, 3)
        self.assertAlmostEqual(self.node.filtered_y, 11.12, delta=0.05)
        self.assertAlmostEqual(self.node.last_yaw, -math.pi / 2)
        self.assertIsNone(self.node.filtered_heading_rate)
        self.assertIsNone(self.node.last_rmc_stamp)
        self.assertEqual(self.node.last_linear_speed, 0.0)
        self.ros.Subscriber.assert_called_once()

    def test_initial_open_errors_and_repeated_disconnects(self):
        first = self.stream(OSError("unplugged"))
        first.close.side_effect = OSError("already gone")
        second = self.stream(self.module.serial.SerialException("unplugged again"))
        last = self.stream(SerialStreamCadenceTest.HEADING, SerialStreamCadenceTest.GGA)
        self.open.side_effect = [self.module.termios.error("not ready"), first, second, last]
        self.node.spin()
        self.assertEqual(self.sleep.call_count, 3)
        self.assertIs(self.node.ser, last)
        second.close.assert_called_once()
        self.node.odom_pub.publish.assert_called_once()
        self.node.close()
        self.node.close()
        last.close.assert_called_once()

    def test_normal_timeout_preserves_connection_and_heading(self):
        self.open.return_value = self.stream(SerialStreamCadenceTest.HEADING, "", "",
                                             SerialStreamCadenceTest.GGA)
        self.node.spin()
        self.open.assert_called_once()
        self.sleep.assert_not_called()
        self.node.odom_pub.publish.assert_called_once()

    def test_shutdown_during_retry_does_not_reopen(self):
        self.open.side_effect = FileNotFoundError()
        self.sleep.side_effect = lambda _: setattr(self, "stopping", True)
        self.node.spin()
        self.open.assert_called_once()
        self.sleep.assert_called_once_with(0.5)
        self.node.odom_pub.publish.assert_not_called()

    def test_unrelated_processing_error_is_not_a_serial_disconnect(self):
        self.open.return_value = self.stream(SerialStreamCadenceTest.GGA)
        self.node.publish_fix = mock.Mock(side_effect=OSError("publication error"))
        with self.assertRaisesRegex(OSError, "publication error"):
            self.node.spin()
        self.sleep.assert_not_called()


if __name__ == "__main__":
    unittest.main()
