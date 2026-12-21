#!/usr/bin/env python3

from dataclasses import replace
import importlib.util
import math
import pathlib
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

import yaml

from autolabor_fod_control.visual_servo import (
    ACQUIRE,
    APPROACH,
    TRACK_WAIT,
    BLIND_ADVANCE,
    AssociationConfig,
    BlindDistanceTracker,
    EdgeTurnCarry,
    MotionLease,
    PixelDetection,
    TerminalSensorFence,
    TargetMachineConfig,
    TargetPhaseMachine,
    advance_confirmation_window,
    approach_speed,
    blind_goal_reached,
    curvature_from_pixel_error,
    find_forbidden_publishers,
    horizontal_error,
    interpolate_planar_pose,
    matching_detections,
    off_center_steering_curvature,
    renew_motion_lease_now,
    terminal_feedback_is_fresh,
    terminal_sensor_fence_unchanged,
    validate_detection,
)


NODE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "scripts"
    / "fod_visual_servo_node.py"
)
CONFIG_PATH = (
    pathlib.Path(__file__).resolve().parents[1] / "config" / "visual_servo.yaml"
)
LAUNCH_PATH = (
    pathlib.Path(__file__).resolve().parents[1] / "launch" / "visual_recovery.launch"
)
NODE_SPEC = importlib.util.spec_from_file_location(
    "fod_visual_servo_node_under_test", NODE_PATH
)
FOD_NODE = importlib.util.module_from_spec(NODE_SPEC)
sys.modules[NODE_SPEC.name] = FOD_NODE
NODE_SPEC.loader.exec_module(FOD_NODE)


WIDTH = 1280
HEIGHT = 1024
TARGET_U = 620.0


def detection(
    u=TARGET_U,
    q=0.50,
    class_id=0,
    class_name="Metal",
    confidence=0.90,
    box_width=100.0,
    box_height=80.0,
):
    v = q * (HEIGHT - 1)
    return PixelDetection(
        class_id=class_id,
        class_name=class_name,
        confidence=confidence,
        x=u - 0.5 * box_width,
        y=v - box_height,
        width=box_width,
        height=box_height,
        anchor_u=u,
        anchor_v=v,
    )


class EdgeTurnTest(unittest.TestCase):
    def test_only_a_large_pixel_and_depth_offset_with_an_established_turn_qualifies(self):
        for filtered, raw, lateral, previous in (
                (.69, .80, -.60, -.30), (.8, .69, -.60, -.30), (.8, .8, -.49, -.30),
                (.8, -.8, -.60, -.30), (.8, .8, None, -.30), (.8, .8, -.60, .30)):
            with self.subTest(filtered=filtered, raw=raw, lateral=lateral, previous=previous):
                turn = EdgeTurnCarry()
                turn.observe(filtered, raw, lateral, -.30, previous, 11.0)
                self.assertEqual(turn.apply(0.0, previous, (0., 0.), 10.), 0.)
                self.assertEqual(turn.state, "ready")

    def test_left_and_right_release_smoothly_once_by_odometry(self):
        for side in (-1., 1.):
            with self.subTest(side=side):
                turn = EdgeTurnCarry()
                turn.observe(-side*.75, -side*.80, side*.55, side*.32, side*.26, 11.3)
                self.assertEqual(turn.apply(side*.32, side*.26, (0., 0.), 10.), side*.32)
                self.assertEqual(turn.apply(side*.24, side*.32, (.1, 0.), 10.2), side*.24)
                self.assertEqual(turn.state, "armed")
                self.assertAlmostEqual(turn.apply(0., side*.24, (1., 0.), 11.), side*.24)
                self.assertAlmostEqual(turn.apply(0., side*.24, (1.125, 0.), 11.2), side*.12)
                self.assertEqual(turn.apply(0., side*.12, (1.25, 0.), 11.5), 0.)
                turn.observe(-side*.8, -side*.8, side*.7, side*.32, side*.32, 15.)
                self.assertEqual(turn.apply(0., side*.32, (1.4, 0.), 12.), 0.)
                self.assertEqual(turn.state, "spent")

    def test_opposed_steer_expired_sighting_and_stationary_deadline(self):
        for condition in ("opposite", "deadline", "lost_odom", "stale"):
            with self.subTest(condition=condition):
                turn = EdgeTurnCarry()
                turn.observe(-.8, -.8, .7, .3, .25, 11.)
                if condition == "stale":
                    self.assertEqual(turn.apply(0., .25, (0., 0.), 11.1), 0.)
                    continue
                self.assertEqual(turn.apply(0., .25, (0., 0.), 10.), .25)
                command, xy, now = {
                    "opposite": (-.05, (0., 0.), 10.1),
                    "deadline": (0., (0., 0.), 11.21),
                    "lost_odom": (0., None, 10.1),
                }[condition]
                self.assertEqual(turn.apply(command, .25, xy, now), command)
                self.assertEqual(turn.state, "spent")

    def test_same_budget_across_approach_blind_crossing_and_group_retry(self):
        node = FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.group_pickup_key, node.last_carried_pickup_key = "run/0", None
        node.approach_progress_step_m = node.blind_progress_step_m = .02
        node._clear_run_metrics()
        node.target_u_px, node.expected_image_width = 640., 1280
        node.machine = SimpleNamespace(locked=SimpleNamespace(anchor_u=1152., track_id=18))
        node.machine_config = TargetMachineConfig(recovery_loss_grace_sec=1.)
        node.phase, node.target_visible = APPROACH, True
        node.last_locked_frame = SimpleNamespace(receipt_monotonic=10.)
        node.horizontal_error_value, node.target_lateral_m = .8, -.55
        pose = SimpleNamespace(x=0., y=0.)
        with mock.patch.object(FOD_NODE.rospy, "loginfo") as log:
            self.assertEqual(node._pickup_curvature(-.32, -.30, pose, 10.), -.32)
            node.machine.locked.anchor_u, node.horizontal_error_value = 640., 0.
            node.target_lateral_m = -.03
            self.assertEqual(node._pickup_curvature(.00011, -.32, pose, 10.2), -.30)
            node.phase = BLIND_ADVANCE
            pose.x = .125
            self.assertAlmostEqual(node._pickup_curvature(0., -.30, pose, 10.6), -.15)
            pose.x = .26
            self.assertEqual(node._pickup_curvature(0., -.15, pose, 10.8), 0.)
            log.assert_called_once()
        self.assertEqual(node.last_carried_pickup_key, "run/0")
        node._clear_run_metrics()
        self.assertEqual(node.edge_turn.state, "spent")
        node.group_pickup_key = "run/1"
        node._clear_run_metrics()
        self.assertEqual(node.edge_turn.state, "ready")


class PixelControllerTest(unittest.TestCase):
    def test_off_center_gain_scales_wheel_angle_symmetrically_and_respects_limit(self):
        wheelbase = 0.65
        limit = math.tan(math.radians(12.0)) / wheelbase
        for direction in (-1, 1):
            for error, old_deg, expected_deg in (
                    (0.29, 6.0, 6.0), (0.30, 8.0, 8.0), (0.375, 8.0, 9.0),
                    (0.45, 8.0, 10.0), (0.497, 9.75, 12.0), (0.85, 12.0, 12.0)):
                with self.subTest(direction=direction, error=error):
                    demand = direction * math.tan(math.radians(old_deg)) / wheelbase
                    changed = off_center_steering_curvature(demand, -direction * error, wheelbase, limit, 1.25)
                    self.assertAlmostEqual(math.degrees(math.atan(wheelbase * changed)), direction * expected_deg)
                    self.assertEqual(off_center_steering_curvature(demand, error, wheelbase, limit, 1.0), demand)

    def test_image_right_commands_negative_ros_yaw_curvature(self):
        error = horizontal_error(TARGET_U + 128.0, TARGET_U, WIDTH)
        curvature = curvature_from_pixel_error(
            error, gain=0.65, steering_sign=-1.0, deadband=0.0, max_curvature=0.4
        )
        self.assertGreater(error, 0.0)
        self.assertLess(curvature, 0.0)

    def test_image_left_commands_positive_ros_yaw_curvature(self):
        error = horizontal_error(TARGET_U - 128.0, TARGET_U, WIDTH)
        curvature = curvature_from_pixel_error(
            error, gain=0.65, steering_sign=-1.0, deadband=0.0, max_curvature=0.4
        )
        self.assertLess(error, 0.0)
        self.assertGreater(curvature, 0.0)

    def test_deadband_centers_steering(self):
        curvature = curvature_from_pixel_error(
            0.01, gain=0.65, steering_sign=-1.0, deadband=0.025, max_curvature=0.4
        )
        self.assertEqual(curvature, 0.0)

    def test_speed_reduces_near_image_bottom(self):
        far = approach_speed(0.50, 0.0, 0.15, 0.06, 0.65, 0.82, 0.45, 0.35)
        near = approach_speed(0.90, 0.0, 0.15, 0.06, 0.65, 0.82, 0.45, 0.35)
        lateral = approach_speed(0.50, 0.45, 0.15, 0.06, 0.65, 0.82, 0.45, 0.35)
        self.assertAlmostEqual(far, 0.15)
        self.assertAlmostEqual(near, 0.06)
        self.assertLess(lateral, far)

    def test_malformed_pixel_detection_is_rejected(self):
        invalid = detection(u=1400.0)
        with self.assertRaises(ValueError):
            validate_detection(invalid, WIDTH, HEIGHT)


class AcquisitionCaptureRangeTest(unittest.TestCase):
    def test_zed_pickup_and_detection_share_top_edge(self):
        from roslaunch.config import ROSLaunchConfig
        from roslaunch.xmlloader import XmlLoader
        config = ROSLaunchConfig()
        XmlLoader().load(str(LAUNCH_PATH), config, argv=['camera_driver:=zed'], verbose=False)
        param = lambda key: config.params['/fod_visual_servo/' + key].value
        node = self.make_node()
        node.min_acquire_anchor_v_fraction = param('min_acquire_anchor_v_fraction')
        node.max_acquire_anchor_v_fraction = param('max_acquire_anchor_v_fraction')
        node.machine_config = TargetMachineConfig(
            roi_top_fraction=param('roi_top_fraction'),
            roi_bottom_fraction=param('roi_bottom_fraction'),
            recovery_region_top_fraction=param('recovery_region_top_fraction'),
            recovery_region_width_fraction=param('recovery_region_width_fraction'),
            select_nearest_by_depth=True)
        for fraction in (.05, .45, .469, .47, .49, .50, .75, 1.0):
            with self.subTest(fraction=fraction):
                v = fraction * 719
                d = PixelDetection(0, 'Metal', .8, 610, v-20, 20, 20,
                                   TARGET_U, v, track_id=1, depth_valid=True,
                                   depth_m=1., range_m=1.1)
                frame = SimpleNamespace(candidates=(d,), width=1280, height=720)
                candidates, reason = node._acquisition_candidates(frame)
                if fraction >= .47:
                    self.assertEqual(candidates, (d,))
                    self.assertEqual(reason, '')
                else:
                    self.assertEqual(candidates, ())
                    self.assertTrue(reason)
                self.assertEqual(node.machine_config.in_recovery_region(d, 1280, 720, TARGET_U),
                                 fraction >= .47)
        left, top, right, bottom = node.machine_config.recovery_region(1280, 720, TARGET_U)
        self.assertAlmostEqual(top, 337.93)
        self.assertAlmostEqual(bottom, 719.)
        self.assertAlmostEqual(left, TARGET_U - 422.4)
        self.assertAlmostEqual(right, TARGET_U + 422.4)
        self.assertEqual(param('verification_roi_top_fraction'), .5)

    @staticmethod
    def make_node():
        node = FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.min_acquire_anchor_v_fraction = 0.20
        node.max_acquire_anchor_v_fraction = 0.80
        node.acquire_max_abs_horizontal_error = 0.65
        node.min_confidence = 0.30
        node.machine_config = TargetMachineConfig()
        node.target_u_px = TARGET_U
        return node

    @staticmethod
    def frame(candidate):
        return SimpleNamespace(
            candidates=(candidate,),
            width=WIDTH,
            height=HEIGHT,
        )

    def test_default_capture_range_matches_runtime_steering_envelope(self):
        with CONFIG_PATH.open(encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        self.assertEqual(config["acquire_max_abs_horizontal_error"], 0.65)
        self.assertEqual(config["max_runtime_horizontal_error"], 0.70)
        self.assertEqual(config["min_confidence"], 0.30)
        self.assertEqual(config["association_max_anchor_distance_ratio"], 0.18)
        self.assertEqual(config["far_speed_mps"], 0.60)
        self.assertEqual(config["near_speed_mps"], 0.60)
        self.assertEqual(config["approach_min_command_speed_mps"], 0.20)
        self.assertEqual(config["max_linear_acceleration_mps2"], 4.00)
        self.assertEqual(config["blind_speed_mps"], 0.60)

    def test_launch_confidence_uses_camera_profile_and_explicit_override(self):
        from roslaunch.config import ROSLaunchConfig
        from roslaunch.xmlloader import XmlLoader

        for args, expected in (
            (["camera_driver:=hikrobot"], 0.30),
            (["camera_driver:=zed"], 0.12),
            (["camera_driver:=zed", "min_confidence:=0.40"], 0.40),
        ):
            with self.subTest(args=args):
                config = ROSLaunchConfig()
                XmlLoader().load(str(LAUNCH_PATH), config, argv=args, verbose=False)
                self.assertAlmostEqual(
                    config.params["/fod_visual_servo/min_confidence"].value, expected)

    def test_stable_targets_well_left_or_right_of_center_can_be_acquired(self):
        node = self.make_node()
        for signed_error in (-0.60, 0.60):
            with self.subTest(signed_error=signed_error):
                candidate = detection(
                    u=TARGET_U + signed_error * 0.5 * WIDTH,
                    q=0.50,
                )
                candidates, reason = node._acquisition_candidates(
                    self.frame(candidate)
                )
                self.assertEqual(candidates, (candidate,))
                self.assertEqual(reason, "")

    def test_target_outside_capture_range_stays_stopped_with_clear_reason(self):
        node = self.make_node()
        candidate = detection(u=TARGET_U - 0.66 * 0.5 * WIDTH, q=0.50)
        candidates, reason = node._acquisition_candidates(self.frame(candidate))
        self.assertEqual(candidates, tuple())
        self.assertIn("exceeds steering capture limit 0.650", reason)

    def test_visible_low_confidence_target_reports_actual_rejection_reason(self):
        node = self.make_node()
        low_confidence = detection(confidence=0.29)
        frame = SimpleNamespace(
            candidates=tuple(),
            observations=(low_confidence,),
            width=WIDTH,
            height=HEIGHT,
        )
        candidates, reason = node._acquisition_candidates(frame)
        self.assertEqual(candidates, tuple())
        self.assertIn("confidence 0.290", reason)
        self.assertIn("threshold 0.300", reason)

    def test_off_center_target_keeps_proven_chassis_start_speed(self):
        error = -0.60
        shaped_speed = approach_speed(
            0.50, abs(error), 0.20, 0.20, 0.65, 0.82, 0.45, 0.35
        )
        speed = max(0.20, shaped_speed)
        max_curvature = math.tan(math.radians(12.0)) / 0.65
        curvature = curvature_from_pixel_error(
            error,
            gain=0.65,
            steering_sign=-1.0,
            deadband=0.025,
            max_curvature=max_curvature,
        )
        self.assertAlmostEqual(speed, 0.20)
        self.assertGreater(curvature, 0.0)


class TargetPhaseMachineTest(unittest.TestCase):
    def setUp(self):
        self.config = TargetMachineConfig(
            acquire_frames=3, filter_alpha=0.35)
        self.machine = TargetPhaseMachine(self.config, AssociationConfig())
        self.stamp = 1.0

    def step(self, candidates, distance=0.0, dt=0.05):
        self.stamp += dt
        return self.machine.process_frame(
            candidates, WIDTH, HEIGHT, TARGET_U, distance, self.stamp)

    def acquire(self):
        for _ in range(self.config.acquire_frames):
            decision = self.step([detection()])
        self.assertEqual(decision.state, APPROACH)
        self.assertTrue(decision.acquired)
        return decision

    def test_requires_consecutive_unique_frames_to_acquire(self):
        first = self.step([detection()])
        ambiguous = self.step([detection(), detection(u=850.0)])
        self.assertEqual(first.state, ACQUIRE)
        self.assertEqual(ambiguous.state, ACQUIRE)
        self.assertIn("multiple", ambiguous.reason)
        self.assertIsNone(ambiguous.target)

    def test_loss_before_bottom_starts_advance_on_first_missing_frame(self):
        self.acquire()
        decision = self.step([], distance=0.02, dt=0.06)
        self.assertEqual(decision.state, BLIND_ADVANCE)
        self.assertFalse(decision.fault)
        self.assertEqual(self.machine.loss_started_stamp, self.stamp)
        self.assertTrue(decision.enter_blind_advance)

    def test_nonmatching_object_does_not_replace_lost_target(self):
        self.acquire()
        decision = self.step([detection(u=1000.0)], distance=0.02)
        self.assertEqual(decision.state, BLIND_ADVANCE)
        self.assertEqual(decision.target.anchor_u, TARGET_U)
        self.assertFalse(decision.fault)

    def test_cropped_ground_band_does_not_require_bottom_entry(self):
        self.config = replace(self.config, roi_top_fraction=.25, roi_bottom_fraction=.625)
        self.machine = TargetPhaseMachine(self.config, AssociationConfig())
        for _ in range(self.config.acquire_frames):
            decision = self.step([detection(q=.25 + .375 * .55)])
        self.assertEqual(decision.state, APPROACH)
        for _ in range(5):
            decision = self.step([], distance=.02, dt=.06)
        self.assertEqual(decision.state, BLIND_ADVANCE)
        self.assertTrue(self.machine.recovery_ready)

    def test_short_dropout_before_region_keeps_approaching(self):
        for _ in range(self.config.acquire_frames):
            self.step([detection(q=.4)])
        self.assertFalse(self.machine.recovery_ready)
        self.assertEqual(self.step([]).state, APPROACH)
        recovered = self.step([detection(u=TARGET_U + 100, q=.45)])
        self.assertEqual(recovered.state, APPROACH)
        self.assertFalse(recovered.fault)

    def test_long_dropout_before_region_waits_then_resumes_same_target(self):
        for _ in range(self.config.acquire_frames):
            self.step([detection(q=.4)])
        for _ in range(9):
            decision = self.step([])
        self.assertEqual(decision.state, TRACK_WAIT)
        self.assertFalse(decision.fault)
        recovered = self.step([detection(q=.43)])
        self.assertEqual(recovered.state, APPROACH)
        self.assertFalse(recovered.fault)

    def test_recovery_region_entry_latches_through_boundary_jitter(self):
        for _ in range(self.config.acquire_frames):
            self.step([detection(q=.49)])
        self.assertFalse(self.machine.recovery_ready)
        self.step([detection(q=.51)])
        self.assertTrue(self.machine.recovery_ready)
        self.step([detection(q=.48)])
        self.assertTrue(self.machine.recovery_ready)
        self.assertEqual(self.step([]).state, BLIND_ADVANCE)

    def test_recovery_region_matches_zed_mask_and_principal_point(self):
        config = replace(self.config, roi_top_fraction=.25, roi_bottom_fraction=.625)
        left, top, right, bottom = config.recovery_region(1280,720,620.0)
        self.assertAlmostEqual(left,236.0)
        self.assertAlmostEqual(right,1004.0)
        self.assertAlmostEqual(top,.4375*719)
        self.assertAlmostEqual(bottom,.625*719)

    def test_no_lock_and_empty_view_never_starts_crossing(self):
        for _ in range(30):
            decision = self.step([])
        self.assertEqual(decision.state, ACQUIRE)
        self.assertIsNone(decision.target)

    def test_confirmed_advance_is_not_reset_by_target_reappearance(self):
        self.acquire()
        for _ in range(5):
            decision = self.step([], dt=.06)
        self.assertEqual(decision.state, BLIND_ADVANCE)
        loss_stamp = self.machine.loss_started_stamp
        for _ in range(5):
            decision = self.step([detection(q=.5)])
            self.assertEqual(decision.state, BLIND_ADVANCE)
            self.assertFalse(decision.fault)
            self.assertEqual(self.machine.loss_started_stamp, loss_stamp)

    def test_distant_interference_does_not_replace_locked_target(self):
        self.acquire()
        locked = detection(u=625.0, q=0.51)
        interference = detection(u=1000.0, q=0.30, class_id=2, class_name="Plastic")
        decision = self.step([interference, locked], distance=0.01)
        self.assertEqual(decision.state, APPROACH)
        self.assertAlmostEqual(decision.target.anchor_u, locked.anchor_u)

    def test_two_plausible_matches_abort_instead_of_switching(self):
        self.acquire()
        left = detection(u=605.0, q=0.51)
        right = detection(u=635.0, q=0.51)
        decision = self.step([left, right], distance=0.01)
        self.assertTrue(decision.fault)
        self.assertIn("multiple", decision.fault)

    def test_matching_can_survive_brief_class_jitter_without_target_jump(self):
        original = detection()
        jittered = detection(u=623.0, q=0.505, class_id=4, class_name="Tool")
        matches = matching_detections(
            original, [jittered], WIDTH, HEIGHT, AssociationConfig())
        self.assertEqual(matches, (jittered,))


class RelaxedDepthAssociationTest(unittest.TestCase):
    def test_requested_handoff_stop_is_not_reported_as_visual_abort(self):
        node=FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.run_lock=threading.RLock()
        node.operator_disable_requested=threading.Event()
        node.operator_disable_requested.set()
        node.phase=APPROACH
        node._control_tick_locked=mock.Mock(side_effect=FOD_NODE.ControllerAbort(
            'operator disable request inhibits motion'))
        node._hard_stop=mock.Mock();node._reset_session=mock.Mock()
        node._abort_locked=mock.Mock();node._publish_status=mock.Mock()
        node._control_tick()
        node._hard_stop.assert_called_once()
        node._reset_session.assert_called_once_with(FOD_NODE.DISABLED,'motion disabled by operator')
        node._abort_locked.assert_not_called()
        node._control_tick_locked.side_effect=FOD_NODE.ControllerAbort('real odometry fault')
        node._control_tick()
        node._abort_locked.assert_called_once_with('real odometry fault')

    def make_machine(self):
        return TargetPhaseMachine(TargetMachineConfig(
            acquire_frames=3,select_nearest_by_depth=True,
            recovery_loss_grace_sec=.35,tracking_loss_grace_sec=.30))

    def frame(self,m,ds,t):
        return m.process_frame(ds,WIDTH,HEIGHT,620.,0.,t)

    def obj(self,identity=1,q=.3,u=620.):
        return replace(detection(u=u,q=q),track_id=identity,
                       depth_valid=True,depth_m=3.,range_m=3.)

    def test_id_and_class_changes_during_confirmation_keep_one_target(self):
        m=self.make_machine()
        self.frame(m,[self.obj()],1.)
        alias=replace(self.obj(77),class_name='Plastic',class_id=2)
        self.frame(m,[alias],1.05)
        result=self.frame(m,[alias],1.10)
        self.assertTrue(result.acquired)
        self.assertEqual(result.target.track_id,77)

    def test_brief_loss_inside_region_reconnects_before_crossing(self):
        m=self.make_machine()
        for i in range(3):self.frame(m,[self.obj(q=.6)],1+i*.05)
        self.assertTrue(m.recovery_ready)
        self.assertEqual(self.frame(m,[],1.15).state,APPROACH)
        alias=replace(self.obj(77,q=.62,u=625.),class_name='Plastic',class_id=2,
                      depth_valid=False,depth_m=0.,range_m=0.)
        result=self.frame(m,[alias],1.25)
        self.assertEqual(result.state,APPROACH)
        self.assertEqual(result.target.track_id,77)
        self.assertFalse(result.enter_blind_advance)
        self.frame(m,[],1.3)
        result=self.frame(m,[],1.7)
        self.assertTrue(result.enter_blind_advance)

    def test_nearby_known_bystander_does_not_replace_selected_target(self):
        m=self.make_machine();near=self.obj(2,u=640.)
        near=replace(near,depth_m=3.1,range_m=3.1)
        for i in range(3):self.frame(m,[self.obj(),near],1+i*.05)
        self.frame(m,[near],1.15)
        result=self.frame(m,[near],1.5)
        self.assertEqual(result.state,TRACK_WAIT)
        self.assertEqual(result.target.track_id,1)
        result=self.frame(m,[near,self.obj(77,u=625.)],1.55)
        self.assertEqual(result.state,APPROACH)
        self.assertEqual(result.target.track_id,77)


class BlindOdometryAndLeaseTest(unittest.TestCase):
    def test_first_loss_pose_is_interpolated_at_its_source_timestamp(self):
        ratio, x, y, yaw = interpolate_planar_pose(
            10.0,
            1.0,
            2.0,
            math.radians(179.0),
            10.2,
            1.2,
            2.4,
            math.radians(-179.0),
            10.05,
        )
        self.assertAlmostEqual(ratio, 0.25)
        self.assertAlmostEqual(x, 1.05)
        self.assertAlmostEqual(y, 2.10)
        self.assertAlmostEqual(math.degrees(yaw), 179.5)

    def test_pose_interpolation_rejects_unbracketed_timestamp(self):
        with self.assertRaises(ValueError):
            interpolate_planar_pose(1.0, 0.0, 0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 2.1)

    def test_blind_distance_uses_odometry_and_reaches_eighty_cm(self):
        tracker = BlindDistanceTracker(1.0, 2.0, 0.0)
        progress = tracker.update(1.79, 2.0, 0.0, max_pose_step_m=0.80)
        self.assertAlmostEqual(progress.path_m, 0.79)
        self.assertFalse(blind_goal_reached(progress, 0.80))
        progress = tracker.update(1.80, 2.0, 0.0, max_pose_step_m=0.10)
        self.assertAlmostEqual(progress.path_m, 0.80)
        self.assertAlmostEqual(progress.forward_m, 0.80)
        self.assertTrue(blind_goal_reached(progress, 0.80))

    def test_blind_tracker_reports_lateral_and_heading_deviation(self):
        tracker = BlindDistanceTracker(0.0, 0.0, 0.0)
        progress = tracker.update(0.10, 0.04, math.radians(3.0), 0.20)
        self.assertAlmostEqual(progress.lateral_m, 0.04)
        self.assertAlmostEqual(math.degrees(progress.yaw_change_rad), 3.0)

    def test_blind_tracker_rejects_pose_jump(self):
        tracker = BlindDistanceTracker(0.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            tracker.update(0.30, 0.0, 0.0, max_pose_step_m=0.15)

    def test_forward_then_backward_path_does_not_complete(self):
        tracker = BlindDistanceTracker(0.0, 0.0, 0.0)
        tracker.update(0.25, 0.0, 0.0, max_pose_step_m=0.30)
        progress = tracker.update(0.0, 0.0, 0.0, max_pose_step_m=0.30)
        self.assertAlmostEqual(progress.path_m, 0.50)
        self.assertAlmostEqual(progress.forward_m, 0.0)
        self.assertFalse(blind_goal_reached(progress, 0.50))

    def test_command_survives_control_pauses_without_heartbeat_expiry(self):
        lease = MotionLease()
        lease.set(0.08, 0.0, now=10.0, absolute_deadline=20.0)
        for now in (10.24, 10.251, 10.9, 15.0):
            self.assertEqual(lease.sample(now), (0.08, 0.0, ""))
        lease.stop()
        self.assertEqual(lease.sample(15.1), (0.0, 0.0, ""))

    def test_delayed_control_update_can_replace_the_retained_command(self):
        lease = MotionLease()
        lease.set(0.08, 0.0, now=10.0, absolute_deadline=20.0)
        lease.set(0.20, 0.05, now=10.90, absolute_deadline=20.0)
        self.assertEqual(lease.sample(11.0), (0.20, 0.05, ""))

    def test_absolute_deadline_still_applies_after_lock_wait(self):
        lease = MotionLease()
        lease.set(0.08, 0.0, now=10.0, absolute_deadline=20.0)
        with self.assertRaises(RuntimeError):
            renew_motion_lease_now(
                lease,
                0.08,
                0.0,
                absolute_deadline=30.0,
                clock=lambda: 20.1,
            )
        linear_x, curvature, reason = lease.sample(20.1)
        self.assertEqual((linear_x, curvature), (0.0, 0.0))
        self.assertIn("absolute", reason)

    def test_live_renewal_does_not_extend_absolute_deadline(self):
        lease = MotionLease()
        lease.set(0.08, 0.0, now=1.0, absolute_deadline=2.0)
        lease.set(0.08, 0.0, now=1.20, absolute_deadline=9.0)
        self.assertEqual(lease.absolute_deadline, 2.0)

    def test_absolute_deadline_also_fails_closed(self):
        lease = MotionLease()
        lease.set(0.08, 0.0, now=1.0, absolute_deadline=1.2)
        linear_x, _, reason = lease.sample(1.2)
        self.assertEqual(linear_x, 0.0)
        self.assertIn("absolute", reason)


class FreshConfirmationWindowTest(unittest.TestCase):
    def test_cached_safe_sample_cannot_advance_a_confirmation_window(self):
        first = advance_confirmation_window(9, 0, None, 10, 10.0, True, 0)
        cached = advance_confirmation_window(
            first.last_sequence,
            first.seen_unsafe_sequence,
            first.start_time,
            10,
            99.0,
            True,
            0,
        )
        self.assertTrue(first.new_sample)
        self.assertFalse(cached.new_sample)
        self.assertEqual(cached.start_time, 10.0)

    def test_unsafe_then_safe_in_one_control_batch_restarts_the_window(self):
        first = advance_confirmation_window(9, 0, None, 10, 10.0, True, 0)
        batch = advance_confirmation_window(
            first.last_sequence,
            first.seen_unsafe_sequence,
            first.start_time,
            12,
            10.5,
            True,
            11,
        )
        self.assertTrue(batch.new_sample)
        self.assertEqual(batch.seen_unsafe_sequence, 11)
        self.assertEqual(batch.start_time, 10.5)

    def test_unsafe_latch_may_lead_an_unconsumed_odom_sample(self):
        pending = advance_confirmation_window(10, 0, 10.0, 10, 10.0, True, 11)
        self.assertFalse(pending.new_sample)
        self.assertEqual(pending.last_sequence, 10)
        self.assertEqual(pending.seen_unsafe_sequence, 11)
        self.assertIsNone(pending.start_time)

    def test_lagging_safe_sample_cannot_restore_pre_unsafe_start_time(self):
        lagging = advance_confirmation_window(9, 9, 8.0, 10, 10.0, True, 11)
        self.assertIsNone(lagging.start_time)
        recovered = advance_confirmation_window(
            lagging.last_sequence,
            lagging.seen_unsafe_sequence,
            lagging.start_time,
            12,
            12.0,
            True,
            11,
        )
        self.assertEqual(recovered.start_time, 12.0)


class GraphPolicyTest(unittest.TestCase):
    def test_all_m2_bypass_publishers_are_reported_and_unrelated_topics_ignored(self):
        forbidden = (
            "/m2_driver/steer_center_bias",
            "/m2_driver/reset_odom",
            "/m2_driver/brake_set",
            "/m2_driver/emergency_stop",
        )
        publishers = [
            ("/fod/detections", ["/fod_detector"]),
            ("/m2_driver/reset_odom", ["/rqt_gui"]),
            ("/m2_driver/steer_center_bias", ["/calibrator"]),
            ("/m2_driver/reset_odom", ["/maintenance_tool"]),
        ]
        self.assertEqual(
            find_forbidden_publishers(publishers, forbidden),
            (
                (
                    "/m2_driver/reset_odom",
                    ("/maintenance_tool", "/rqt_gui"),
                ),
                ("/m2_driver/steer_center_bias", ("/calibrator",)),
            ),
        )

    def test_no_forbidden_publishers_is_an_empty_result(self):
        self.assertEqual(
            find_forbidden_publishers(
                [("/cmd_vel", ["/fod_visual_servo"])],
                ["/m2_driver/steer_center_bias"],
            ),
            (),
        )


class RawCanQuerySchedulingTest(unittest.TestCase):
    @staticmethod
    def make_node():
        node = FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.sensor_lock = threading.Lock()
        node.raw_can_timeout_sec = 2.5
        node.raw_can_query_interval_sec = 0.2
        node.last_raw_query_monotonic = 0.0
        node.raw_can_query_index = 0
        node.canbus_proxy = mock.Mock()
        node.raw_can_status = {
            msg_type: (9.5, True, 0, "")
            for msg_type in FOD_NODE.RAW_QUERY_ORDER
        }
        node.raw_can_fault_generation = 0
        node.session_raw_can_fault_generation = 0
        node.last_raw_can_fault_reason = ""
        node.external_estop_override = False
        node.phase = FOD_NODE.PRECHECK
        return node

    def test_queries_are_single_message_round_robin_not_a_four_item_burst(self):
        node = self.make_node()

        with mock.patch.object(FOD_NODE.time, "monotonic", return_value=10.0):
            node._query_and_check_raw_can()
        with mock.patch.object(FOD_NODE.time, "monotonic", return_value=10.1):
            node._query_and_check_raw_can()
        with mock.patch.object(FOD_NODE.time, "monotonic", return_value=10.21):
            node._query_and_check_raw_can()

        self.assertEqual(node.canbus_proxy.call_count, 2)
        request_batches = [
            call.args[0] for call in node.canbus_proxy.call_args_list
        ]
        self.assertTrue(all(len(batch) == 1 for batch in request_batches))
        self.assertEqual(
            [batch[0].msg_type for batch in request_batches],
            [FOD_NODE.VCU_HARD_EMERGENCY, FOD_NODE.VCU_SOFT_EMERGENCY],
        )

    def test_round_robin_monitor_still_aborts_on_an_unsafe_value(self):
        node = self.make_node()
        node.raw_can_status[FOD_NODE.VCU_HARD_EMERGENCY] = (
            9.9,
            False,
            1,
            "",
        )

        with mock.patch.object(FOD_NODE.time, "monotonic", return_value=10.0):
            with self.assertRaisesRegex(FOD_NODE.ControllerAbort, "unsafe"):
                node._query_and_check_raw_can()

    def test_external_estop_override_neither_queries_nor_requires_can_status(self):
        node = self.make_node()
        node.external_estop_override = True
        node.raw_can_status.clear()

        with mock.patch.object(FOD_NODE.time, "monotonic", return_value=10.0):
            node._query_and_check_raw_can()

        node.canbus_proxy.assert_not_called()


class ExternalEstopOverrideTest(unittest.TestCase):
    @staticmethod
    def make_graph_node(override):
        node = FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.phase = FOD_NODE.PRECHECK
        node.external_estop_override = override
        node.last_graph_check_monotonic = 0.0
        node.graph_check_interval_sec = 0.5
        node.master_pid = 42
        node.master = mock.Mock()
        node.master.getPid.return_value = 42
        node.detections_topic = "/fod/detections"
        node.camera_info_topic = "/fod_camera/camera_info"
        node.odom_topic = "/odom"
        node.wheel_angle_topic = "/m2_driver/wheel_angle"
        node.chassis_status_topic = "/m2_driver/chassis_info"
        node.control_timeout_topic = "/m2_driver/control_timeout"
        node.canbus_topic = "/canbus_msg"
        node.canbus_service = "/canbus_server"
        node.chassis_parameter_service = "/m2_driver/chassis_parameter"
        node.cmd_vel_topic = "/cmd_vel"
        node.ackermann_topic = "/ackerman_vel"
        node.m2_bypass_topics = (
            "/m2_driver/steer_center_bias",
            "/m2_driver/reset_odom",
            "/m2_driver/brake_set",
        )
        node.expected_detector_node = "/fod_detector"
        node.expected_camera_node = "/fod_camera/driver"
        node.expected_driver_node = "/m2_driver"
        node.expected_cmd_vel_subscriber_node = "/m2_driver"
        node.expected_canbus_node = "/canbus_driver"
        node.cmd_pub = mock.Mock()
        node.cmd_pub.get_num_connections.return_value = 1
        return node

    def test_graph_override_does_not_require_can_or_vcu_safety_endpoints(self):
        node = self.make_graph_node(override=True)
        node.master.getSystemState.return_value = (
            [
                ("/fod/detections", ["/fod_detector"]),
                ("/fod_camera/camera_info", ["/fod_camera/driver"]),
                ("/odom", ["/m2_driver"]),
                ("/m2_driver/wheel_angle", ["/m2_driver"]),
                ("/cmd_vel", ["/fod_visual_servo"]),
            ],
            [("/cmd_vel", ["/m2_driver"])],
            [("/m2_driver/chassis_parameter", ["/m2_driver"])],
        )

        def get_param(name, default=None):
            return False if name == "/use_sim_time" else default

        with mock.patch.object(
            FOD_NODE.rospy, "get_name", return_value="/fod_visual_servo"
        ), mock.patch.object(
            FOD_NODE.rospy, "get_param", side_effect=get_param
        ), mock.patch.object(
            FOD_NODE.time, "monotonic", return_value=10.0
        ):
            node._check_graph(force=True)

        self.assertEqual(node.last_graph_check_monotonic, 10.0)

    def test_runtime_override_ignores_missing_chassis_and_vcu_timeout(self):
        node = FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.external_estop_override = True
        node.phase = FOD_NODE.ACQUIRE
        node.session_detection_floor = 0
        node.session_invalid_camera_generation = 0
        node.session_invalid_odom_generation = 0
        node.session_invalid_wheel_generation = 0
        node.session_chassis_fault_generation = 0
        node.session_m2_bypass_event_generation = 0
        node.camera_info_timeout_sec = 0.60
        node.odom_timeout_sec = 0.60
        node.wheel_angle_timeout_sec = 0.60
        node.max_measured_speed_mps = 0.30
        node.max_steering_angle_deg = 12.0
        node.detections_topic = "/fod/detections"
        node.camera_info_topic = "/fod_camera/camera_info"
        node.odom_topic = "/odom"
        node.wheel_angle_topic = "/m2_driver/wheel_angle"
        valid_sample = SimpleNamespace(
            error="", receipt_monotonic=9.9, stamp_sec=100.0, sequence=1
        )
        odom = SimpleNamespace(
            receipt_monotonic=9.9,
            stamp_sec=100.0,
            linear_x=0.0,
        )
        node._sensor_snapshot = mock.Mock(
            return_value={
                "detection": valid_sample,
                "camera": valid_sample,
                "invalid_camera_generation": 0,
                "odom": odom,
                "invalid_odom_reason": "",
                "invalid_odom_monotonic": 0.0,
                "invalid_odom_generation": 0,
                "wheel_angle": 0.0,
                "wheel_receipt": 9.9,
                "invalid_wheel_reason": "",
                "invalid_wheel_monotonic": 0.0,
                "invalid_wheel_generation": 0,
                "chassis": None,
                "chassis_receipt": None,
                "chassis_fault_generation": 999,
                "last_chassis_fault_reason": "forced test fault",
                "m2_bypass_event_generation": 0,
                "last_m2_bypass_event_topic": "",
                "control_timeout_seen": True,
                "detection_overflow": False,
                "odom_overflow": False,
            }
        )
        node._source_age_check = mock.Mock()

        with mock.patch.object(FOD_NODE.time, "monotonic", return_value=10.0):
            node._check_sensor_health()

    def test_override_can_arm_without_chassis_or_raw_can_samples(self):
        node = FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.external_estop_override = True
        node.sensor_lock = threading.Lock()
        node.latest_camera = SimpleNamespace(error="")
        node.latest_odom = SimpleNamespace(receipt_monotonic=10.0)
        node.latest_wheel_angle = 0.0
        node.latest_wheel_angle_monotonic = 10.0
        node.invalid_odom_reason = ""
        node.invalid_odom_monotonic = 0.0
        node.invalid_wheel_reason = ""
        node.invalid_wheel_monotonic = 0.0
        node.latest_chassis_status = None
        node.raw_can_status = {}
        node.invalid_camera_generation = 1
        node.invalid_odom_generation = 2
        node.invalid_wheel_generation = 3
        node.chassis_fault_generation = 4
        node.raw_can_fault_generation = 5
        node.m2_bypass_event_generation = 6

        node._arm_session_fault_latches()

        self.assertEqual(node.session_raw_can_fault_generation, 5)

    def test_override_terminal_commit_does_not_reintroduce_can_vcu_gates(self):
        node = FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.external_estop_override = True
        node.operator_disable_requested = threading.Event()
        node.mode_deadline_monotonic = 11.0
        node.final_stop_started_monotonic = 9.0
        node.final_stop_timeout_sec = 3.0
        node.camera_info_timeout_sec = 0.60
        node.odom_timeout_sec = 0.60
        node.wheel_angle_timeout_sec = 0.60
        node.source_stamp_timeout_sec = 0.80
        node.latest_detection = SimpleNamespace(
            error="", receipt_monotonic=9.9, stamp_sec=100.0
        )
        node.latest_camera = SimpleNamespace(
            error="", receipt_monotonic=9.9, stamp_sec=100.0
        )
        node.latest_odom = SimpleNamespace(
            receipt_monotonic=9.9, stamp_sec=100.0
        )
        node.latest_wheel_angle = 0.0
        node.latest_wheel_angle_monotonic = 9.9
        node.latest_chassis_status = None
        node.latest_chassis_status_monotonic = None
        node.raw_can_status = {}
        ros_now = SimpleNamespace(to_sec=lambda: 100.1)

        with mock.patch.object(
            FOD_NODE.rospy, "is_shutdown", return_value=False
        ), mock.patch.object(
            FOD_NODE.rospy.Time, "now", return_value=ros_now
        ), mock.patch.object(
            FOD_NODE.time, "monotonic", return_value=10.0
        ):
            node._check_terminal_commit_health_locked()


class TerminalSensorFenceTest(unittest.TestCase):
    def test_any_unprocessed_feedback_or_fault_change_blocks_complete(self):
        expected = TerminalSensorFence(
            odom_sequence=100,
            wheel_sequence=200,
            detection_sequence=300,
            invalid_camera_generation=1,
            invalid_odom_generation=2,
            invalid_wheel_generation=3,
            chassis_fault_generation=4,
            raw_can_fault_generation=5,
            m2_bypass_event_generation=6,
            control_timeout_seen=False,
            detection_queue_size=0,
            odom_queue_size=0,
            detection_queue_overflow=False,
            odom_queue_overflow=False,
        )
        self.assertTrue(terminal_sensor_fence_unchanged(expected, expected))

        changed_fields = {
            "odom_sequence": 101,
            "wheel_sequence": 201,
            "detection_sequence": 301,
            "invalid_camera_generation": 2,
            "invalid_odom_generation": 3,
            "invalid_wheel_generation": 4,
            "chassis_fault_generation": 5,
            "raw_can_fault_generation": 6,
            "m2_bypass_event_generation": 7,
            "control_timeout_seen": True,
            "detection_queue_size": 1,
            "odom_queue_size": 1,
            "detection_queue_overflow": True,
            "odom_queue_overflow": True,
        }
        for field, value in changed_fields.items():
            with self.subTest(field=field):
                current = replace(expected, **{field: value})
                self.assertFalse(
                    terminal_sensor_fence_unchanged(expected, current)
                )

    def test_time_advance_without_callbacks_invalidates_terminal_feedback(self):
        receipt_limits = (
            (10.0, 0.35),
            (10.0, 0.60),
            (10.0, 0.60),
        )
        self.assertTrue(
            terminal_feedback_is_fresh(
                now_monotonic=10.20,
                now_source_time=100.20,
                receipt_limits=receipt_limits,
                source_stamps=(100.0, 100.0, 100.0),
                source_timeout=0.80,
                absolute_deadlines=(11.0, 11.0),
            )
        )
        self.assertFalse(
            terminal_feedback_is_fresh(
                now_monotonic=10.61,
                now_source_time=100.61,
                receipt_limits=receipt_limits,
                source_stamps=(100.0, 100.0, 100.0),
                source_timeout=0.80,
                absolute_deadlines=(11.0, 11.0),
            )
        )

    def test_expired_mode_or_final_deadline_blocks_terminal_commit(self):
        common = dict(
            now_source_time=100.10,
            receipt_limits=((10.0, 0.60),),
            source_stamps=(100.0,),
            source_timeout=0.80,
        )
        self.assertFalse(
            terminal_feedback_is_fresh(
                now_monotonic=10.50,
                absolute_deadlines=(10.50, 20.0),
                **common
            )
        )
        self.assertFalse(
            terminal_feedback_is_fresh(
                now_monotonic=10.50,
                absolute_deadlines=(20.0, 10.40),
                **common
            )
        )


class NearestSingleTargetTest(unittest.TestCase):
    def test_full_frame_tracks_below_old_mask_then_crosses_once_after_loss(self):
        def at(v):
            return replace(self.near, y=v-25, height=25, anchor_v=v)
        for stamp in (1., 1.05):
            result = self.machine.process_frame([at(300)], 1280, 720, TARGET_U, 0., stamp)
        self.assertEqual(result.state, APPROACH)
        self.assertFalse(self.machine.recovery_ready)
        for i, v in enumerate((370, 460, 550, 650, 710)):
            result = self.machine.process_frame([at(v)], 1280, 720, TARGET_U, 0., 1.1+i*.05)
            self.assertEqual(result.state, APPROACH)
            self.assertEqual(result.target.track_id, self.near.track_id)
            self.assertFalse(result.enter_blind_advance)
        self.assertTrue(self.machine.recovery_ready)
        result = self.machine.process_frame([], 1280, 720, TARGET_U, 0., 1.4)
        self.assertEqual(result.state, BLIND_ADVANCE)
        self.assertTrue(result.enter_blind_advance)
        loss_stamp = self.machine.loss_started_stamp
        result = self.machine.process_frame([self.other], 1280, 720, TARGET_U, .1, 1.45)
        self.assertEqual(result.state, BLIND_ADVANCE)
        self.assertEqual(self.machine.loss_started_stamp, loss_stamp)

    def test_ros_detection_callback_passes_depth_and_ids_to_selector(self):
        from collections import deque
        from autolabor_fod_msgs.msg import FodDetection, FodDetectionArray
        node=FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.expected_image_width=WIDTH
        node.expected_image_height=HEIGHT
        node.expected_camera_frame='left'
        node.expected_model_sha256='a'*64
        node.allowed_class_names={'Metal'}
        node.min_confidence=.3
        node.sensor_lock=threading.Lock()
        node.last_detection_stamp=None
        node.detection_sequence=0
        node.detection_queue=deque(maxlen=8)
        node.pickup_frames=deque(maxlen=48)
        node.detection_queue_overflow=False
        for stamp in (10,10.03):
            message=FodDetectionArray()
            message.header.stamp=FOD_NODE.rospy.Time.from_sec(stamp)
            message.header.frame_id='left'
            message.image_width=WIDTH
            message.image_height=HEIGHT
            message.model_sha256='a'*64
            message.model_task='detect'
            distant = replace(self.far, track_id=99, depth_m=12.0, range_m=12.1)
            for d in (self.far,self.near,self.other,distant):
                item=FodDetection()
                item.class_name=d.class_name
                item.confidence=d.confidence
                item.bbox.x_offset=int(d.x)
                item.bbox.y_offset=int(d.y)
                item.bbox.width=int(d.width)
                item.bbox.height=int(d.height)
                item.anchor_px.x=d.anchor_u
                item.anchor_px.y=d.anchor_v
                item.track_id=d.track_id
                item.depth_valid=d.depth_valid
                item.depth_m=d.depth_m
                item.range_m=d.range_m
                message.detections.append(item)
            node._detection_cb(message)
            frame=node.detection_queue[-1]
            self.assertEqual(frame.error,'')
            self.assertNotIn(99, [d.track_id for d in frame.observations])
            self.assertNotIn(99, [d.track_id for d in frame.candidates])
            decision=self.step(frame.candidates,stamp)
        self.assertTrue(decision.acquired)
        self.assertEqual(decision.target.track_id,2)
        self.assertAlmostEqual(decision.target.range_m,1.1)

    def setUp(self):
        self.machine = TargetPhaseMachine(TargetMachineConfig(
            select_nearest_by_depth=True, acquire_frames=2, filter_alpha=1.0))
        self.near = replace(detection(), track_id=2, depth_valid=True, depth_m=1.0, range_m=1.1)
        self.other = replace(detection(u=850), track_id=3, depth_valid=True, depth_m=2.0, range_m=2.1)
        self.far = replace(detection(u=450), track_id=4, depth_valid=True, depth_m=3.0, range_m=3.1)

    def step(self, items, stamp=1.0, distance=0.0):
        return self.machine.process_frame(items, WIDTH, HEIGHT, TARGET_U, distance, stamp)

    def acquire(self):
        self.step([self.far,self.near,self.other])
        return self.step([self.other,self.far,self.near],1.03)

    def test_selects_nearest_and_never_switches_when_another_becomes_nearer(self):
        decision=self.acquire()
        self.assertTrue(decision.acquired)
        self.assertEqual(decision.target.track_id,2)
        closer=replace(self.other,depth_m=.5,range_m=.6,confidence=.99)
        decision=self.step([closer,self.near,self.far],1.06)
        self.assertEqual(decision.target.track_id,2)
        self.assertFalse(decision.fault)

    def test_no_valid_depth_stays_in_acquire(self):
        invalid=replace(self.near,depth_valid=False,depth_m=0,range_m=0)
        for i in range(8):
            decision=self.step([invalid],1+i*.03)
            self.assertEqual(decision.state,ACQUIRE)
            self.assertFalse(decision.acquired)
        self.assertIn('depth',decision.reason)

    def test_far_only_frames_never_acquire_even_with_high_confidence(self):
        for depth, distance in ((10.001, 10.001), (9.9, 10.001), (30., 30.)):
            with self.subTest(depth=depth, distance=distance):
                self.machine.reset()
                distant = replace(self.near, confidence=1., depth_m=depth, range_m=distance)
                for i in range(8):
                    decision = self.step([distant], 1+i*.03)
                    self.assertEqual(decision.state, ACQUIRE)
                    self.assertIsNone(decision.target)
                    self.assertFalse(decision.acquired)
                    self.assertFalse(decision.fault)

    def test_exactly_ten_metres_is_eligible(self):
        boundary = replace(self.near, depth_m=10., range_m=10.)
        distant = replace(self.other, depth_m=10.01, range_m=10.01)
        self.step([distant, boundary])
        decision = self.step([boundary, distant], 1.03)
        self.assertTrue(decision.acquired)
        self.assertEqual(decision.target, boundary)

    def test_pending_target_cannot_finish_acquisition_with_far_depth(self):
        self.step([self.near])
        distant = replace(self.near, depth_m=15., range_m=15.)
        self.assertFalse(self.step([distant], 1.03).acquired)
        self.assertFalse(self.step([self.near], 1.06).acquired)
        self.assertTrue(self.step([self.near], 1.09).acquired)

    def test_locked_identity_with_far_depth_is_not_a_pixel_fallback(self):
        self.near = replace(self.near, y=.3*(HEIGHT-1)-self.near.height,
                            anchor_v=.3*(HEIGHT-1))
        self.acquire()
        distant = replace(self.near, depth_m=12., range_m=12.)
        self.assertEqual(self.machine.target_candidates([distant]), ())
        decision = self.step([distant], 1.06)
        self.assertEqual(decision.target, self.near)
        self.assertFalse(self.machine.recovery_ready)
        decision = self.step([distant], 1.5)
        self.assertEqual(decision.state, TRACK_WAIT)
        self.assertEqual(decision.target.range_m, self.near.range_m)
        self.assertFalse(decision.fault)

    def test_depth_dropout_of_locked_target_does_not_retarget(self):
        self.acquire()
        invalid=replace(self.near,depth_valid=False,depth_m=0,range_m=0)
        decision=self.step([self.other,invalid],1.06)
        self.assertEqual(decision.target.track_id,2)
        self.assertEqual(decision.state,APPROACH)

    def test_other_visible_objects_do_not_prevent_selected_object_blind_entry(self):
        self.acquire()
        decision=self.step([self.other,self.far],1.2,.3)
        self.assertEqual(decision.state,BLIND_ADVANCE)
        self.assertTrue(decision.enter_blind_advance)
        self.assertEqual(decision.target.track_id,2)
        self.assertEqual(self.step([self.other],1.4,.3).state,BLIND_ADVANCE)

    def test_capture_filters_all_objects_before_nearest_selection(self):
        node=AcquisitionCaptureRangeTest.make_node()
        node.machine_config=replace(node.machine_config,select_nearest_by_depth=True)
        outside=replace(self.near,anchor_u=20,track_id=5,range_m=.3)
        frame=SimpleNamespace(candidates=(outside,self.other),width=WIDTH,height=HEIGHT)
        candidates,reason=node._acquisition_candidates(frame)
        self.assertEqual(candidates,(self.other,))
        self.assertFalse(reason)

    def test_blind_advance_ignores_bystanders_and_selected_reappearance(self):
        self.acquire()
        node=FOD_NODE.FodVisualServoNode.__new__(FOD_NODE.FodVisualServoNode)
        node.machine=self.machine
        node.phase=FOD_NODE.BLIND_ADVANCE
        frame=SimpleNamespace(error='',observations=(self.other,self.far))
        node._take_detection_events=lambda:[frame]
        node._process_detection_events()
        frame.observations=(replace(self.near,confidence=.1),self.other)
        node._process_detection_events()
        self.assertEqual(node.phase, FOD_NODE.BLIND_ADVANCE)
        self.assertEqual(node.machine.locked.track_id, 2)


if __name__ == "__main__":
    unittest.main()
