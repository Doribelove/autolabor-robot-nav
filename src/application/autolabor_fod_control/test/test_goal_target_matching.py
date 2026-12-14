#!/usr/bin/env python3
"""Original-goal matching regressions; no ROS master or vehicle commands."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import threading
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest import mock

import rospy
from autolabor_fod_msgs.msg import FodDetection, FodDetectionArray
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String

from autolabor_fod_control.gps_recovery import FodGpsMemory, point_matches_recovery_goal
from autolabor_fod_control.visual_servo import PixelDetection


def load_node(name, filename):
    spec = importlib.util.spec_from_file_location(
        name, Path(__file__).resolve().parents[1] / 'scripts' / filename)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


MODE = load_node('goal_matching_mode', 'fod_navigation_mode_manager.py')
VISUAL = load_node('goal_matching_visual', 'fod_visual_servo_node.py')


def observation(identity=1, x=4., y=0., valid=True):
    d = FodDetection()
    d.track_id, d.class_name, d.class_id, d.confidence = identity, 'Metal', 0, .9
    u, v = 635 - 523*y/x, 366 + 523*.45/x
    d.bbox.x_offset, d.bbox.y_offset = round(u)-10, round(v)-10
    d.bbox.width, d.bbox.height = 20, 20
    d.anchor_px.x, d.anchor_px.y = u, v+10
    d.depth_valid = valid
    d.depth_m = x if valid else 0.
    d.range_m = math.sqrt(x*x+y*y+.45**2) if valid else 0.
    return d


class GoalMatchingTest(unittest.TestCase):
    def setUp(self):
        n = self.node = MODE.FodNavigationModeManager.__new__(MODE.FodNavigationModeManager)
        n.lock = threading.RLock()
        n.gps_fallback_enabled, n.recovery_armed = True, True
        n.mode = MODE.GPS_ACTIVE
        n.detection_stamp = None
        n.allowed_class_names, n.min_confidence = {'Metal', 'Plastic'}, .12
        n.select_nearest_by_depth = True
        n.fod_gps_memory = FodGpsMemory(frames=3)
        n.fod_gps_point, n.fod_reference_goal = None, None
        n.fod_approach_started = False
        n.gps_pose, n.gps_origin = (0., 0., 'camera_init'), (30.3, 104.3, 0.)
        n.gps_pose_yaw, n.latest_linear_x = 0., 0.
        n.latest_odom_receipt, n.odom_timeout_sec = MODE.time.monotonic(), .6
        n.arbiter = MODE.CommandArbiter(.5)
        n.gps_route = dict(active=True, paused=False, route_id='original',
                           frame_id='camera_init', final_x=4.2, final_y=0.)
        n.recovery_generation, n.recovery_radius_m = 0, 10.
        n.vehicle_footprint = [[.8,.4],[.8,-.4],[-.8,-.4],[-.8,.4]]
        n._recovery_distance_locked = mock.Mock(return_value=4.2)
        n._maybe_start_recovery = mock.Mock()
        n._maybe_fallback_to_gps = mock.Mock()
        n._publish_zero_locked = mock.Mock()
        n.camera_info = CameraInfo()
        n.camera_info.header.frame_id = 'optical'
        n.camera_info.width, n.camera_info.height = 1280, 720
        n.camera_info.P = [523.,0.,635.,0.,0.,523.,366.,0.,0.,0.,1.,0.]
        tf = TransformStamped()
        tf.transform.translation.z = .45
        q = tf.transform.rotation
        q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
        n.tf_buffer = mock.Mock()
        n.tf_buffer.lookup_transform.return_value = tf
        n.recovery_sweep_ready = True
        n.recovery_cancel_requested = threading.Event()
        n.gps_fallback_ack = threading.Event()
        patcher = mock.patch.object(MODE.rospy, 'loginfo_throttle')
        self.addCleanup(patcher.stop)
        patcher.start()

    def feed(self, detections, stamp):
        msg = FodDetectionArray()
        msg.header.stamp, msg.header.frame_id = rospy.Time.from_sec(stamp), 'optical'
        msg.image_width, msg.image_height = 1280, 720
        msg.detections = detections
        self.node._detections_cb(msg)

    def lock(self):
        for i in range(3):
            self.feed([observation()], 1+i*.04)
        self.assertIsNotNone(self.node.fod_gps_point)

    def test_five_metre_radius_is_2d_and_inclusive(self):
        self.assertTrue(point_matches_recovery_goal((7., 4., 8.), (4., 0.)))
        self.assertFalse(point_matches_recovery_goal((9.00001, 0., 0.), (4., 0.)))
        self.assertFalse(point_matches_recovery_goal((8., 4., 0.), (4., 0.)))
        self.assertFalse(point_matches_recovery_goal((math.nan, 0.), (4., 0.)))
        # The detection from pt5 attempt 9 was about 4.91 m from its goal.
        self.assertTrue(point_matches_recovery_goal(
            (42.66105072483355, 38.41302735503278),
            (42.847302776709846, 43.315861020721336)))

    def test_closer_side_target_never_locks_slows_gps_or_becomes_fallback(self):
        self.node.gps_route['final_x'] = 7.2
        for i in range(12):
            self.feed([observation(231, 2., -1.)], 1+i*.04)
        self.assertIsNone(self.node.fod_gps_point)
        self.assertFalse(self.node.fod_approach_started)
        self.assertFalse(self.node._has_fod_locked())
        self.assertFalse(self.node._prepare_gps_fallback_locked())
        self.assertTrue(self.node.gps_route['active'])
        self.assertEqual(self.node.mode, MODE.GPS_ACTIVE)

    def test_near_goal_target_wins_even_with_closer_side_target(self):
        self.node.gps_route['final_x'] = 7.2
        for i in range(3):
            self.feed([observation(231, 2., -1.), observation()], 1+i*.04)
        self.assertEqual(self.node.fod_gps_point['track_id'], 1)
        self.assertTrue(self.node.fod_approach_started)
        self.assertAlmostEqual(self.node.fod_gps_point['fod_x'], 4.)

    def test_multiple_in_radius_prefer_nearest_to_camera_then_keep_lock(self):
        for i in range(3):
            self.feed([observation(), observation(2, x=3.7, y=.3)], 1+i*.04)
        self.assertEqual(self.node.fod_gps_point['track_id'], 2)
        self.assertIn('圈内 2 个', self.node.fod_gps_reason)
        self.feed([observation(), observation(3, x=3.4, y=-.3), observation(2, x=3.7, y=.3)], 1.2)
        self.assertEqual(self.node.fod_gps_point['track_id'], 2)

    def test_group_slows_gps_on_entry_without_detections_and_releases_for_new_goal(self):
        n = self.node
        n._new_verification(grouped=True)
        del n._maybe_start_recovery  # Exercise the actual proximity callback.
        n.shutdown_event = threading.Event()
        n.proximity_worker_started = n.sweep_start_requested = False
        n.arbiter = MODE.CommandArbiter(.5)
        n.command_source, n.cmd_pub = MODE.GPS_SOURCE, mock.Mock()

        def output(speed, turn):
            n.arbiter.update(n.command_source, speed, turn, MODE.time.monotonic())
            n._publish_command()
            command = n.cmd_pub.publish.call_args.args[0]
            return command.linear.x, command.angular.z

        with mock.patch.object(MODE.threading, 'Thread') as sweep:
            for distance in (4.51, 4.5):
                n._recovery_distance_locked.return_value = distance
                n._maybe_start_recovery()
                self.assertEqual(output(1.2, .4), (1.2, .4))
            sweep.assert_not_called()
            n._recovery_distance_locked.return_value = 4.49
            n._maybe_start_recovery()
            sweep.assert_called_once()
            self.assertFalse(n._has_fod_locked())
            self.assertEqual(output(1.2, .4), (.6, .2))
            self.assertEqual(output(.3, .1), (.3, .1))
            self.assertEqual(output(0., 0.), (0., 0.))

            n._recovery_distance_locked.return_value = 4.51
            n._maybe_start_recovery()
            self.assertEqual(output(1.2, .4), (.6, .2))
            n._gps_route_cb(String(data=json.dumps(dict(n.gps_route, route_id='new'))))
            self.assertEqual(output(1.2, .4), (1.2, .4))

    def test_airpot_main_first_frame_uses_range_not_heading_or_image_centre(self):
        n = self.node
        n._new_verification(grouped=True)
        n._recovery_distance_locked.return_value = 4.49
        n.gps_pose_yaw = math.radians(110.)
        n.latest_linear_x = -.15
        n.arbiter.update(MODE.GPS_SOURCE, -.25, 0., MODE.time.monotonic())
        self.feed([observation(11, x=3.), observation(12, x=2., y=1.)], 1.)
        self.assertEqual(n._group_handoff_target_locked().track_id, 12)
        self.assertIsNone(n.fod_gps_point)
        n.gps_pose_yaw = math.pi
        self.feed([], 1.1)
        self.assertEqual(n._group_handoff_target_locked().track_id, 12)
        self.assertTrue(n.fod_approach_started)

    def test_airpot_main_prepares_sweep_on_entry_without_a_frontal_box(self):
        n = self.node
        n._new_verification(grouped=True)
        del n._maybe_start_recovery
        n.gps_pose_yaw = math.pi
        n.shutdown_event = threading.Event()
        n.sweep_start_requested = n.proximity_worker_started = False
        with mock.patch.object(MODE.threading, 'Thread') as worker:
            n._recovery_distance_locked.return_value = 4.51
            n._maybe_start_recovery()
            worker.assert_not_called()
            n._recovery_distance_locked.return_value = 4.49
            n._maybe_start_recovery()
            worker.assert_called_once()
            self.assertTrue(n.fod_approach_started)
            self.assertFalse(n._has_fod_locked())

    def test_group_first_frame_holds_gps_and_hands_same_target_to_servo(self):
        n = self.node
        n._new_verification(grouped=True)
        n.direct_recovery, n.retain_gps_route = False, True
        n.target_loss_grace_sec = 1.
        n._recovery_distance_locked.return_value = 4.49
        n.sweep_start_requested, n.recovery_sweep_ready = False, False
        n.proximity_worker_started = True
        n.transition_lock, n.shutdown_event = threading.Lock(), threading.Event()
        n.command_source, n.visual_state = MODE.GPS_SOURCE, 'DISABLED'
        n.arbiter = MODE.CommandArbiter(.5)
        n.cmd_pub, n._publish_status = mock.Mock(), mock.Mock()
        del n._publish_zero_locked  # Exercise the actual command output, using a fake publisher.
        n._output_route_error = mock.Mock(return_value='')
        n._pause_navigation_route = mock.Mock(return_value=(True, 'paused'))
        n._cancel_all_move_base_goals = mock.Mock()
        n.visual_enable_service = '/fod_visual_servo/set_enabled'
        n._call_set_bool = mock.Mock(return_value=(True, 'enabled'))

        def start_sweeper(enabled):
            self.assertTrue(enabled)
            self.feed([observation(9, x=4.), observation(7, x=3.6)], 1.)
            self.assertIsNone(n.fod_gps_point)  # The GPS memory still needs stable frames.
            self.assertTrue(n._has_fod_locked())
            n.arbiter.update(MODE.GPS_SOURCE, .6, .2, MODE.time.monotonic())
            n._publish_command()
            cmd = n.cmd_pub.publish.call_args.args[0]
            self.assertEqual((cmd.linear.x, cmd.angular.z), (0., 0.))
            self.feed([], 3.)  # Only one qualifying frame during the hydraulic operation.
            return True, 'ready'

        def while_braking():
            self.feed([observation(99, x=3.0, y=.4)], 4.)
            self.feed([], 5.2)
            return True

        n._set_sweep = mock.Mock(side_effect=start_sweeper)
        n._wait_for_stopped_vehicle = mock.Mock(side_effect=while_braking)
        params = {}
        with mock.patch.object(MODE.rospy, 'set_param', side_effect=params.__setitem__):
            n._proximity_recovery_worker()
        self.assertEqual(n.mode, MODE.FOD_ACTIVE)
        n.arbiter.update(MODE.FOD_SOURCE, .7, .2, MODE.time.monotonic())
        n._publish_command()
        camera_command = n.cmd_pub.publish.call_args.args[0]
        self.assertEqual((camera_command.linear.x, camera_command.angular.z), (.7, .2))
        n._pause_navigation_route.assert_called_once_with(True)
        n._wait_for_stopped_vehicle.assert_called_once()
        n._call_set_bool.assert_called_once_with(n.visual_enable_service, True)
        self.assertEqual(params['/fod_visual_servo/preferred_track_id'], 7)
        self.assertEqual(params['/fod_visual_servo/preferred_target']['track_id'], 7)
        self.assertEqual(params['/fod_visual_servo/recovery_reference_goal']['route_id'], 'original')
        reference = params['/fod_visual_servo/recovery_reference_goal']
        self.assertTrue(reference['airpot_main_handoff'])
        self.assertNotIn('central_only', reference)
        self.assertNotIn('allow_group_search', reference)

        vis = self.handoff_servo(params)
        vis._group_candidates = mock.Mock(side_effect=AssertionError('unexpected extra pickup screen'))
        self.assertEqual(vis.machine.config.acquire_frames, 1)
        self.assertEqual(vis.machine_config.acquire_frames, 3)
        self.feed_servo(vis, 1, ())
        self.feed_servo(vis, 4, ())
        self.assertEqual(vis.phase, 'ACQUIRE')
        nearer = replace(vis.preferred_target, track_id=99, depth_m=2.5, range_m=2.6)
        self.feed_servo(vis, 12, (nearer, vis.preferred_target))
        self.assertEqual(vis.phase, 'APPROACH')
        self.assertEqual(vis.machine.locked.track_id, 7)
        vis._start_approach_odometry.assert_called_once()

    def handoff_servo(self, params):
        n = self.node
        vis = VISUAL.FodVisualServoNode.__new__(VISUAL.FodVisualServoNode)
        vis.sensor_lock = threading.Lock()
        vis.latest_camera = SimpleNamespace(frame_id='optical', projection=n.camera_info.P)
        vis.steering_tf_buffer = n.tf_buffer
        vis.expected_base_frame = 'base_link'
        vis.normal_blind_distances = (.8, .9)
        vis.association_config = VISUAL.AssociationConfig()
        vis.machine_config = VISUAL.TargetMachineConfig(acquire_frames=3, select_nearest_by_depth=True)
        with mock.patch.object(VISUAL.rospy, 'get_param',
                               side_effect=lambda key, default: params.get('/fod_visual_servo/' + key[1:], default)):
            vis._configure_recovery_profile()
        vis.phase, vis.target_u_px, vis.approach_path_m = 'ACQUIRE', 640., 0.
        vis.min_acquire_anchor_v_fraction, vis.max_acquire_anchor_v_fraction = 0., 1.
        vis.acquire_max_abs_horizontal_error, vis.min_confidence = .85, .12
        vis._start_approach_odometry = mock.Mock()
        return vis

    def feed_servo(self, vis, seq, observations):
        candidates = tuple(d for d in observations if d.confidence >= vis.min_confidence)
        stamp = 6. + .04 * seq
        frame = VISUAL.DetectionFrame(seq, stamp, stamp, 1280, 720, observations, candidates)
        vis._take_detection_events = mock.Mock(return_value=[frame])
        vis._process_detection_events()

    def test_group_can_replace_lost_handoff_only_with_a_qualified_current_goal_detection(self):
        seed = PixelDetection(0, 'Soft', .15, 1066, 385, 100, 21, 1116, 405,
                              track_id=130, depth_valid=True, depth_m=2.15, range_m=2.92)
        reference = dict(route_id='original', frame_id='camera_init', x=5.82, y=0.,
                         vehicle_footprint=self.node.vehicle_footprint)
        params = {'/fod_visual_servo/group_profile': True, '/fod_visual_servo/preferred_track_id': 130,
                  '/fod_visual_servo/preferred_target': vars(seed), '/fod_visual_servo/recovery_reference_goal': reference}
        vis = self.handoff_servo(params)
        target = PixelDetection(0, 'Metal', .7, 545, 424, 12, 12, 551, 436,
                                track_id=142, depth_valid=True, depth_m=1.5, range_m=1.53)
        bad_depth = replace(seed, depth_valid=False, depth_m=0., range_m=0.)
        outside_goal = replace(seed, track_id=220, depth_m=.86, range_m=1.2)
        self.feed_servo(vis, 1, (bad_depth, replace(target, confidence=.01), replace(target, track_id=0),
                                 replace(target, range_m=6.1), outside_goal))
        self.assertEqual(vis.phase, 'ACQUIRE')
        # The camera and base transforms can put an in-goal candidate inside the chassis.
        body = TransformStamped()
        body.transform.rotation = self.node.tf_buffer.lookup_transform.return_value.transform.rotation
        body.transform.translation.x = -1.1
        world = self.node.tf_buffer.lookup_transform.return_value
        vis.steering_tf_buffer.lookup_transform.side_effect = lambda dst, *_: body if dst == 'base_link' else world
        self.feed_servo(vis, 4, (target,))
        self.assertEqual(vis.phase, 'ACQUIRE')
        vis.steering_tf_buffer.lookup_transform.side_effect = None
        self.feed_servo(vis, 7, ())
        farther = replace(target, track_id=143, depth_m=3., range_m=3.1)
        self.feed_servo(vis, 14, (bad_depth, farther, target))
        self.assertEqual(vis.phase, 'APPROACH')
        self.assertEqual(vis.machine.locked.track_id, 142)
        vis._start_approach_odometry.assert_called_once()
        self.feed_servo(vis, 15, (target, replace(farther, range_m=1.2)))
        self.assertEqual(vis.machine.locked.track_id, 142)

        params['/fod_visual_servo/group_profile'] = False
        single = self.handoff_servo(params)
        self.assertEqual(single.machine.config.acquire_frames, 3)
        for seq in range(5):
            self.feed_servo(single, seq, (target,))
        self.assertEqual(single.phase, 'ACQUIRE')
        for seq, phase in ((5, 'ACQUIRE'), (6, 'ACQUIRE'), (7, 'APPROACH')):
            self.feed_servo(single, seq, (seed,))
            self.assertEqual(single.phase, phase)

    def test_group_only_accepts_qualified_frame_in_current_goal_area_and_attempt(self):
        n = self.node
        n._new_verification(grouped=True)
        n.gps_route['final_x'] = 7.2
        for stamp, distance in ((.9, 4.51), (1., 4.5)):
            n._recovery_distance_locked.return_value = distance
            self.feed([observation()], stamp)
            self.assertIsNone(n._group_handoff_target_locked())
        n._recovery_distance_locked.return_value = 4.49
        noisy = observation()
        noisy.confidence = .01
        self.feed([observation(0), observation(valid=False), observation(x=6.5),
                   observation(x=2.), noisy], 1.1)
        self.assertFalse(n._has_fod_locked())
        self.feed([observation()], 1.2)
        self.assertTrue(n._has_fod_locked())
        n._gps_route_cb(String(data=json.dumps(dict(n.gps_route, route_id='new'))))
        self.assertFalse(n._has_fod_locked())
        n.group_goal_wait_started, n.group_goal_wait_route_id = 10., 'new'
        n.gps_route.update(active=False, state='COMPLETE')
        self.feed([observation(8)], 1.3)
        self.assertEqual(n._group_handoff_target_locked().track_id, 8)
        n._new_verification(True)
        self.assertIsNone(n._group_handoff_target_locked())

    def test_single_point_still_requires_stable_gps_match_before_handoff(self):
        n = self.node
        n.target_loss_grace_sec = 1.
        self.feed([observation()], 1.)
        self.assertFalse(n._has_fod_locked())
        self.feed([observation()], 1.1)
        self.feed([observation()], 1.2)
        self.assertTrue(n._has_fod_locked())

    def test_group_timeout_keeps_last_nonempty_rejection_in_verification(self):
        n = self.node
        n.verification = n._new_verification(grouped=True)
        n.group_goal_wait_started, n.group_goal_wait_route_id = 100., 'original'
        n.transition_timeout_sec, n.proximity_worker_started = 12., False
        n.gps_route['final_x'] = 8.2
        self.feed([observation(x=3.0)], 1.)
        self.feed([], 2.)
        with mock.patch.object(MODE.threading, 'Thread'), mock.patch.object(MODE.rospy, 'logwarn') as warn:
            n._group_wait_tick(112.)
        self.assertEqual(n.verification.phase, 'INCONCLUSIVE')
        self.assertIn('相机未检出 FOD', n.verification.reason)
        self.assertIn('候选均超出下发点匹配半径', n.verification.reason)
        self.assertIn('匹配半径 5 米', n.verification.reason)
        self.assertIn('5.200 米', n.verification.reason)
        self.assertIn('清扫机构已就绪', n.verification.reason)
        self.assertEqual(warn.call_args.args[1], 'original')

    def test_unknown_depth_never_acquires_but_keeps_verified_target_visible(self):
        for i in range(3):
            self.feed([observation(valid=False)], .1+i*.04)
        self.assertIsNone(self.node.fod_gps_point)
        self.lock()
        old = dict(self.node.fod_gps_point)
        self.feed([observation(valid=False)], 1.2)
        self.assertAlmostEqual(self.node.fod_gps_memory.last_seen_stamp, 1.2)
        self.assertEqual(self.node.fod_gps_point, old)

    def test_same_id_outside_goal_cannot_refresh_visibility_or_refine_memory(self):
        self.node.gps_route['final_x'] = 8.2
        self.lock()
        old, seen = dict(self.node.fod_gps_point), self.node.fod_gps_memory.last_seen_stamp
        for i in range(4):
            self.feed([observation(x=3.1)], 2+i*.04)
        self.assertEqual(self.node.fod_gps_point, old)
        self.assertEqual(self.node.fod_gps_memory.last_seen_stamp, seen)

    def test_crossing_endpoint_is_not_clipped_to_the_object_radius(self):
        self.lock()
        self.feed([], 3.)
        self.assertTrue(self.node._prepare_gps_fallback_locked())
        self.assertAlmostEqual(self.node.gps_fallback_target['goal_x'], 4.8)
        self.assertEqual(self.node.fod_reference_goal['x'], 4.2)

    def test_paused_route_keeps_original_reference_for_visual_tracking(self):
        self.lock()
        self.node.mode, self.node.recovery_armed = MODE.FOD_ACTIVE, False
        self.node.gps_route['paused'] = True
        self.feed([observation()], 1.2)
        self.assertEqual(self.node.fod_reference_goal['x'], 4.2)
        self.assertAlmostEqual(self.node.fod_gps_memory.last_seen_stamp, 1.2)

    def test_loss_during_visual_acquisition_uses_verified_memory_after_grace(self):
        self.lock()
        self.node.mode, self.node.recovery_armed = MODE.FOD_ACTIVE, False
        self.node.visual_state = 'ACQUIRE'
        self.node.target_loss_grace_sec = 1.
        self.node.proximity_worker_started = False
        self.node.detection_stamp = 1.5
        with mock.patch.object(MODE.threading, 'Thread') as worker:
            MODE.FodNavigationModeManager._maybe_fallback_to_gps(self.node)
            worker.assert_not_called()
            self.node.detection_stamp = 2.2
            MODE.FodNavigationModeManager._maybe_fallback_to_gps(self.node)
            self.assertEqual(self.node.mode, MODE.ENTERING_GPS_RECOVERY)
            self.assertAlmostEqual(self.node.gps_fallback_target['goal_x'], 4.8)
            worker.return_value.start.assert_called_once()

    def test_replacement_goal_clears_previous_fod_and_reference(self):
        self.lock()
        route = dict(self.node.gps_route, route_id='next', final_x=10.)
        self.node._gps_route_cb(String(data=json.dumps(route)))
        self.assertIsNone(self.node.fod_gps_point)
        self.assertIsNone(self.node.fod_reference_goal)
        for i in range(3):
            self.feed([observation()], 2+i*.04)
        self.assertIsNone(self.node.fod_gps_point)
        self.assertFalse(self.node.fod_approach_started)

    def test_frame_mismatch_or_missing_final_goal_leaves_gps_in_control(self):
        for changes in ({'frame_id':'other'}, {'final_x':None}, {'active':False}):
            with self.subTest(changes=changes):
                self.setUp()
                self.node.gps_route.update(changes)
                for i in range(3):
                    self.feed([observation()], 1+i*.04)
                self.assertIsNone(self.node.fod_gps_point)
                self.assertFalse(self.node.fod_approach_started)
                self.assertEqual(self.node.mode, MODE.GPS_ACTIVE)

    def test_old_detection_cannot_commit_after_route_replacement(self):
        tf = self.node.tf_buffer.lookup_transform.return_value
        def replace_route(*args):
            self.node.recovery_generation += 1
            self.node.gps_route = dict(self.node.gps_route, route_id='next', final_x=8.)
            return tf
        self.node.tf_buffer.lookup_transform.side_effect = replace_route
        self.feed([observation()], 1.)
        self.assertIsNone(self.node.fod_reference_goal)
        self.assertIsNone(self.node.fod_gps_point)

    def test_visual_tracking_rejects_same_id_at_wrong_location(self):
        node = VISUAL.FodVisualServoNode.__new__(VISUAL.FodVisualServoNode)
        node.sensor_lock = threading.Lock()
        node.recovery_reference_goal = dict(frame_id='camera_init', x=8.2, y=0.)
        node.latest_camera = SimpleNamespace(frame_id='optical', projection=self.node.camera_info.P)
        node.steering_tf_buffer = self.node.tf_buffer
        observations = []
        for msg in (observation(x=3.7), observation(x=3.1), observation(valid=False)):
            observations.append(PixelDetection(msg.class_id, msg.class_name, msg.confidence,
                msg.bbox.x_offset,msg.bbox.y_offset,msg.bbox.width,msg.bbox.height,
                msg.anchor_px.x,msg.anchor_px.y,track_id=msg.track_id,
                depth_valid=msg.depth_valid,depth_m=msg.depth_m,range_m=msg.range_m))
        frame = VISUAL.DetectionFrame(1, 1., 1., 1280, 720, tuple(observations), tuple(observations))
        filtered = node._filter_goal_observations(frame)
        self.assertEqual(filtered.observations, (observations[0], observations[2]))
        self.assertEqual(filtered.candidates, filtered.observations)
        node.recovery_reference_goal = None
        self.assertIs(node._filter_goal_observations(frame), frame)


if __name__ == '__main__':
    unittest.main()
