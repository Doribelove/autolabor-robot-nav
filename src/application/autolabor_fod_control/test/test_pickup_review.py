"""FOD-102 group regressions at the real callback boundaries. Never start ROS."""
from collections import deque
import json
import math
import threading
import time
import unittest
from dataclasses import replace
from types import SimpleNamespace as Obj
from unittest import mock

# catkin's nosetests -P omits the sibling callback fixtures from sys.path.
import sys
from pathlib import Path
if str(Path(__file__).parent.resolve()) not in sys.path:
    sys.path.insert(0, str(Path(__file__).parent.resolve()))

import test_direct_recovery as direct
import test_goal_target_matching as goal
from autolabor_fod_control.pickup_review import (
    approach_view, displacement, screen, loss_warning, predicted_travel, REVIEW_STATE,
)

V, M = goal.VISUAL, direct.MODE


def box(identity, x, y, width, height, z):
    return V.PixelDetection(0, 'Metal', .8, x, y, width, height,
                            x + width/2, y + height, identity, True, z, z + .05)


class PickupTest(unittest.TestCase):
    def setUp(self):
        goal.GoalMatchingTest.setUp(self)
        self.node.airpot_main_handoff = False

    handoff_servo = goal.GoalMatchingTest.handoff_servo
    feed_servo = goal.GoalMatchingTest.feed_servo
    feed = goal.GoalMatchingTest.feed

    def servo(self, seed):
        ref = dict(route_id='test', frame_id='camera_init', x=2., y=0.,
                   vehicle_footprint=self.node.vehicle_footprint)
        n = self.handoff_servo({'/fod_visual_servo/group_profile': True,
                                '/fod_visual_servo/preferred_track_id': seed.track_id,
                                '/fod_visual_servo/preferred_target': vars(seed),
                                '/fod_visual_servo/recovery_reference_goal': ref})
        n.machine_config = replace(n.machine.config, recovery_loss_grace_sec=1.)
        n.machine = V.TargetPhaseMachine(n.machine_config)
        n._hard_stop, n._publish_status, n._start_blind_measurement = mock.Mock(), mock.Mock(), mock.Mock()
        return n

    def test_reverse_or_large_error_defers_handoff_and_drops_the_previous_seed(self):
        n = self.node
        n._new_verification(grouped=True)
        self.feed([goal.observation(13)],1.)
        self.assertEqual(n._group_handoff_target_locked().track_id,13)
        n.latest_linear_x = -.12
        self.feed([goal.observation(14)],1.1)
        self.assertIsNone(n._group_handoff_target_locked())
        self.assertIn('倒车',n.group_view.hold_reason)
        n.latest_linear_x = 0.
        n.arbiter.update(M.GPS_SOURCE,-.2,0.,time.monotonic())
        self.feed([goal.observation(15)],1.2)
        self.assertFalse(n._has_fod_locked())
        n.arbiter.clear()
        n.gps_pose_yaw = math.radians(65.)
        self.feed([goal.observation(16)],1.3)
        self.assertFalse(n._has_fod_locked())
        self.assertIn('65°',n.group_view.hold_reason)
        n.gps_pose_yaw = math.radians(23.)
        self.feed([],1.4)
        self.assertFalse(n._has_fod_locked())
        self.feed([goal.observation(17)],1.5)
        self.assertEqual(n._group_handoff_target_locked().track_id,17)

    def test_close_stationary_bearing_reversal_needs_real_frontal_box(self):
        n = self.node
        n._new_verification(grouped=True)
        n.gps_route.update(final_x=-.3)
        n.latest_linear_x = .18
        self.feed([goal.observation(21,x=2.)],1.)
        self.assertFalse(n._has_fod_locked())
        n.latest_linear_x = 0.
        self.feed([goal.observation(22,x=2.,y=1.)],1.1)
        self.assertTrue(n.group_view.central_only)
        self.assertFalse(n._has_fod_locked())
        self.feed([goal.observation(23,x=2.)],1.2)
        self.assertEqual(n._group_handoff_target_locked().track_id,23)

    def test_real_reversal_and_frontal_exception_prefer_an_eligible_weak_box(self):
        n = self.node
        n._new_verification(grouped=True)
        for stamp, yaw, speed, requested in [(1.,166.88,-.383,-.816),(1.1,141.79,.049,.2)]:
            n.gps_pose_yaw = -math.radians(yaw)
            n.latest_linear_x = speed
            n.arbiter.update(M.GPS_SOURCE, requested, 0., time.monotonic())
            self.feed([goal.observation(18)], stamp)
            self.assertFalse(n._has_fod_locked())
        n.gps_route.update(final_x=.5)
        n.arbiter.clear()
        n.latest_linear_x = 0.
        small = goal.observation(20, x=1.6)
        small.confidence = .11
        self.feed([goal.observation(19,x=2.,y=1.),small],1.2)
        self.assertTrue(n.group_view.central_only)
        self.assertEqual(n._group_handoff_target_locked().track_id,20)

    def test_front_candidate_preferred_while_single_side_remains_eligible(self):
        n = self.node
        n._new_verification(grouped=True)
        side = goal.observation(61,x=1.7,y=1.)
        self.feed([side],1.)
        self.assertEqual(n._group_handoff_target_locked().track_id,61)
        n.fod_gps_memory.reset()
        n._new_verification(grouped=True)
        self.feed([side,goal.observation(62,x=2.5)],1.1)
        self.assertEqual(n._group_handoff_target_locked().track_id,62)

    def test_view_wrap_and_unchanged_slowdown_while_repositioning(self):
        view = approach_view(0.,0.,math.radians(179),-3.,-.05,.3,.3)
        self.assertLess(abs(view.error_deg),3.)
        self.assertFalse(view.hold_reason)
        n = self.node
        n._new_verification(grouped=True)
        del n._maybe_start_recovery
        n.shutdown_event = threading.Event()
        n.sweep_start_requested = n.proximity_worker_started = False
        n.gps_pose_yaw = math.pi
        with mock.patch.object(M.threading,'Thread') as sweep:
            n._maybe_start_recovery()
            self.assertTrue(n.fod_approach_started)
            sweep.assert_not_called()
            n.gps_pose_yaw = .25
            n._maybe_start_recovery()
            sweep.assert_called_once()

    def test_low_score_small_object_and_wider_capture_with_same_runtime_limit(self):
        # Weak 2.5 cm object and 12.9 cm stripe from separate 12/10 events.
        small = replace(box(1143,650,470,12,12,1.14),confidence=.102)
        stripe = replace(box(1477,319,445,55,19,1.23),confidence=.103)
        n = self.servo(small)
        self.feed_servo(n,1,(stripe,replace(small,confidence=.099)))
        self.assertEqual(n.phase,V.ACQUIRE)
        self.feed_servo(n,2,(small,))
        self.assertEqual(n.machine.locked.track_id,1143)
        n = self.servo(small)
        strong = box(141,625,440,18,17,1.9)
        self.feed_servo(n,1,(small,strong))
        self.assertEqual(n.machine.locked.track_id,141)
        side = box(33,74,500,12,15,1.2)
        n = self.servo(side)
        n.max_runtime_horizontal_error = .9
        self.feed_servo(n,1,(replace(side,anchor_u=42),))
        self.assertEqual(n.phase,V.ACQUIRE)
        self.feed_servo(n,2,(side,))
        self.assertEqual(n.machine.locked.track_id,33)

    def test_group_manager_small_confidence_matches_servo_only_for_acquisition(self):
        n = self.node
        d = goal.observation(x=1.6)
        d.confidence = .11
        self.feed([d],1.)
        self.assertIsNone(n.fod_gps_memory.last_detection)
        n._new_verification(grouped=True)
        self.feed([goal.observation(x=1.6,valid=False)],2.)
        self.assertIsNone(n._group_handoff_target_locked())
        self.feed([d],3.)
        self.assertEqual(n._group_handoff_target_locked().track_id,1)

    def test_fresh_precheck_frame_can_lock_immediately_but_old_frames_cannot(self):
        target = box(20,600,500,20,20,1.5)
        n = self.servo(target)
        n.session_detection_floor,n.session_source_floor,n.mode_started_monotonic = 10,9.8,9.75
        n.operator_disable_requested = threading.Event()
        f = V.DetectionFrame(11,9.95,9.9,1280,720,(target,),(target,))
        with mock.patch.object(V.rospy.Time,'now',return_value=V.rospy.Time.from_sec(10.)), \
                mock.patch.object(V.time,'monotonic',return_value=10.):
            for stale in (replace(f,sequence=10),replace(f,stamp_sec=9.79),replace(f,receipt_monotonic=9.4),
                          replace(f,stamp_sec=10.1),replace(f,error='invalid')):
                n._try_precheck_frame(stale)
                self.assertEqual(n.phase,V.ACQUIRE)
            n._try_precheck_frame(f)
        self.assertTrue(n.pickup_precheck_frame)
        self.assertEqual(n.phase,V.APPROACH)
        self.assertEqual(n.machine.locked.track_id,20)

    @staticmethod
    def airport_frame(stamp, boxes, rejected):
        msg = goal.FodDetectionArray()
        msg.header.stamp, msg.header.frame_id = V.rospy.Time.from_sec(stamp), 'optical'
        msg.image_width, msg.image_height = 1280, 720
        msg.model_sha256, msg.model_task = 'a' * 64, 'detect'
        msg.detections = boxes
        return Obj(raw=msg, rejected_track_ids=rejected)

    def test_airport_handoff_uses_current_frame_and_preserves_visibility(self):
        n = self.node
        n._new_verification(grouped=True)
        near = goal.observation(12, x=1.25)
        small = goal.observation(13, x=1.6)
        small.confidence = .11
        n._airport_frame_cb(self.airport_frame(1., [near, small], [12, 13]))
        self.assertFalse(n._has_fod_locked())
        self.assertFalse(n.fod_approach_started)
        self.assertSetEqual(n.visible_track_ids, {12, 13})
        self.assertIn('背景', n.fod_gps_reason)
        n._airport_frame_cb(self.airport_frame(1.1, [near, small], [12]))
        self.assertEqual(n._group_handoff_target_locked().track_id, 13)
        n._airport_frame_cb(self.airport_frame(1.15, [near], [12]))
        self.assertFalse(n.fod_target_present)
        self.assertEqual(n._group_handoff_target_locked().track_id, 13)
        for stamp in (1.2, 1.3, 1.4):
            n._airport_frame_cb(self.airport_frame(stamp, [small], [13]))
        self.assertEqual(n.fod_gps_point['track_id'], 13)
        self.assertAlmostEqual(n.fod_gps_memory.last_seen_stamp, 1.4)

    def test_airport_servo_only_filters_initial_lock_including_weak_candidates(self):
        n = self.servo(box(7, 625, 503, 20, 20, 1.6))
        n.expected_image_width, n.expected_image_height = 1280, 720
        n.expected_camera_frame, n.expected_model_sha256 = 'optical', 'a' * 64
        n.allowed_class_names = {'Metal'}
        n.last_detection_stamp, n.detection_sequence = None, 0
        n.detection_queue, n.pickup_frames = deque(maxlen=8), deque(maxlen=48)
        small = goal.observation(7, x=1.6)
        small.confidence = .11
        near = goal.observation(9, x=1.25)
        for stamp, excluded in ((1., [9, 7]), (1.1, [9]), (1.2, [9, 7])):
            n._airport_frame_cb(self.airport_frame(stamp, [near, small], excluded))
        for phase in (V.ACQUIRE, V.APPROACH, V.APPROACH):
            frame = n.detection_queue.popleft()
            self.assertEqual(len(frame.observations), 2)
            n._process_detection_events((frame,))
            self.assertEqual(n.phase, phase)
        self.assertEqual(n.machine.locked.track_id, 7)
        self.assertTrue(n.target_visible)
        self.assertEqual(n.machine.missing_frames, 0)
        self.assertEqual(len(n.pickup_frames), 3)

    def test_airport_cover_still_blocks_nested_hole(self):
        cover = box(1830, 398, 520, 151, 63, .74)
        hole = box(1846, 475, 571, 17, 13, .65)
        n = self.servo(cover)
        frame = V.DetectionFrame(1, 6., 6., 1280, 720, (cover, hole), (cover, hole),
                                 rejected_track_ids=(1830,))
        n._process_detection_events((frame,))
        self.assertEqual(n.phase, V.ACQUIRE)
        self.assertEqual([d['track_id'] for d in n.pickup_rejections], [1830, 1846])

    def test_airport_pixel_mode_still_checks_geometry_after_rejection(self):
        n = self.handoff_servo({})
        n.machine_config = replace(n.machine_config, select_nearest_by_depth=False)
        n.machine = V.TargetPhaseMachine(n.machine_config)
        n.acquire_max_abs_horizontal_error = .60
        boxes = (box(7, 610, 450, 18, 15, 1.2), box(8, 1100, 450, 18, 15, 1.2))
        for i in range(5):
            frame = V.DetectionFrame(i+1, 6.+.05*i, 6.+.05*i, 1280, 720, boxes, boxes,
                                     rejected_track_ids=(7,))
            n._process_detection_events((frame,))
            self.assertEqual(n.phase, V.ACQUIRE)

    def test_airport_direct_filters_only_before_lock(self):
        n = self.handoff_servo({})
        target = box(8, 610, 450, 18, 15, 1.2)
        for i in range(5):
            frame = V.DetectionFrame(i+1, 6.+.05*i, 6.+.05*i, 1280, 720, (target,), (target,),
                                     rejected_track_ids=(8,) if i in (0,4) else ())
            n._process_detection_events((frame,))
            self.assertEqual(n.phase, V.ACQUIRE if i < 3 else V.APPROACH)
        self.assertTrue(n.target_visible)

    def test_only_continuous_no_lock_prompts_search_not_a_stream_gap(self):
        target = box(22,610,450,18,15,1.2)
        for gap, found, allowed in ((False,False,True),(True,False,True),(False,True,True),(False,False,False)):
            n = self.servo(target)
            n.operator_disable_requested = threading.Event()
            n.recovery_reference_goal['allow_group_search'] = allowed
            for i in range(12):
                if gap and 3 <= i <= 6:
                    continue
                t = 6.+.2*i
                with mock.patch.object(V.time,'monotonic',return_value=t), \
                        mock.patch.object(V.rospy.Time,'now',return_value=V.rospy.Time.from_sec(t)):
                    self.feed_servo(n,i*5,(target,) if i==10 and found else ())
            expected = V.APPROACH if found else V.SEARCH_STATE if allowed and not gap else V.ACQUIRE
            self.assertEqual(n.phase,expected)
            n._start_blind_measurement.assert_not_called()

    def test_two_cover_replacements_and_nested_cavity(self):
        # Rounded, representative geometry from 1210_143358 attempts 6 and 7.
        for cover, target, nested in (
                (box(1551,606,610,167,70,.51), box(1528,441,412,21,18,1.72), ()),
                (box(1830,398,520,151,63,.74), box(1828,449,398,19,16,2.08),
                 (box(1846,475,571,17,13,.65),))):
            n = self.servo(cover)
            self.feed_servo(n, 1, (cover, target) + nested)
            self.assertEqual(n.machine.locked.track_id, target.track_id)
            self.assertFalse(n.pickup_score.reason)
            self.assertEqual([row['track_id'] for row in n.pickup_rejections],
                             [cover.track_id] + [r.track_id for r in nested])

    def test_short_history_does_not_require_more_frames(self):
        a = box(1,600,510,10,20,1.)
        b = replace(a, track_id=2, x=575)
        scores = screen((a,b), 523., lambda d: .25 if d == a else None)
        self.assertIn('移动', scores[a].reason)
        self.assertFalse(scores[b].reason)
        self.assertIsNone(scores[b].shift)
        self.assertIn('内参', screen((a,), 0., lambda d: None)[a].reason)

    def test_motion_subtracts_vehicle_travel_ignores_future_sample(self):
        a = box(1,630,510,10,20,2.)
        odom = [Obj(stamp_sec=1+i*.05, x=.05*i, y=0., yaw=0.,
                    frame_id='odom', child_frame_id='base_link') for i in range(11)]
        def shift(moving):
            frames = [V.DetectionFrame(i, t.stamp_sec, t.stamp_sec,1280,720,
                      (replace(a, depth_m=2.-(0 if moving else t.x)),), ()) for i,t in enumerate(odom)]
            return displacement(a,1.45,frames,odom,self.node.camera_info.P,(.96,0,.07),(.5,-.5,.5,-.5))
        self.assertAlmostEqual(shift(False), 0.)
        self.assertAlmostEqual(shift(True), .35)
        odom[5].frame_id = 'reset'
        self.assertIsNone(shift(True))

    def test_rejected_evidence_survives_empty_frames_but_allows_early_replacement(self):
        cover = box(91,500,470,110,60,1.1)
        for replacement in ((), (box(92,605,460,20,20,1.4),)):
            n = self.servo(cover)
            with mock.patch.object(V.time,'monotonic',return_value=5.):
                self.feed_servo(n,1,(cover,))
            with mock.patch.object(V.time,'monotonic',return_value=5.4):
                self.feed_servo(n,11,())
            with mock.patch.object(V.time,'monotonic',return_value=6.9):
                self.feed_servo(n,48,replacement)
            with mock.patch.object(V.time,'monotonic',return_value=7.1):
                self.feed_servo(n,53,replacement)
            if replacement:
                self.assertEqual(n.machine.locked.track_id,92)
            else:
                self.assertEqual(n.phase,REVIEW_STATE)
                n._hard_stop.assert_called()
                n._start_blind_measurement.assert_not_called()

    def test_far_loss_holds_then_recovers_same_id_or_requests_review(self):
        a = box(852,600,410,12,12,4.08)
        n = self.servo(a)
        self.feed_servo(n,1,(a,))
        self.feed_servo(n,2,())
        self.feed_servo(n,9,())
        self.assertTrue(n.pickup_hold)
        n._command_visual_approach()
        n._hard_stop.assert_called()
        self.feed_servo(n,10,(a,))
        self.assertFalse(n.pickup_hold)
        self.feed_servo(n,11,())
        self.feed_servo(n,37,())
        self.assertEqual(n.phase, REVIEW_STATE)
        self.assertIn('4.08',n.pickup_hint)
        n._start_blind_measurement.assert_not_called()

    def test_stable_real_empty_frames_retain_original_group_loss_behavior(self):
        a = box(1380,458,425,11,11,1.62)
        n = self.servo(a)
        n.recovery_reference_goal['airpot_main_handoff'] = True
        self.feed_servo(n,1,(a,))
        self.assertEqual(n.phase, V.APPROACH)
        n.latest_detection = n.last_locked_frame
        self.assertFalse(n._group_stream_interrupted())
        n._start_blind_measurement.assert_not_called()
        for i in (2,10):
            self.feed_servo(n,i,())
            self.assertFalse(getattr(n,'pickup_hold',False))
            self.assertEqual(n.phase, V.APPROACH)
        n._start_blind_measurement.assert_not_called()
        self.feed_servo(n,30,())
        n._start_blind_measurement.assert_called_once()
        self.assertEqual(n.phase,V.BLIND_ADVANCE)

    def test_detection_silence_is_neither_an_empty_frame_nor_a_crossing(self):
        a = box(1,600,610,30,45,.59)
        n = self.servo(a)
        self.feed_servo(n,1,(a,))
        n.latest_detection = n.last_locked_frame
        for age, stopped in ((.14,False),(.4,True),(.7,True)):
            t = n.latest_detection.stamp_sec + age
            with mock.patch.object(V.rospy.Time,'now',return_value=V.rospy.Time.from_sec(t)), \
                    mock.patch.object(V.time,'monotonic',return_value=t):
                self.assertEqual(n._group_stream_interrupted(),stopped)
        self.assertEqual(n.phase, REVIEW_STATE)
        n._start_blind_measurement.assert_not_called()
        n.phase = 'APPROACH'
        n.group_profile = False
        self.assertFalse(n._group_stream_interrupted())

    def test_near_loss_allows_only_one_measured_crossing(self):
        a = box(1,600,610,30,45,.59)
        n = self.servo(a)
        self.feed_servo(n,1,(a,))
        for seq in (2,15,28,32):
            self.feed_servo(n,seq,())
        n._start_blind_measurement.assert_called_once()
        self.assertFalse(n.pickup_hold)
        self.assertTrue(loss_warning(.59,1.,1.5))
        self.assertTrue(loss_warning(float('nan'),1.,1.))
        self.assertFalse(loss_warning(.8,1.,1.3))


class ReviewModeTest(unittest.TestCase):
    def setUp(self):
        direct.DirectRecoveryTest.setUp(self)
        n = self.n
        n.airpot_main_handoff = False
        n.person_last_stamp, n.person_sample = 0., None
        n.pickup_review_required = False
        n.group_profile = n.recovery_armed = True
        n._group_wait_tick = mock.Mock()
        for item in (mock.patch.object(M.rospy.Time,'now',return_value=M.rospy.Time.from_sec(10.)),
                     mock.patch.object(M.threading,'Thread')):
            self.thread = item.start()
            self.addCleanup(item.stop)

    def person(self,t,detected=True,available=True):
        self.n._person_cb(Obj(data=json.dumps(dict(stamp=t, detected=detected,available=available))))

    def test_airpot_main_recorded_person_sample_is_not_a_mission_result(self):
        n = self.n
        n.airpot_main_handoff = True
        before = (n.mode, n.command_source, n.recovery_armed, n.verification.phase)
        # Replay 13:03:19.395 relative to the mocked ROS clock.
        for t, detected in [(9.51, False), (9.78, True), (9.99, False)]:
            n._person_cb(Obj(data=json.dumps(dict(stamp=t, detected=detected,
                                                 available=True, confidence=.423 if detected else 0.))))
            self.assertEqual((n.mode, n.command_source, n.recovery_armed, n.verification.phase), before)
            self.assertFalse(n.pickup_review_required)
            self.assertIsNone(n._person_state_locked())
        self.thread.assert_not_called()

    def start_search(self):
        n = self.n
        n.gps_route = dict(active=True,paused=True,route_id='original',state='PAUSED')
        n.remote_paused = n.verification_emergency = False
        n.pickup_key,n.last_group_search_key = 'one/2',None
        n.mode, n.command_source = M.FOD_ACTIVE, M.FOD_SOURCE
        n.group_visual_engaged = n.gps_paused = n.recovery_sweep_ready = True
        n.recovery_armed = n.group_search_pending = False
        n.detection_stamp,n.detection_receipt = 9.95,time.monotonic()
        self.person(9.9,False)
        token = n.group_search_token = n._group_search_identity_locked()
        n._visual_state_cb(Obj(data=M.SEARCH_STATE))
        n._visual_state_cb(Obj(data=M.SEARCH_STATE))
        self.thread.assert_called_once()
        self.assertEqual(n.command_source,M.STOP_SOURCE)
        return token

    def test_group_lost_seed_during_braking_cannot_resume_another_route(self):
        n = self.n
        n.mode, n.command_source = M.ENTERING_FOD, M.STOP_SOURCE
        n.gps_route = dict(active=True, paused=True, route_id='replacement', state='PAUSED')
        n._return_to_gps = mock.Mock()
        ok, reason = n._resume_waiting_for_target()
        self.assertFalse(ok)
        self.assertIn('原路线', reason)
        self.assertTrue(n.pickup_review_required)
        n._return_to_gps.assert_not_called()
        n._pause_navigation_route.assert_not_called()
        self.assertEqual(n.command_source, M.STOP_SOURCE)

    def test_resume_original_once_armed_and_speed_limited_without_old_target(self):
        token = self.start_search()
        n = self.n
        def resume(paused):
            self.assertFalse(paused)
            self.assertEqual(n.command_source,M.STOP_SOURCE)
            n.gps_route.update(state='ACTIVE_FINAL',paused=False)
            return True,'resumed'
        n._pause_navigation_route.side_effect = resume
        n._group_search_worker(token)
        self.assertEqual(n.mode,M.GPS_ACTIVE)
        self.assertTrue(n.recovery_armed and n.fod_approach_started and n.recovery_sweep_ready)
        self.assertFalse(n.group_visual_engaged)
        self.assertIsNone(n.group_handoff_candidate)
        self.assertIsNone(n.fod_gps_point)
        self.assertEqual(n.group_search_floor,10.)
        self.assertEqual(n.last_group_search_key,'one/2')
        n._group_search_worker(token)
        n._pause_navigation_route.assert_called_once_with(False)
        n._stop_recovery_sweep.assert_not_called()
        n._recovery_finished_locked('GPS arrival only')
        self.assertEqual(n.verification.phase,'INCONCLUSIVE')

    def test_search_requires_original_active_route_and_no_people(self):
        n = self.n
        token = self.start_search()
        n.gps_route.update(state='COMPLETE',active=False)
        n._group_search_worker(token)
        self.assertTrue(n.pickup_review_required)
        n._pause_navigation_route.assert_not_called()

    def test_remote_pause_preempts_search_during_stopping(self):
        token = self.start_search()
        n = self.n
        def pause():
            n.remote_paused = True
            return True
        n._wait_for_stopped_vehicle.side_effect = pause
        n._group_search_worker(token)
        self.assertEqual(n.command_source,M.STOP_SOURCE)
        n._pause_navigation_route.assert_not_called()

    def test_change_route_in_resume_service_cannot_enable_gps(self):
        token = self.start_search()
        n = self.n
        def replace_route(paused):
            n.gps_route.update(route_id='other',state='ACTIVE_FINAL',paused=False)
            return True,'superseded'
        n._pause_navigation_route.side_effect = replace_route
        n._group_search_worker(token)
        self.assertEqual(n.command_source,M.STOP_SOURCE)
        self.assertTrue(n.pickup_review_required)
        self.assertFalse(n.allow_move_base_goals)

    def test_person_preempts_search(self):
        token = self.start_search()
        n = self.n
        def personnel():
            self.person(10.)
            return True
        n._wait_for_stopped_vehicle.side_effect = personnel
        n._group_search_worker(token)
        self.assertEqual(n.command_source,M.STOP_SOURCE)
        self.assertTrue(n.pickup_review_required)
        n._pause_navigation_route.assert_not_called()

    def test_revoke_ownership_before_cleanup_and_ignore_late_worker(self):
        n = self.n
        self.person(9.8)
        self.assertTrue(n.pickup_review_required)
        self.assertTrue(n.recovery_cancel_requested.is_set())
        self.assertFalse(n.recovery_armed)
        n._publish_zero_locked.assert_called()
        self.assertEqual(n.command_source,M.STOP_SOURCE)
        self.assertEqual(n.verification.phase,'INCONCLUSIVE')
        self.person(9.9,False)
        n._set_mode(M.FOD_ABORTED,'stale callback',M.STOP_SOURCE,False)
        self.assertEqual(n.mode,M.FOD_COMPLETE_STOP)
        n._publish_command()
        self.assertTrue(n._set_fod_enabled_cb(Obj(data=False)).success)
        self.thread.assert_called_once()
        self.assertFalse(n._return_to_gps('stale handoff', keep_sweep=True)[0])
        n._pause_navigation_route.assert_not_called()
        n._review_cleanup(n.recovery_generation)
        n._pause_navigation_route.assert_called_once_with(True)
        n._stop_recovery_sweep.assert_called_once()

    def test_review_reset_requires_explicit_goal_and_confirmed_cleanup(self):
        n = self.n
        self.person(9.8)
        self.person(9.9, False)
        n._stop_recovery_sweep.return_value = False
        self.assertFalse(n._return_to_gps('new goal',new_goal=True)[0])
        n._pause_navigation_route.assert_not_called()
        self.assertTrue(n.pickup_review_required)
        n._stop_recovery_sweep.return_value = True
        self.assertTrue(n._return_to_gps('new goal',new_goal=True)[0])
        self.assertFalse(n.pickup_review_required)
        self.assertEqual(n.mode,M.GPS_ACTIVE)

    def test_no_late_cleanup_against_new_generation(self):
        self.person(10.)
        self.n._review_cleanup(self.n.recovery_generation-1)
        self.n._cancel_all_move_base_goals.assert_not_called()

    def test_abort_during_verification(self):
        self.n.mode = M.FOD_VERIFY
        self.n.verification.phase = 'REVERSING'
        self.person(9.8)
        self.assertTrue(self.n.pickup_review_required)

    def test_visual_review_carries_detailed_reason_and_does_not_reverse(self):
        n = self.n
        n.mode = M.FOD_ACTIVE
        n._visual_state_cb(Obj(data=REVIEW_STATE))
        n._call_set_bool.return_value = (True, '现场复核：框 42 过宽')
        n._review_cleanup(n.recovery_generation)
        self.assertEqual(n.mode,M.FOD_COMPLETE_STOP)
        self.assertIn('42',n.pickup_hint)
        self.assertFalse(n.allow_move_base_goals)

    def test_unknown_stale_future_out_of_order_and_direct(self):
        n = self.n
        self.person(8.)
        self.person(10.5)
        self.person(9.6,'false')
        self.assertIsNone(n._person_state_locked())
        self.person(9.8,False)
        self.person(9.7)
        self.assertIs(n._person_state_locked(),False)
        self.person(9.9,False,False)
        self.assertIsNone(n._person_state_locked())
        n.group_profile = False
        self.person(10.)
        self.assertIs(n._person_state_locked(),True)
        self.assertFalse(n.pickup_review_required)
        self.thread.assert_not_called()

    def test_start_denied_if_already_positive(self):
        n = self.n
        n.recovery_armed = n.group_profile = False
        self.person(10.)
        n._set_group_profile_cb(Obj(data=True))
        with mock.patch.object(M.rospy, 'get_param', return_value='group/1'):
            result = n._set_fod_enabled_cb(Obj(data=True))
        self.assertEqual(n.pickup_key, 'group/1')
        self.assertFalse(result.success)
        self.assertIn('现场复核',result.message)
        self.assertTrue(n.pickup_review_required)

    def test_stop_prediction_has_no_command_path(self):
        n = self.n
        n.odom_timeout_sec,n.latest_linear_x = .4, .6
        self.assertAlmostEqual(n._stop_estimate_locked(.1), .155,places=3)
        self.assertIsNone(n._stop_estimate_locked(1.))
        self.assertIsNone(predicted_travel(-.1,True))
        n.mode,n.visual_state = M.FOD_ACTIVE,'BLIND_ADVANCE'
        self.assertAlmostEqual(n._stop_estimate_locked(0.), .40,places=2)
        n._publish_zero_locked.assert_not_called()

