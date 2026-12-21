"""New grouped profile against actual callbacks; no ROS master or motion."""
import threading
from types import SimpleNamespace as Obj
import unittest
from unittest import mock

# catkin's nosetests -P omits the sibling callback fixtures from sys.path.
import sys
from pathlib import Path
if str(Path(__file__).parent.resolve()) not in sys.path:
    sys.path.insert(0, str(Path(__file__).parent.resolve()))

import test_direct_recovery as direct
import test_recovery_verification as verification
from test_remote_pause import VISUAL
from autolabor_fod_msgs.msg import FodDetection, FodDetectionArray
from autolabor_fod_control.visual_servo import TargetMachineConfig, TargetPhaseMachine, PixelDetection

MODE = direct.MODE


class GroupProfileTests(unittest.TestCase):
    setUp = direct.DirectRecoveryTest.setUp

    def test_profile_is_one_shot_and_manual_recovery_retains_old_settings(self):
        self.assertTrue(self.n._set_group_profile_cb(Obj(data=True)).success)
        self.n._set_sweep.assert_not_called()
        with mock.patch.object(MODE.rospy,'get_param',return_value=0.):
            self.assertTrue(self.n._set_fod_enabled_cb(Obj(data=True)).success)
        self.assertEqual(self.n.recovery_radius_m, 4.5)
        self.assertEqual(self.n.verification.distance_m,1.)
        self.assertEqual(self.n.verification_roi,(.25,.50,.75,.95))
        self.assertFalse(self.n.group_profile_pending)
        self.n.recovery_armed=False
        with mock.patch.object(MODE.rospy,'get_param',return_value=0.):
            self.assertTrue(self.n._set_fod_enabled_cb(Obj(data=True)).success)
        self.assertFalse(self.n.group_profile)
        self.assertEqual(self.n.recovery_radius_m,10.)
        self.assertEqual(self.n.verification.distance_m,1.5)
        self.assertEqual(self.n.verification_roi,(0.,.5,1.,1.))

    def test_group_forces_verification_but_does_not_change_manual_preference(self):
        self.n.verification_enabled=False
        self.n._set_group_profile_cb(Obj(data=True))
        with mock.patch.object(MODE.rospy,'get_param',return_value=0.):
            self.n._set_fod_enabled_cb(Obj(data=True))
        self.assertTrue(self.n.verification_this_run)
        self.assertFalse(self.n.verification_enabled)

    def test_gps_arrival_without_visual_recovery_cannot_pass(self):
        self.n.verification=self.n._new_verification(True)
        self.n.verification_this_run=True
        self.n._recovery_finished_locked('GPS arrival')
        self.assertEqual(self.n.mode,'FOD_COMPLETE_STOP')
        self.assertEqual(self.n.verification.phase,'INCONCLUSIVE')

    def test_visual_completion_prepares_reverse_only_once(self):
        self.n.verification=self.n._new_verification(True)
        self.n.verification_this_run=True
        self.n.group_visual_engaged=True
        self.n._recovery_finished_locked('visual crossing complete')
        self.assertEqual(self.n.mode,'FOD_VERIFY')
        self.assertEqual(self.n.verification.phase,'PREPARING')
        self.assertEqual(self.n.verification.distance_m,1.)

    def test_group_cannot_fall_back_to_old_point_eight_gps_crossing(self):
        self.n.group_profile=True
        self.n.fod_gps_point={'fod_x':4.,'fod_y':0.}
        self.n.fod_reference_goal={'x':4.,'y':0.}
        self.n.recovery_sweep_ready=True
        self.assertFalse(self.n._prepare_gps_fallback_locked())

    def test_roi_residual_inside_fails_outside_passes_with_valid_frames(self):
        self.check_reinspection(airport=False)

    def test_airport_rejected_tracks_still_count_in_reinspection(self):
        self.check_reinspection(airport=True)

    def test_airpot_main_retries_central_residual_and_ignores_side_only(self):
        self.check_reinspection(airport=False, stable=True)

    def check_reinspection(self, airport, stable=False):
        # Full-frame pixels. Only overlapping boxes count, including the three
        # newly covered strips. Touching an edge from outside is insufficient.
        cases = (
            (600,500,True,30,'FOD_REMAINS'),
            (100,500,False,30,'PASSED'),
            (600,500,False,30,'FOD_REMAINS' if stable else 'INCONCLUSIVE'),
            (600,500,True,100,'FOD_REMAINS' if stable else 'INCONCLUSIVE'),
            (390,500,True,30,'FOD_REMAINS'),
            (853,500,True,30,'FOD_REMAINS'),
            (600,360,True,30,'FOD_REMAINS'),
            (290,500,True,30,'PASSED' if stable else 'INCONCLUSIVE'),
            (960,500,True,30,'PASSED' if stable else 'INCONCLUSIVE'),
            (600,330,True,30,'PASSED'),
            (600,684,True,30,'PASSED'),
        )
        for x,y,valid,width,expected in cases:
            with self.subTest(x=x,y=y,valid=valid,width=width):
                n=self.n
                n.airpot_main_handoff = stable
                n._new_verification(True)
                n.verification=verification.VerificationTest().observing()
                n.gps_fallback_enabled=False
                n.camera_info=Obj(P=[523.])
                n.allowed_class_names,n.min_confidence={'Metal'},.12
                n.select_nearest_by_depth=True
                start=n.verification.observe_started
                for i in range(1,46):
                    t=start+i*.05
                    msg=FodDetectionArray()
                    msg.header.stamp=MODE.rospy.Time.from_sec(t)
                    msg.image_width,msg.image_height=1280,720
                    d=FodDetection();d.class_name,d.confidence,d.track_id='Metal',.8,1
                    d.bbox.x_offset,d.bbox.y_offset=x,y;d.bbox.width,d.bbox.height=width,30
                    d.anchor_px.x,d.anchor_px.y=x+15,y+30
                    d.depth_valid=valid  # Missing depth must not erase residual evidence.
                    if valid:
                        d.depth_m,d.range_m=1.,1.1
                    msg.detections=[d]
                    with mock.patch.object(MODE.rospy.Time,'now',return_value=msg.header.stamp), \
                            mock.patch.object(MODE.time,'monotonic',return_value=t):
                        if airport:
                            n._airport_frame_cb(Obj(raw=msg, rejected_track_ids=[1]))
                            self.assertFalse(n.fod_target_present)
                        else:
                            n._detections_cb(msg)
                    n.verification.image(t,t)
                    n.verification.motion((-1.5,0.,0.,'odom',t),0.,t,t)
                self.assertEqual(n.verification.phase,expected)
                self.assertEqual(n.verification.review_required,expected=='INCONCLUSIVE')

    def test_valid_image_outside_inspection_region_cannot_hide_black_region(self):
        import cv2
        import numpy as np
        n=self.n
        n._new_verification(True)
        n.verification=Obj(phase='OBSERVING',image=mock.Mock())
        n.verification_roi_top,n.verification_roi_bottom=.5,1.
        pixels=np.tile(np.arange(100,dtype=np.uint8),(100,1))
        pixels[50:95,25:75]=0
        msg=Obj(header=Obj(stamp=MODE.rospy.Time.from_sec(10.)),data=cv2.imencode('.png',pixels)[1].tobytes())
        with mock.patch.object(MODE.rospy.Time,'now',return_value=MODE.rospy.Time.from_sec(10.1)):
            n._verification_image_cb(msg)
        self.assertFalse(n.verification.image.call_args[0][2])

    def test_near_goal_arrival_waits_for_visual_and_times_out_as_unknown(self):
        n=self.n
        n.verification=n._new_verification(True)
        n.verification_this_run=n.recovery_armed=True
        n.proximity_worker_started=False;n.transition_timeout_sec=12.
        n.gps_route=dict(active=True,route_id='same')
        route=dict(active=False,state='COMPLETE',route_id='same',final_x=0.,final_y=0.,frame_id='odom')
        import json
        with mock.patch.object(MODE.time,'monotonic',return_value=100.):
            n._gps_route_cb(Obj(data=json.dumps(route)))
        self.assertTrue(n.recovery_armed)
        self.assertEqual(n.mode,'GPS_ACTIVE')
        self.assertTrue(n._group_completed_goal_waiting(route))
        self.assertFalse(n._group_completed_goal_waiting(dict(route,route_id='other')))
        with mock.patch.object(MODE.threading,'Thread') as thread:
            n._group_wait_tick(111.)
            self.assertTrue(n.recovery_armed);thread.assert_not_called()
            n._group_wait_tick(113.)
            self.assertFalse(n.recovery_armed);thread.assert_called_once()
        self.assertEqual(n.verification.phase,'INCONCLUSIVE')

    def test_lost_locked_target_outside_old_region_commits_group_crossing_only(self):
        for grouped,expected in ((True,'BLIND_ADVANCE'),(False,'TRACK_WAIT')):
            with self.subTest(grouped=grouped):
                n=VISUAL.FodVisualServoNode.__new__(VISUAL.FodVisualServoNode)
                n.group_profile=grouped
                n.recovery_reference_goal=None
                n.machine_config=TargetMachineConfig(acquire_frames=3,recovery_region_top_fraction=.9)
                n.machine=TargetPhaseMachine(n.machine_config)
                n.phase='ACQUIRE';n.target_u_px=640.;n.approach_path_m=0.
                n._start_approach_odometry=mock.Mock();n._start_blind_measurement=mock.Mock();n._hard_stop=mock.Mock()
                n._filter_goal_observations=lambda f:f
                n._acquisition_candidates=lambda f:(f.observations,'')
                d=PixelDetection(0,'Metal',.9,625,400,30,30,640,430,track_id=1)
                frames=[Obj(error='',observations=(d,),width=1280,height=720,stamp_sec=t) for t in (1.,1.1,1.2)]
                frames.extend(Obj(error='',observations=(),width=1280,height=720,stamp_sec=t) for t in (1.3,1.8))
                n._take_detection_events=lambda:frames
                n._process_detection_events()
                self.assertEqual(n.phase,expected)
                self.assertEqual(n._start_blind_measurement.call_count,1 if grouped else 0)


if __name__=='__main__':unittest.main()
