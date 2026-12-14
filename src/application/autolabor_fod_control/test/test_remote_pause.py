"""Remote pause regressions against the real callbacks, without a ROS master."""
import importlib.util
from pathlib import Path
import threading
import time
from types import SimpleNamespace as Obj
import unittest
from unittest import mock

from autolabor_fod_control.mode_manager import CommandArbiter


def module(name, filename):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).resolve().parents[1]/'scripts'/filename)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


MODE = module('remote_mode_test', 'fod_navigation_mode_manager.py')
VISUAL = module('remote_visual_test', 'fod_visual_servo_node.py')


class ModePauseTest(unittest.TestCase):
    def setUp(self):
        self.n = n = MODE.FodNavigationModeManager.__new__(MODE.FodNavigationModeManager)
        n.lock, n.transition_lock, n.remote_command_lock = threading.RLock(), threading.Lock(), threading.Lock()
        n.remote_paused, n.remote_pause_started, n.remote_pause_revision = False, None, 0
        n.remote_resume_gps = n.remote_visual_paused = n.gps_paused = n.verification_emergency = False
        n.mode, n.command_source = MODE.GPS_ACTIVE, MODE.GPS_SOURCE
        n.gps_route = {'route_id':'retained', 'final_latitude':30., 'final_longitude':104.}
        n.visual_enable_service = '/fod_visual_servo/set_enabled'
        n._publish_zero_locked, n._publish_status, n._cancel_all_move_base_goals = mock.Mock(), mock.Mock(), mock.Mock()
        n._call_set_bool, n._pause_navigation_route = mock.Mock(return_value=(True,'ok')), mock.Mock(return_value=(True,'ok'))
        n._maybe_start_recovery = mock.Mock()
        n.arbiter = CommandArbiter(.5)

    def test_pause_and_resume_retains_current_target_without_resending(self):
        before = dict(self.n.gps_route)
        self.assertTrue(self.n._set_remote_paused_cb(Obj(data=True)).success)
        self.n._publish_command()
        self.assertTrue(self.n.remote_paused)
        self.n._pause_navigation_route.assert_called_with(True)
        self.assertTrue(self.n._set_remote_paused_cb(Obj(data=False)).success)
        self.n._pause_navigation_route.assert_called_with(False)
        self.assertEqual(before, self.n.gps_route)
        self.assertFalse(self.n.remote_paused)

    def test_pause_is_immediate_even_during_actuator_transition(self):
        self.n.transition_lock.acquire()
        worker = threading.Thread(target=lambda:self.n._set_remote_paused_cb(Obj(data=True)))
        worker.start()
        deadline = time.monotonic()+1
        while not self.n.remote_paused and time.monotonic()<deadline:
            time.sleep(.001)
        self.assertTrue(self.n.remote_paused)
        self.n._publish_zero_locked.assert_called()
        self.n.transition_lock.release(); worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_visual_resume_preserves_phase_and_does_not_resume_old_gps_route(self):
        self.n.mode, self.n.command_source, self.n.gps_paused = MODE.FOD_ACTIVE, MODE.FOD_SOURCE, True
        self.n._set_remote_paused_cb(Obj(data=True))
        self.n._set_remote_paused_cb(Obj(data=False))
        self.assertEqual(self.n.mode, MODE.FOD_ACTIVE)
        self.assertEqual(self.n._call_set_bool.call_args_list, [
            mock.call('/fod_visual_servo/set_paused',True), mock.call('/fod_visual_servo/set_paused',False)])
        self.assertNotIn(mock.call(False),self.n._pause_navigation_route.call_args_list)

    def test_existing_emergency_or_fault_is_not_cleared_by_resume(self):
        self.n._set_remote_paused_cb(Obj(data=True))
        self.n.verification_emergency = True
        self.assertFalse(self.n._set_remote_paused_cb(Obj(data=False)).success)
        self.assertTrue(self.n.remote_paused)
        self.n.verification_emergency = False
        self.n.mode = MODE.FOD_ABORTED
        self.assertFalse(self.n._set_remote_paused_cb(Obj(data=False)).success)

    def test_failed_gps_resume_keeps_zero_and_can_retry(self):
        self.n._set_remote_paused_cb(Obj(data=True))
        self.n._pause_navigation_route.return_value = (False,'GPS stale')
        self.assertFalse(self.n._set_remote_paused_cb(Obj(data=False)).success)
        self.assertTrue(self.n.remote_paused)
        self.n._pause_navigation_route.return_value = (True,'ok')
        self.assertTrue(self.n._set_remote_paused_cb(Obj(data=False)).success)

    def test_repeat_resume_does_not_create_task(self):
        self.assertTrue(self.n._set_remote_paused_cb(Obj(data=False)).success)
        self.n._pause_navigation_route.assert_not_called()
        self.n._call_set_bool.assert_not_called()

    def test_new_stop_preempts_inflight_resume(self):
        self.n._set_remote_paused_cb(Obj(data=True))
        def newer_stop(_):
            self.n.remote_pause_revision += 1
            return True, 'ok'
        self.n._pause_navigation_route.side_effect = newer_stop
        self.assertFalse(self.n._set_remote_paused_cb(Obj(data=False)).success)
        self.assertTrue(self.n.remote_paused)

    def test_reverse_progress_survives_pause(self):
        self.n.mode,self.n.command_source = MODE.FOD_VERIFY,MODE.STOP_SOURCE
        self.n.verification = Obj(phase='REVERSING',reverse_started=50.,stopped_since=None,progress_m=.7)
        with mock.patch.object(MODE.time,'monotonic',return_value=60.):
            self.n._set_remote_paused_cb(Obj(data=True))
        with mock.patch.object(MODE.time,'monotonic',return_value=360.):
            self.n._set_remote_paused_cb(Obj(data=False))
        self.assertEqual(self.n.verification.reverse_started,350.)
        self.assertEqual(self.n.verification.progress_m,.7)

    def test_observation_resume_discards_old_residual_frames(self):
        from autolabor_fod_control.recovery_verification import RecoveryVerification
        n=self.n;n.mode,n.command_source=MODE.FOD_VERIFY,MODE.STOP_SOURCE
        n.verification=c=RecoveryVerification()
        c.phase='OBSERVING';c.reverse_started=50.
        c.peak_stable_sec=.8;c.peak_consecutive_frames=12;c.residual_detected=True
        c.stable_track_id=7;c.tracks=[('previous',50.,12)]
        c.frame_count=c.image_count=20;c.image_error='old gap'
        c.side=Obj(residual_detected=True)
        c.uncertain=Obj(residual_detected=True)
        with mock.patch.object(MODE.time,'monotonic',return_value=60.):
            n._set_remote_paused_cb(Obj(data=True))
        with mock.patch.object(MODE.time,'monotonic',return_value=360.), \
                mock.patch.object(MODE.rospy.Time,'now',return_value=MODE.rospy.Time.from_sec(1000.)):
            self.assertTrue(n._set_remote_paused_cb(Obj(data=False)).success)
        self.assertEqual(c.observe_sec,1.)
        self.assertEqual(c.observe_started,360.)
        self.assertEqual(c.peak_consecutive_frames,0)
        self.assertFalse(c.residual_detected)
        self.assertFalse(c.review_required)
        self.assertIsNone(c.stable_track_id)
        self.assertFalse(c.tracks)
        self.assertIsNone(c.image_error)


class VisualPauseTest(unittest.TestCase):
    def node(self, phase):
        n = VISUAL.FodVisualServoNode.__new__(VISUAL.FodVisualServoNode)
        n.phase, n.run_lock = phase, threading.RLock()
        n.remote_pause_requested = threading.Event()
        n.remote_pause_started = n.remote_pause_ros_started = None
        n.edge_turn = VISUAL.EdgeTurnCarry()
        n._hard_stop, n._publish_status = mock.Mock(), mock.Mock()
        n.machine = Obj(loss_started_stamp=100., locked=Obj(track_id=17), recovery_ready=True)
        for attr in ('mode_started_monotonic','mode_deadline_monotonic','precheck_deadline_monotonic',
                     'approach_motion_started_monotonic','approach_last_progress_monotonic',
                     'pending_loss_monotonic','blind_started_monotonic','blind_drive_started_monotonic',
                     'blind_last_progress_monotonic','final_stop_started_monotonic'):
            setattr(n, attr, 100. if 'deadline' not in attr else 200.)
        n.blind_progress, n.approach_path_m = Obj(forward_m=.45), 2.1
        return n

    def test_long_pause_keeps_target_crossing_distance_and_extends_deadline(self):
        for phase in (VISUAL.APPROACH,VISUAL.BLIND_ADVANCE,VISUAL.FINAL_STOP):
            n = self.node(phase)
            with mock.patch.object(VISUAL.time,'monotonic',return_value=110.), mock.patch.object(VISUAL.rospy.Time,'now',return_value=Obj(to_sec=lambda:110.)):
                self.assertTrue(n._set_paused_cb(Obj(data=True)).success)
            with mock.patch.object(VISUAL.time,'monotonic',return_value=410.), mock.patch.object(VISUAL.rospy.Time,'now',return_value=Obj(to_sec=lambda:410.)):
                self.assertTrue(n._set_paused_cb(Obj(data=False)).success)
            self.assertEqual(n.mode_deadline_monotonic,500.)
            self.assertEqual(n.machine.locked.track_id,17)
            self.assertEqual(n.blind_progress.forward_m,.45)
            self.assertEqual(n.phase,phase)
            self.assertFalse(n.remote_pause_requested.is_set())

    def test_paused_motion_update_only_stops(self):
        n = self.node(VISUAL.APPROACH)
        n.remote_pause_requested.set()
        n._set_motion(.6,.1)
        n._hard_stop.assert_called_once()


if __name__ == '__main__':
    unittest.main()
