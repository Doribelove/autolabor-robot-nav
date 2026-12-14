#!/usr/bin/env python3

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
import io
import time
import tempfile
import threading
from unittest import mock
from fod_platform_protocol import decode_incoming
from fod_detector_queue import DetectorRecoveryQueue

from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from autolabor_canbus_driver.msg import ChassisStatusInfo
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64, String


SCRIPT = Path(__file__).resolve().parent / "fod_platform_link.py"
SPEC = importlib.util.spec_from_file_location("fod_cloud_pose_reporter", str(SCRIPT))
REPORTER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(REPORTER)


class FodCloudPoseReporterTest(unittest.TestCase):
    def test_cancel_fod_keeps_batch_and_later_deliveries_until_new_click(self):
        from fod_platform_groups import GroupRunner
        from test_fod_platform_groups import FakeBackend
        from fod_platform_inbox import message_plan
        reporter = REPORTER.CloudPoseReporter.__new__(REPORTER.CloudPoseReporter)
        reporter.state = SimpleNamespace(simulated=False)
        reporter.task_start_lock = threading.RLock()
        backend = FakeBackend([])
        waiting, stopping, release = threading.Event(), threading.Event(), threading.Event()

        def wait(point, receipt, recovery, check, progress):
            waiting.set()
            if not runner.cancel_event.wait(4):
                raise RuntimeError('cancel timeout')
            check()

        def stop():
            stopping.set()
            if not release.wait(4):
                raise RuntimeError('cleanup timeout')

        def deliver(*numbers):
            doc = dict(datatype='FOD_TARGETS', vehicleId='FOD-102', missionId='M',
                       data=[dict(id=n, lat=30., lon=104.+n/10000.) for n in numbers])
            record = dict(decode_incoming(json.dumps(doc).encode(), 'FOD-102'),
                          system_ns=time.time_ns(), exchange='autopilot.mission.direct')
            queue.receive(record, message_plan(record))

        backend.wait_result, backend.stop = wait, stop
        with tempfile.TemporaryDirectory() as folder:
            queue = reporter.detector_queue = DetectorRecoveryQueue(Path(folder)/'queue.db', reporter.task_start_lock)
            self.addCleanup(queue.db.close)
            queue.set_enabled(True)
            runner = reporter.group_runner = GroupRunner(backend, Path(folder)/'group.json', queue.finished)
            deliver(241, 242)
            first = queue.snapshot()['next_id']
            reporter._start_first(first)
            queue.dispatch(lambda:True, lambda g:runner.start(g, return_to_origin=False))
            try:
                self.assertTrue(waiting.wait(3))
                task = runner.snapshot(for_operator=True)
                self.assertTrue(task['cancel_fod_available'])
                request = dict(run_id=task['run_id'], report_id=first)
                for stale in (None, {}, dict(request, run_id='prior'), dict(request, report_id=True),
                              dict(request, report_id=first+1)):
                    with self.assertRaises(ValueError):
                        reporter._cancel_fod(stale)
                reporter.state.simulated = True
                with self.assertRaises(ValueError):
                    reporter._cancel_fod(request)
                reporter.state.simulated = False
                self.assertFalse(runner.cancel_event.is_set())
                reporter._cancel_fod(request)
                self.assertTrue(stopping.wait(3))
                self.assertFalse(runner.snapshot(for_operator=True)['cancel_fod_available'])
                with self.assertRaises(ValueError):
                    reporter._cancel_fod(request)
                deliver(243)
                with self.assertRaises(ValueError):
                    reporter._start_first(queue.snapshot()['next_id'])
            finally:
                release.set()
                runner.thread.join(5)
            self.assertFalse(runner.thread.is_alive())
            self.assertEqual(runner.snapshot()['state'], 'CANCELED')
            self.assertTrue(runner.home_status()['available'])
            self.assertEqual(len(backend.calls), 1)
            result = queue.pending_result()
            self.assertEqual((result['fod_id'], result['status'], result['reason_code']), (241, 7, 0))
            queue.confirm_result(result['seq'])
            self.assertIsNone(queue.pending_result())
            deliver(241, 244)  # Redelivery of the canceled ID is not a new assignment.
            state = queue.snapshot()
            self.assertTrue(state['listening'])
            self.assertFalse(state['enabled'])
            self.assertEqual(state['pending'], 3)
            self.assertEqual([p['fod_id'] for b in state['assignments'] for p in b['points']
                              if p['state'] == 'queued'], [242, 243, 244])
            started = []
            queue.dispatch(lambda:True, started.append)
            self.assertFalse(started)
            reporter._start_first(state['next_id'])
            queue.dispatch(lambda:True, started.append)
            self.assertEqual(started[0]['points'][0]['fod_id'], 242)
            with self.assertRaises(ValueError):
                reporter._cancel_fod(request)
            self.assertTrue(queue.snapshot()['enabled'])

    def test_manual_return_holds_new_and_existing_assignments_until_operator_starts_again(self):
        from fod_platform_groups import GroupRunner
        from test_fod_platform_groups import FakeBackend
        from fod_platform_inbox import message_plan
        r = REPORTER.CloudPoseReporter.__new__(REPORTER.CloudPoseReporter)
        r.task_start_lock = threading.RLock()
        r.state = SimpleNamespace(simulated=False, action_status=GoalStatusArray())
        r._detector_ready = mock.Mock(return_value=True)
        r.route_runner = mock.Mock()
        with tempfile.TemporaryDirectory() as folder:
            q = r.detector_queue = DetectorRecoveryQueue(Path(folder)/'queue.db',r.task_start_lock)
            self.addCleanup(q.db.close)
            q.set_enabled(True)
            def receive(k):
                doc = dict(datatype='FOD_TARGETS',vehicleId='FOD-102',missionId='TASK',
                           data=[dict(id=k,lat=30.,lon=104.+k/1000.)])
                rec = dict(decode_incoming(json.dumps(doc).encode(),'FOD-102'),system_ns=time.time_ns(),
                           exchange='autopilot.mission.direct')
                q.receive(rec,message_plan(rec))
            backend=FakeBackend(['PASSED'])
            runner=r.group_runner=GroupRunner(backend,Path(folder)/'group.json',q.finished,hold_seconds=0.)
            receive(1)
            receive(2)
            with self.assertRaises(ValueError):
                r._start_return()
            r._start_first(q.snapshot()['next_id'])
            q.dispatch(lambda:True,lambda g:runner.start(g,asynchronous=False,return_to_origin=False))
            seq=q.pending_result()['seq']
            q.confirm_result(seq)
            r._detector_ready.return_value=False
            with self.assertRaises(ValueError):
                r._start_return()
            r._detector_ready.return_value=True
            r.state.action_status.status_list = [GoalStatus(status=GoalStatus.ACTIVE)]
            with self.assertRaises(ValueError):
                r._start_return()
            r.state.action_status.status_list = []
            with mock.patch.object(backend,'departure',return_value=None):
                with self.assertRaises(ValueError):
                    r._start_return()
            r.state.simulated=True
            with self.assertRaises(ValueError):
                r._start_return()
            r.state.simulated=False
            self.assertTrue(q.snapshot()['enabled'])
            arrived=threading.Event()
            def wait(point,receipt,recovery,check,progress):
                if not arrived.wait(3):raise RuntimeError('test timeout')
                return dict(result='GPS_ARRIVED')
            backend.wait_result=wait
            r._start_return()
            try:
                self.assertTrue(r._return_home_status()['active'])
                self.assertFalse(q.snapshot()['enabled'])
                with self.assertRaises(ValueError):
                    r._start_return()
                with self.assertRaises(ValueError):
                    r._start_first(q.snapshot()['next_id'])
                receive(3)
                self.assertTrue(q.snapshot()['listening'])
                self.assertEqual(q.snapshot()['pending'],2)
            finally:
                arrived.set()
                runner.thread.join(3)
            self.assertEqual(runner.snapshot()['state'],'COMPLETED')
            self.assertIsNone(q.pending_result())
            self.assertEqual(len(backend.calls),2)
            started=[]
            q.dispatch(lambda:True,started.append)
            self.assertFalse(started)
            r._start_first(q.snapshot()['next_id'])
            q.dispatch(lambda:True,started.append)
            self.assertEqual(started[0]['points'][0]['fod_id'],2)

    def test_numbered_results_retry_in_order_and_preserve_raw_faults_and_schema(self):
        reporter = REPORTER.CloudPoseReporter.__new__(REPORTER.CloudPoseReporter)
        reporter.command, reporter.device = '1008', 'FOD-102'
        reporter.exchange, reporter.routing_key = 'FOD_CAR_HEARTBEAT', ''
        reporter.connection, reporter.channel = mock.Mock(), mock.Mock()
        reporter.published_count, reporter.outbox_log = 0, io.StringIO()
        reporter.publish_status = mock.Mock()
        reporter.group_runner = mock.Mock()
        reporter.group_runner.snapshot.return_value = dict(owns_status=True, status=1,
                point_report=dict(fod_id=299900, status=1, reason_code=0))
        snapshot = dict(timestamp_ms=1000, local_timestamp_ms=1010, device='FOD-102',
                        longitude=104., latitude=30., course_angle=6., roll=0., pitch=0.,
                        status=9, error_code=1003, speed=0., mode=1, soc=98., brake=True)
        regular_keys = set(REPORTER.make_heartbeat(snapshot)['DATA'][0])
        def send(error):
            reporter.publish_once(dict(snapshot, error_code=error))
            data = json.loads(reporter.channel.basic_publish.call_args[1]['body'])['DATA'][0]
            self.assertEqual(set(data), regular_keys)
            self.assertIs(data['BRAKE'], True)
            return data['STATUS'], data['ERRORCODE']
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'assignments.sqlite'
            queue = DetectorRecoveryQueue(path, threading.RLock())
            for index, (fod_id, status, reason) in enumerate([(1,6,0),(299900,7,1),(5,7,0)]):
                task = dict(run_id='R', original_index=index, owns_status=True,
                            point_report=dict(fod_id=fod_id,status=status,reason_code=reason))
                queue.remember_result(task)
                queue.remember_result(task)
            queue.db.close()
            reporter.detector_queue = DetectorRecoveryQueue(path, threading.RLock())
            self.addCleanup(reporter.detector_queue.db.close)
            reporter.channel.basic_publish.return_value = False
            with self.assertRaises(RuntimeError):
                send(1003)
            self.assertEqual(reporter.detector_queue.pending_result()['fod_id'], 1)
            reporter.channel.basic_publish.return_value = None
            self.assertEqual(send(1003), (6,100))
            self.assertEqual(send(1003), (1,1003))
            self.assertEqual(send(1003), (7,29990001))
            self.assertEqual(send(1003), (1,1003))
            self.assertEqual(send(0), (7,500))
            self.assertIsNone(reporter.detector_queue.pending_result())
            self.assertEqual(send(0), (1,29990000))
            self.assertEqual(reporter.confirmed_heartbeat['fod_id'], 299900)
            self.assertEqual(send(1003), (1,1003))
            self.assertNotIn('fod_id', reporter.confirmed_heartbeat)
            self.assertEqual(reporter.last_fod_result['fod_id'], 5)
            reporter.route_runner = mock.Mock()
            reporter.route_runner.snapshot.return_value = dict(owns_status=True, status=6)
            self.assertEqual(send(0), (6,0))

    def test_heartbeat_matches_cmd_1008_field_contract(self):
        heartbeat = REPORTER.make_heartbeat(
            {
                "timestamp_ms": 1000,
                "local_timestamp_ms": 1010,
                "device": "100",
                "longitude": 104.1,
                "latitude": 30.2,
                "course_angle": 6.5,
                "roll": 1.0,
                "pitch": -0.1,
                "status": REPORTER.STATUS_RUNNING,
                "error_code": 0,
                "speed": 2.5,
                "mode": 1,
                "soc": 43.0,
            }
        )
        self.assertEqual(heartbeat["CMD"], "1008")
        self.assertEqual(heartbeat["CHECK"], "0")
        self.assertEqual(heartbeat["RESERVED"], "0")
        self.assertEqual(len(heartbeat["DATA"]), 1)
        data = heartbeat["DATA"][0]
        self.assertEqual(data["DEVICE"], "100")
        self.assertEqual(data["STATUS"], 1)
        self.assertEqual(data["LON"], 104.1)
        self.assertEqual(data["LAT"], 30.2)

    def test_route_status_uses_documented_task_codes(self):
        self.assertEqual(REPORTER.route_status_code({"active": True}), 1)
        self.assertEqual(REPORTER.route_status_code({"state": "COMPLETE"}), 6)
        self.assertEqual(REPORTER.route_status_code({"state": "ABORTED"}), 7)
        self.assertEqual(REPORTER.route_status_code({"state": "IDLE"}), 9)

    def test_active_action_has_priority_over_old_terminal_entries(self):
        message = GoalStatusArray()
        failed = GoalStatus()
        failed.status = GoalStatus.ABORTED
        active = GoalStatus()
        active.status = GoalStatus.ACTIVE
        message.status_list = [failed, active]
        self.assertEqual(REPORTER.action_status_code(message), 1)

    def test_fod_mode_keeps_whole_recovery_running_and_reports_fault(self):
        for state in ("ENTERING_FOD", "FOD_ACTIVE", "FOD_VERIFY", "RETURNING_GPS",
                      "ENTERING_GPS_RECOVERY", "GPS_FOD_RECOVERY"):
            self.assertEqual(REPORTER.fod_mode_status_code(state), 1)
        self.assertEqual(REPORTER.fod_mode_status_code("FOD_ABORTED"), 7)
        self.assertEqual(REPORTER.fod_mode_status_code("FAULT_STOP"), 7)
        self.assertEqual(REPORTER.fod_mode_status_code("FOD_COMPLETE_STOP"), 1)
        self.assertIsNone(REPORTER.fod_mode_status_code("GPS_ACTIVE"))

    def test_parked_recovery_only_reports_success_after_passed_verification(self):
        details = dict(state='FOD_COMPLETE_STOP', verification={'result': 'PASSED'},
                       sweep_cleanup_pending=False, sweep_cleanup_confirmed=True)
        self.assertEqual(REPORTER.fod_mode_status_code(details['state'], details), 6)
        for result in ('FOD_REMAINS', 'INCONCLUSIVE', 'CANCELED', None):
            with self.subTest(result=result):
                value = dict(details, verification={'result': result})
                self.assertEqual(REPORTER.fod_mode_status_code(value['state'], value), 7)
        for updates in ({'sweep_cleanup_pending': True}, {'sweep_cleanup_confirmed': False},
                        {'pickup_review_required': True},
                        {'verification': None}, {'verification': {}}):
            value = dict(details, **updates)
            self.assertEqual(REPORTER.fod_mode_status_code(value['state'], value), 7)

    def test_short_false_detections_report_status_six_after_one_second(self):
        from autolabor_fod_control.recovery_verification import RecoveryVerification
        from autolabor_fod_control.visual_servo import PixelDetection
        detection=PixelDetection(0,'Metal',.8,500,300,30,30,515,330,track_id=1)
        for count,expected in ((3,6),(4,6),(8,7)):
            with self.subTest(count=count):
                c=RecoveryVerification()
                c.begin_reverse((0.,0.,0.,'odom',100.),100.)
                c.phase='OBSERVING';c.observe_started=c.observe_ros_started=100.
                for i in range(1,9):
                    t=100.+i/8
                    c.image(t,t);c.detections(t,t,[detection] if i<=count else [])
                    c.motion((0.,0.,0.,'odom',t),0.,t,t)
                state=REPORTER.VehicleState('FOD-102',1,2.,2.,2.,5.)
                fix=NavSatFix(latitude=30.3,longitude=104.4)
                fix.header.stamp=REPORTER.rospy.Time.from_sec(time.time())
                fix.status.status=NavSatStatus.STATUS_FIX
                state.fix_callback(fix)
                details=dict(state='FOD_COMPLETE_STOP',verification=c.status(),
                             sweep_cleanup_pending=False,sweep_cleanup_confirmed=True)
                state.update_fod_mode_status(details)
                body=REPORTER.make_heartbeat(state.snapshot())
                self.assertEqual(body['DATA'][0]['STATUS'],expected)
                if expected==6:
                    details['sweep_cleanup_confirmed']=False
                    self.assertEqual(REPORTER.fod_mode_status_code(details['state'],details),7)

    def test_recovery_lifecycle_overrides_gps_arrival_until_reinspection_ends(self):
        state = REPORTER.VehicleState('FOD-102', 1, 2., 2., 2., 5.)
        fix = NavSatFix(latitude=30.3, longitude=104.4)
        fix.header.stamp = REPORTER.rospy.Time.from_sec(time.time())
        fix.status.status = NavSatStatus.STATUS_FIX
        state.fix_callback(fix)
        state.route_status_callback(String(data='{"state":"COMPLETE","active":false}'))
        state.update_fod_mode_status(dict(state='GPS_ACTIVE', recovery_armed=True))
        self.assertEqual(state.snapshot()['status'], 1)
        for phase in ('PREPARING', 'REVERSING', 'STOPPING', 'OBSERVING'):
            state.update_fod_mode_status(dict(state='FOD_VERIFY', verification={'phase':phase,'result':None}))
            self.assertEqual(state.snapshot()['status'], 1)
        # /state is published just before the matching JSON. It is not a result.
        state.fod_mode_state_callback(String(data='FOD_COMPLETE_STOP'))
        self.assertEqual(state.snapshot()['status'], 1)
        terminal = dict(state='FOD_COMPLETE_STOP', sweep_cleanup_pending=False,
                        sweep_cleanup_confirmed=True)
        for result, expected in [('PASSED', 6), ('FOD_REMAINS', 7), ('INCONCLUSIVE', 7), ('CANCELED', 7)]:
            state.update_fod_mode_status(dict(terminal, verification={'result':result}))
            snapshot = state.snapshot()
            body = REPORTER.make_heartbeat(snapshot)
            self.assertEqual(body['DATA'][0]['STATUS'], expected)
            self.assertEqual(set(body), {'CMD','DATA','CHECK','RESERVED'})
            self.assertEqual(set(body['DATA'][0]), {'timestamp','localtimestamp','DEVICE','LON','LAT',
                'COURSE_ANGLE','ROLL','PITCH','STATUS','ERRORCODE','SPEED','MODE','SOC','BRAKE'})
        # A subsequent ordinary GPS task does not inherit an old camera result.
        state.update_fod_mode_status(dict(state='GPS_ACTIVE', recovery_armed=False,
                                          verification={'result':'FOD_REMAINS'}))
        state.route_status_callback(String(data='{"state":"ACTIVE_FINAL","active":true}'))
        self.assertEqual(state.snapshot()['status'], 1)
        state.route_status_callback(String(data='{"state":"COMPLETE","active":false}'))
        self.assertEqual(state.snapshot()['status'], 6)
        state.update_fod_mode_status(dict(state='GPS_ACTIVE', recovery_armed=False))
        state.route_status_callback(String(data='{"state":"IDLE","active":false}'))
        self.assertEqual(state.snapshot()['status'], 9)

    def test_existing_full_status_callback_updates_heartbeat_without_new_topic(self):
        reporter = REPORTER.CloudPoseReporter.__new__(REPORTER.CloudPoseReporter)
        reporter.state = REPORTER.VehicleState('FOD-102', 1, 2., 2., 2., 5.)
        payload = dict(state='FOD_COMPLETE_STOP', verification={'result':'PASSED'},
                       sweep_cleanup_confirmed=True, sweep_cleanup_pending=False)
        reporter.remote_navigation_callback(String(data=json.dumps(payload)))
        self.assertEqual(reporter.state.fod_mode_details, payload)
        self.assertEqual(REPORTER.fod_mode_status_code(reporter.state.fod_mode_state,
                                                      reporter.state.fod_mode_details), 6)

    def test_heading_and_level_orientation_are_normalized(self):
        self.assertAlmostEqual(REPORTER.normalize_heading_degrees(-10.0), 350.0)
        quaternion = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
        roll, pitch = REPORTER.quaternion_roll_pitch_degrees(quaternion)
        self.assertAlmostEqual(roll, 0.0)
        self.assertAlmostEqual(pitch, 0.0)

    def test_vehicle_snapshot_combines_live_ros_inputs(self):
        state = REPORTER.VehicleState("100", 1, 2.0, 2.0, 2.0, 5.0)
        fix = NavSatFix()
        fix.header.stamp = REPORTER.rospy.Time.from_sec(time.time())
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.latitude = 30.2
        fix.longitude = 104.1
        state.fix_callback(fix)
        state.heading_callback(Float64(data=370.0))
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = 2.5
        state.odom_callback(odom)
        state.battery_callback(ChassisStatusInfo(battery_percent=43.0))
        state.route_status_callback(String(data='{"active": true, "state": "ACTIVE_FINAL"}'))
        state.fod_mode_state_callback(String(data="FOD_ACTIVE"))

        snapshot = state.snapshot()
        self.assertIsNotNone(snapshot)
        self.assertEqual(snapshot["error_code"], 0)
        self.assertEqual(snapshot["status"], REPORTER.STATUS_RUNNING)
        self.assertAlmostEqual(snapshot["course_angle"], 10.0)
        self.assertAlmostEqual(snapshot["speed"], 2.5)
        self.assertAlmostEqual(snapshot["soc"], 43.0)

        state.fod_mode_state_callback(String(data="FAULT_STOP"))
        self.assertEqual(state.snapshot()["status"], REPORTER.STATUS_FAILED)

    def test_publish_uses_required_exchange_and_json_body(self):
        class FakeChannel:
            def __init__(self):
                self.call = None

            def basic_publish(self, **kwargs):
                self.call = kwargs

        class FakeConnection:
            def process_data_events(self):
                pass

        reporter = REPORTER.CloudPoseReporter.__new__(REPORTER.CloudPoseReporter)
        reporter.exchange = "FOD_CAR_HEARTBEAT"
        reporter.routing_key = ""
        reporter.command = "1008"
        reporter.device = 'FOD-102'
        reporter.outbox_log = io.StringIO()
        reporter.channel = FakeChannel()
        reporter.connection = FakeConnection()
        reporter.published_count = 0
        reporter.publish_status = lambda *args, **kwargs: None
        snapshot = {
            "timestamp_ms": 1000,
            "local_timestamp_ms": 1010,
            "device": "100",
            "longitude": 104.1,
            "latitude": 30.2,
            "course_angle": 6.5,
            "roll": 0.0,
            "pitch": 0.0,
            "status": 1,
            "error_code": 0,
            "speed": 2.5,
            "mode": 1,
            "soc": 43.0,
        }
        reporter.publish_once(snapshot)
        self.assertEqual(reporter.channel.call["exchange"], "FOD_CAR_HEARTBEAT")
        self.assertEqual(reporter.channel.call["routing_key"], "")
        body = json.loads(reporter.channel.call["body"].decode("utf-8"))
        self.assertEqual(body["CMD"], "1008")
        self.assertEqual(reporter.published_count, 1)
        self.assertTrue(reporter.channel.call['mandatory'])
        self.assertTrue(json.loads(reporter.outbox_log.getvalue())['broker_confirmed'])

        # Legacy mission completion cannot overwrite a failed/unknown reinspection.
        reporter.task_status = dict(owns_task_status=True, state='COMPLETED', active=False)
        reporter.publish_once(dict(snapshot, status=7, recovery_status=7))
        body = json.loads(reporter.channel.call['body'].decode('utf-8'))
        self.assertEqual(body['DATA'][0]['STATUS'], 7)
        self.assertNotIn('recovery_status', body['DATA'][0])
        # Group outcome owns the one-second result window and a partial group's
        # summary; the GPS return-arrival cannot turn failed FODs into success.
        reporter.group_runner = mock.Mock()
        for group_status in (1, 6, 7):
            reporter.group_runner.snapshot.return_value = dict(owns_status=True, status=group_status)
            reporter.publish_once(dict(snapshot, status=6, recovery_status=7))
            payload = json.loads(reporter.channel.call['body'].decode('utf-8'))
            self.assertEqual(payload['DATA'][0]['STATUS'], group_status)
            self.assertEqual(set(payload['DATA'][0]), set(body['DATA'][0]))
        reporter.group_runner.snapshot.return_value = dict(owns_status=False, status=7)
        reporter.task_status = {}
        reporter.publish_once(dict(snapshot, status=9))
        self.assertEqual(json.loads(reporter.channel.call['body'])['DATA'][0]['STATUS'], 9)

        for brake in (True, True, False):
            reporter.publish_once(dict(snapshot, status=1, brake=brake))
            packet = json.loads(reporter.channel.call['body'])
            self.assertEqual(packet['CMD'], '1008')
            self.assertEqual(packet['DATA'][0]['STATUS'], 1)
            self.assertIs(packet['DATA'][0]['BRAKE'], brake)

    def test_invalid_or_stale_fix_is_not_reported_as_live_position(self):
        state = REPORTER.VehicleState('FOD-102', 1, 2., 2., 2., 5.)
        fix = NavSatFix(latitude=30., longitude=104.)
        fix.header.stamp = REPORTER.rospy.Time.from_sec(time.time())
        fix.status.status = -1
        state.fix_callback(fix)
        self.assertIsNone(state.snapshot())
        fix.status.status = 0
        state.fix_received -= 3.
        self.assertIsNone(state.snapshot())
        state.fix_callback(fix)
        fix.header.stamp = REPORTER.rospy.Time.from_sec(time.time()-5.)
        self.assertIsNone(state.snapshot())  # Fresh delivery of an old fix is still old.
        fix.latitude = 104.
        state.fix_callback(fix)
        self.assertIsNone(state.snapshot())

    def test_document_mission_and_other_vehicle_are_received_but_never_executed(self):
        body = dict(vehicleId='FOD-102', missionId='test', type='normal',
                    waypoints=[dict(lat=30.3, lon=104.4, action='go')])
        r = decode_incoming(json.dumps(body).encode(), 'FOD-102')
        self.assertEqual(r['kind'], 'mission')
        self.assertTrue(r['addressed_to_this_vehicle'])
        self.assertFalse(r['executed'])
        body['vehicleId'] = 'OTHER'
        self.assertFalse(decode_incoming(json.dumps(body).encode(), 'FOD-102')['addressed_to_this_vehicle'])

    def test_existing_target_and_valid_group_formats_keep_coordinate_order(self):
        for body in [dict(TARGETS=[dict(LAT='30.3', LON='104.4')]), [[dict(lat=30.3,lon=104.4)]]]:
            r = decode_incoming(json.dumps(body).encode(), 'FOD-102')
            self.assertEqual(r['points'][0]['longitude'],104.4)
            self.assertEqual(r['points'][0]['latitude'],30.3)

    def test_malformed_groups_swapped_coordinates_and_nan_are_rejected(self):
        for body in [b'{[[{}]]}', b'{"x":NaN}',
                     b'{"TARGETS":[{"LAT":104.4,"LON":30.3}]}',
                     b'{"waypoints":[{"lat":true,"lon":104.4}]}']:
            with self.assertRaises((ValueError, TypeError)):
                decode_incoming(body, 'FOD-102')

    def test_inbox_records_invalid_packet_before_acknowledging_own_copy(self):
        reporter = REPORTER.CloudPoseReporter.__new__(REPORTER.CloudPoseReporter)
        reporter.vehicle_id = 'FOD-102'
        reporter.received_count = reporter.valid_count = reporter.rejected_count = 0
        reporter.inbox_log = io.StringIO()
        reporter.inbox_pub = mock.Mock()
        reporter.publish_status = mock.Mock()
        channel = mock.Mock()
        method = SimpleNamespace(exchange='autopilot.mission.direct', routing_key='', delivery_tag=7, redelivered=False)
        with mock.patch.object(REPORTER.rospy.Time, 'now', return_value=REPORTER.rospy.Time(123)):
            reporter.receive(channel, method, SimpleNamespace(message_id='sample'), b'bad JSON')
        self.assertFalse(json.loads(reporter.inbox_log.getvalue())['valid'])
        self.assertEqual(reporter.rejected_count,1)
        channel.basic_ack.assert_called_once_with(delivery_tag=7)


if __name__ == "__main__":
    unittest.main()
