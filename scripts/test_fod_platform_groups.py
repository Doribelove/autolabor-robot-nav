import itertools
from contextlib import nullcontext
import json
import math
from pathlib import Path
import sqlite3
import tempfile
import threading
import time
import unittest
from unittest import mock

from fod_platform_groups import GroupRunner, shortest_order, RosGroupBackend, TEB_NODE, _PickupApproach
from fod_platform_protocol import decode_incoming
from fod_platform_inbox import RemoteInbox, message_plan
from fod_platform_tasks import PickupReviewRequired, TaskCanceled
from fod_detector_queue import DetectorRecoveryQueue, report_second


class FakeBackend:
    def __init__(self, outcomes):
        self.outcomes, self.calls, self.stops = list(outcomes), [], 0
        self.clear_review_route = mock.Mock()
        self.pickup_keys = []
        self.paused, self.resume = False, threading.Event()
    def idle(self): return True
    def departure(self): return dict(name='首个远程任务出发点', latitude=30.2, longitude=104.2, gps_stamp_ns=1)
    def pickup_approach(self, point, canceled): return nullcontext()
    def begin_task(self, check):
        check()
        self.paused = False
    def plan(self, points):
        return dict(name='START', latitude=30., longitude=104.), dict(order=list(range(len(points))))
    def wait_unpaused(self, canceled):
        while self.paused and not self.resume.is_set() and not canceled.is_set():
            self.resume.wait(.01)
    def prepare(self, recovery, check, pickup_key=''):
        check()
        if recovery:
            self.pickup_keys.append(pickup_key)
    def dispatch(self, point): self.calls.append(point['name']); return {}
    def wait_result(self, point, receipt, recovery, check, progress):
        check()
        if not recovery: return {'result':'GPS_ARRIVED'}
        item = self.outcomes.pop(0)
        if isinstance(item, Exception): raise item
        return {'verification':{'result':item}}
    def stop(self): self.stops += 1


class PickupApproachTests(unittest.TestCase):
    reverse = 'allow_init_with_backwards_motion'
    weight = 'weight_kinematics_forward_drive'

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / 'group.json'
        self.backend = RosGroupBackend.__new__(RosGroupBackend)
        self.backend.mode = {'group_handoff_profile': 'heading_review'}
        self.backend.ros = mock.MagicMock()
        self.backend.lock = threading.RLock()
        self.backend.map_state = dict(origin=(30.,104.,0.))
        self.backend.fix = mock.Mock(latitude=30., longitude=104.)
        self.backend.fix.status.status = 0
        self.age = self.backend.ros.Time.now.return_value.__sub__.return_value.to_sec
        self.age.return_value = .1
        self.point = dict(name='A',latitude=30.00003,longitude=104.)
        self.canceled = threading.Event()
        self.initial = {self.reverse:True, self.weight:5., 'max_vel_x_backwards':1.6,
                        'yaw_goal_tolerance':6.283}
        self.current = dict(self.initial)
        self.backend.ros.get_param.return_value = self.current
        self.writes = []
        connect = mock.patch.object(_PickupApproach, '_connect', return_value=self.write)
        self.connect = connect.start()
        self.addCleanup(connect.stop)

    def test_stable_dispatch_never_depends_on_teb_reconfiguration(self):
        for status in ({}, {'group_handoff_profile': 'airpot-main'}):
            self.backend.mode = status
            with self.backend.pickup_approach(self.point, self.canceled):
                self.assertEqual(self.current, self.initial)
        self.connect.assert_not_called()
        self.assertEqual(self.writes, [])

    def write(self, changes):
        self.writes.append(dict(changes))
        self.current.update(changes)
        return dict(self.current)

    def runner(self, outcomes):
        backend = FakeBackend(outcomes)
        backend.pickup_approach = self.backend.pickup_approach
        return GroupRunner(backend, self.path, hold_seconds=0.)

    def test_only_near_points_use_forward_initialization(self):
        from autolabor_gps_keepout.geometry import xy_to_gps
        for metres in (6.51, 15., 80., 6.5, 6.49):
            lat, lon = xy_to_gps(metres, 0., self.backend.map_state['origin'])
            with self.backend.pickup_approach(dict(latitude=lat, longitude=lon), self.canceled):
                self.assertEqual(self.current[self.reverse], metres > 6.5)
                self.assertEqual(self.current[self.weight], 5.)
                self.assertEqual(self.current['max_vel_x_backwards'], 1.6)
        self.assertEqual(self.connect.call_count, 2)
        self.assertEqual(self.current, self.initial)

    def test_departure_requires_recent_valid_gps(self):
        fix = self.backend.fix
        fix.header.stamp.to_nsec.return_value = 123456
        origin = self.backend.departure()
        self.assertEqual((origin['latitude'], origin['longitude'], origin['gps_stamp_ns']),
                         (30., 104., 123456))
        for age, status, lat, lon in ((2.01, 0, 30., 104.), (-.1, 0, 30., 104.),
                                      (.1, -1, 30., 104.), (.1, 0, float('nan'), 104.),
                                      (.1, 0, 91., 104.), (.1, 0, 30., -181.)):
            self.age.return_value, fix.status.status = age, status
            fix.latitude, fix.longitude = lat, lon
            self.assertIsNone(self.backend.departure())
        self.backend.fix = None
        self.assertIsNone(self.backend.departure())

    def test_missing_stale_future_or_invalid_fix_skips_teb(self):
        fix = self.backend.fix
        for age, status in ((2.01, 0),(-.1, 0),(.1, -1)):
            self.age.return_value, fix.status.status = age, status
            with self.backend.pickup_approach(self.point, self.canceled):
                self.assertEqual(self.current, self.initial)
        self.backend.fix = None
        with self.backend.pickup_approach(self.point, self.canceled):
            self.assertEqual(self.current, self.initial)
        self.connect.assert_not_called()

    def test_retry_uses_latest_fix_after_far_first_dispatch(self):
        runner = self.runner(['FOD_REMAINS','PASSED'])
        self.backend.fix.latitude = 30.001
        seen = []
        def dispatch(point):
            seen.append(self.current[self.reverse])
            self.backend.fix.latitude = 30.
            return {}
        runner.backend.dispatch = dispatch
        runner.start(dict(points=[self.point]),asynchronous=False,return_to_origin=False)
        self.assertEqual(seen, [True,False])
        self.connect.assert_called_once()
        self.assertEqual(self.current, self.initial)

    def test_only_during_each_pickup_not_sync_return_or_reporting(self):
        runner = self.runner(['FOD_REMAINS', 'PASSED'])
        seen = []
        dispatch, wait = runner.backend.dispatch, runner.backend.wait_result
        def snapshot(point, method, *args):
            seen.append((point['name'], self.current[self.reverse], self.current[self.weight]))
            return method(point, *args)
        runner.backend.dispatch = lambda point:snapshot(point, dispatch)
        runner.backend.wait_result = lambda point,*args:snapshot(point, wait, *args)
        reports = []
        runner.notify = lambda s:reports.append(dict(self.current)) if s['state']=='REPORTING' else None
        runner.start(dict(points=[self.point]), asynchronous=False, sync_waypoint=dict(name='SYNC'))
        self.assertEqual(runner.snapshot()['state'], 'COMPLETED')
        self.assertEqual(seen, [('SYNC',True,5.)]*2 + [('A',False,5.)]*4 + [('START',True,5.)]*2)
        self.assertGreaterEqual(len(reports), 2)
        self.assertTrue(all(config == self.initial for config in reports))
        self.assertEqual(self.writes, [{self.reverse:False},{self.reverse:True}]*2)
        self.backend.ros.get_param.assert_called_with(TEB_NODE)

    def test_stronger_or_already_forward_configuration_is_preserved(self):
        self.current[self.weight] = 200.
        with self.backend.pickup_approach(self.point, self.canceled):
            self.assertEqual(self.current[self.weight], 200.)
        self.assertEqual(self.writes, [{self.reverse:False},{self.reverse:True}])
        self.current[self.reverse] = False
        with self.backend.pickup_approach(self.point, self.canceled):
            pass
        self.assertEqual(len(self.writes), 2)

    def test_review_and_operator_changes_restore_only_unchanged_owned_fields(self):
        with self.assertRaises(PickupReviewRequired):
            with self.backend.pickup_approach(self.point, self.canceled):
                self.current[self.weight] = 120.
                self.current['max_vel_x_backwards'] = .4
                raise PickupReviewRequired('等待现场确认')
        self.assertEqual(self.writes[-1], {self.reverse:True})
        self.assertEqual(self.current[self.weight], 120.)
        self.assertEqual(self.current['max_vel_x_backwards'], .4)

    def test_unavailable_service_keeps_normal_navigation(self):
        self.connect.side_effect = RuntimeError('offline')
        runner = self.runner(['PASSED'])
        runner.start(dict(points=[self.point]),asynchronous=False,return_to_origin=False)
        self.assertEqual(runner.backend.calls, ['A'])
        self.assertEqual(runner.snapshot()['state'], 'COMPLETED')
        self.backend.ros.logwarn.assert_called_once()
        self.assertEqual(self.writes, [])

    def test_cancel_during_connection_never_writes_or_dispatches(self):
        runner = self.runner(['PASSED'])
        def cancel():
            runner.cancel(takeover=True)
            return self.write
        self.connect.side_effect = cancel
        runner.start(dict(points=[self.point]),asynchronous=False)
        self.assertEqual(runner.backend.calls, [])
        self.assertEqual(self.writes, [])
        self.assertEqual(runner.snapshot()['state'], 'CANCELED')

    def test_canceled_wait_restores_configuration(self):
        runner = self.runner([])
        def cancel(*args):
            runner.cancel()
            runner.check()
        runner.backend.wait_result = cancel
        runner.start(dict(points=[self.point]), asynchronous=False)
        self.backend._approach.worker.join(1.)
        self.assertEqual(runner.snapshot()['state'], 'CANCELED')
        self.assertEqual(runner.backend.stops, 1)
        self.assertEqual(self.current, self.initial)

    def test_close_releases_even_if_wait_result_has_not_returned(self):
        runner = GroupRunner(self.backend, self.path, hold_seconds=0.)
        self.backend.idle = lambda:True
        self.backend.prepare = mock.Mock()
        self.backend.dispatch = mock.Mock(return_value={})
        self.backend.wait_unpaused = lambda event:None
        observed = []
        def close_inside_wait(*args):
            runner.close()
            observed.append(dict(self.current))
            runner.check_canceled()
        self.backend.wait_result = close_inside_wait
        self.backend.stop = mock.Mock()
        runner.start(dict(source='platform_assignment', points=[self.point]),
                     asynchronous=False, return_to_origin=False)
        self.backend.stop.assert_not_called()
        self.assertEqual(runner.snapshot()['state'], 'CANCELED')
        self.assertEqual(observed, [self.initial])

    def test_late_connection_cannot_apply_after_deadline(self):
        done = threading.Event()
        def connect():
            done.wait(2.)
            return self.write
        self.connect.side_effect = connect
        with mock.patch('fod_platform_groups.TEB_SETUP_TIMEOUT', .02):
            with self.backend.pickup_approach(self.point, self.canceled):
                self.assertFalse(done.is_set())
        done.set()
        self.backend._approach.worker.join(1.)
        self.assertEqual(self.writes, [])

    def test_delayed_write_prevents_dispatch_and_restores_after_reply(self):
        runner = self.runner(['PASSED'])
        response = threading.Event()
        def delayed(changes):
            config = self.write(changes)
            response.wait(2.)
            return config
        self.connect.return_value = delayed
        with mock.patch('fod_platform_groups.TEB_SETUP_TIMEOUT', .05), \
                mock.patch('fod_platform_groups.TEB_RESTORE_TIMEOUT', .05):
            runner.start(dict(points=[self.point]),asynchronous=False)
        self.assertEqual(runner.backend.calls, [])
        with self.assertRaises(TaskCanceled):
            self.backend.pickup_approach(self.point, self.canceled)
        response.set()
        self.backend._approach.worker.join(1.)
        self.assertEqual(self.current, self.initial)
        self.assertFalse(self.backend._approach.pending)

    def test_dropped_reply_after_partial_change_is_reconciled(self):
        def change(changes):
            if changes[self.reverse] is False:
                self.current[self.reverse] = False
                raise RuntimeError('reply lost')
            return self.write(changes)
        self.connect.return_value = change
        with self.backend.pickup_approach(self.point, self.canceled):
            self.assertEqual(self.current, self.initial)
        self.assertEqual(self.writes, [{self.reverse:True}])

    def test_restore_failure_never_issues_next_point(self):
        def fail_restore(changes):
            if changes[self.reverse] is True:
                raise RuntimeError('offline')
            return self.write(changes)
        self.connect.return_value = fail_restore
        runner = self.runner(['PASSED', 'PASSED'])
        runner.start(dict(points=[self.point, dict(name='B')]), asynchronous=False)
        self.assertEqual(runner.backend.calls, ['A'])
        self.assertEqual(runner.snapshot()['state'], 'CANCELED')
        self.backend.ros.logerr.assert_called_once()


class GroupTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/'group.json'
        self.group = dict(key='message:G1', points=[dict(name=n,latitude=30.,longitude=104.) for n in ('A','B','C')])

    def execute(self, outcomes):
        backend, states = FakeBackend(outcomes), []
        runner = GroupRunner(backend,self.path,lambda s:states.append(s),hold_seconds=0.)
        runner.start(self.group,asynchronous=False)
        return runner,backend,states

    def test_selected_cancel_and_verification_commit_are_mutually_exclusive(self):
        point = dict(self.group['points'][0], fod_id=101)
        group = dict(source='platform_assignment', report_id=15, points=[point])
        for click_first in (True, False):
            with self.subTest(click_first=click_first):
                backend = FakeBackend(['PASSED'])
                reports = []
                runner = GroupRunner(backend, self.path, lambda s:reports.append(s['point_report']), hold_seconds=0.)
                update = runner.update
                def intercept(**fields):
                    if fields.get('state') != 'REPORTING':
                        return update(**fields)
                    token = runner.snapshot()['run_id']
                    if click_first:
                        runner.cancel_fod(token, 15)
                    update(**fields)
                    if not click_first:
                        with self.assertRaises(ValueError):
                            runner.cancel_fod(token, 15)
                runner.update = intercept
                runner.start(group, asynchronous=False, return_to_origin=False)
                self.assertEqual(runner.snapshot()['state'], 'CANCELED' if click_first else 'COMPLETED')
                self.assertEqual({r['status'] for r in reports if r['status'] != 1}, {7 if click_first else 6})
                self.assertEqual(backend.stops, int(click_first))

    def test_selected_cancel_before_publish_and_during_retry(self):
        group = dict(source='platform_assignment', report_id=16, points=[self.group['points'][0]])
        for before_publish in (True, False):
            with self.subTest(before_publish=before_publish):
                backend = FakeBackend(['FOD_REMAINS', 'PASSED'])
                runner = GroupRunner(backend, self.path, hold_seconds=0.)
                def cancel():
                    runner.cancel_fod(runner.snapshot()['run_id'], 16)
                if before_publish:
                    backend.departure = cancel
                else:
                    runner.hold = cancel
                    backend.stop = mock.Mock(side_effect=RuntimeError('clear_route error'))
                runner.start(group, asynchronous=False, return_to_origin=False)
                task = runner.snapshot()
                self.assertEqual(task['state'], 'CANCELED')
                self.assertEqual(backend.calls, [] if before_publish else ['A'])
                self.assertEqual(runner.home_status()['available'], not before_publish)
                if not before_publish:
                    self.assertIn('收尾未确认', task['reason'])
                    self.assertEqual(task['cleanup_error'], 'clear_route error')

    def test_selected_cancel_does_not_stop_local_or_manual_group_or_return(self):
        backend = FakeBackend(['PASSED', 'PASSED'])
        runner = GroupRunner(backend, self.path, hold_seconds=0.)
        blocked = []
        original = backend.wait_result
        def attempt(*args):
            task = runner.snapshot(for_operator=True)
            try:
                runner.cancel_fod(task['run_id'], 17)
            except ValueError:
                blocked.append((task['group']['source'],task['cancel_fod_available']))
            return original(*args)
        backend.wait_result = attempt
        group = dict(report_id=17, points=[self.group['points'][0]])
        runner.start(dict(group, source='qt_fod_target'), asynchronous=False, return_to_origin=False)
        runner.start(dict(group, source='platform_group'), asynchronous=False)
        runner.start_return(asynchronous=False)
        self.assertEqual(blocked, [(k,False) for k in ('qt_fod_target','platform_group','platform_group','manual_return')])
        self.assertEqual(backend.stops, 0)

    def test_home_is_first_actual_platform_departure_and_only_this_session(self):
        backend = FakeBackend(['PASSED', 'FOD_REMAINS', 'PASSED', 'PASSED'])
        runner = GroupRunner(backend, self.path, hold_seconds=0.)
        remote = dict(self.group, source='platform_assignment', points=[self.group['points'][0]])
        backend.departure = mock.Mock(side_effect=backend.departure)
        runner.start(dict(remote, source='qt_fod_target'), asynchronous=False, return_to_origin=False)
        self.assertFalse(runner.home_status()['available'])
        with self.assertRaises(ValueError):
            runner.start_return(asynchronous=False)
        runner.start(remote, asynchronous=False, return_to_origin=False)
        runner.start(remote, asynchronous=False, return_to_origin=False)
        self.assertEqual(backend.calls, ['A']*4)
        backend.departure.assert_called_once()
        self.assertEqual(runner.home_status()['latitude'], 30.2)
        backend.prepare = mock.Mock()
        backend.dispatch = mock.Mock(return_value={})
        backend.begin_task = mock.Mock()
        runner.start_return(asynchronous=False)
        backend.begin_task.assert_not_called()
        backend.prepare.assert_called_once_with(False,runner.check)
        point = backend.dispatch.call_args.args[0]
        self.assertEqual((point['latitude'],point['longitude']),(30.2,104.2))
        self.assertEqual(runner.snapshot()['return_result']['result'],'GPS_ARRIVED')
        self.assertEqual(runner.snapshot()['point_count'],0)
        self.assertIsNone(runner.snapshot()['point_report'])
        self.assertFalse(GroupRunner(backend,self.path).home_status()['available'])

    def test_home_sample_precedes_sync_goal_and_survives_automatic_group_return(self):
        backend = FakeBackend(['PASSED'])
        backend.departure = mock.Mock(side_effect=backend.departure)
        runner = GroupRunner(backend,self.path,hold_seconds=0.)
        sample = backend.dispatch
        def send(point):
            backend.departure.assert_called_once()
            return sample(point)
        backend.dispatch = send
        runner.start(dict(self.group, source='platform_group', points=[self.group['points'][1]]),
                     asynchronous=False, sync_waypoint=dict(name='SYNC'))
        self.assertEqual(backend.calls,['SYNC','B','START'])
        self.assertTrue(runner.home_status()['available'])

    def test_failed_dispatch_does_not_register_a_home_and_missing_fix_is_never_substituted(self):
        backend=FakeBackend(['PASSED','PASSED'])
        runner=GroupRunner(backend,self.path,hold_seconds=0.)
        group=dict(self.group, source='platform_assignment',points=[self.group['points'][0]])
        original=backend.dispatch
        backend.dispatch=mock.Mock(side_effect=RuntimeError('no subscribers'))
        runner.start(group,asynchronous=False,return_to_origin=False)
        self.assertFalse(runner.home_status()['available'])
        backend.dispatch=original
        with mock.patch.object(backend,'departure',return_value=None):
            runner.start(group,asynchronous=False,return_to_origin=False)
        runner.start(group,asynchronous=False,return_to_origin=False)
        self.assertFalse(runner.home_status()['available'])
        self.assertIn('无有效 GPS',runner.home_status()['reason'])

    def test_manual_return_cancel_and_arrival_confirmation(self):
        backend=FakeBackend(['PASSED'])
        runner=GroupRunner(backend,self.path,hold_seconds=0.)
        runner.start(dict(self.group,source='platform_assignment',points=[self.group['points'][0]]),
                     asynchronous=False,return_to_origin=False)
        def cancel(*args):
            runner.cancel()
            runner.check()
        backend.wait_result=cancel
        runner.start_return(asynchronous=False)
        self.assertEqual(runner.snapshot()['state'],'CANCELED')
        self.assertEqual(backend.stops,1)
        backend.wait_result=mock.Mock(return_value=dict(result='REJECTED'))
        runner.start_return(asynchronous=False)
        self.assertEqual(runner.snapshot()['state'],'FAILED')
        self.assertEqual(backend.stops,2)
        self.assertIsNone(runner.snapshot()['point_report'])

    def test_numbered_fod_reports_only_final_results_not_failed_first_attempt(self):
        for outcomes, terminal, reason in ((['FOD_REMAINS','PASSED'],6,0),
                                          (['FOD_REMAINS','FOD_REMAINS'],7,1),
                                          (['INCONCLUSIVE','INCONCLUSIVE'],7,0)):
            with self.subTest(outcomes=outcomes):
                states = []
                point = dict(self.group['points'][0], fod_id=299900)
                runner = GroupRunner(FakeBackend(outcomes), self.path, states.append, hold_seconds=0.)
                runner.start(dict(source='platform_assignment',points=[point]), asynchronous=False, return_to_origin=False)
                first = [t['point_report'] for t in states if t.get('attempt') == 1]
                self.assertTrue(first)
                self.assertTrue(all(r == dict(fod_id=299900,status=1,reason_code=0) for r in first))
                self.assertEqual(runner.snapshot()['point_report'],dict(fod_id=299900,status=terminal,reason_code=reason))
                replay = []
                restored = GroupRunner(FakeBackend([]), self.path, restore_result=replay.append)
                self.assertEqual(replay[0]['point_report']['status'], terminal)
                self.assertNotIn('point_report', restored.snapshot())

    def test_all_pass_then_return_and_wait(self):
        runner,backend,states = self.execute(['PASSED']*3)
        self.assertEqual(backend.calls,['A','B','C','START'])
        self.assertEqual(runner.snapshot()['success_count'],3)
        self.assertEqual(runner.snapshot()['state'],'COMPLETED')
        self.assertFalse(runner.snapshot()['active'])
        self.assertEqual([s['status'] for s in states if s['state']=='RETURNING'],[1])

    def test_review_retains_completed_work_and_ends_without_retry_or_return(self):
        review = PickupReviewRequired('请查看侧边小件', {'result':'INCONCLUSIVE'})
        runner, backend, events = self.execute(['PASSED',review,'PASSED'])
        result = runner.snapshot()
        self.assertEqual(backend.calls, ['A','B'])
        backend.clear_review_route.assert_called_once_with()
        self.assertEqual(backend.stops, 0)
        self.assertTrue(result['pickup_review_required'])
        self.assertEqual(result['pickup_hint'], '请查看侧边小件')
        self.assertEqual(result['state'], 'FAILED')
        self.assertEqual(result['status'], 7)
        self.assertEqual((result['success_count'],result['failed_count']), (1,1))
        self.assertEqual([p['success'] for p in result['results']], [True,False])
        self.assertEqual(result['attempts'][0]['result']['verification']['result'], 'INCONCLUSIVE')
        self.assertEqual(json.loads(self.path.read_text()), result)
        runner.start(dict(points=[self.group['points'][2]]), asynchronous=False, return_to_origin=False)
        self.assertFalse(runner.snapshot().get('pickup_review_required'))
        self.assertEqual(backend.calls, ['A','B','C'])

    def test_review_refusal_while_arming_never_sends_a_goal_or_releases_gps(self):
        backend = RosGroupBackend.__new__(RosGroupBackend)
        backend.lock, backend.mode_version = threading.RLock(), 0
        backend.idle, backend.ros, backend.dispatch = lambda:True, mock.Mock(), mock.Mock()
        backend.mode = {}
        backend.ros.is_shutdown.return_value = False
        def service(name, srv_type):
            return mock.Mock(return_value=mock.Mock(success=name!='/fod_navigation_mode/set_fod_enabled',
                                                   message='现场复核，有人经过'))
        backend.ros.ServiceProxy.side_effect = service
        runner = GroupRunner(backend, self.path, hold_seconds=0.)
        runner.start(dict(source='platform_assignment', points=[self.group['points'][0]]),
                     asynchronous=False, return_to_origin=False)
        backend.dispatch.assert_not_called()
        self.assertEqual(runner.snapshot()['pickup_hint'], '现场复核，有人经过')
        calls=[c.args[0] for c in backend.ros.ServiceProxy.call_args_list]
        self.assertEqual(calls.count('/fod_navigation_mode/set_fod_enabled'), 1)
        self.assertEqual(calls[-1], '/gps/long_range/clear_route')

    def test_local_target_retries_only_selected_point_and_finishes_there(self):
        for last_result, state in [('PASSED', 'COMPLETED'), ('FOD_REMAINS', 'FAILED')]:
            with self.subTest(last_result=last_result):
                backend = FakeBackend(['FOD_REMAINS', last_result])
                runner = GroupRunner(backend, self.path, hold_seconds=0.)
                runner.start(dict(points=[self.group['points'][1]]), asynchronous=False, return_to_origin=False)
                self.assertEqual(backend.calls, ['B', 'B'])
                self.assertEqual(runner.snapshot()['state'], state)
                self.assertNotIn('return_result', runner.snapshot())

    def test_failed_sync_navigation_does_not_dispatch_recovery(self):
        backend = FakeBackend(['PASSED']*3)
        backend.wait_result = mock.Mock(return_value={'result': 'ABORTED'})
        runner = GroupRunner(backend, self.path, hold_seconds=0.)
        gate = dict(name='SYNC', latitude=30.001, longitude=104.001)
        runner.start(self.group, asynchronous=False, sync_waypoint=gate)
        self.assertEqual(backend.calls, ['SYNC'])
        self.assertEqual(backend.stops, 1)
        self.assertEqual(runner.snapshot()['state'], 'FAILED')
        self.assertEqual(runner.snapshot()['results'], [])

    def test_two_failures_skip_only_that_point_then_return(self):
        runner,backend,states = self.execute(['FOD_REMAINS','INCONCLUSIVE','PASSED','PASSED'])
        self.assertEqual(backend.calls,['A','A','B','C','START'])
        self.assertEqual(runner.snapshot()['failed_count'],1)
        self.assertEqual(runner.snapshot()['success_count'],2)
        self.assertEqual(runner.snapshot()['state'],'PARTIAL_FAILED')
        self.assertEqual(runner.snapshot()['status'],7)
        self.assertEqual(len(runner.snapshot()['results'][0]['attempts']),2)

    def test_first_failed_second_passes_is_success_without_third_try(self):
        runner,backend,_ = self.execute(['FOD_REMAINS','PASSED','PASSED','PASSED'])
        self.assertEqual(backend.calls,['A','A','B','C','START'])
        run_id = runner.snapshot()['run_id']
        self.assertEqual(backend.pickup_keys, [f'{run_id}/{index}' for index in (0, 0, 1, 2)])
        self.assertEqual(runner.snapshot()['failed_count'],0)

    def test_navigation_rejections_recorded_and_do_not_skip_other_points(self):
        runner,backend,_ = self.execute([RuntimeError('目标不可达'),RuntimeError('目标不可达'),'PASSED','PASSED'])
        self.assertEqual(backend.calls,['A','A','B','C','START'])
        self.assertEqual(backend.stops,2)
        self.assertEqual(runner.snapshot()['status'],7)

    def test_unknown_result_is_not_success(self):
        runner,backend,_ = self.execute([None,None,None,None,None,None])
        self.assertEqual(runner.snapshot()['failed_count'],3)
        self.assertEqual(backend.calls,['A','A','B','B','C','C','START'])

    def test_stop_does_not_skip_to_next(self):
        runner,backend,_ = self.execute([TaskCanceled('operator stop')])
        self.assertEqual(backend.calls,['A'])
        self.assertEqual(runner.snapshot()['state'],'CANCELED')

    def test_result_is_held_one_second_before_next_goal(self):
        backend, events = FakeBackend(['PASSED']*3), []
        runner = GroupRunner(backend,self.path,lambda s:events.append((s['state'],time.monotonic())))
        runner.start(self.group,asynchronous=False)
        reports = [t for s,t in events if s=='REPORTING']
        following = [t for s,t in events if s in ('RECOVERING','RETURNING')][1:]
        self.assertTrue(all(b-a >= 1. for a,b in zip(reports[::2],following)))
        self.assertGreaterEqual(events[-1][1]-events[0][1],3.)

    def test_pause_between_points_prevents_advancement(self):
        backend = FakeBackend(['PASSED']*3)
        def notify(s):
            if s.get('state')=='REPORTING' and s['point_index']==1: backend.paused=True
        runner = GroupRunner(backend,self.path,notify,hold_seconds=.05)
        runner.start(self.group)
        deadline=time.monotonic()+2
        while not backend.paused and time.monotonic()<deadline: time.sleep(.01)
        self.assertTrue(backend.paused)
        with self.assertRaises(ValueError): runner.start(self.group)
        time.sleep(.1); self.assertEqual(backend.calls,['A'])
        backend.resume.set();runner.thread.join(3)
        self.assertEqual(backend.calls,['A','B','C','START'])

    def test_restart_does_not_resume_or_repeat_goal(self):
        self.path.write_text(json.dumps(dict(active=True,state='RECOVERING',results=[{'success':True}])))
        backend=FakeBackend([]);runner=GroupRunner(backend,self.path)
        self.assertFalse(runner.snapshot()['active']);self.assertEqual(backend.calls,[])
        self.assertEqual(runner.snapshot()['state'],'INTERRUPTED')
        self.assertEqual(len(runner.snapshot()['results']),1)

    def test_manual_takeover_does_not_stop_new_operator_goal(self):
        backend=FakeBackend(['PASSED'])
        runner=GroupRunner(backend,self.path,hold_seconds=0.)
        backend.wait_result=lambda *args:runner.cancel('manual takeover',True)
        runner.start(self.group,asynchronous=False)
        self.assertEqual(backend.stops,0)
        self.assertFalse(runner.snapshot()['owns_status'])

    def test_planning_error_after_manual_takeover_cannot_cancel_operator_goal(self):
        backend=FakeBackend([]);runner=GroupRunner(backend,self.path,hold_seconds=0.)
        def plan(_):
            runner.cancel('manual takeover',True)
            raise ValueError('planning interrupted')
        backend.plan=plan
        runner.start(self.group,asynchronous=False)
        self.assertEqual(backend.stops,0)
        self.assertFalse(runner.snapshot()['owns_status'])

    def test_interrupted_arm_clears_pending_profile_for_next_manual_task(self):
        backend=RosGroupBackend.__new__(RosGroupBackend)
        backend.lock=threading.RLock();backend.mode_version=1
        backend.ros=mock.Mock()
        def service(name,value):
            if name=='/gps/long_range/set_paused':raise TaskCanceled('operator took over')
        backend.call=mock.Mock(side_effect=service)
        with self.assertRaises(TaskCanceled):backend.prepare(True)
        self.assertEqual(backend.call.call_args,mock.call('/fod_navigation_mode/set_group_profile',False))

    def test_exact_tour_matches_exhaustive_permutations(self):
        xy=[(0,0),(9,2),(1,5),(7,8),(2,4),(10,0)]
        matrix=[[math.dist(a,b) for b in xy] for a in xy]
        order,length,solver=shortest_order(matrix)
        expected=min(sum(matrix[a][b] for a,b in zip((0,)+p,p+(0,)))
                     for p in itertools.permutations(range(1,len(xy))))
        self.assertAlmostEqual(length,expected);self.assertEqual(solver,'exact_closed_tour')
        self.assertEqual(sorted(order),list(range(5)))

    def test_map_detour_costs_affect_order_not_just_nearest_gps(self):
        costs=[[0,1,4,5],[1,0,20,2],[4,20,0,2],[5,2,2,0]]
        order,length,_=shortest_order(costs)
        self.assertEqual(length,9)
        self.assertIn(order,([0,2,1],[1,2,0]))

    def test_large_group_approximation_is_labeled_and_visits_each_once(self):
        costs=[[abs(i-j) for j in range(15)] for i in range(15)]
        order,length,solver=shortest_order(costs)
        self.assertEqual(sorted(order),list(range(14)))
        self.assertEqual(solver,'nearest_2opt');self.assertEqual(length,28)


class ProtocolGroupTests(unittest.TestCase):
    def record(self, payload):
        return dict(decode_incoming(payload.encode(),'FOD-102'),system_ns=time.time_ns(),exchange='autopilot.mission.direct')

    def test_actual_peer_unquoted_groups_are_data_only(self):
        record=self.record('[{lat:30,lon:104}],[],[{lat:31,lon:105},{lat:32,lon:106}]')
        self.assertTrue(record['legacy_normalized'])
        self.assertEqual([p['group'] for p in record['points']], [0,2,2]);self.assertEqual(record['group_count'],3)
        self.assertEqual(message_plan(record)['kind'], 'ignored')
        with tempfile.TemporaryDirectory() as d:
            backend=mock.Mock();inbox=RemoteInbox(backend,Path(d)/'inbox.json',mock.Mock())
            inbox.submit(record);inbox.submit(record)
            self.assertEqual(inbox.groups(), [])
            self.assertEqual(len(inbox.jobs),0);backend.control.assert_not_called();backend.merge.assert_not_called()

    def test_datatype_groups_retain_address_identifier_and_empty_groups(self):
        doc={'datatype':'FOD_TARGETS','missionId':'R-7','vehicleId':'FOD-102',
             'data':[[{'lat':30.,'lon':104.}],[],[{'lat':30.1,'lon':104.1}]]}
        plan=message_plan(self.record(json.dumps(doc)))
        self.assertEqual(plan['identifier'],'R-7');self.assertEqual(plan['point_groups'],[0,2])
        doc['missionid']=doc.pop('missionId')
        self.assertEqual(message_plan(self.record(json.dumps(doc)))['identifier'],'R-7')
        doc['vehicleId']='OTHER'
        self.assertEqual(message_plan(self.record(json.dumps(doc)))['kind'],'ignored')

    def test_route_guidance_is_not_silently_reinterpreted_as_fod(self):
        r=self.record(json.dumps({'datatype':'ROUTE_GUIDANCE','data':{'missionid':'R1',
            'vehicleId':'FOD-102','type':'normal','waypoints':[{'lat':30,'lon':104,'action':'go'}]}}))
        self.assertEqual(r['mission_id'],'R1');self.assertEqual(r['kind'],'mission')
        self.assertEqual(message_plan(r)['kind'],'route')

    def test_legacy_compatibility_never_evaluates_code_or_unknown_keys(self):
        for payload in ('[{lat:30,lon:104,action:stop}]', '[{lat:__import__("os"),lon:104}]',
                        '[{lat:NaN,lon:104}]', '{"datatype":"ROUTE_GUIDANCE","data":[]}'):
            with self.assertRaises((ValueError,TypeError)): self.record(payload)

    def test_flat_points_are_one_group(self):
        p=message_plan(self.record('{"datatype":"FOD_TARGETS","vehicleId":"FOD-102","data":[{"lat":30,"lon":104},{"lat":31,"lon":105}]}'))
        self.assertEqual(p['point_groups'],[0,0]);self.assertEqual(p['group_count'],1)


class DetectorQueueTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / 'detector.sqlite'
        self.open_queue()

    def open_queue(self):
        self.queue = DetectorRecoveryQueue(self.path, threading.RLock())
        self.addCleanup(self.queue.db.close)
        self.queue.set_enabled(True)

    def receive(self, lon, mission=None, **fields):
        doc = dict(datatype='FOD_TARGETS', vehicleId='FOD-102', data=[dict(lat=30., lon=lon)])
        if mission is not None:
            doc['missionId'] = mission
        record = dict(decode_incoming(json.dumps(doc).encode(), 'FOD-102'), system_ns=time.time_ns(),
                      exchange='autopilot.mission.direct', **fields)
        return self.queue.receive(record, message_plan(record))

    def deliver_points(self, points, mission='M1', **fields):
        doc = dict(datatype='FOD_TARGETS', vehicleId='FOD-102', missionId=mission, data=points)
        record = dict(decode_incoming(json.dumps(doc).encode(), 'FOD-102'), system_ns=time.time_ns(),
                      exchange='autopilot.mission.direct', **fields)
        plan = message_plan(record)
        self.queue.receive(record, plan)
        return plan['points']

    def test_platform_ids_preserve_fifo_across_overlapping_batches(self):
        a = dict(id=1, lat=30., lon=104.)
        b = dict(a, id=299900)
        c = dict(a, id=3, lon=105.)
        first = self.deliver_points([a])
        second = self.deliver_points([[a,b],[],[c,a]], message_id='batch2')
        self.assertEqual(second[0], first[0])
        self.assertEqual([p['fod_id'] for p in second], [1,299900,3])
        self.deliver_points([dict(b, lon=104.001)], message_id='redelivered')
        self.assertEqual(self.queue.snapshot()['pending'], 3)
        batches = self.queue.snapshot()['assignments']
        self.assertEqual([b['mission_id'] for b in batches], ['M1', 'M1'])
        self.assertEqual([[p['fod_id'] for p in b['points']] for b in batches], [[1], [299900, 3]])
        started = []
        self.queue.dispatch(lambda:True, started.append)
        self.assertFalse(started)
        self.queue.start_first(self.queue.snapshot()['next_id'])
        for expected in (1,299900,3):
            self.queue.dispatch(lambda:True, started.append)
            self.assertEqual(started[-1]['points'][0]['fod_id'], expected)
            if expected == 299900:
                self.assertEqual(started[-1]['points'][0]['longitude'], 104.)
                remaining = self.queue.snapshot()['assignments']
                self.assertEqual(len(remaining), 1)
                self.assertEqual([p['state'] for p in remaining[0]['points']], ['running', 'queued'])
            if expected == 3:
                batch = self.queue.snapshot()['assignments'][0]
                self.assertEqual([p['state'] for p in batch['points']], ['COMPLETED', 'running'])
            self.queue.finished(dict(group=started[-1],active=False,state='COMPLETED',reason='done'))
        self.assertEqual(self.queue.snapshot()['pending'], 0)
        self.assertEqual(self.queue.snapshot()['assignments'], [])
        for invalid in (-1, 0, True, 1.5, 'bad', (1 << 53)):
            with self.assertRaises(ValueError):
                self.deliver_points([dict(a, id=4), dict(b, id=invalid)])
        self.assertEqual(self.queue.snapshot()['pending'], 0)

    def test_edit_across_deliveries_keeps_new_tail_and_dispatches_the_displayed_order(self):
        a, b, c, d, e = [dict(id=i, lat=30., lon=104.) for i in (11, 12, 13, 14, 15)]
        self.deliver_points([a, b])
        self.deliver_points([c, d], mission='M2')
        original = self.queue.snapshot()['pending_order']
        self.deliver_points([e], mission='M3')
        tail = self.queue.snapshot()['pending_order'][-1]
        new = [original[3], original[0], original[2]]
        self.queue.edit_pending(original, new)
        snapshot = self.queue.snapshot()
        self.assertEqual(snapshot['pending_order'], new + [tail])
        self.assertEqual(snapshot['next_point']['fod_id'], 14)
        self.assertEqual([g['mission_id'] for g in snapshot['assignments']], ['M2', 'M1', 'M3'])
        self.assertEqual([(p['fod_id'], p['queue_position']) for g in snapshot['assignments']
                          for p in g['points']], [(14, 1), (13, 3), (11, 2), (15, 4)])
        self.deliver_points([b], redelivered=True)
        self.assertEqual(self.queue.snapshot()['pending_order'], new + [tail])
        started = []
        self.queue.start_first(new[0])
        for number in [14, 11, 13, 15]:
            self.queue.dispatch(lambda: True, started.append)
            self.assertEqual(started[-1]['points'][0]['fod_id'], number)
            self.queue.finished(dict(group=started[-1], active=False, state='COMPLETED', reason='done'))
        self.assertEqual(self.queue.snapshot()['assignments'], [])
        self.assertIsNone(self.queue.pending_result())

    def test_edit_rejects_stale_or_invalid_lists_and_preserves_running_task(self):
        for lon in (104., 105., 106.):
            self.receive(lon)
        old = self.queue.snapshot()['pending_order']
        for invalid in ([True], [old[0], old[0]], [999], '1'):
            with self.assertRaises(ValueError):
                self.queue.edit_pending(old, invalid)
        self.assertEqual(self.queue.snapshot()['pending_order'], old)
        self.queue.start_first(old[0])
        started = []
        self.queue.dispatch(lambda: True, started.append)
        with self.assertRaisesRegex(ValueError, '队列已变化'):
            self.queue.edit_pending(old, [])
        pending = old[1:]
        self.queue.edit_pending(pending, pending[::-1])
        with self.assertRaisesRegex(ValueError, '队列已变化'):
            self.queue.edit_pending(pending, [])
        self.queue.edit_pending(pending[::-1], [])
        self.assertTrue(self.queue.snapshot()['enabled'])
        self.assertEqual(self.queue.snapshot()['pending'], 0)
        self.assertEqual(self.queue.snapshot()['assignments'][0]['points'][0]['state'], 'running')
        self.receive(107.)
        self.queue.dispatch(lambda: True, started.append)
        self.assertEqual(len(started), 1)
        self.queue.finished(dict(group=started[0], active=False, state='COMPLETED', reason='done'))
        self.queue.dispatch(lambda: True, started.append)
        self.assertEqual(started[-1]['points'][0]['longitude'], 107.)

    def test_moving_a_confirmed_but_unstarted_head_requires_confirming_its_replacement(self):
        self.receive(104.)
        self.receive(105.)
        old = self.queue.snapshot()['pending_order']
        self.queue.start_first(old[0])
        self.queue.edit_pending(old, old[::-1])
        started = []
        self.queue.dispatch(lambda: True, started.append)
        self.assertFalse(started)
        self.assertFalse(self.queue.snapshot()['enabled'])
        self.queue.start_first(old[1])
        self.queue.dispatch(lambda: True, started.append)
        self.assertEqual(started[0]['report_id'], old[1])

    def test_existing_queue_database_keeps_history_and_accepts_edits_to_new_points(self):
        self.path = self.path.with_name('legacy.sqlite')
        legacy = sqlite3.connect(str(self.path))
        with legacy:
            legacy.execute('''CREATE TABLE reports (id INTEGER PRIMARY KEY, identity TEXT UNIQUE NOT NULL,
                           point TEXT NOT NULL, received_ns INTEGER NOT NULL, state TEXT NOT NULL)''')
            legacy.execute("INSERT INTO reports VALUES (9,'historic','{}',1,'queued')")
        legacy.close()
        self.open_queue()
        self.assertEqual(self.queue.snapshot()['pending_order'], [])
        self.assertEqual(self.queue.db.execute('SELECT state FROM reports WHERE id=9').fetchone()[0], 'interrupted')
        self.receive(104.)
        self.receive(105.)
        new = self.queue.snapshot()['pending_order']
        self.queue.edit_pending(new, new[::-1])
        self.assertEqual(self.queue.snapshot()['next_point']['longitude'], 105.)

    def test_no_redispatch_after_restart_or_operator_disable(self):
        self.receive(104., 'observation-1')
        self.receive(104.001, 'observation-2')
        started = []
        self.queue.dispatch(lambda:True, started.append)
        self.assertEqual(started, [])
        original = self.queue.snapshot()['next_id']
        self.queue.start_first(original)
        self.queue.dispatch(lambda:True, started.append)
        self.queue.dispatch(lambda:True, started.append)
        self.assertEqual(len(started), 1)
        self.assertEqual(self.queue.snapshot()['pending'], 1)
        self.open_queue()
        self.assertFalse(self.queue.snapshot()['enabled'])
        self.assertEqual(self.queue.snapshot()['pending'], 0)
        self.assertEqual(self.queue.snapshot()['assignments'], [])
        self.receive(104., 'observation-1', redelivered=True)
        self.assertEqual(self.queue.snapshot()['pending'], 0)
        self.receive(104., 'observation-3')
        self.assertEqual(self.queue.snapshot()['pending'], 1)
        with self.assertRaises(ValueError):
            self.queue.start_first(original)
        self.queue.dispatch(lambda:True, started.append)
        self.assertEqual(len(started), 1)
        self.queue.set_enabled(False)
        self.receive(104.002, 'observation-4')
        self.queue.set_enabled(True)
        self.assertEqual(self.queue.snapshot()['pending'], 0)

    def test_first_click_is_bound_to_queue_head_and_holds_across_idle_gaps(self):
        started = []
        with self.assertRaises(ValueError):
            self.queue.start_first(1)
        self.receive(104.01, 'A')
        head = self.queue.snapshot()['next_id']
        self.receive(104.02, 'B')
        self.queue.set_enabled(True)
        with self.assertRaises(ValueError):
            self.queue.start_first(self.queue.snapshot()['latest']['id'])
        self.queue.dispatch(lambda:True, started.append)
        self.assertEqual(started, [])
        self.queue.start_first(head)
        self.queue.start_first(head)  # a repeated Qt request is idempotent
        self.queue.dispatch(lambda:False, started.append)
        self.assertEqual(self.queue.snapshot()['pending'], 2)
        for lon in (104.01, 104.02, 104.03):
            if lon == 104.03:
                self.assertEqual(self.queue.snapshot()['pending'], 0)
                self.receive(lon, 'C')
            self.queue.dispatch(lambda:True, started.append)
            self.queue.finished(dict(group=started[-1],active=False,state='COMPLETED',reason='复查通过'))
        self.assertEqual([group['points'][0]['longitude'] for group in started], [104.01,104.02,104.03])

    def test_same_coordinates_can_be_reported_again_and_older_backlog_is_saved(self):
        now = int(time.time())
        self.assertEqual(report_second(str(now * 1000) + '.000000'), now)
        self.receive(104., 'old', published_at=now-3600)
        self.receive(104., published_at=now-3600)
        self.assertEqual(self.queue.snapshot()['pending'], 0)
        self.receive(104.)
        self.receive(104., redelivered=True)
        self.receive(104.)
        self.assertEqual(self.queue.snapshot()['pending'], 2)
        latest = self.queue.snapshot()['latest']
        self.receive(105., 'old', published_at=now-3600)
        self.assertEqual(self.queue.snapshot()['latest'], latest)
        self.assertEqual(latest['point']['longitude'], 104.)

    def test_cancel_holds_pending_points_for_explicit_restart(self):
        self.receive(104.)
        self.receive(105.)
        started = []
        self.queue.start_first(self.queue.snapshot()['next_id'])
        self.queue.dispatch(lambda:True, started.append)
        self.queue.finished(dict(group=started[0], active=False, state='CANCELED', reason='操作员取消'))
        self.queue.dispatch(lambda:True, started.append)
        self.assertFalse(self.queue.snapshot()['enabled'])
        self.assertEqual(self.queue.snapshot()['pending'], 1)
        self.queue.set_enabled(True)
        self.assertFalse(self.queue.snapshot()['enabled'])
        self.queue.start_first(self.queue.snapshot()['next_id'])
        self.queue.dispatch(lambda:True, started.append)
        self.assertEqual([g['points'][0]['longitude'] for g in started], [104., 105.])

    def test_review_stops_dispatch_and_reports_only_one_failure_until_first_click(self):
        self.deliver_points([dict(id=i,lat=30.,lon=104.) for i in (1,2)])
        self.queue.start_first(self.queue.snapshot()['next_id'])
        backend=FakeBackend([PickupReviewRequired('检查现场'), 'PASSED'])
        backend.clear_review_route.side_effect=RuntimeError('GPS 服务不可用')
        runner=GroupRunner(backend,self.path.with_suffix('.json'),self.queue.finished,hold_seconds=0.)
        def start(group):
            runner.start(group, asynchronous=False, return_to_origin=False)
        self.queue.dispatch(lambda:True,start)
        result=self.queue.pending_result()
        self.assertEqual((result['fod_id'],result['status'],result['reason_code']),(1,7,0))
        self.assertIn('清除原路线失败',runner.snapshot()['reason'])
        self.queue.confirm_result(result['seq'])
        self.assertIsNone(self.queue.pending_result())
        self.deliver_points([dict(id=3,lat=30.,lon=104.)])
        self.queue.dispatch(lambda:True,start)
        self.assertEqual(len(backend.calls),1)
        queue=self.queue.snapshot()
        self.assertTrue(queue['listening'])
        self.assertFalse(queue['enabled'])
        self.assertEqual(queue['pending'],2)
        self.assertEqual(queue['next_point']['fod_id'],2)
        self.queue.start_first(queue['next_id'])
        self.queue.dispatch(lambda:True,start)
        self.assertEqual(self.queue.pending_result()['fod_id'],2)
        self.assertEqual(self.queue.snapshot()['next_point']['fod_id'],3)

    def test_manual_camera_review_revokes_automatic_queue_start(self):
        self.receive(104.)
        self.queue.start_first(self.queue.snapshot()['next_id'])
        def ready():
            self.queue.finished(dict(group={'source':'qt_fod_target'},active=False,
                pickup_review_required=True,owns_status=True,state='FAILED',reason='现场复核'))
            return True
        launch=mock.Mock()
        self.queue.dispatch(ready,launch)
        launch.assert_not_called()
        self.assertEqual(self.queue.snapshot()['pending'],1)
        self.assertFalse(self.queue.snapshot()['enabled'])


if __name__=='__main__': unittest.main()
