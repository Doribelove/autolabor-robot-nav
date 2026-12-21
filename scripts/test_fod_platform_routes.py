import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest import mock

from fod_platform_protocol import decode_incoming
from fod_platform_inbox import RemoteInbox, message_plan
from fod_platform_routes import RouteRunner, RosRouteBackend
from fod_platform_tasks import TaskCanceled


def record(doc):
    return dict(decode_incoming(json.dumps(doc).encode(), 'FOD-102'), system_ns=time.time_ns())


def message():
    return {'datatype': 'ROUTE_GUIDANCE', 'data': {'missionid': 'ROUTE-SQUARE-001',
        'vehicleId': 'FOD-102', 'type': 'normal', 'waypoints': [
            {'lat': 30., 'lon': 104., 'speed': .3},
            {'lat': 30.0000144, 'lon': 104., 'speed': .3},
            {'lat': 30.0000144, 'lon': 104.0000166, 'speed': .3},
            {'lat': 30., 'lon': 104.0000166, 'speed': .3},
            {'lat': 30., 'lon': 104., 'action': 'park'}]}}


class RouteTests(unittest.TestCase):
    def test_start_releases_pause_only_after_old_route_is_cleared(self):
        backend = RosRouteBackend.__new__(RosRouteBackend)
        backend.lock = threading.RLock()
        backend.mode = {'remote_paused': True}
        backend.mode_version = 0
        backend.call = mock.Mock()
        backend.begin_task()
        calls = backend.call.call_args_list
        self.assertEqual(calls[0], mock.call('/gps/long_range/clear_route', None))
        self.assertEqual(calls[-1], mock.call('/fod_navigation_mode/set_remote_paused', False))
        self.assertIn(mock.call('/fod_navigation_mode/set_fod_enabled', False), calls)
        backend.call.reset_mock()
        backend.mode['remote_paused'] = False
        backend.begin_task()
        backend.call.assert_not_called()

    def test_start_clear_failure_never_resumes_retained_target(self):
        backend = RosRouteBackend.__new__(RosRouteBackend)
        backend.lock = threading.RLock()
        backend.mode = {'remote_paused': True}
        backend.mode_version = 0
        backend.call = mock.Mock(side_effect=RuntimeError('clear failed'))
        with self.assertRaises(RuntimeError):
            backend.begin_task()
        backend.call.assert_called_once_with('/gps/long_range/clear_route', None)

    def test_new_guidance_ends_paused_recovery_before_preparing_gps(self):
        backend = RosRouteBackend.__new__(RosRouteBackend)
        backend.lock = threading.RLock()
        backend.mode = {'remote_paused': True, 'state': 'FOD_ACTIVE'}
        backend.mode_version = 0
        backend.call = mock.Mock()
        backend.prepare()
        self.assertEqual(backend.call.call_args_list, [
            mock.call('/gps/long_range/clear_route', None),
            mock.call('/fod_navigation_mode/set_fod_enabled', False),
            mock.call('/fod_navigation_mode/prepare_gps_goal', None),
            mock.call('/gps/long_range/set_paused', False),
        ])

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)
        self.backend = mock.Mock()
        self.backend.idle.return_value = True
        self.backend.wait_result.return_value = {'result': 'GPS_ARRIVED'}
        self.route = message_plan(record(message()))

    def runner(self):
        return RouteRunner(self.backend, self.path/'run.json')

    def test_received_route_is_saved_and_never_imported_as_fod_or_executed(self):
        inbox = RemoteInbox(self.backend, self.path/'inbox.json', mock.Mock())
        value = record(message())
        self.assertIn('等待点击', inbox.submit(value))
        inbox.submit(value)
        inbox.start(); time.sleep(.05); inbox.close()
        self.assertEqual(len(inbox.routes()), 1)
        self.assertEqual(inbox.groups(), [])
        self.backend.merge.assert_not_called()
        self.backend.control.assert_not_called()
        self.backend.dispatch.assert_not_called()
        self.assertEqual(RemoteInbox(self.backend, self.path/'inbox.json', mock.Mock()).routes(), inbox.routes())

    def test_legacy_saved_route_without_mission_field_still_deduplicates(self):
        old = dict(self.route, state='SAVED', reason='legacy saved route')
        old.pop('mission_id', None)
        path = self.path/'legacy.json'
        path.write_text(json.dumps({old['key']:old}))
        inbox = RemoteInbox(self.backend, path, mock.Mock())
        self.assertIn('重复消息', inbox.submit(record(message())))
        self.backend.control.assert_not_called()

    def test_closed_square_preserves_order_and_return_point_without_extra_goal(self):
        runner = self.runner(); runner.start(self.route, asynchronous=False)
        sent = [c.args[0] for c in self.backend.dispatch.call_args_list]
        self.assertEqual(sent, self.route['points'])
        self.assertEqual((sent[0]['latitude'],sent[0]['longitude']), (sent[-1]['latitude'],sent[-1]['longitude']))
        self.assertTrue(all(c.args[0] is False for c in self.backend.prepare.call_args_list))
        self.assertTrue(all(c.args[2] is False for c in self.backend.wait_result.call_args_list))
        self.assertEqual(len(runner.snapshot()['results']), 5)
        self.assertEqual(runner.snapshot()['status'], 6)
        self.assertFalse(runner.snapshot()['active'])
        self.backend.plan.assert_not_called()
        self.backend.stop.assert_not_called()

    def test_nonclosed_route_does_not_invent_a_return_point(self):
        self.route['points'] = self.route['points'][1:3]
        self.runner().start(self.route, asynchronous=False)
        self.assertEqual(self.backend.dispatch.call_count, 2)

    def test_rejected_goal_stops_sequence_and_never_skips_a_corner(self):
        self.backend.wait_result.side_effect = RuntimeError('目标不可达')
        runner = self.runner(); runner.start(self.route, asynchronous=False)
        self.assertEqual(self.backend.dispatch.call_count, 1)
        self.backend.stop.assert_called_once()
        self.assertEqual(runner.snapshot()['status'], 7)

    def test_cancel_does_not_send_the_next_waypoint(self):
        runner = self.runner()
        def wait(*args):
            runner.cancel(); args[3]()
        self.backend.wait_result.side_effect = wait
        runner.start(self.route, asynchronous=False)
        self.assertEqual(self.backend.dispatch.call_count, 1)
        self.assertEqual(runner.snapshot()['state'], 'CANCELED')
        self.backend.stop.assert_called_once()

    def test_manual_takeover_never_cancels_new_operator_goal(self):
        runner = self.runner()
        def wait(*args):
            runner.cancel('manual goal', takeover=True); args[3]()
        self.backend.wait_result.side_effect = wait
        runner.start(self.route, asynchronous=False)
        self.backend.stop.assert_not_called()
        self.assertFalse(runner.snapshot()['owns_status'])

    def test_pause_and_duplicate_click_preserve_pending_waypoint(self):
        runner = self.runner(); release = threading.Event()
        def paused(canceled):
            while not release.is_set() and not canceled.is_set(): release.wait(.01)
        self.backend.wait_unpaused.side_effect = paused
        runner.start(self.route)
        try:
            with self.assertRaises(ValueError): runner.start(self.route)
            self.backend.dispatch.assert_not_called()
        finally:
            release.set(); runner.thread.join(3)
        self.assertEqual(self.backend.dispatch.call_count, 5)

    def test_restart_records_interruption_and_never_resumes_driving(self):
        (self.path/'run.json').write_text(json.dumps({'active':True,'state':'NAVIGATING','route':self.route}))
        runner = self.runner()
        self.assertEqual(runner.snapshot()['state'], 'INTERRUPTED')
        self.backend.dispatch.assert_not_called()

    def test_explicit_go_with_route_is_not_an_automatic_resume(self):
        d = message(); d['data']['command'] = 'go'
        self.assertEqual(message_plan(record(d))['kind'], 'route')

    def test_routes_for_other_vehicles_remain_inert(self):
        for extra in ({'vehicleId':'FOD-103'},):
            d = message(); d['data'].update(extra)
            self.assertEqual(message_plan(record(d))['kind'], 'ignored')
        self.assertEqual(message_plan(record({'lines':[{'points':[{'lat':30.,'lon':104.}]}]}))['kind'], 'ignored')

    def test_test_labeled_route_is_saved_for_operator_start(self):
        d=message();d['data'].update(missionid='COMM-TEST-001',testOnly=True)
        inbox=RemoteInbox(self.backend,self.path/'inbox.json',mock.Mock())
        self.assertIn('等待点击',inbox.submit(record(d)))
        self.assertEqual(len(inbox.routes()),1)
        self.backend.dispatch.assert_not_called()

    def test_malformed_routes_and_recovery_conflicts_are_rejected(self):
        for extra in ({'waypoints':[]}, {'recovery':True},
                      {'waypoints':[{'lat':30.,'lon':104.,'action':'park'},
                                    {'lat':30.1,'lon':104.,'action':'go'}]},
                      {'waypoints':[{'lat':30.,'lon':104.,'speed':-1}]},
                      {'waypoints':[{'lat':30.,'lon':104.,'speed':True}]},
                      {'waypoints':[{'lat':30.,'lon':104.,'action':'sweep'}]}):
            d=message();d['data'].update(extra)
            with self.assertRaises((ValueError,TypeError)): message_plan(record(d))

    def test_route_backend_never_arms_recovery_or_group_profile(self):
        b=RosRouteBackend.__new__(RosRouteBackend)
        b.mode={}
        b.lock=threading.RLock();b.mode_version=1;b.call=mock.Mock()
        b.prepare(False)
        self.assertNotIn(mock.call('/fod_navigation_mode/set_fod_enabled',True), b.call.call_args_list)
        self.assertFalse(any('set_group_profile' in c.args[0] for c in b.call.call_args_list))
        with self.assertRaises(ValueError):b.prepare(True)


if __name__ == '__main__': unittest.main()
