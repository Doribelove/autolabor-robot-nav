import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest import mock

from fod_platform_inbox import RemoteInbox
from test_fod_platform_inbox import record


def targets(name, lon=104., groups=None):
    return record({'datatype': 'FOD_TARGETS', 'data': {
        'missionId': name, 'vehicleId': 'FOD-102',
        'groups': groups if groups is not None else [[{'lat': 30., 'lon': lon}]]}})


class LatestFodTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/'inbox.json'
        self.backend = mock.Mock()
        self.backend.merge.return_value = 'saved'
        self.backend.control.return_value = 'paused'
        self.updates = []
        self.inbox = RemoteInbox(self.backend, self.path, self.updates.append)

    def start(self, inbox=None):
        inbox = inbox or self.inbox
        inbox.start()
        self.addCleanup(inbox.close)

    def wait_for(self, check):
        deadline = time.monotonic()+4
        while not check() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue(check())

    def test_latest_message_keeps_all_groups_and_history(self):
        self.inbox.submit(targets('old'))
        self.inbox.submit(targets('new', groups=[
            [{'lat': 30., 'lon': 105.}], [],
            [{'lat': 31., 'lon': 106.}, {'lat': 32., 'lon': 107.}]]))
        rows = self.inbox.groups()
        self.assertEqual([g['identifier'] for g in rows], ['new', 'new'])
        self.assertEqual([g['group'] for g in rows], [0, 2])
        self.assertEqual([len(g['points']) for g in rows], [1, 2])
        self.assertEqual(len(json.loads(self.path.read_text())), 2)
        latest = json.loads(self.inbox.latest_path.read_text())
        self.assertEqual(latest['identifier'], 'new')
        self.assertEqual(len(latest['points']), 3)
        rows[0]['points'].clear()
        self.assertEqual(len(self.inbox.groups()[0]['points']), 1)
        self.backend.control.assert_not_called()

    def test_old_redelivery_cannot_restore_an_older_message(self):
        first, second = targets('old'), targets('new', 105.)
        self.inbox.submit(first); self.inbox.submit(second)
        self.assertIn('重复消息', self.inbox.submit(first))
        self.inbox.submit(second)
        self.assertEqual(self.inbox.groups()[0]['identifier'], 'new')
        self.assertEqual(len(self.inbox.jobs), 2)

    def test_clock_adjustment_does_not_change_reception_order(self):
        first, second = targets('old'), targets('new', 105.)
        first['system_ns'] = 200
        second['system_ns'] = 100
        self.inbox.submit(first); self.inbox.submit(second)
        self.assertEqual(self.inbox.groups()[0]['identifier'], 'new')
        restored = RemoteInbox(self.backend, self.path, self.updates.append)
        self.assertEqual(restored.groups()[0]['identifier'], 'new')

    def test_restart_restores_latest_only_and_reimports_without_driving(self):
        self.inbox.submit(targets('old'))
        self.inbox.submit(targets('new', 105.))
        self.start()
        self.wait_for(lambda: self.inbox.target_status()['state'] == 'SAVED')
        self.inbox.close()
        self.backend.reset_mock()
        restored = RemoteInbox(self.backend, self.path, self.updates.append)
        self.assertEqual(restored.groups()[0]['identifier'], 'new')
        self.assertEqual(restored.target_status()['source'], 'local_cache')
        self.start(restored)
        self.wait_for(lambda: restored.target_status()['state'] == 'SAVED')
        self.backend.merge.assert_called_once()
        self.assertEqual(self.backend.merge.call_args.args[0][0]['longitude'], 105.)
        self.backend.control.assert_not_called()

    def test_queue_burst_imports_only_current_message(self):
        for i in range(30):
            self.inbox.submit(targets('message-'+str(i), 104.+i*.001))
        self.start()
        self.wait_for(lambda: self.inbox.target_status()['state'] == 'SAVED')
        self.backend.merge.assert_called_once()
        self.assertIn('message-29', self.backend.merge.call_args.args[0][0]['name'])
        self.assertEqual(sum(j['state'] == 'SUPERSEDED' for j in self.inbox.jobs.values()), 29)

    def test_other_packets_do_not_displace_latest_fod_or_route_catalog(self):
        self.inbox.submit(targets('latest'))
        for doc in [
            {'vehicleId': 'FOD-103', 'TARGETS': [{'lat': 31., 'lon': 105.}]},
            {'CMD': '1002', 'DEVICE': 'FOD-102'},
            {'missionId': 'route', 'vehicleId': 'FOD-102', 'waypoints': [{'lat': 31., 'lon': 105.}]},
        ]:
            self.inbox.submit(record(doc))
        with self.assertRaises(ValueError):
            self.inbox.submit(targets('invalid', groups=[]))
        self.assertEqual(self.inbox.groups()[0]['identifier'], 'latest')
        self.assertEqual(self.inbox.routes()[0]['identifier'], 'route')
        self.assertEqual(json.loads(self.inbox.latest_path.read_text())['identifier'], 'latest')

    def test_old_upload_cannot_claim_new_assignment_or_replace_it_after_reboot(self):
        self.path.write_text(json.dumps({'targets:old':dict(kind='targets', key='targets:old', identifier='old',
                            received_ns=1, group_count=1, point_groups=[0], state='PENDING',
                            points=[dict(name='old-target',latitude=30.,longitude=104.)])}))
        restored=RemoteInbox(self.backend,self.path,self.updates.append,inbox_queue='autolabor.FOD-102.inbox')
        self.assertEqual(restored.groups(),[])
        assignment=targets('assigned')
        upload=dict(assignment,exchange='FOD_CAR_TARGET_CLIENT')
        self.assertIn('上报平台',restored.submit(upload))
        self.assertEqual(restored.groups(),[])
        restored.submit(assignment)
        private=dict(assignment,exchange='',routing_key='autolabor.FOD-105.inbox')
        self.assertIn('非任务下行',restored.submit(private))
        anonymous=record(dict(datatype='FOD_TARGETS',data=[dict(lat=30.,lon=105.)]))
        self.assertIn('未指定接收车',restored.submit(dict(anonymous,routing_key='autolabor.FOD-102.inbox')))
        self.assertEqual(restored.groups()[0]['identifier'],'assigned')
        self.assertIn('targets:old',restored.jobs)

    def test_inflight_old_import_cannot_overwrite_new_snapshot_or_display(self):
        started, release = threading.Event(), threading.Event()
        def merge(points):
            if points[0]['longitude'] == 104.:
                started.set(); release.wait(3)
            return 'saved'
        self.backend.merge.side_effect = merge
        self.inbox.submit(targets('old'))
        self.start()
        self.assertTrue(started.wait(2))
        try:
            self.inbox.submit(targets('new', 105.))
            last_old_update = len(self.updates)
        finally:
            release.set()
        self.wait_for(lambda: self.inbox.target_status()['state'] == 'SAVED')
        self.assertEqual(self.inbox.latest['identifier'], 'new')
        self.assertTrue(all(j['identifier'] == 'new' for j in self.updates[last_old_update:]))
        self.assertEqual(json.loads(self.inbox.latest_path.read_text())['identifier'], 'new')


if __name__ == '__main__':
    unittest.main()
