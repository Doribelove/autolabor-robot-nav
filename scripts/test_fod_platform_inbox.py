import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest import mock

from fod_platform_protocol import decode_incoming
from fod_platform_inbox import message_plan, RemoteInbox, RosInboxBackend
from autolabor_gps_keepout.targets import merge_targets


def record(doc, message_id=None, exchange='autopilot.mission.direct'):
    return dict(decode_incoming(json.dumps(doc).encode(), 'FOD-102'),
                system_ns=time.time_ns(), message_id=message_id, exchange=exchange)


class InboxTest(unittest.TestCase):
    def test_single_and_multi_stop_are_visible_and_scheduled_without_next(self):
        with tempfile.TemporaryDirectory() as directory:
            backend = mock.Mock()
            backend.schedule_route.return_value = dict(state='GUIDANCE_SENT', reason='started')
            inbox = RemoteInbox(backend, Path(directory)/'inbox.json', lambda _:None)
            singles = [dict(lat=30.335605, lon=104.439118, action='stop', speed=0)]
            routes = [singles, [dict(lat=30.335534, lon=104.439327, action='go')] + singles]
            for points in routes:
                msg = record(dict(missionId='MISSION-001', vehicleId='FOD-102',
                                  type='normal', waypoints=points))
                inbox.submit(msg)
                self.assertIn('重复消息', inbox.submit(msg))
            self.assertEqual([len(row['points']) for row in inbox.routes()], [1, 2])
            inbox.start()
            try:
                end = time.monotonic()+3
                while backend.schedule_route.call_count < 2 and time.monotonic() < end:
                    time.sleep(.01)
            finally:
                inbox.close()
            self.assertEqual(backend.schedule_route.call_count, 2)
            for call in backend.schedule_route.call_args_list:
                self.assertFalse(call.kwargs['only_if_running'])
            backend.control.assert_not_called()

    def test_multi_guidance_takeover_prepares_before_release_and_start(self):
        backend=RosInboxBackend();calls=mock.Mock()
        backend.guidance_backend=calls.navigation
        backend.guidance_takeover=calls.takeover
        backend.guidance_route_start=calls.start
        backend.control=calls.control
        route={'points':[{'latitude':30.,'longitude':104.}]}
        backend.guide_route(route)
        self.assertEqual(calls.mock_calls,[mock.call.takeover(),mock.call.navigation.prepare(False),
                                          mock.call.control(False),mock.call.start(route)])

    def test_1118_next_and_current_position_control_need_no_waypoints(self):
        for wrap in (False, True):
            for fields, action in (({'type':'next'}, 'resume'),
                                   ({'type':'controlPoints'}, 'pause'),
                                   ({'type':'normal', 'action':'stop'}, 'pause')):
                doc = dict(vehicleId='FOD-102', missionId='FIELD-001', **fields)
                value = {'datatype':'ROUTE_GUIDANCE', 'data':doc} if wrap else doc
                plan = message_plan(record(value))
                self.assertEqual((plan['kind'], plan['action']), ('control', action))
                self.assertNotIn('points', plan)

    def test_next_matches_current_arrived_stop_and_is_deduplicated(self):
        with tempfile.TemporaryDirectory() as directory:
            backend = mock.Mock()
            backend.waiting_stop.return_value = None
            backend.release_stop.return_value = 'released'
            inbox = RemoteInbox(backend, Path(directory)/'inbox.json', lambda _:None)
            release = record(dict(vehicleId='FOD-102', missionId='FIELD-001', type='next'))
            with self.assertRaisesRegex(ValueError, '已到达'):
                inbox.submit(release)
            backend.waiting_stop.return_value = ('run-id', 'stop-route', 2)
            inbox.submit(release)
            self.assertIn('重复消息', inbox.submit(release))
            inbox.start()
            try:
                end = time.monotonic()+3
                while not backend.release_stop.called and time.monotonic() < end:
                    time.sleep(.01)
            finally:
                inbox.close()
            backend.release_stop.assert_called_once_with('FIELD-001', ['run-id', 'stop-route', 2])
            backend.schedule_route.assert_not_called()
            backend.control.assert_not_called()

    def test_prepare_failure_never_releases_or_publishes(self):
        backend=RosInboxBackend()
        backend.guidance_backend=mock.Mock()
        backend.guidance_route_start=mock.Mock()
        backend.guidance_backend.prepare.side_effect=RuntimeError('clear failed')
        backend.control=mock.Mock()
        with self.assertRaisesRegex(RuntimeError,'clear failed'):
            backend.guide_route({'points':[{'latitude':30.,'longitude':104.}]})
        backend.control.assert_not_called()
        backend.guidance_route_start.assert_not_called()

    def test_1118_foreign_controls_remain_inert(self):
        for extra in ({'vehicleId':'FOD-103'}, {'vehicleId':'100'}, {'vehicleId':'1'}):
            doc = dict(vehicleId='FOD-102', missionId='FIELD-001', type='next')
            doc.update(extra)
            self.assertEqual(message_plan(record({'datatype':'ROUTE_GUIDANCE','data':doc}))['kind'], 'ignored')
        with self.assertRaises(ValueError):
            record({'datatype':'ROUTE_GUIDANCE','data':{'type':'normal'}})

    def test_test_labels_do_not_change_normal_message_handling(self):
        for identity in ('COMM-TEST-FOD-102-002','LOCAL-LINK-CHECK-001','M001'):
            for marker in ('testOnly','TEST_ONLY'):
                for doc,kind in (({'vehicleId':'FOD-102','TARGETS':[{'lat':30.,'lon':104.}]},'targets'),
                                 ({'CMD':'1002','DEVICE':'FOD-102'},'control'),
                                 ({'type':'next','vehicleId':'FOD-102'},'control'),
                                 ({'type':'normal','vehicleId':'FOD-102','waypoints':[
                                     {'lat':30.,'lon':104.,'action':'go'}]},'route')):
                    data=dict(doc,missionId=identity,**{marker:True})
                    value=record(data)
                    value['amqp_headers']={'TEST_ONLY':True,'test_only':True}
                    self.assertEqual(message_plan(value)['kind'],kind)
                    if kind!='targets':
                        wrapped=record({'datatype':'ROUTE_GUIDANCE',marker:True,'data':data}) if 'CMD' not in doc else None
                        if wrapped:self.assertEqual(message_plan(wrapped)['kind'],kind)
        conflicting_labels=record({'datatype':'ROUTE_GUIDANCE','testOnly':True,'data':{
            'missionId':'COMM-TEST-M','vehicleId':'FOD-102','testOnly':False,'type':'next'}})
        self.assertEqual(message_plan(conflicting_labels)['kind'],'control')

    def test_broadcast_fod_device_is_source_not_control_recipient(self):
        report = {'CMD':'1007','DEVICE':'100','TARGETS':[{'LAT':30.1,'LON':104.1}]}
        for doc in (report, dict(report, vehicleId='FOD-102')):
            self.assertEqual(message_plan(record(doc, exchange='FOD_CAR_TARGET_CLIENT'))['kind'], 'ignored')
        self.assertEqual(message_plan(record(report))['kind'], 'ignored')

    def test_groups_and_single_fod_alert(self):
        grouped = message_plan(record({'datatype':'FOD_TARGETS','vehicleId':'FOD-102',
                                       'data':[[{'lat':30.,'lon':104.}], [{'lat':31.,'lon':105.}]]}))
        self.assertIn('-G1-', grouped['points'][0]['name'])
        self.assertIn('-G2-', grouped['points'][1]['name'])
        single = message_plan(record({'id':'F-1','vehicleId':'FOD-102','type':'FOD','lat':30.,'lon':104.}))
        self.assertEqual(len(single['points']), 1)

    def test_bad_coords_not_swapped_and_batch_not_partially_imported(self):
        with self.assertRaises(ValueError):
            record({'TARGETS':[{'lat':30.,'lon':104.},{'lat':104.,'lon':30.}]})

    def test_maps_and_other_vehicle_packets_are_not_goals(self):
        for doc in ({'lines':[{'points':[{'lat':30.,'lon':104.}]}]},
                    {'vehicleId':'FOD-103','TARGETS':[{'lat':30.,'lon':104.}]}):
            self.assertEqual(message_plan(record(doc))['kind'], 'ignored')

    def test_recovery_waypoints_become_saved_points_only(self):
        self.assertEqual(message_plan(record({'type':'recovery','vehicleId':'FOD-102',
            'waypoints':[{'lat':30.,'lon':104.,'action':'go'}]}))['kind'], 'targets')

    def test_controls_require_recipient_and_resume_identifier(self):
        for doc in ({'CMD':'1002'}, {'CMD':'1001','DEVICE':'100'},
                    {'CMD':'1002','vehicleId':'FOD-102','DEVICE':'FOD-103'}):
            self.assertEqual(message_plan(record(doc))['kind'], 'ignored')
        self.assertEqual(message_plan(record({'CMD':'1002','DEVICE':'FOD-102'}))['action'], 'brake')
        resume = record({'CMD':'1001','DEVICE':'FOD-102'})
        self.assertEqual(message_plan(resume)['action'], 'resume')
        self.assertEqual(message_plan(dict(resume, redelivered=True))['kind'], 'ignored')
        with self.assertRaises(ValueError):
            message_plan(record({'vehicleId':'FOD-102','action':'resume'}))
        self.assertEqual(message_plan(record({'vehicleId':'FOD-102','action':'resume'}, 'unique'))['action'], 'resume')

    def test_atomic_append_preserves_old_points_and_deduplicates(self):
        old = [dict(name='pt1',latitude=30.,longitude=104.)]
        batch = message_plan(record({'vehicleId':'FOD-102','TARGETS':[{'lat':30.1,'lon':104.1}]}))['points']
        first = merge_targets(old, batch)
        self.assertEqual(first[0], old[0])
        self.assertEqual(merge_targets(first,batch), first)
        with self.assertRaises(ValueError):
            merge_targets(old,[dict(name='pt1',latitude=30.2,longitude=104.)])
        self.assertEqual(len(old),1)

    def test_map_retains_platform_id_and_first_coordinates_on_incremental_batches(self):
        def items(points):
            return message_plan(record(dict(datatype='FOD_TARGETS', vehicleId='FOD-102',
                                            missionId='M', data=points)))['points']
        first = items([dict(id=1, lat=30., lon=104.)])
        later = items([dict(id=1, lat=30.1, lon=104.), dict(id=2, lat=30., lon=104.)])
        merged = merge_targets(first, later)
        self.assertEqual(merged, first + [later[1]])
        self.assertEqual([p['fod_id'] for p in merged], [1,2])

    def test_worker_saves_only_points_and_controls_do_not_replay(self):
        with tempfile.TemporaryDirectory() as directory:
            backend = mock.Mock()
            backend.merge.return_value = 'saved'
            backend.control.return_value = 'ok'
            path = Path(directory)/'inbox.json'
            updates = []
            inbox = RemoteInbox(backend,path,updates.append)
            data = record({'vehicleId':'FOD-102','TARGETS':[{'lat':30.1,'lon':104.1}]})
            stop = record({'vehicleId':'FOD-102','command':'stop','commandId':'stop-1'})
            inbox.submit(data); inbox.submit(data); inbox.submit(stop); inbox.start()
            deadline = time.monotonic()+3
            while len(updates)<3 and time.monotonic()<deadline:
                time.sleep(.01)
            inbox.close()
            backend.merge.assert_called_once()
            backend.control.assert_called_once_with(True)
            second = RemoteInbox(backend,path,updates.append)
            self.assertIn('重复消息', second.submit(stop))
            with self.assertRaises(ValueError):
                second.submit(record({'vehicleId':'FOD-102','action':'resume','commandId':'stop-1'}))
            second.start(); second.close()
            backend.control.assert_called_once()

    def test_demo_parses_controls_without_service_calls(self):
        with tempfile.TemporaryDirectory() as directory:
            backend = mock.Mock()
            inbox = RemoteInbox(backend,Path(directory)/'state.json',lambda x:None,False)
            self.assertIn('不执行车辆动作', inbox.submit(record({'CMD':'1002','DEVICE':'FOD-102'})))
            backend.control.assert_not_called()

    def test_brake_and_continue_execute_in_received_order(self):
        with tempfile.TemporaryDirectory() as directory:
            backend = mock.Mock()
            backend.control.return_value = 'ok'
            inbox = RemoteInbox(backend, Path(directory)/'state.json', lambda _:None)
            inbox.submit(record({'CMD':1002,'DEVICE':'FOD-102'}, 'emergency'))
            inbox.submit(record({'CMD':1001,'DEVICE':'FOD-102'}, 'continue'))
            inbox.start()
            try:
                deadline = time.monotonic()+3
                while inbox.jobs['control:continue']['state'] != 'RESUMED' and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertEqual(inbox.jobs['control:emergency']['state'], 'PAUSED')
                self.assertEqual(inbox.jobs['control:continue']['state'], 'RESUMED')
                self.assertEqual(backend.control.call_args_list, [mock.call(True), mock.call(False)])
            finally:
                inbox.close()


if __name__ == '__main__':
    unittest.main()
