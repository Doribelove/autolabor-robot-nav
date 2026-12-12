"""Mission replacement and FIFO tests with real inbox/runner, no ROS or hardware."""
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

from fod_platform_inbox import RemoteInbox, RosInboxBackend
from fod_platform_protocol import decode_incoming
from fod_platform_routes import RouteRunner


class Navigation:
    def __init__(self):
        self.goals, self.events = [], []
        self.paused = False

    def idle(self): return True
    def begin_task(self, check): check()
    def prepare(self, recovery=False, check_cancel=lambda:None):
        check_cancel()
        assert not recovery
        self.events.append('clear_old_route')
    def set_speed(self, value): pass
    def restore_speed(self): pass
    def wait_unpaused(self, canceled):
        while self.paused and not canceled.is_set(): canceled.wait(.005)
    def dispatch(self, point):
        goal = dict(point=point, done=threading.Event(), result='GPS_ARRIVED')
        self.goals.append(goal)
        return goal
    def wait_result(self, point, receipt, recovery, check, progress):
        while not receipt['done'].wait(.005): check()
        check()
        return {'result':receipt['result']}
    def stop(self): self.events.append('stop')


class MissionQueueTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.nav=Navigation();self.backend=RosInboxBackend()
        self.runner=RouteRunner(self.nav,self.root/'route.json')
        self.backend.guidance_runner=self.runner
        self.backend.guidance_backend=self.nav
        self.backend.guidance_route_start=lambda route:self.runner.start(route,prepared=True)
        def takeover():
            self.runner.cancel('different mission',takeover=True)
            if self.runner.thread:self.runner.thread.join(2)
        self.backend.guidance_takeover=takeover
        def control(paused):
            self.backend.remote_paused = paused
            self.nav.paused=paused;self.nav.events.append(('pause',paused));return 'ok'
        self.backend.control=control
        self.inbox=RemoteInbox(self.backend,self.root/'inbox.json',lambda _:None)
        self.inbox.start()
        self.addCleanup(self.close)

    def close(self):
        self.inbox.close();self.runner.close()

    def wait(self, predicate):
        end=time.monotonic()+3
        while time.monotonic()<end:
            if predicate():return
            time.sleep(.005)
        self.fail(str(self.runner.snapshot()))

    def receive(self, mission, lats=None, tail='stop', actions=None, **extra):
        doc=dict(missionId=mission,vehicleId='FOD-102',type='normal' if lats else 'next')
        if lats:
            actions = actions or ['go'] * (len(lats)-1) + [tail]
            doc['waypoints'] = [dict(lat=lat, lon=104., action=action)
                                for lat, action in zip(lats, actions)]
        doc.update(extra)
        rec=dict(decode_incoming(json.dumps(doc).encode(),'FOD-102'),system_ns=time.time_ns())
        return self.inbox.submit(rec)

    def start_first(self, lats=(30.,30.01)):
        self.receive('A',lats)
        self.wait(lambda:len(self.nav.goals)==1)

    def finish(self,index):self.nav.goals[index]['done'].set()
    def sent(self):return [g['point']['latitude'] for g in self.nav.goals]

    def command(self, code):
        body = json.dumps({'CMD':str(code), 'DEVICE':'FOD-102'}).encode()
        self.inbox.submit(dict(decode_incoming(body, 'FOD-102'), system_ns=time.time_ns()))

    def test_same_mission_keeps_all_first_points_then_fifo_without_terminal_next(self):
        self.start_first()
        before=list(self.nav.events)
        self.receive('A',[30.02,30.03]);self.receive('A',[30.04,30.05])
        self.wait(lambda:len(self.runner.snapshot().get('pending_routes',[]))==2)
        self.receive('A',[30.04,30.05])
        with self.assertRaisesRegex(ValueError, '已到达'):
            self.receive('A')
        self.assertEqual(self.nav.events,before)
        self.assertEqual(self.sent(),[30.])
        for i in range(6):
            self.wait(lambda:len(self.nav.goals)>i)
            self.finish(i)
        self.wait(lambda:self.runner.snapshot()['state']=='COMPLETED')
        self.assertEqual(self.sent(),[30.,30.01,30.02,30.03,30.04,30.05])
        self.assertEqual(len(self.runner.snapshot()['completed_routes']),3)

    def test_other_mission_replaces_active_route_and_discards_old_queue(self):
        self.start_first()
        self.receive('A',[30.02,30.03])
        self.wait(lambda:len(self.runner.snapshot()['pending_routes'])==1)
        self.receive('B',[31.,31.01])
        self.wait(lambda:len(self.nav.goals)==2)
        self.assertEqual(self.sent(),[30.,31.])
        self.finish(1);self.wait(lambda:len(self.nav.goals)==3);self.finish(2)
        self.wait(lambda:self.runner.snapshot()['state']=='COMPLETED')
        self.assertEqual(self.sent(),[30.,31.,31.01])
        self.assertEqual(self.runner.snapshot()['pending_routes'],[])

    def test_single_point_guidance_is_tracked_and_go_only_update_is_queued(self):
        self.start_first([30.])
        self.receive('A',[30.02,30.03],tail='go')
        self.wait(lambda:len(self.runner.snapshot()['pending_routes'])==1)
        self.assertEqual(self.sent(),[30.]);self.finish(0)
        self.wait(lambda:len(self.nav.goals)==2)
        self.assertEqual(self.sent(),[30.,30.02])

    def test_middle_stop_requires_next_even_if_same_mission_route_is_waiting(self):
        self.receive('A', [30., 30.01, 30.02, 30.03], actions=['go', 'stop', 'go', 'stop'])
        self.wait(lambda:len(self.nav.goals)==1)
        self.finish(0)
        self.wait(lambda:len(self.nav.goals)==2)
        self.finish(1)
        self.wait(lambda:self.runner.snapshot()['state']=='WAITING_NEXT')
        self.receive('A', [30.04, 30.05], tail='go')
        self.wait(lambda:len(self.runner.snapshot()['pending_routes'])==1)
        self.assertEqual(self.runner.snapshot()['state'], 'WAITING_NEXT')
        self.assertEqual(self.sent(), [30., 30.01])
        with self.assertRaisesRegex(ValueError, '编号匹配'):
            self.receive('B')
        self.receive('A')
        for i in range(2, 6):
            self.wait(lambda:len(self.nav.goals)>i)
            self.finish(i)
        self.wait(lambda:self.runner.snapshot()['state']=='COMPLETED')
        self.assertEqual(self.sent(), [30., 30.01, 30.02, 30.03, 30.04, 30.05])

    def test_terminal_stop_accepts_later_go_route_without_next(self):
        self.start_first([30.])
        self.finish(0)
        self.wait(lambda:self.runner.snapshot()['state']=='COMPLETED')
        self.assertFalse(self.runner.snapshot()['active'])
        self.assertTrue(self.runner.accepts_route_update())
        restored = RouteRunner(self.nav, self.runner.path)
        self.assertFalse(restored.accepts_route_update())
        with self.assertRaisesRegex(ValueError, '已到达'):
            self.receive('A')
        self.receive('B', [31.], tail='go')
        self.wait(lambda:len(self.nav.goals)==2)
        self.assertEqual(self.sent(), [30., 31.])

    def test_independent_pause_does_not_release_when_advancing_queue(self):
        self.start_first()
        self.receive('A',[30.02,30.03])
        self.wait(lambda:len(self.runner.snapshot()['pending_routes'])==1)
        self.finish(0);self.wait(lambda:len(self.nav.goals)==2)
        rec=dict(decode_incoming(b'{"action":"stop","vehicleId":"FOD-102"}','FOD-102'),system_ns=time.time_ns())
        self.inbox.submit(rec);self.wait(lambda:self.nav.paused)
        self.finish(1);time.sleep(.05)
        self.assertEqual(self.sent(),[30.,30.01])
        self.assertTrue(self.nav.paused)

    def test_new_mission_takes_over_after_brake_and_preserves_old_route_history(self):
        self.start_first()
        self.command(1002)
        self.wait(lambda:self.nav.paused)
        self.receive('A', [30.02, 30.03], tail='go')
        self.wait(lambda:len(self.runner.snapshot()['pending_routes']) == 1)
        self.assertEqual(self.sent(), [30.])
        self.receive('B', [31., 31.01], tail='go')
        self.wait(lambda:len(self.sent()) == 2)
        self.assertFalse(self.nav.paused)
        self.command(1001)
        self.finish(1)
        self.wait(lambda:len(self.sent()) == 3)
        self.finish(2)
        self.wait(lambda:self.runner.snapshot()['state'] == 'COMPLETED')
        history = [json.loads(line) for line in self.runner.path.with_suffix('.jsonl').read_text().splitlines()]
        old = next(row for row in reversed(history) if row['route']['mission_id'] == 'A')
        self.assertEqual([p['latitude'] for p in old['route']['points']], [30., 30.01])
        self.assertEqual([p['latitude'] for p in old['discarded_routes'][0]['points']], [30.02, 30.03])
        self.assertEqual(self.sent(), [30., 31., 31.01])

    def test_all_go_mission_takes_over_from_braked_idle_but_not_unbraked_idle(self):
        self.receive('SAVED', [30.], tail='go')
        self.wait(lambda:self.inbox.latest.get('state') == 'SAVED')
        self.assertEqual(self.sent(), [])
        self.command(1002)
        self.receive('NEW', [31.], tail='go')
        self.wait(lambda:len(self.sent()) == 1)
        self.assertEqual(self.sent(), [31.])
        self.assertFalse(self.nav.paused)

    def test_failure_does_not_execute_waiting_route(self):
        self.start_first()
        self.receive('A',[30.02,30.03])
        self.wait(lambda:len(self.runner.snapshot()['pending_routes'])==1)
        self.nav.goals[0]['result']='ABORTED';self.finish(0)
        self.wait(lambda:self.runner.snapshot()['state']=='FAILED')
        self.assertEqual(self.sent(),[30.])
        self.assertEqual(len(self.runner.snapshot()['discarded_routes']),1)

    def test_restart_never_replays_pending_routes(self):
        self.start_first()
        self.receive('A',[30.02,30.03])
        self.wait(lambda:len(self.runner.snapshot()['pending_routes'])==1)
        saved=self.runner.snapshot()
        path=self.root/'restart.json';path.write_text(json.dumps(saved))
        other=RouteRunner(self.nav,path)
        self.assertEqual(other.snapshot()['state'],'INTERRUPTED')
        self.assertEqual(other.snapshot()['pending_routes'],[])
        self.assertEqual(self.sent(),[30.])


if __name__=='__main__':unittest.main()
