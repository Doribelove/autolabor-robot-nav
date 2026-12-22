#!/usr/bin/env python3
"""Status transport races, with all ROS I/O and worker execution intercepted."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
from sweeper_mcp import ros_backend
from sweeper_mcp.agent import AgentRunner


class Clock:
    def __init__(self):
        self.now = 100.
        self.deliver = lambda: None

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds
        self.deliver()


class StatusDelivery(unittest.TestCase):
    def make(self, initial, expected='a' * 32):
        clock = Clock()
        backend = ros_backend.ROSBackend()
        backend._ensure = lambda: None
        backend._rospy = SimpleNamespace(is_shutdown=lambda: False)
        backend._relative_run_id = expected
        backend._latest['relative_coverage'] = SimpleNamespace(data=json.dumps(initial))
        backend._received['relative_coverage'] = clock.now
        return backend, clock

    def test_agent_waits_for_new_run_after_start_ack(self):
        # Both cached IDLE and a previous completed task can be fresh when the
        # service ACK arrives. Neither is a failure or completion of this run.
        for initial in ({'state': 'IDLE', 'active': False},
                        {'state': 'COVERED', 'active': False, 'run_id': 'b' * 32}):
            with self.subTest(initial=initial):
                backend, clock = self.make(initial)
                delivered = {'run_id': 'a' * 32, 'state': 'COVERED', 'active': False}
                def deliver():
                    if clock.now >= 100.12:
                        backend._cache('relative_coverage')(SimpleNamespace(data=json.dumps(delivered)))
                clock.deliver = deliver
                calls = []
                def call(name, *args, **kwargs):
                    calls.append(name)
                    if name != 'get_relative_coverage_status':
                        return {'text': '{}', 'is_error': False}
                    result = backend.get_relative_coverage_status()
                    return {'text': result.text, 'is_error': result.is_error}
                runner = object.__new__(AgentRunner)
                runner.mcp = SimpleNamespace(call_tool=call)
                runner.coverage_wait_timeout = 5.
                runner._check_cancelled = lambda: None
                runner._authorised = lambda: True
                runner._cancel = threading.Event()
                runner.poll_interval = .001
                runner.event_callback = None
                with patch.object(ros_backend, 'time', clock):
                    ok, result = runner._poll_relative_coverage(
                        'start_relative_coverage', json.dumps({'run_id': 'a' * 32}))
                self.assertTrue(ok)
                self.assertEqual(json.loads(result), delivered)
                self.assertNotIn('cancel_relative_coverage', calls)

    def test_foreign_or_missing_status_does_not_become_success(self):
        for initial in ({}, {'state': 'COMPLETE', 'active': False, 'run_id': 'b' * 32}):
            backend, clock = self.make(initial)
            with patch.object(ros_backend, 'time', clock):
                result = backend.get_relative_coverage_status()
            self.assertTrue(result.is_error)
            self.assertEqual(json.loads(result.text)['expected_run_id'], 'a' * 32)
            self.assertGreaterEqual(clock.now, 102.5)
            self.assertLess(clock.now, 102.54)

    def test_real_failure_for_current_run_is_returned_immediately(self):
        status = {'run_id': 'a' * 32, 'state': 'FAILED', 'active': False, 'detail': 'blocked'}
        backend, clock = self.make(status)
        with patch.object(ros_backend, 'time', clock):
            result = backend.get_relative_coverage_status()
        self.assertFalse(result.is_error)
        self.assertEqual(json.loads(result.text), status)
        self.assertEqual(clock.now, 100.)

    def test_readonly_observer_without_owned_run_gets_latest(self):
        status = {'run_id': 'b' * 32, 'state': 'SWEEPING', 'active': True}
        backend, clock = self.make(status, expected='')
        with patch.object(ros_backend, 'time', clock):
            result = backend.get_relative_coverage_status()
        self.assertEqual(json.loads(result.text), status)


class CommandAcknowledgement(unittest.TestCase):
    def test_start_and_return_publish_before_starting_worker(self):
        import relative_coverage_node as module
        with tempfile.TemporaryDirectory() as directory:
            node = object.__new__(module.RelativeCoverage)
            node.lock = threading.RLock()
            node.active = node.other_goal_active = False
            node.data = dict(state='IDLE', active=False)
            node.stop = threading.Event()
            node.output = Path(directory)
            node.frame = 'camera_init'
            node.pose = lambda: (2., 3., 0.)
            node.client = SimpleNamespace(wait_for_server=lambda _: True)
            node.footprint = [(1.32,.45),(1.32,-.45),(-.62,-.45),(-.62,.45)]
            node.preview_swaths = lambda lanes, region: None
            published = []
            node.publish = lambda _: published.append(copy.deepcopy(node.data))
            expected_state = ['PREPARING']
            def worker_start():
                self.assertTrue(published)
                self.assertEqual(published[-1]['state'], expected_state[0])
                self.assertEqual(published[-1]['run_id'], 'a' * 32)
                self.assertTrue(published[-1]['active'])
            with patch.object(module.rospy, 'wait_for_service'), \
                 patch.object(module.rospy, 'get_param', side_effect=lambda key,default:default), \
                 patch.object(module.threading, 'Thread', return_value=SimpleNamespace(start=worker_start)):
                request = SimpleNamespace(operation='start', run_id='a' * 32, length_m=3., width_m=1.)
                response = node.command(request)
                self.assertTrue(response.accepted)
                node.active = False
                node.data.update(state='COVERED', active=False)
                request.operation = 'return'
                expected_state[0] = 'RETURNING'
                self.assertTrue(node.command(request).accepted)


if __name__ == '__main__':
    unittest.main(verbosity=2)
