#!/usr/bin/env python3
"""Offline actuator-worker tests. No ROS or physical controller connection."""
import copy
import json
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from sweep_device_runtime import ROD_ACTIONS, SweepDevice, load_config, prepare_runtime

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'validation/sweep_device_20261114'
CONFIG = dict(ip='127.0.0.1', port=50003, timeout_s=.1,
              settle_s=.2, operation_timeout_s=.4)


def result(action, **changes):
    data = dict(success=True, state=int(action == 'recovery-start'),
                motor_confirmed=True, acknowledged=True, hydraulic_sent=True,
                duration_s=3, message=action)
    data.update(changes)
    return data


def finished(device, timeout=2):
    deadline = time.monotonic() + timeout
    while device.status()['active'] and time.monotonic() < deadline:
        time.sleep(.005)
    if device.status()['active']:
        raise AssertionError('worker did not finish')
    return device.status()


class SweepRuntimeTest(unittest.TestCase):
    def test_four_rod_actions_never_switch_motor_or_stop_motor_on_shutdown(self):
        for operation, (direction, duration) in ROD_ACTIONS.items():
            with self.subTest(operation=operation):
                receipt = dict(success=True,action=direction,duration_s=duration,state=-1,
                               acknowledged=True,hydraulic_sent=True,motor_command_sent=False,
                               motor_confirmed=False,position_confirmed=False)
                runner=Mock(return_value=receipt)
                device=SweepDevice(CONFIG,runner=runner)
                accepted, initial=device.submit(operation)
                self.assertTrue(accepted)
                self.assertEqual(initial['state'],'EXTENDING' if direction=='extend' else 'RETRACTING')
                final=finished(device)
                self.assertEqual(final['state'],'ROD_DONE')
                self.assertEqual(final['action'],operation)
                self.assertEqual(final['duration_s'],duration)
                self.assertFalse(final['position_confirmed'])
                self.assertFalse(final['command_result']['motor_confirmed'])
                device.shutdown()
                runner.assert_called_once_with(operation)

    def test_rod_is_single_pulse_while_busy_and_stop_is_queued(self):
        entered,release=threading.Event(),threading.Event()
        calls=[]
        def run(operation):
            calls.append(operation)
            if operation=='extend_2s':
                entered.set()
                self.assertTrue(release.wait(2))
                return dict(success=True,action='extend',duration_s=2,state=-1,
                            acknowledged=True,hydraulic_sent=True,motor_command_sent=False)
            return result(operation)
        device=SweepDevice(CONFIG,runner=run)
        try:
            device.submit('extend_2s')
            self.assertTrue(entered.wait(1))
            for operation in ('start',*ROD_ACTIONS):
                self.assertFalse(device.submit(operation)[0])
            self.assertTrue(device.submit('stop')[0])
            self.assertEqual(device.status()['state'],'STOPPING')
            release.set()
            self.assertEqual(finished(device)['state'],'OFF')
            self.assertEqual(calls,['extend_2s','off'])
        finally:
            release.set()
            device.shutdown()

    def test_incomplete_rod_ack_or_wrong_direction_duration_never_reports_done(self):
        receipt=dict(success=True,action='retract',duration_s=3,state=-1,
                     acknowledged=True,hydraulic_sent=True,motor_command_sent=False)
        for key,value in [('success',False),('action','extend'),('duration_s',2),
                          ('acknowledged',False),('hydraulic_sent',False),('motor_command_sent',True)]:
            with self.subTest(field=key):
                device=SweepDevice(CONFIG,runner=Mock(return_value=dict(receipt,**{key:value})))
                device.submit('retract_3s')
                self.assertEqual(finished(device)['state'],'FAILED')
                device.shutdown()

    def test_rod_subprocess_selects_original_cli_direction_and_duration(self):
        device=SweepDevice(CONFIG)
        for operation,(direction,duration) in ROD_ACTIONS.items():
            response=subprocess.CompletedProcess([],0,'{"success":true}','')
            with patch('sweep_device_runtime.subprocess.run',return_value=response) as call:
                device.invoke(operation)
                argv=call.call_args[0][0]
                self.assertEqual(argv[3],direction)
                self.assertEqual(argv[argv.index('--duration')+1],str(duration))
                self.assertNotIn('recovery-start',argv)
                self.assertNotIn('recovery-stop',argv)

    def test_unused_constructor_status_and_shutdown_do_not_invoke(self):
        runner = Mock(side_effect=AssertionError('unused controller connected'))
        device = SweepDevice(CONFIG, runner=runner)
        self.assertEqual(device.status()['state'], 'UNKNOWN')
        self.assertFalse(device.status()['position_confirmed'])
        device.shutdown()
        runner.assert_not_called()
        accepted, _ = device.submit('start')
        self.assertFalse(accepted)

    def test_repeated_start_while_starting_and_on_has_single_pulse(self):
        entered, release = threading.Event(), threading.Event()
        calls = []
        def run(action):
            calls.append(action)
            if action == 'recovery-start':
                entered.set()
                self.assertTrue(release.wait(2))
            return result(action)
        device = SweepDevice(CONFIG, runner=run)
        try:
            accepted, first = device.submit('start')
            self.assertTrue(accepted)
            self.assertTrue(entered.wait(1))
            for _ in range(20):
                accepted, repeated = device.submit('start')
                self.assertTrue(accepted)
                self.assertEqual(first['run_id'], repeated['run_id'])
            self.assertEqual(calls, ['recovery-start'])
            release.set()
            self.assertEqual(finished(device)['state'], 'ON')
            _, repeated = device.submit('start')
            self.assertEqual(first['run_id'], repeated['run_id'])
            self.assertEqual(calls, ['recovery-start'])
        finally:
            release.set()
            device.shutdown()
        self.assertEqual(calls, ['recovery-start', 'off'])

    def test_stop_during_start_is_responsive_ordered_and_never_overwritten(self):
        start_entered, start_release = threading.Event(), threading.Event()
        stop_entered, stop_release = threading.Event(), threading.Event()
        calls, updates = [], []
        def run(action):
            calls.append(action)
            entered, release = ((start_entered, start_release) if action == 'recovery-start'
                                else (stop_entered, stop_release))
            entered.set()
            self.assertTrue(release.wait(2))
            return result(action)
        device = SweepDevice(CONFIG, runner=run,
                             on_update=lambda data: updates.append(data))
        try:
            device.submit('start')
            self.assertTrue(start_entered.wait(1))
            begin = time.monotonic()
            accepted, stop = device.submit('stop')
            self.assertLess(time.monotonic()-begin, .2)
            self.assertTrue(accepted)
            self.assertEqual(stop['state'], 'STOPPING')
            self.assertEqual(device.submit('stop')[1]['run_id'], stop['run_id'])
            self.assertFalse(device.submit('start')[0])
            stop_index = len(updates)-1
            start_release.set()
            self.assertTrue(stop_entered.wait(1))
            self.assertEqual(device.status()['state'], 'STOPPING')
            self.assertTrue(device.status()['previous_command_result']['success'])
            self.assertEqual(calls, ['recovery-start', 'off'])
            stop_release.set()
            self.assertEqual(finished(device)['state'], 'OFF')
            self.assertNotIn('ON', [data['state'] for data in updates[stop_index:]])
        finally:
            start_release.set()
            stop_release.set()
            device.shutdown()
        self.assertEqual(calls, ['recovery-start', 'off'])

    def test_incomplete_or_failed_start_never_reports_on(self):
        for field, value in [('success', False), ('motor_confirmed', False),
                             ('state', 0), ('acknowledged', False),
                             ('hydraulic_sent', False), ('duration_s', 2)]:
            with self.subTest(field=field):
                device = SweepDevice(CONFIG, runner=lambda action:
                                     result(action, **{field: value}))
                device.submit('start')
                self.assertEqual(finished(device)['state'], 'FAILED')
                self.assertFalse(device.status()['position_confirmed'])
                device.shutdown()

    def test_runner_exception_records_failure_and_shutdown_attempts_off(self):
        calls = []
        def run(action):
            calls.append(action)
            if action == 'recovery-start':
                raise RuntimeError('simulated link failure')
            return result(action)
        device = SweepDevice(CONFIG, runner=run)
        device.submit('start')
        state = finished(device)
        self.assertEqual(state['state'], 'FAILED')
        self.assertIn('simulated link failure', state['message'])
        self.assertEqual(device.shutdown()['state'], 'OFF')
        self.assertEqual(calls, ['recovery-start', 'off'])

    def test_stop_only_then_shutdown_does_not_stop_again(self):
        runner = Mock(return_value=result('off'))
        device = SweepDevice(CONFIG, runner=runner)
        device.submit('stop')
        self.assertEqual(finished(device)['state'], 'OFF')
        device.shutdown()
        runner.assert_called_once_with('off')

    def test_shutdown_during_start_waits_for_then_stops_owned_device(self):
        entered, release = threading.Event(), threading.Event()
        calls = []
        def run(action):
            calls.append(action)
            if action == 'recovery-start':
                entered.set()
                self.assertTrue(release.wait(2))
            return result(action)
        device = SweepDevice(CONFIG, runner=run)
        device.submit('start')
        self.assertTrue(entered.wait(1))
        shutdown = threading.Thread(target=device.shutdown)
        shutdown.start()
        deadline = time.monotonic()+1
        while device.status()['state'] != 'STOPPING' and time.monotonic() < deadline:
            time.sleep(.005)
        self.assertEqual(device.status()['state'], 'STOPPING')
        release.set()
        shutdown.join(2)
        self.assertFalse(shutdown.is_alive())
        self.assertEqual(device.status()['state'], 'OFF')
        self.assertEqual(calls, ['recovery-start', 'off'])

    def test_public_status_is_copy_and_display_failure_does_not_alter_result(self):
        device = SweepDevice(CONFIG, runner=lambda action: result(action),
                             on_update=Mock(side_effect=RuntimeError('display gone')))
        device.submit('start')
        snapshot = finished(device)
        snapshot['command_result']['success'] = False
        self.assertTrue(device.status()['command_result']['success'])
        self.assertEqual(device.status()['state'], 'ON')
        self.assertEqual(device.shutdown()['state'], 'OFF')

    def test_subprocess_error_timeout_or_bad_json_never_confirms(self):
        device = SweepDevice(CONFIG)
        responses = [subprocess.CompletedProcess([], 2, json.dumps(result('recovery-start')), ''),
                     subprocess.CompletedProcess([], 0, 'not JSON', ''),
                     subprocess.CompletedProcess([], 0, '[]', '')]
        for response in responses:
            with patch('sweep_device_runtime.subprocess.run', return_value=response):
                self.assertFalse(device.invoke('recovery-start')['success'])
        with patch('sweep_device_runtime.subprocess.run',
                   side_effect=subprocess.TimeoutExpired(['simulated'], .1)):
            response = device.invoke('recovery-start')
            self.assertFalse(response['success'])
            self.assertTrue(response['execution_uncertain'])
        self.assertEqual(device.shutdown()['state'], 'UNKNOWN')

    def test_invalid_config_rejected_before_device_construction(self):
        OUTPUT.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=OUTPUT) as directory:
            path = Path(directory)/'config.json'
            for change in [dict(ip='host.invalid'), dict(port=True), dict(port=65536),
                           dict(timeout_s=0), dict(operation_timeout_s=float('nan')),
                           dict(settle_s=False)]:
                path.write_text(json.dumps(dict(CONFIG, **change)))
                with self.subTest(change=change), self.assertRaises(ValueError):
                    load_config(path)
            path.write_text('{')
            with self.assertRaises(ValueError):
                load_config(path)

    def test_prepare_runtime_preserves_existing_lock_inode_and_snapshots_config(self):
        OUTPUT.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=OUTPUT) as directory:
            base = Path(directory)
            (base/'config').mkdir()
            (base/'config/sweep_device.json').write_text(json.dumps(CONFIG))
            shared = base/'shared.lock'
            shared.write_text('existing lock inode must survive')
            inode = shared.stat().st_ino
            snapshot = base/'snapshot.json'
            with patch('sweep_device_runtime.WS', base), \
                    patch('sweep_device_runtime.lock_path', return_value=shared):
                prepare_runtime(snapshot)
            self.assertEqual(shared.stat().st_ino, inode)
            self.assertEqual(shared.read_text(), 'existing lock inode must survive')
            self.assertEqual(json.loads(snapshot.read_text()), CONFIG)


if __name__ == '__main__':
    unittest.main(verbosity=2)
