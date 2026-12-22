#!/usr/bin/env python3
"""Isolated task ordering, first-frame retention and timed apparatus regression."""
import json
import math
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/sweeper_mcp/scripts'))
from test_agent_planning import FakeLLM,LocalMCP,_step
from sweeper_mcp.agent import AgentRunner
from sweeper_mcp.mock_backend import MockBackend
from test_relative_coverage import Orchestration
from sweep_device_runtime import SweepDevice
from test_sweep_device_runtime import CONFIG,finished
from sweep_test import SweepTester

TEXT='请清扫车头正前方宽两米、长十米的区域，完成后返回本次起点'
PLAN=dict(steps=[_step('start_relative_coverage',dict(width_m=2,length_m=10)),_step('return_to_coverage_start',{})])
ORDER=['prepare_relative_coverage','start_sweep_device','start_relative_coverage','stop_sweep_device','retract_sweep_device','return_to_coverage_start']

def agent(backend):
    return AgentRunner(local=True,llm=FakeLLM(PLAN),mcp=LocalMCP(backend),
        front_coverage_device_cycle=True,poll_interval=.001,
        sweep_device_wait_timeout=.5,sweep_device_cleanup_timeout=.5)

class CycleTests(unittest.TestCase):
    def test_six_steps_wait_for_receipts_and_preserve_origin_id(self):
        class Backend(MockBackend):
            def start_sweep_device(self,extend_seconds=3):
                assert self.relative['state']=='PREPARED'
                self.prepared_id=self.relative['run_id']
                assert extend_seconds==2
                return super().start_sweep_device(extend_seconds)
            def start_relative_coverage(self,width_m,length_m):
                assert self.sweep_device['state']=='ON' and not self.sweep_device['active']
                assert self.sweep_device['command_result']['duration_s']==2
                result=super().start_relative_coverage(width_m,length_m)
                assert self.relative['run_id']==self.prepared_id
                return result
            def retract_sweep_device(self,duration_s):
                assert self.sweep_device['state']=='OFF'
                assert self.relative['state']=='COVERED'
                return super().retract_sweep_device(duration_s)
            def return_to_coverage_start(self):
                assert self.sweep_device['state']=='ROD_DONE'
                return super().return_to_coverage_start()
        b=Backend(delay=.003);r=agent(b).run(TEXT,execute=True)
        self.assertEqual(r['state'],'SUCCEEDED',r)
        self.assertEqual([c[0] for c in b.calls],ORDER)

    def test_coverage_failure_stops_brush_without_return_or_retract(self):
        b=MockBackend(delay=.003,fail_tool='start_relative_coverage')
        r=agent(b).run(TEXT,execute=True)
        self.assertEqual(r['state'],'FAILED')
        self.assertEqual(b.sweep_device['state'],'OFF')
        self.assertNotIn('return_to_coverage_start',[c[0] for c in b.calls])
        self.assertNotIn('retract_sweep_device',[c[0] for c in b.calls])

    def test_prepare_failure_never_activates_brush(self):
        b=MockBackend(fail_tool='prepare_relative_coverage');r=agent(b).run(TEXT,execute=True)
        self.assertEqual(r['state'],'FAILED')
        self.assertEqual([c[0] for c in b.calls],['prepare_relative_coverage'])

    def test_preview_is_six_steps_but_dispatches_nothing(self):
        b=MockBackend();r=agent(b).run(TEXT,execute=False)
        self.assertEqual([s['tool'] for s in r['plan']['steps']],ORDER)
        self.assertEqual(b.calls,[])

    def test_retraction_failure_does_not_start_return(self):
        b=MockBackend(delay=.003,fail_tool='retract_sweep_device');r=agent(b).run(TEXT,execute=True)
        self.assertEqual(r['state'],'FAILED')
        self.assertNotIn('return_to_coverage_start',[c[0] for c in b.calls])

    def test_actual_worker_requires_two_second_ack(self):
        for duration in (2,3):
            receipt=dict(success=True,state=1,motor_confirmed=True,acknowledged=True,hydraulic_sent=True,duration_s=duration)
            run=Mock(return_value=receipt);d=SweepDevice(CONFIG,runner=run)
            d.submit('start_2s');state=finished(d)
            self.assertEqual(state['state'],'ON' if duration==2 else 'FAILED')
            run.assert_called_once_with('recovery-start-2s')
        d=SweepDevice(CONFIG)
        with patch('sweep_device_runtime.subprocess.run',return_value=SimpleNamespace(stdout='{}',stderr='',returncode=0)) as p:
            d.invoke('recovery-start-2s')
            argv=p.call_args[0][0]
            self.assertIn('recovery-start',argv);self.assertEqual(argv[argv.index('--duration')+1],'2')

    def test_hardware_protocol_single_two_second_pulse(self):
        d=SweepTester('127.0.0.1',50003,.1,.2)
        with patch.object(d,'status',return_value=0),patch.object(d,'_start_hydraulic') as pulse,\
             patch.object(d,'_request_state'),patch.object(d,'_wait_hydraulic'),patch.object(d,'set_state'):
            d.set_recovery(True,2)
            pulse.assert_called_once_with('extend',2)

    def test_first_pose_saved_before_device_and_reused_after_vehicle_pose_changes(self):
        with tempfile.TemporaryDirectory() as tmp:
            node,m=Orchestration().make(tmp)
            node.active=False;node.other_goal_active=False;node.data=dict(state='IDLE')
            node.output=Path(tmp);node.client.wait_for_server=lambda _:True
            original=(3.,4.,.7);node.pose=lambda:original
            request=SimpleNamespace(operation='prepare',run_id='a'*32,width_m=2.,length_m=10.)
            with patch.object(m.rospy,'wait_for_service'),patch.object(m.rospy,'get_param',side_effect=lambda key,default:default),\
                 patch.object(m.rospy.Time,'now',return_value=m.rospy.Time.from_sec(1)),\
                 patch.object(m.threading,'Thread') as worker:
                result=node.command(request)
                self.assertTrue(result.accepted);worker.assert_not_called()
                self.assertFalse(node.active);self.assertEqual(node.data['state'],'PREPARED')
                saved=(node.run_dir/'plan.json').read_bytes()
                node.pose=lambda:(8.,9.,-1.)
                request.operation='start';self.assertTrue(node.command(request).accepted)
                self.assertEqual(node.origin,original)
                self.assertEqual((node.run_dir/'plan.json').read_bytes(),saved)
                plan=json.loads(saved);self.assertEqual(len(plan['transit_endpoints_world']),1)
                worker.return_value.start.assert_called_once()
                self.assertEqual(node.commands,[])

if __name__=='__main__':unittest.main(verbosity=2)
