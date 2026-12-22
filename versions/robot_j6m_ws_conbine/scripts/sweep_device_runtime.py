#!/usr/bin/env python3
"""Fixed sweep-device operations using the existing, single-client TCP CLI.

No network connection is made by construction. The device times the 3 s rod
pulse. This worker keeps ROS/MCP responsive while the original CLI confirms it.
"""
import argparse
import copy
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid

WS = Path(__file__).resolve().parents[1]
ROD_ACTIONS = {
    'extend_2s': ('extend', 2), 'extend_3s': ('extend', 3),
    'retract_2s': ('retract', 2), 'retract_3s': ('retract', 3),
}


def load_config(path=None):
    path = path or os.environ.get('SWEEPER_DEVICE_CONFIG') or WS/'config/sweep_device.json'
    data = json.loads(Path(path).read_text())
    data['ip'] = str(ipaddress.IPv4Address(data['ip']))
    if type(data['port']) is not int or not 1 <= data['port'] <= 65535:
        raise ValueError('清扫器 TCP 端口无效')
    for key in ('timeout_s', 'settle_s', 'operation_timeout_s'):
        if not isinstance(data[key], (int,float)) or isinstance(data[key],bool) or not 0 < data[key] <= 60:
            raise ValueError('清扫器通信时限无效: '+key)
    return data


def lock_path(config):
    identity = hashlib.sha256(('{}:{}'.format(config['ip'],config['port'])).encode()).hexdigest()[:16]
    return Path('/tmp')/('autolabor-sweep-{}-{}.lock'.format(os.getuid(),identity))


class SweepDevice:
    def __init__(self, config, runner=None, on_update=None):
        self.config = dict(config)
        self.runner = runner or self.invoke
        self.on_update = on_update or (lambda state: None)
        self.lock = threading.RLock()
        self.thread = None
        self.pending_stop = None
        self.owned = False
        self.closing = False
        self.state = dict(run_id='',state='UNKNOWN',active=False,
                          message='尚未操作清扫装置，电机状态未查询',
                          command_result=None,position_confirmed=False,
                          snapshot_source='last_command_readback')

    def status(self):
        with self.lock:
            return copy.deepcopy(self.state)

    def publish(self):
        try:
            self.on_update(self.status())
        except Exception:
            # Recording/display does not alter an actuator command result.
            pass

    def invoke(self, action):
        cfg = self.config
        command = ROD_ACTIONS[action][0] if action in ROD_ACTIONS else action
        if action == 'recovery-start-2s':
            command = 'recovery-start'
        argv = [sys.executable,'-B',str(WS/'scripts/sweep_test.py'),command,
                '--json','--ip',cfg['ip'],'--port',str(cfg['port']),
                '--timeout',str(cfg['timeout_s']),'--settle',str(cfg['settle_s']),
                '--lock-dir','/tmp']
        if action == 'off':
            argv.append('--verify-stable')
        elif action in ROD_ACTIONS:
            argv.extend(['--duration', str(ROD_ACTIONS[action][1])])
        elif action == 'recovery-start-2s':
            argv.extend(['--duration', '2'])
        try:
            response = subprocess.run(argv,capture_output=True,text=True,
                                      timeout=cfg['operation_timeout_s'])
            result = json.loads(response.stdout)
            if not isinstance(result,dict):
                raise ValueError('控制器程序结果不是对象')
            if response.returncode:
                result['success'] = False
            if response.stderr:
                result['diagnostic_tail'] = response.stderr[-3000:]
            return result
        except (OSError,ValueError,subprocess.TimeoutExpired) as exc:
            return dict(success=False,state=-1,motor_confirmed=False,
                        execution_uncertain=True,
                        message='清扫器命令未确认：'+str(exc)+'；没有自动重发指令')

    def submit(self, action, closing=False):
        if action not in ('start','start_2s','stop') and action not in ROD_ACTIONS:
            raise ValueError('unknown device action')
        with self.lock:
            if self.closing and not closing:
                return False,dict(self.state,message='清扫装置接口正在关闭')
            if action in ('start','start_2s'):
                if self.state['state'] in ('STARTING','ON'):
                    # A repeated start does not send another hydraulic pulse.
                    return True,copy.deepcopy(self.state)
                if self.thread is not None:
                    return False,dict(self.state,message='清扫装置有动作正在执行，请等待当前动作结束')
                self.owned = True
            elif action == 'stop' and self.state['state'] == 'STOPPING':
                return True,copy.deepcopy(self.state)
            elif action in ROD_ACTIONS and self.thread is not None:
                return False,dict(self.state,message='清扫装置有动作正在执行，未发送新的拉杆指令')
            job = dict(run_id=uuid.uuid4().hex,action=action)
            if action in ROD_ACTIONS:
                direction, duration = ROD_ACTIONS[action]
                job['duration_s'] = duration
                state = 'EXTENDING' if direction == 'extend' else 'RETRACTING'
                message = '拉杆{}{}秒；不发送清扫盘启停命令'.format(
                    '伸出' if direction == 'extend' else '收回', duration)
            else:
                state = 'STARTING' if action in ('start','start_2s') else 'STOPPING'
                message = ('伸杆2秒并启动转盘' if action == 'start_2s' else '伸杆3秒并启动转盘' if action == 'start' else
                           '停止转盘；不收杆，已发拉杆脉冲由控制器计时结束')
            self.state = dict(job,state=state,
                              active=True,started_at=time.time(),position_confirmed=False,
                              command_result=None,snapshot_source='last_command_readback',
                              message=message)
            if self.thread is not None:
                self.pending_stop = job
            else:
                self.thread = threading.Thread(target=self.work,args=(job,),daemon=True)
                self.thread.start()
            response = copy.deepcopy(self.state)
        self.publish()
        return True,response

    def work(self, job):
        while job is not None:
            try:
                command = {'start': 'recovery-start', 'start_2s':'recovery-start-2s', 'stop': 'off'}.get(job['action'],job['action'])
                result = self.runner(command)
            except Exception as exc:
                result = dict(success=False,state=-1,motor_confirmed=False,message=str(exc))
            if job['action'] in ROD_ACTIONS:
                direction, duration = ROD_ACTIONS[job['action']]
                success = (result.get('success') is True and result.get('action') == direction
                           and result.get('acknowledged') is True
                           and result.get('hydraulic_sent') is True
                           and result.get('duration_s') == duration
                           and result.get('motor_command_sent') is False)
                finished_state = 'ROD_DONE'
            else:
                wanted = 1 if job['action'] in ('start','start_2s') else 0
                success = (result.get('success') is True and result.get('motor_confirmed') is True
                           and result.get('state') == wanted)
                if wanted:
                    success = (success and result.get('acknowledged') is True
                               and result.get('hydraulic_sent') is True
                               and result.get('duration_s')==(2 if job['action']=='start_2s' else 3))
                finished_state = 'ON' if wanted else 'OFF'
            with self.lock:
                if self.state['run_id']==job['run_id']:
                    self.state.update(active=False,state=finished_state if success else 'FAILED',
                                      finished_at=time.time(),command_result=result,
                                      message=result.get('message','清扫器未确认动作完成'))
                else:
                    # A queued stop owns the visible state. Keep the completed
                    # start evidence without overwriting STOPPING with ON.
                    self.state['previous_command_result'] = result
                job = self.pending_stop
                self.pending_stop = None
                if job is None:
                    self.thread = None
            self.publish()

    def shutdown(self):
        with self.lock:
            self.closing = True
            stop_needed = self.owned and self.state['state']!='OFF'
        if stop_needed:
            self.submit('stop',closing=True)
        with self.lock:
            worker = self.thread
        if worker:
            worker.join(timeout=2*self.config['operation_timeout_s']+2)
        return self.status()


def prepare_runtime(destination):
    """Host-side setup only: snapshot config and retain the legacy lock inode."""
    config = load_config(WS/'config/sweep_device.json')
    path = lock_path(config)
    with path.open('a'):
        pass
    destination = Path(destination)
    destination.write_text(json.dumps(config,indent=2)+'\n')
    print(path)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--prepare-runtime',required=True)
    args=parser.parse_args()
    prepare_runtime(args.prepare_runtime)
