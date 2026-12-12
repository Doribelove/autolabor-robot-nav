"""FOD inbox, route guidance, and vehicle-addressed controls."""
import copy
import hashlib
import json
import math
from pathlib import Path
import queue
import re
import threading
import time

from fod_platform_protocol import fod_assignment_rejection


def route_plan(obj, points):
    """Keep a received route's exact order, including its closing waypoint."""
    if obj.get('type', 'normal') not in ('normal', 'return', 'route'):
        raise ValueError('路由测试仅支持普通导航任务')
    raw = obj.get('waypoints', [])
    if not points or len(points) != len(raw) or len(points) > 500:
        raise ValueError('路由任务需要 1～500 个有效 waypoints')
    ordered = []
    for index, (point, source) in enumerate(zip(points, raw)):
        if not -85 <= point['latitude'] <= 85:
            raise ValueError('路由纬度超出导航地图支持范围')
        action = str(source.get('action', 'go')).lower()
        if action not in ('go', 'park', 'stop') or (action == 'park' and index != len(points)-1):
            raise ValueError('路由点支持 go 或 stop，park 仅用于末点')
        speed = source.get('speed')
        if speed is not None:
            if isinstance(speed, bool):
                raise ValueError('路由 speed 必须是数值')
            speed = float(speed)
            if not math.isfinite(speed) or speed < 0 or (speed == 0 and action not in ('park', 'stop')):
                raise ValueError('路由行驶速度必须为正值')
        ordered.append(dict(point, name='路由点%d' % (index+1), action=action, speed=speed))
    identifier = obj.get('missionId', obj.get('id'))
    canonical = json.dumps(dict(identifier=identifier, vehicle=obj.get('vehicleId'), points=ordered), sort_keys=True)
    digest = hashlib.sha256(canonical.encode()).hexdigest()[:16]
    plan = dict(kind='route', key='route:'+digest, identifier=identifier or digest,
                mission_id=str(obj['missionId']) if obj.get('missionId') else None,
                vehicle_id=obj.get('vehicleId'), points=ordered)
    if any(point['action'] == 'stop' for point in ordered):
        if not plan['mission_id']:
            raise ValueError('引导 stop/next 需要 missionId 关联任务')
        plan['guidance_route'] = True
    return plan


def message_plan(record, vehicle_id='FOD-102', inbox_queue=None):
    doc = record['document']
    envelope = record.get('envelope', {})
    obj = {k:envelope[k] for k in ('vehicleId', 'missionId', 'testOnly', 'TEST_ONLY') if k in envelope}
    if isinstance(doc, dict):
        obj.update(doc)
    # Field authorization: test labels are metadata, not an execution switch.
    # Routing, addressed controls and the operator's start buttons still apply.
    command = str(obj.get('command', obj.get('action', ''))).lower()
    route_type = str(obj.get('type', '')).lower()
    cmd = str(obj.get('CMD', '')).lower()
    if cmd.startswith('0x'):
        cmd = cmd[2:]
    if cmd == '1002':
        control = 'brake'
    elif not obj.get('waypoints') and (
            command in ('stop', 'pause', 'emergency_stop') or route_type == 'controlpoints'):
        control = 'pause'
    elif cmd == '1001' or command in ('start', 'go', 'resume', 'continue') or route_type == 'next':
        control = 'resume'
    else:
        control = None
    kind = record.get('kind')
    recovery = obj.get('recovery') is True or obj.get('type') in ('recovery', 'fod')
    if record.get('datatype') == 'ROUTE_GUIDANCE' and recovery:
        raise ValueError('ROUTE_GUIDANCE 不能包含回收要求')
    is_fod = kind in ('fod_targets', 'fod_point_groups', 'fod_alert') or (kind == 'mission' and recovery)
    if is_fod or record.get('exchange') == 'FOD_CAR_TARGET_CLIENT':
        rejection = fod_assignment_rejection(record, vehicle_id, inbox_queue)
        if rejection:
            return {'kind': 'ignored', 'reason': rejection}
        if cmd and cmd != '1007':
            return {'kind': 'ignored', 'reason': '该 CMD 不是 FOD 回收任务，已留档'}
        control = None
    # A navigation route with action=go is stored for a click, never an implicit resume.
    if kind == 'mission' and not recovery and control == 'resume' and route_type != 'next':
        control = None
    recipient = obj.get('vehicleId', record.get('vehicle_id'))
    if control:
        # DEVICE on CMD1007 names the source inspection car; on control packets
        # it addresses the controlled vehicle. Never execute broadcast control.
        addresses = [str(obj[k]) for k in ('vehicleId', 'DEVICE') if k in obj]
        if not addresses or any(a != vehicle_id for a in addresses):
            return {'kind': 'ignored', 'reason': '启停命令未明确发给本车 FOD-102'}
        command_id = obj.get('commandId') or record.get('message_id')
        identifier = command_id or obj.get('missionId')
        if control == 'resume' and cmd != '1001' and not identifier:
            raise ValueError('继续命令需要唯一 commandId / missionId / AMQP message_id')
        if cmd == '1001' and not identifier and record.get('redelivered'):
            return {'kind': 'ignored', 'reason': '无编号的 CMD1001 重投，只存原文'}
        # missionId identifies the route, so stop and next may share it.
        # An explicit command/message id still identifies one unique action.
        key = ('control:' + str(identifier)) if identifier else None
        if key and not command_id:
            key += ':' + control
        plan = {'kind': 'control', 'action': control, 'identifier': identifier, 'key': key}
        if control == 'resume' and route_type == 'next':
            mission = obj.get('missionId')
            if not mission:
                raise ValueError('next 需要 missionId 关联停车点')
            plan.update(mission_id=str(mission), vehicle_id=vehicle_id, guidance_next=True,
                        command_id=command_id)
        return plan
    if recipient is not None and str(recipient) != vehicle_id:
        return {'kind': 'ignored', 'reason': '消息发给其他车辆，只存原文'}
    if kind == 'mission' and not recovery:
        plan = route_plan(obj, record.get('points', []))
        if ((plan.get('guidance_route') and recipient != vehicle_id) or
                ('DEVICE' in obj and str(obj['DEVICE']) != vehicle_id)):
            return {'kind': 'ignored', 'reason': '启停命令未明确发给本车 FOD-102'}
        return plan
    if kind not in ('fod_targets', 'fod_point_groups', 'fod_alert', 'mission'):
        return {'kind': 'ignored', 'reason': '该消息不属于 FOD 点或启停命令，只存原文'}
    points = record.get('points', [])
    if not points:
        raise ValueError('FOD 消息未包含有效坐标')
    if len(points) > 500:
        raise ValueError('单条消息超过 500 个 FOD 点')
    mission = obj.get('missionId', obj.get('id'))
    canonical = json.dumps({'points': points, 'id': mission}, sort_keys=True)
    digest = hashlib.sha256(canonical.encode()).hexdigest()[:12]
    label = re.sub(r'[^\w.-]', '_', str(obj.get('missionId', obj.get('id', 'FOD'))))[:30]
    scope = hashlib.sha256(json.dumps([vehicle_id, mission]).encode()).hexdigest()[:12]
    targets = []
    point_groups = []
    seen_ids = set()
    for index, p in enumerate(points, 1):
        if not -85 <= p['latitude'] <= 85:
            raise ValueError('FOD 纬度超出本导航地图支持范围')
        group = '-G%d' % (p['group']+1) if 'group' in p else ''
        target = dict(name=f'远端-{label}-{digest}{group}-{index:02d}',
                      latitude=p['latitude'], longitude=p['longitude'])
        if 'fod_id' in p:
            if p['fod_id'] in seen_ids:
                continue
            seen_ids.add(p['fod_id'])
            target['fod_id'] = p['fod_id']
            target['name'] = f"远端-{label}-{scope}-FOD{p['fod_id']}"
        targets.append(target)
        point_groups.append(p.get('group', 0))
    return {'kind': 'targets', 'key': 'assigned-targets:'+vehicle_id+':'+digest, 'points': targets,
            'platform_assignment': True, 'vehicle_id': vehicle_id,
            'group_count': record.get('group_count', 1),
            'point_groups': point_groups,
            'identifier': obj.get('missionId', obj.get('id', digest))}


def navigation_route(plan):
    if plan['kind'] == 'route' and plan.get('mission_id') and plan.get('vehicle_id') == 'FOD-102':
        return plan
    return None


class RosInboxBackend:
    def __init__(self):
        self.guidance_backend = None
        self.guidance_runner = None
        self.guidance_route_start = None
        self.guidance_takeover = lambda: None
        self.guidance_lock = threading.RLock()
        self.remote_paused = False

    def guiding(self):
        return self.guidance_runner is not None and self.guidance_runner.accepts_route_update()

    def schedule_route(self, route, only_if_running=False, continuation=False):
        with self.guidance_lock:
            guiding = self.guiding()
            if self.guidance_runner is None or (only_if_running and not (guiding or self.remote_paused)):
                return None
            if continuation and not (guiding or self.remote_paused):
                previous = self.guidance_runner.snapshot()
                if previous.get('state') != 'COMPLETED' or not previous.get('owns_status'):
                    raise RuntimeError('先前引导已取消、被接管或失败，本次待排路线不自动启动')
            if self.guidance_runner.enqueue(route):
                return dict(state='QUEUED', reason='同一 missionId：已排队，当前完整路线结束后顺序执行')
            # Different mission (or the preceding route just finished): stop
            # dispatching old points, clear the retained GPS route, then start
            # the new route from the current localization via the existing API.
            result = self.guide_route(route)
            return dict(state='GUIDANCE_SENT', reason=result)

    def merge(self, points):
        import rospy
        from autolabor_gps_keepout.srv import KeepoutCommand
        name = '/gps/keepout/command'
        rospy.wait_for_service(name, timeout=1.)
        reply = rospy.ServiceProxy(name, KeepoutCommand)('targets_merge', json.dumps(points, ensure_ascii=False))
        if not reply.success:
            raise ValueError(reply.message)
        return reply.message

    def control(self, paused):
        import rospy
        from std_srvs.srv import SetBool
        name = '/fod_navigation_mode/set_remote_paused'
        # The platform listener starts before the navigation service on a cold boot.
        # Keep an addressed brake in this session's ordered control worker until ready.
        rospy.wait_for_service(name, timeout=None if paused else 1.)
        reply = rospy.ServiceProxy(name, SetBool)(paused)
        if not reply.success:
            raise ValueError(reply.message)
        self.remote_paused = paused
        return reply.message

    def waiting_stop(self, mission):
        return self.guidance_runner.waiting_stop(mission) if self.guidance_runner is not None else None

    def release_stop(self, mission, stop):
        if self.guidance_runner is None:
            raise RuntimeError('引导接口尚未初始化')
        self.guidance_runner.release_stop(mission, stop)
        return '已放行当前中间 stop 点，继续本条路线'

    def guide_route(self, route):
        if self.guidance_backend is None or self.guidance_route_start is None:
            raise RuntimeError('多点引导接口尚未初始化')
        with self.guidance_lock:
            self.guidance_takeover()
            self.guidance_backend.prepare(False)
            self.control(False)
            self.guidance_route_start(route)
        return '已接入引导路线，从当前位置按顺序导航并在末点停车；不执行回收'


class RemoteInbox:
    def __init__(self, backend, path, notify, control_enabled=True, vehicle_id='FOD-102', inbox_queue=None):
        self.backend, self.path, self.notify = backend, Path(path), notify
        self.control_enabled = control_enabled
        self.vehicle_id, self.inbox_queue = vehicle_id, inbox_queue
        self.detector_reports = None
        self.lock, self.stop = threading.RLock(), threading.Event()
        self.jobs = json.loads(self.path.read_text()) if self.path.exists() else {}
        self.latest_path = self.path.with_name(self.path.stem+'.latest_fod.json')
        self.controls = queue.Queue()
        self.latest = {'state': 'READY', 'reason': '等待最新 FOD 消息；自动保存全部分组', 'points': []}
        # Only data imports can be retried after restart, never movement commands.
        for job in self.jobs.values():
            if job['kind'] == 'targets' and 'point_groups' not in job:
                # Older saved batches encoded group identity in target names.
                matches = [re.search(r'-G(\d+)-\d+$', p['name']) for p in job['points']]
                job['point_groups'] = [int(m.group(1))-1 if m else 0 for m in matches]
                job['group_count'] = max(job['point_groups'], default=0)+1
            if job['kind'] in ('control', 'route') and job['state'] in ('PENDING', 'PROCESSING', 'QUEUED'):
                job.update(state='INTERRUPTED', reason='进程中断，启停命令不自动重放')
        latest = self._latest_targets_locked()
        self.restored_target_key = latest['key'] if latest else None
        if latest:
            self._supersede_pending_locked(latest['key'])
            latest.update(state='PENDING', reason='已恢复最近保存的 FOD；自动保存点位并监听队列更新')
            self.latest = copy.deepcopy(latest)
        self._save()
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._imports, self._controls)]

    @staticmethod
    def _write_json(path, value):
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix('.tmp')
        with temporary.open('w') as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.flush()
            import os
            os.fsync(stream.fileno())
        temporary.replace(path)

    def _save(self):
        self._write_json(self.path, self.jobs)
        # Derived snapshot only: the complete inbox remains the history source.
        self._write_json(self.latest_path, self._latest_targets_locked() or {})

    def _latest_targets_locked(self):
        # JSON preserves insertion order. Re-delivery of an old key must not
        # replace newer data, including when the system clock is adjusted.
        return next((j for j in reversed(list(self.jobs.values())) if j['kind'] == 'targets'
                     and j.get('platform_assignment') and j.get('vehicle_id') == self.vehicle_id), None)

    def _supersede_pending_locked(self, current_key):
        for job in self.jobs.values():
            if job['kind'] == 'targets' and job['key'] != current_key and job['state'] == 'PENDING':
                job.update(state='SUPERSEDED', reason='已有更新的 FOD 消息；保留历史，不再导入旧点位')

    def target_status(self):
        with self.lock:
            job = self._latest_targets_locked()
            if not job:
                return {}
            return dict(key=job['key'], identifier=job['identifier'], received_ns=job.get('received_ns'),
                        group_count=job.get('group_count', 1), point_count=len(job['points']),
                        state=job['state'], reason=job['reason'],
                        source='local_cache' if job['key'] == self.restored_target_key else 'received',
                        snapshot_path=str(self.latest_path))

    def _update(self, job, state, reason):
        with self.lock:
            job.update(state=state, reason=reason, updated_ns=time.time_ns())
            self._save()
            current = job['kind'] != 'targets' or job is self._latest_targets_locked()
            if current:
                self.latest = copy.deepcopy(job)
        if current:
            self.notify(copy.deepcopy(job))

    def start(self):
        for thread in self.threads:
            thread.start()

    def groups(self):
        """All groups from the newest FOD message; old messages stay archived."""
        with self.lock:
            rows = []
            job = self._latest_targets_locked()
            if job:
                for group in range(job.get('group_count', 1)):
                    indices = job.get('point_groups', [0]*len(job['points']))
                    points = [dict(p) for p,g in zip(job['points'], indices) if g == group]
                    if points:
                        rows.append(dict(key=job['key']+':'+str(group), group=group,
                                         identifier=job['identifier'], points=points,
                                         received_ns=job.get('received_ns')))
            return rows

    def routes(self):
        with self.lock:
            return [dict(key=j['key'], identifier=j['identifier'], vehicle_id=j.get('vehicle_id'),
                         points=[dict(p) for p in j['points']], received_ns=j.get('received_ns'))
                    for j in self.jobs.values() if j['kind'] == 'route']

    def brake_pending(self):
        with self.lock:
            return any(job.get('action') in ('pause', 'brake') and job['state'] in ('PENDING', 'PROCESSING')
                       for job in self.jobs.values())

    def submit(self, record):
        plan = message_plan(record, self.vehicle_id, self.inbox_queue)
        handling = self._store(record, plan)
        if plan['kind'] == 'targets' and self.detector_reports is not None:
            return self.detector_reports(record, plan) or handling
        return handling

    def _store(self, record, plan):
        if plan['kind'] == 'ignored':
            return plan['reason']
        if (plan['kind'] == 'control' or plan.get('guidance_route')) and not self.control_enabled:
            return '通信模拟：已识别%s，不执行车辆动作' % plan.get('action', '引导路线')
        key = plan['key'] or 'control:'+str(record['system_ns'])
        addressed_route = bool(self.control_enabled and navigation_route(plan))
        update_running_route = addressed_route and self.backend.guiding() is True
        if plan.get('guidance_next'):
            stop = self.backend.waiting_stop(plan['mission_id'])
            if not isinstance(stop, tuple):
                raise ValueError('当前没有已到达且编号匹配的 stop 点等待 next')
            plan['waiting_stop'] = list(stop)
            # Tie an unnumbered next to this specific route run and stop. A
            # duplicate queued before advancement cannot release the next stop.
            key = 'next:' + str(plan['command_id'] or ':'.join(map(str, stop)))
        with self.lock:
            old = self.jobs.get(key)
            if old:
                fields = ('kind', 'identifier', 'vehicle_id', 'points') if plan['kind'] == 'route' else (
                    'kind', 'action', 'mission_id', 'vehicle_id', 'waiting_stop', 'points')
                if any(old.get(field) != plan.get(field) for field in fields):
                    raise ValueError('命令编号重复但动作不同，拒绝执行')
                if old is self._latest_targets_locked():
                    self.restored_target_key = None
                return '重复消息：'+old['reason']
            dispatch = plan['kind'] == 'control' or (addressed_route and (
                plan.get('guidance_route') or update_running_route or self.backend.remote_paused is True or
                any(j.get('action') in ('pause', 'brake') and j['state'] in ('PENDING', 'PROCESSING')
                    for j in self.jobs.values())))
            job = dict(plan, key=key, state='PENDING', reason='已收到，等待处理', received_ns=record['system_ns'])
            if update_running_route:
                job['route_update_requested'] = True
            self.jobs[key] = job
            if plan['kind'] == 'route' and not dispatch:
                job.update(state='SAVED', reason='已保存 %d 个路由点；等待点击启动，不执行回收' % len(plan['points']))
            elif plan['kind'] == 'targets':
                self._supersede_pending_locked(key)
                self.restored_target_key = None
                self.latest = copy.deepcopy(job)
            self._save()
            if dispatch:
                self.controls.put(job)
        if plan['kind'] == 'route' and not dispatch:
            self.latest = dict(job)
            self.notify(dict(job))
            return job['reason']
        if dispatch:
            if update_running_route:
                return '已收到引导更新：同一 missionId 排队，不同 missionId 切换路线'
            if plan.get('guidance_route'):
                return '已收到 %d 点引导路线；中间 stop 等 next，末点停车后接受下一条路线' % len(plan['points'])
            if addressed_route:
                return '已收到 %d 点路线，等待导航状态确认' % len(plan['points'])
            if plan.get('action') == 'brake':
                return '已收到 CMD1002，制动并保留当前任务进度'
            return ('已收到 next，等待放行确认' if plan.get('guidance_next') else
                    '已收到%s命令，等待导航确认' % plan['action'])
        self.notify(copy.deepcopy(job))
        return '已保存最新 FOD 消息的 %d 个点；旧消息已从回收列表隐藏，等待点位导入' % len(plan['points'])

    def _controls(self):
        while not self.stop.is_set():
            try:
                job = self.controls.get(timeout=.2)
            except queue.Empty:
                continue
            self._update(job, 'PROCESSING', '正在处理 '+job.get('action', '路由更新'))
            try:
                route = navigation_route(job)
                if route is not None and self.control_enabled:
                    scheduled = self.backend.schedule_route(route,
                        only_if_running=not (job.get('guidance_route') or job.get('route_update_requested')),
                        continuation=job.get('route_update_requested', False))
                    if isinstance(scheduled, dict):
                        self._update(job, scheduled['state'], scheduled['reason'])
                        continue
                    if job['kind'] == 'route' and not job.get('guidance_route'):
                        self._update(job, 'SAVED', '已保存路由，等待点击启动')
                        continue
                if job.get('guidance_next'):
                    result = self.backend.release_stop(job['mission_id'], job['waiting_stop'])
                    self._update(job, 'RELEASED', result)
                else:
                    paused = job['action'] in ('pause', 'brake')
                    result = self.backend.control(paused)
                    self._update(job, 'PAUSED' if paused else 'RESUMED', result)
            except Exception as exc:
                self._update(job, 'FAILED', str(exc))

    def _imports(self):
        while not self.stop.is_set():
            with self.lock:
                latest = self._latest_targets_locked()
                pending = [latest] if latest and latest['state'] == 'PENDING' else []
            for job in pending:
                if self.stop.is_set():
                    return
                with self.lock:
                    if job is not self._latest_targets_locked():
                        continue
                try:
                    result = self.backend.merge(job['points'])
                    self._update(job, 'SAVED', result+'；未发送导航目标')
                except ValueError as exc:
                    self._update(job, 'FAILED', str(exc))
                except Exception as exc:
                    if job['reason'] != str(exc):
                        self._update(job, 'PENDING', str(exc))
            self.stop.wait(1.)

    def close(self):
        self.stop.set()  # Exiting communication must not cancel local navigation.
        for thread in self.threads:
            thread.join(timeout=2.)
