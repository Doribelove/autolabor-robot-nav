"""Operator-started grouped FOD recovery through the existing navigation APIs.

Receiving a group only saves data. This module does not publish velocity, clear
emergency stops, or invent a successful pickup when verification is inconclusive.
"""
import copy
from contextlib import contextmanager, nullcontext
import itertools
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid

from fod_platform_tasks import PickupReviewRequired, TaskCanceled, RosNavigationBackend


PICKUP_LOOKAHEAD_M = 6.5  # gps_cruise.yaml max_global_plan_lookahead_dist
TEB_NODE = '/move_base/TebLocalPlannerROS'
TEB_SETUP_TIMEOUT = .8
TEB_RESTORE_TIMEOUT = .7


class _PickupApproach:
    """One temporary TEB preference, scoped to one grouped pickup attempt."""

    def __init__(self, ros):
        self.ros = ros
        self.ready, self.release = threading.Event(), threading.Event()
        self.lock = threading.Lock()
        self.pending = False
        self.failed = False

    def _connect(self):
        from dynamic_reconfigure.encoding import decode_config, encode_config
        from dynamic_reconfigure.srv import Reconfigure
        name = TEB_NODE + '/set_parameters'
        self.ros.wait_for_service(name, timeout=.4)
        service = self.ros.ServiceProxy(name, Reconfigure)
        return lambda changes: decode_config(service(encode_config(changes)).config)

    def _restore(self, update, initial, changes):
        # The dynamic server writes parameters before replying. Check each
        # value before each attempt, including after a lost service response.
        for attempt in range(2):
            try:
                current = self.ros.get_param(TEB_NODE)
                restore = {k:initial[k] for k, v in changes.items() if current[k] == v}
                if restore:
                    actual = update(restore)
                    if any(actual.get(k) != v for k, v in restore.items()):
                        raise ValueError('TEB 未确认恢复值')
                self.pending = False
                return
            except Exception as error:
                if attempt:
                    self.failed = True
                    self.ros.logerr('分组前进偏好恢复失败：%s', error)

    def _run(self, canceled):
        try:
            update = self._connect()
            initial = dict(self.ros.get_param(TEB_NODE))
            reverse = 'allow_init_with_backwards_motion'
            if initial[reverse] is not True:
                return
            changes = {reverse:False}
            with self.lock:
                if self.release.is_set() or canceled.is_set():
                    return
                self.pending = True
            # ROS1 service calls have no response timeout. A late reply must
            # still reach the restore path, even if the point was canceled.
            applied = update(changes)
            if any(applied.get(k) != v for k, v in changes.items()):
                raise ValueError('TEB 未确认前进配置')
            self.ready.set()
            self.release.wait()
        except Exception as error:
            self.ros.logwarn('分组前进偏好未启用，使用现有 TEB 规划参数：%s', error)
        finally:
            if self.pending:
                self._restore(update, initial, changes)
            self.ready.set()

    @contextmanager
    def active(self, canceled):
        self.worker = threading.Thread(target=self._run, args=(canceled,), daemon=True, name='fod-teb')
        self.worker.start()
        try:
            deadline = time.monotonic() + TEB_SETUP_TIMEOUT
            while not self.ready.wait(.025) and not canceled.is_set():
                if time.monotonic() >= deadline:
                    with self.lock:
                        self.release.set()
                        if self.pending:
                            raise TaskCanceled('TEB 前进设置未确认，本次未发点')
                    self.ros.logwarn('分组前进偏好连接超时，沿用现有 TEB 规划参数')
                    break
            if self.failed:
                raise TaskCanceled('TEB 前进设置恢复未确认，本次未发点')
            yield
        finally:
            with self.lock:
                self.release.set()
            if self.pending:
                self.worker.join(timeout=.05 if canceled.is_set() else TEB_RESTORE_TIMEOUT)
        if self.pending:
            raise TaskCanceled('TEB 前进设置恢复未确认，已停止后续派点')


def point_report(point, status, reason_code=0):
    if 'fod_id' in point:
        return dict(fod_id=point['fod_id'], status=status, reason_code=reason_code)
    return None


def shortest_order(cost):
    """Closed tour, node 0 is departure. Exact Held–Karp for <= 12 FODs."""
    n = len(cost)-1
    if n < 1:
        raise ValueError('本组没有 FOD 点')
    if n <= 12:
        table = {(1 << (j-1), j): (cost[0][j], (j,)) for j in range(1, n+1)}
        for size in range(2, n+1):
            for subset in itertools.combinations(range(1, n+1), size):
                mask = sum(1 << (j-1) for j in subset)
                for j in subset:
                    before = mask ^ (1 << (j-1))
                    table[mask, j] = min((table[before, k][0]+cost[k][j], table[before, k][1]+(j,))
                                        for k in subset if k != j)
        length, order = min((table[(1 << n)-1, j][0]+cost[j][0], table[(1 << n)-1, j][1])
                            for j in range(1, n+1))
        return [j-1 for j in order], length, 'exact_closed_tour'
    # Large imports remain usable; explicitly label the approximation.
    remaining, tour = set(range(1, n+1)), [0]
    while remaining:
        nxt = min(remaining, key=lambda j:(cost[tour[-1]][j], j))
        tour.append(nxt); remaining.remove(nxt)
    tour.append(0)
    for _ in range(5):
        improved = False
        for i in range(1, n):
            for j in range(i+1, n+1):
                a,b,c,d = tour[i-1],tour[i],tour[j],tour[j+1]
                if cost[a][c]+cost[b][d] < cost[a][b]+cost[c][d]-1e-8:
                    tour[i:j+1] = reversed(tour[i:j+1]); improved = True
        if not improved:
            break
    return [j-1 for j in tour[1:-1]], sum(cost[a][b] for a,b in zip(tour,tour[1:])), 'nearest_2opt'


class GroupRunner:
    def __init__(self, backend, path, notify=lambda value:None, hold_seconds=1.0, restore_result=None):
        self.backend, self.path, self.notify = backend, Path(path), notify
        self.hold_seconds = hold_seconds
        self.lock, self.cancel_event = threading.RLock(), threading.Event()
        self.takeover = False
        self.thread = None
        # Session only. Historical journal entries are never navigation targets.
        # None = no platform dispatch yet, {} = no usable fix at first dispatch.
        self._home = None
        self.current = json.loads(self.path.read_text()) if self.path.exists() else {}
        if self.current.get('point_report'):
            # Account for an exit between saving a final point and notifying the outbox.
            if restore_result:
                restore_result(dict(self.current))
            self.current.pop('point_report')
        if self.current.get('active'):
            self.current.update(active=False, state='INTERRUPTED', status=7,
                                owns_status=False, reason='进程重启：保留进度，不自动恢复行驶')
            self._save()

    def _save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix('.tmp')
        with tmp.open('w') as stream:
            json.dump(self.current, stream, ensure_ascii=False, allow_nan=False, indent=2)
            stream.flush(); os.fsync(stream.fileno())
        tmp.replace(self.path)

    def snapshot(self, *, for_operator=False):
        with self.lock:
            value = copy.deepcopy(self.current)
            if for_operator:
                value['cancel_fod_available'] = self._can_cancel_fod_locked()
            return value

    def _can_cancel_fod_locked(self):
        task = self.current
        group = task.get('group') or {}
        if (not task.get('active') or not task.get('owns_status') or self.cancel_event.is_set()
                or group.get('source') != 'platform_assignment'
                or type(group.get('report_id')) is not int or group['report_id'] <= 0
                or len(group.get('points', [])) != 1):
            return False
        # The first unsuccessful verification is still retryable. Once a final
        # result is in the outbox, a late click must never rewrite that result.
        return (task['state'] in ('PLANNING', 'RECOVERING') or
                (task['state'] == 'REPORTING' and task.get('attempt') == 1 and task['status'] != 6))

    def cancel_fod(self, run_id, report_id):
        with self.lock:
            if (not self._can_cancel_fod_locked() or not isinstance(run_id, str)
                    or run_id != self.current['run_id'] or type(report_id) is not int
                    or report_id != self.current['group']['report_id']):
                raise ValueError('当前 FOD 已变更、已结束或正在取消，未取消其他目标')
            self.current.update(cancel_fod_requested=True, reason='正在取消当前 FOD 并停止回收')
            self.cancel_reason = '操作员取消当前 FOD，待收点保留，等待手动启动'
            self.cancel_event.set()

    def home_status(self):
        with self.lock:
            manual = (self.current.get('group') or {}).get('source') == 'manual_return'
            active = bool(manual and self.current.get('active'))
            if self._home is None:
                reason = '等待本轮首个远程 FOD 任务出发'
            elif not self._home:
                reason = '首单出发时无有效 GPS，本轮未记录返航点'
            elif manual:
                reason = self.current['reason']
            else:
                reason = '已记录首个远程 FOD 任务的出发点'
            return dict(self._home or {}, available=bool(self._home) and not active,
                        active=active, reason=reason)

    def _dispatch_pickup_leg(self, point):
        # Sample before sending the first GPS goal (including a sync waypoint).
        # A failed publish must not consume the first departure.
        with self.lock:
            first = self._home is None and self.current['group'].get('source') in (
                'platform_assignment', 'platform_group')
        origin = self.backend.departure() if first else None
        # Serialize publication with the operator click, including a click
        # during the departure sample. Do not hold this lock while navigating.
        with self.lock:
            self.check_canceled()
            receipt = self.backend.dispatch(point)
            if first:
                self._home = dict(origin) if origin else {}
        return receipt

    def start_return(self, asynchronous=True):
        self.start(dict(source='manual_return', identifier='返回首个远程任务出发点', points=[]),
                   asynchronous=asynchronous, return_to_origin=False)

    def update(self, **fields):
        with self.lock:
            # This lock also guards cancel_fod. A verification can finish
            # between the worker's last check and the terminal result commit.
            if self.current.get('cancel_fod_requested') and (
                    fields.get('state') in ('RECOVERING', 'REPORTING') or fields.get('pickup_review_required')):
                self.check_canceled()
            if fields.get('state') in ('FAILED', 'CANCELED'):
                report = self.current.get('point_report')
                if report and report['status'] == 1:
                    fields['point_report'] = dict(report, status=7, reason_code=0)
            self.current.update(fields, updated_ns=time.time_ns())
            self._save()
            value = copy.deepcopy(self.current)
            with self.path.with_suffix('.jsonl').open('a') as stream:
                stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False)+'\n')
        self.notify(value)

    def start(self, group, asynchronous=True, sync_waypoint=None, return_to_origin=True):
        with self.lock:
            manual = group.get('source') == 'manual_return'
            if manual and not self._home:
                raise ValueError(self.home_status()['reason'])
            if self.current.get('active') or (self.thread and self.thread.is_alive()):
                raise ValueError('当前组尚未结束；重复点击不会新建任务')
            if not self.backend.idle():
                raise ValueError('当前已有导航/回收任务，请结束后再启动本组')
            self.cancel_event.clear(); self.takeover = False
            self.current = dict(run_id=uuid.uuid4().hex, group=copy.deepcopy(group), active=True,
                                owns_status=True, state='PLANNING', status=1, return_to_origin=return_to_origin,
                                reason='正在规划本组闭合路线' if return_to_origin else '准备回收所选 FOD 点',
                                results=[], success_count=0, failed_count=0, point_index=0,
                                point_count=len(group['points']), started_ns=time.time_ns())
            if manual:
                self.current.update(state='RETURNING', origin=dict(self._home),
                                    current_point=dict(self._home), point_report=None,
                                    reason='正在返回首个远程 FOD 任务出发点')
            elif not return_to_origin:
                self.current['point_report'] = point_report(group['points'][0], 1)
            if sync_waypoint is not None:
                self.current['sync_waypoint'] = copy.deepcopy(sync_waypoint)
            self.update()
            if asynchronous:
                self.thread = threading.Thread(target=self.run, name='fod-group', daemon=True)
                self.thread.start()
        if not asynchronous:
            self.run()

    def cancel(self, reason='操作员停止本组', takeover=False):
        with self.lock:
            if not self.current.get('active'):
                if self.current.get('owns_status'):
                    self.update(owns_status=False)
                return
            if self.current.get('cancel_fod_requested') and not takeover:
                return  # A stop echo must not replace the selected point's cancellation.
            self.takeover = takeover
            self.cancel_reason = reason
            self.cancel_event.set()

    def check_canceled(self):
        if self.cancel_event.is_set():
            raise TaskCanceled(getattr(self, 'cancel_reason', '本组已停止'))

    def check(self):
        self.check_canceled()
        self.backend.wait_unpaused(self.cancel_event)
        if self.cancel_event.is_set():
            raise TaskCanceled(getattr(self, 'cancel_reason', '本组已停止'))

    def hold(self):
        remaining = self.hold_seconds
        while remaining > 0:
            self.check()
            duration = min(.05, remaining)
            before = time.monotonic()
            self.cancel_event.wait(duration)
            remaining -= time.monotonic()-before

    def _return_to(self, origin):
        self.backend.prepare(False, self.check)
        self.check()
        receipt = self.backend.dispatch(origin)
        returned = self.backend.wait_result(origin, receipt, False, self.check,
                                            lambda text:self.update(reason='返航：'+text))
        self.check()
        if returned.get('result') != 'GPS_ARRIVED':
            raise RuntimeError('未确认到达返航点')
        return returned

    def run(self):
        try:
            task = self.snapshot()
            group = task['group']
            if group.get('source') == 'manual_return':
                # A return must never release a remote brake or arm pickup.
                self.check()
                returned = self._return_to(task['origin'])
                self.update(state='COMPLETED', active=False, status=6, return_result=returned,
                            reason='已返回首个远程任务出发点，停车等待手动启动')
                return
            # Only an explicit start may release an earlier remote brake.
            if group.get('source') != 'platform_assignment':
                self.backend.begin_task(self.check_canceled)
            self.check()
            return_to_origin = task.get('return_to_origin', True)
            if return_to_origin:
                origin, plan = self.backend.plan(group['points'])
                self.update(origin=origin, plan=plan)
            else:
                plan = dict(order=[0], includes_return=False, solver='selected_target')
                self.update(plan=plan)
            sync_waypoint = task.get('sync_waypoint')
            if sync_waypoint is not None:
                self.check()
                self.update(state='NAVIGATING_TO_SYNC', current_point=sync_waypoint,
                            reason='正在前往同步导航点，到达后开始本组相机回收')
                self.backend.prepare(False, self.check)
                self.check()
                receipt = self._dispatch_pickup_leg(sync_waypoint)
                arrived = self.backend.wait_result(sync_waypoint, receipt, False, self.check,
                                                   lambda text:self.update(reason='前往同步导航点 · '+text))
                self.check()
                if arrived.get('result') != 'GPS_ARRIVED':
                    raise RuntimeError('未确认到达同步导航点，本组回收未开始')
                self.update(sync_result=arrived)
            for visit, index in enumerate(plan['order'], 1):
                self.check()
                point, attempts = group['points'][index], []
                for attempt in (1, 2):
                    self.check()
                    self.update(state='RECOVERING', status=1, point_index=visit,
                                original_index=index, attempt=attempt, current_point=point,
                                point_report=point_report(point, 1),
                                reason='第 %d/%d 点，第 %d 次尝试' % (visit, len(plan['order']), attempt))
                    try:
                        self.backend.prepare(True, self.check, pickup_key=f"{task['run_id']}/{index}")
                        self.check()
                        with self.backend.pickup_approach(point, self.cancel_event):
                            self.check()
                            receipt = self._dispatch_pickup_leg(point)
                            result = self.backend.wait_result(point, receipt, True, self.check,
                                                             lambda text:self.update(reason=text))
                    except TaskCanceled:
                        raise
                    except PickupReviewRequired as exc:
                        # The recovery controller has already stopped. Clearing
                        # only the route preserves its review and cleanup state.
                        self.check_canceled()
                        hint = str(exc)
                        result = dict(result='REVIEW_REQUIRED', reason=hint, verification=exc.verification)
                        try:
                            self.backend.clear_review_route()
                        except Exception as error:
                            result['cleanup_error'] = str(error)
                            hint += '。清除原路线失败，请检查导航状态'
                        attempts.append(dict(attempt=attempt, success=False, result=result,
                                             finished_ns=time.time_ns()))
                        results = self.snapshot()['results']
                        results.append(dict(point=point, original_index=index, success=False, attempts=attempts))
                        self.update(state='FAILED', active=False, status=7, attempts=attempts, results=results,
                                    failed_count=sum(not p['success'] for p in results),
                                    point_report=point_report(point, 7), pickup_review_required=True,
                                    pickup_hint=hint, reason=hint+'。本轮已停止，现场确认后请手动启动')
                        return
                    except Exception as exc:
                        result = dict(result='ATTEMPT_FAILED', reason=str(exc))
                        # Existing stop/reset API, never a new velocity publisher.
                        # A failed cleanup is not permission to drive onward.
                        self.check()
                        self.backend.stop()
                    self.check()
                    verification = (result.get('verification') or {}).get('result')
                    passed = verification == 'PASSED'
                    attempts.append(dict(attempt=attempt, success=passed, result=result,
                                         finished_ns=time.time_ns()))
                    status = 6 if passed else 7
                    if 'fod_id' in point and not passed and attempt == 1:
                        status = 1  # A retry is still part of this FOD's recovery.
                    report = point_report(point, status, int(status == 7 and verification == 'FOD_REMAINS'))
                    self.update(state='REPORTING', status=status, attempts=attempts, point_report=report,
                                reason='复查通过，结果上报 1 秒' if passed else
                                       ('复查未通过，准备重试一次' if attempt == 1 else '两次未通过，记录该点失败'))
                    self.hold()
                    if passed:
                        break
                results = self.snapshot()['results']
                results.append(dict(point=point, original_index=index, success=passed, attempts=attempts))
                self.update(results=results, success_count=sum(p['success'] for p in results),
                            failed_count=sum(not p['success'] for p in results))
            self.check()
            failed = self.snapshot()['failed_count']
            if not return_to_origin:
                self.update(state='FAILED' if failed else 'COMPLETED', active=False, status=7 if failed else 6,
                            reason='所选 FOD 点两次回收未通过，已停车' if failed else '所选 FOD 点复查通过，已停车')
                return
            self.update(state='RETURNING', status=1, point_report=None, reason='本组已处理完，返回本次出发点')
            returned = self._return_to(origin)
            self.update(state='PARTIAL_FAILED' if failed else 'COMPLETED', active=False,
                        status=7 if failed else 6, return_result=returned,
                        reason='已返航停车；%d 个点失败，等待下次点击' % failed if failed else
                               '本组全部复查通过，已返航停车，等待下次点击')
        except TaskCanceled as exc:
            reason = str(exc)
            if not self.takeover:
                try:
                    self.backend.stop()
                except Exception as error:
                    self.update(cleanup_error=str(error))
                    reason += '。停车或回收收尾未确认：'+str(error)
            self.update(state='CANCELED', active=False, status=7, owns_status=not self.takeover, reason=reason)
        except Exception as exc:
            if not self.takeover:
                try:
                    self.backend.stop()
                except Exception as error:
                    self.update(cleanup_error=str(error))
            self.update(state='FAILED', active=False, status=7, owns_status=not self.takeover, reason=str(exc))

    def close(self):
        # Communication shutdown does not cancel an independently running vehicle.
        self.cancel('分组程序结束，进度保留且不会自动重放', takeover=True)
        approach = getattr(self.backend, '_approach', None)
        if approach:
            # The dispatch/wait thread may still be in another ROS service.
            approach.release.set()
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=2.)
        if approach and approach.pending:
            approach.worker.join(timeout=TEB_RESTORE_TIMEOUT)


class RosGroupBackend(RosNavigationBackend):
    def __init__(self):
        super().__init__()
        from sensor_msgs.msg import NavSatFix
        from std_msgs.msg import String
        self.fix, self.map_state = None, {}
        self.subs.extend([self.ros.Subscriber('/gps/fix', NavSatFix, self._fix, queue_size=1),
                          self.ros.Subscriber('/gps/keepout/state', String, self._map, queue_size=1)])

    def _valid_fix(self, fix):
        return (fix is not None and fix.status.status >= 0
                and all(math.isfinite(v) for v in (fix.latitude, fix.longitude))
                and 0 <= (self.ros.Time.now()-fix.header.stamp).to_sec() <= 2.)

    def departure(self):
        with self.lock:
            fix = self.fix
        if (not self._valid_fix(fix) or not -90 <= fix.latitude <= 90
                or not -180 <= fix.longitude <= 180):
            return None
        return dict(name='首个远程任务出发点', latitude=fix.latitude, longitude=fix.longitude,
                    gps_stamp_ns=fix.header.stamp.to_nsec())

    def pickup_approach(self, point, canceled):
        # The stable profile uses the normal planner for every distance.
        # Do not let availability of the experimental TEB override affect dispatch.
        if self.mode.get('group_handoff_profile') != 'heading_review':
            return nullcontext()
        if getattr(self, '_approach', None) and self._approach.pending:
            raise TaskCanceled('上一点的 TEB 前进设置恢复未确认，未发新点')
        # Re-evaluate at each dispatch, including retries after the vehicle moved.
        # Keep normal reversing and turning on longer approaches.
        try:
            from autolabor_gps_keepout.geometry import gps_to_xy
            with self.lock:
                fix, origin = self.fix, self.map_state.get('origin')
            if not self._valid_fix(fix):
                return nullcontext()
            origin = origin or (fix.latitude, fix.longitude, 0.)
            distance = math.dist(gps_to_xy(fix.latitude, fix.longitude, origin),
                                 gps_to_xy(point['latitude'], point['longitude'], origin))
            # Allow rounding at the boundary when converting latitude/longitude.
            if not math.isfinite(distance) or distance > PICKUP_LOOKAHEAD_M + 1e-8:
                return nullcontext()
        except (ImportError, ValueError, TypeError, KeyError, IndexError, AttributeError):
            return nullcontext()
        self._approach = _PickupApproach(self.ros)
        return self._approach.active(canceled)

    def _fix(self, msg):
        with self.lock:
            self.fix = msg

    def _map(self, msg):
        with self.lock:
            self.map_state = json.loads(msg.data)

    def saved_target(self, selection):
        from autolabor_gps_keepout.srv import KeepoutCommand
        self.ros.wait_for_service('/gps/keepout/command', timeout=1.)
        response = self.ros.ServiceProxy('/gps/keepout/command', KeepoutCommand)('targets_get', '{}')
        if not response.success:
            raise ValueError(response.message)
        for point in json.loads(response.config_json):
            if all(point[key] == selection[key] for key in ('name', 'latitude', 'longitude')):
                return point
        raise ValueError('所选 FOD 点已删除或坐标已更新，请在目标点列表重新选择')

    def wait_unpaused(self, canceled):
        while self.mode.get('remote_paused') and not canceled.is_set() and not self.ros.is_shutdown():
            canceled.wait(.1)
        if self.ros.is_shutdown():
            raise TaskCanceled('ROS 已结束')

    def clear_review_route(self):
        self.call('/gps/long_range/clear_route')

    def plan(self, points):
        from autolabor_gps_keepout.geometry import gps_to_xy, KeepoutGeometry
        import ast
        with self.lock:
            fix, state = self.fix, copy.deepcopy(self.map_state)
        if not self._valid_fix(fix):
            raise ValueError('无法取得当前有效 GPS 出发点；不使用模拟或历史坐标返航')
        origin = dict(latitude=fix.latitude, longitude=fix.longitude, name='本组出发点',
                      gps_stamp_ns=fix.header.stamp.to_nsec())
        frame_origin = state.get('origin') or (fix.latitude,fix.longitude,0.)
        footprint = self.ros.get_param('/move_base/global_costmap/footprint', [[.8,.4],[.8,-.4],[-.8,-.4],[-.8,.4]])
        if isinstance(footprint, str):
            footprint = ast.literal_eval(footprint)
        padding = float(self.ros.get_param('/move_base/global_costmap/footprint_padding', .1))
        resolution = float(self.ros.get_param('/move_base/global_costmap/resolution', .1))
        clearance = max(math.hypot(abs(x)+padding,abs(y)+padding) for x,y in footprint)+resolution*math.sqrt(2)/2+.01
        geometry = KeepoutGeometry.from_state(state, route_clearance=clearance)
        xy = [gps_to_xy(p['latitude'],p['longitude'],frame_origin) for p in [origin]+points]
        matrix = [[0.]*len(xy) for _ in xy]
        blocked = []
        for i,a in enumerate(xy):
            for j in range(i):
                try:
                    path = geometry.path(a,xy[j])
                    distance = sum(math.dist(u,v) for u,v in zip(path,path[1:]))
                except ValueError as exc:
                    # Still let the actual navigator reject/record these points;
                    # do not abandon other FODs because one point is unreachable.
                    blocked.append(dict(a=i,b=j,reason=str(exc)))
                    distance = 1e12+math.dist(a,xy[j])
                matrix[i][j] = matrix[j][i] = distance
        order,length,solver = shortest_order(matrix)
        return origin, dict(order=order, length_m=length if not blocked else None, solver=solver,
                            map_revision=state.get('revision'), blocked_pairs=blocked,
                            cost_source='keepout_map' if state.get('enabled') else 'gps_straight_distance',
                            includes_return=True, exact=solver=='exact_closed_tour' and not blocked)

    def prepare(self, recovery, check_cancel=lambda:None, pickup_key=''):
        with self.lock:
            self.point_mode_floor = self.mode_version
            self.point_pickup_key = pickup_key if recovery else ''
        try:
            if recovery:
                check_cancel()
                # Both attempts at this point share one optional steering correction.
                self.ros.set_param('/fod_visual_servo/group_pickup_key', pickup_key)
            for name,value in (('/gps/long_range/clear_route',None),
                               ('/fod_navigation_mode/prepare_gps_goal',None),
                               ('/fod_navigation_mode/set_group_profile',recovery),
                               ('/gps/long_range/set_paused',False),
                               ('/fod_navigation_mode/set_fod_enabled',recovery)):
                check_cancel(); self.call(name,value)
        except Exception:
            # A cancellation between setting the one-shot profile and arming
            # must not apply grouped settings to the operator's next task.
            try:
                self.call('/fod_navigation_mode/set_group_profile',False)
            except Exception:
                pass
            raise
