"""GPS routes with explicit starts and mission-aware FIFO/replacement updates."""
import copy
import threading
import time
import uuid

from fod_platform_groups import GroupRunner, RosGroupBackend
from fod_platform_tasks import TaskCanceled, RosNavigationBackend


class RosRouteBackend(RosGroupBackend):
    # Ordinary navigation preparation: never enable a group profile or recovery.
    def prepare(self, recovery=False, check_cancel=lambda: None):
        if recovery:
            raise ValueError('路由测试不允许启用回收')
        with self.lock:
            paused_recovery = self.mode.get('remote_paused') and self.mode.get('state') in (
                'ENTERING_FOD', 'FOD_ACTIVE', 'ENTERING_GPS_RECOVERY', 'GPS_FOD_RECOVERY',
                'FOD_VERIFY', 'RETURNING_GPS')
        # A new mission can take over while the paused recovery still owns the chassis.
        return RosNavigationBackend.prepare(self, False, check_cancel, end_paused_recovery=paused_recovery)


class RouteRunner(GroupRunner):
    """Share journal/cancel/pause handling; replace the FOD execution sequence."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.stop_arrival = threading.Condition(self.lock)
        self.awaiting_route = False
        if self.current.get('pending_routes'):
            self.current.update(discarded_routes=self.current['pending_routes'], pending_routes=[])
            self._save()

    @staticmethod
    def mission(route):
        return route.get('mission_id') or route.get('identifier')

    def accepts_route_update(self):
        with self.lock:
            return not self.cancel_event.is_set() and bool(self.current.get('active') or self.awaiting_route)

    def enqueue(self, route):
        """Append a complete same-mission route without touching navigation."""
        with self.lock:
            if (not self.current.get('active') or self.cancel_event.is_set() or
                    self.mission(self.current['route']) != self.mission(route)):
                return False
            pending = self.current.get('pending_routes', [])
            accepted = [self.current['route']] + pending + [
                item['route'] for item in self.current.get('completed_routes', [])]
            if any(item['key'] == route['key'] for item in accepted):
                return True
            self.update(pending_routes=pending+[copy.deepcopy(route)])
            return True

    def start(self, route, asynchronous=True, prepared=False):
        with self.lock:
            if self.current.get('active') or (self.thread and self.thread.is_alive()):
                raise ValueError('路由测试正在执行，重复点击不会新建任务')
            if not route.get('points'):
                raise ValueError('所选路线没有路由点')
            # An incoming guidance route has already cleared the route and prepared
            # GPS through synchronous services; topic snapshots can lag those.
            if not prepared and not self.backend.idle():
                raise ValueError('导航未就绪或已有任务，请结束当前任务后再启动路由测试')
            self.cancel_event.clear()
            self.takeover = False
            self.awaiting_route = False
            self.current = dict(run_id=uuid.uuid4().hex, route=copy.deepcopy(route), active=True,
                                kind='route_test', owns_status=True, state='NAVIGATING', status=1,
                                reason='按接收顺序执行路由，只导航不回收', results=[],
                                point_index=0, point_count=len(route['points']), started_ns=time.time_ns(),
                                pending_routes=[], completed_routes=[])
            self.update()
            if asynchronous:
                self.thread = threading.Thread(target=self.run, name='route-test', daemon=True)
                self.thread.start()
        if not asynchronous:
            self.run()

    def cancel(self, reason='操作员停止路由测试', takeover=False):
        with self.lock:
            self.awaiting_route = False
            if self.current.get('pending_routes'):
                self.update(discarded_routes=self.current['pending_routes'], pending_routes=[])
            super().cancel(reason, takeover)
            self.stop_arrival.notify_all()

    def waiting_stop(self, mission):
        with self.lock:
            if self.current.get('state') == 'WAITING_NEXT' and not self.cancel_event.is_set():
                route = self.current['route']
                if self.mission(route) == mission:
                    return self.current['run_id'], route['key'], self.current['point_index']
            return None

    def release_stop(self, mission, stop):
        with self.lock:
            if not stop or self.waiting_stop(mission) != tuple(stop):
                raise ValueError('当前没有已到达且编号匹配的 stop 点等待 next')
            self.update(state='RELEASED', status=1, reason='已收到 next，放行当前停车点')
            self.stop_arrival.notify_all()

    def run(self):
        dispatched = False
        try:
            route = self.snapshot()['route']
            self.backend.begin_task(self.check_canceled)
            while True:
                for index, point in enumerate(route['points'], 1):
                    self.check()
                    self.update(state='NAVIGATING', status=1, point_index=index, current_point=point,
                                reason='路由第 %d/%d 点；仅导航' % (index, len(route['points'])))
                    self.backend.prepare(False, self.check)
                    self.check()
                    self.backend.set_speed(point.get('speed'))
                    self.check()
                    receipt = self.backend.dispatch(point)
                    dispatched = True
                    result = self.backend.wait_result(point, receipt, False, self.check,
                                                      lambda text: self.update(reason='路由：'+text))
                    self.check()
                    if result.get('result') != 'GPS_ARRIVED':
                        raise RuntimeError('未确认当前路由点到达，不继续下一点')
                    results = self.snapshot()['results']
                    results.append(dict(point_index=index, point=point, result=result, finished_ns=time.time_ns()))
                    self.update(results=results)
                    if point.get('action') == 'stop' and index < len(route['points']):
                        self.backend.restore_speed()
                        with self.stop_arrival:
                            self.check_canceled()
                            self.update(state='WAITING_NEXT', status=1,
                                        reason='已到达第 %d 个点，停车等待同一 missionId 的 next' % index)
                            while self.current['state'] == 'WAITING_NEXT' and not self.cancel_event.is_set():
                                self.stop_arrival.wait()
                            self.check_canceled()
                # Completion and dequeue share the enqueue lock: a route is
                # either appended here or handled as a new start by the caller.
                with self.lock:
                    self.check_canceled()
                    completed = self.current.get('completed_routes', []) + [dict(
                        route=copy.deepcopy(route), results=copy.deepcopy(self.current['results']),
                        finished_ns=time.time_ns())]
                    pending = self.current.get('pending_routes', [])
                    if not pending:
                        self.awaiting_route = route['points'][-1].get('action') == 'stop'
                        self.update(state='COMPLETED', active=False, status=6,
                                    completed_routes=completed,
                                    reason=('已到达路线末点停车，等待下一条路线' if self.awaiting_route else
                                            '全部排队路线已到达末点停车；未执行回收'),
                                    finished_ns=time.time_ns())
                        break
                    route = copy.deepcopy(pending[0])
                    self.update(route=route, pending_routes=pending[1:], completed_routes=completed,
                                results=[], point_index=0, point_count=len(route['points']),
                                reason='上一条完整路线已完成，开始同一 missionId 的下一条路线')
        except Exception as exc:
            # Do not cancel a new goal sent by the local operator.
            if dispatched and not self.takeover:
                try:
                    self.backend.stop()
                except Exception as error:
                    self.update(cleanup_error=str(error))
            with self.lock:
                self.update(discarded_routes=self.current.get('discarded_routes', [])+
                            self.current.get('pending_routes', []), pending_routes=[])
            self.update(state='CANCELED' if isinstance(exc, TaskCanceled) else 'FAILED', active=False,
                        status=7, owns_status=not self.takeover, reason=str(exc), finished_ns=time.time_ns())
        finally:
            self.backend.restore_speed()

    def close(self):
        self.cancel('路由程序结束，保留记录且不自动续发', takeover=True)
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=2.)
