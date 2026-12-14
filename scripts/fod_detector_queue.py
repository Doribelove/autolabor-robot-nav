"""Ordered recovery of FOD assignments addressed to this vehicle by the platform."""
import json
import sqlite3
import threading
import time
from datetime import datetime


def report_second(value):
    """Field senders use local calendar time or Unix seconds/milliseconds."""
    stamp = str(value or '')
    integer = stamp.split('.')[0]
    if integer.isdigit() and len(integer) in (10, 13):
        try:
            return int(float(stamp) / (1000 if len(integer) == 13 else 1))
        except (ValueError, OverflowError):
            return None
    try:
        if '.' in stamp[:10]:
            return int(datetime.strptime(stamp, '%Y.%m.%d %H:%M:%S').timestamp())
        return int(datetime.fromisoformat(stamp.replace('Z', '+00:00')).timestamp())
    except (ValueError, OverflowError, OSError):
        return None


class DetectorRecoveryQueue:
    pending_sql = """SELECT id,point,received_ns,COALESCE(queue_order,id) AS slot
                     FROM reports WHERE state='queued' ORDER BY slot,id"""

    def __init__(self, path, start_lock):
        self.start_lock = start_lock
        self.lock = threading.RLock()
        self.db = sqlite3.connect(str(path), check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.listening_since = None
        # The operator's first start belongs to this navigation session only.
        self.first_report_id = None
        self.latest = None
        self.reason = '等待开启联调'
        with self.db:
            self.db.execute('''CREATE TABLE IF NOT EXISTS reports (
                id INTEGER PRIMARY KEY, identity TEXT UNIQUE NOT NULL, point TEXT NOT NULL,
                received_ns INTEGER NOT NULL, state TEXT NOT NULL, queue_order INTEGER)''')
            if 'queue_order' not in {row['name'] for row in self.db.execute('PRAGMA table_info(reports)')}:
                self.db.execute('ALTER TABLE reports ADD COLUMN queue_order INTEGER')
            self.db.execute('CREATE INDEX IF NOT EXISTS reports_by_state ON reports(state, id)')
            self.db.execute('CREATE INDEX IF NOT EXISTS reports_by_receipt ON reports(received_ns, id)')
            self.db.execute('''CREATE TABLE IF NOT EXISTS assignment_batches (
                received_ns INTEGER PRIMARY KEY, mission_id TEXT)''')
            self.db.execute('''CREATE TABLE IF NOT EXISTS fod_results (
                seq INTEGER PRIMARY KEY, run_id TEXT NOT NULL, point_index INTEGER NOT NULL,
                fod_id INTEGER NOT NULL, status INTEGER NOT NULL, reason_code INTEGER NOT NULL,
                confirmed INTEGER NOT NULL DEFAULT 0, UNIQUE(run_id, point_index))''')
            self.db.execute('CREATE INDEX IF NOT EXISTS pending_fod_results ON fod_results(confirmed, seq)')
            # A restarted vehicle never dispatches unfinished work from a prior session.
            self.db.execute("UPDATE reports SET state='interrupted' WHERE state IN ('queued','running')")

    def set_enabled(self, enabled):
        with self.start_lock, self.lock, self.db:
            if enabled and self.listening_since is None:
                self.listening_since = time.time_ns()
                self.reason = '等待平台派单'
            elif not enabled:
                removed = self.db.execute("UPDATE reports SET state='withdrawn' WHERE state='queued'").rowcount
                self.listening_since = None
                self.first_report_id = None
                self.reason = '联调已关闭，已撤下 %d 个待收目标' % removed
            return self.reason

    def hold_for_return(self):
        """Keep listening and keep all queued points, but require a fresh click."""
        with self.start_lock, self.lock:
            self.first_report_id = None
            if self.listening_since is not None:
                self.reason = '已选择返航，待收点保留，停车后请重新点击启动首个回收任务'

    def start_first(self, report_id):
        with self.start_lock, self.lock:
            if self.listening_since is None:
                raise ValueError('联调已关闭')
            if type(report_id) is not int:
                raise ValueError('请在远程页选择当前待启动的首个任务')
            if self.first_report_id == report_id:
                return '本轮首个任务 #%d 已确认' % report_id
            if self.first_report_id is not None:
                raise ValueError('本轮已经启动，后续目标将依次执行')
            first = self._next()
            if first is None:
                raise ValueError('等待平台发给本车的首个任务')
            if first['id'] != report_id:
                raise ValueError('待启动的首个任务已更新，请查看当前队首')
            self.first_report_id = report_id
            self.reason = '首个任务 #%d 已确认，等待车辆可执行' % report_id
            return self.reason

    def receive(self, record, plan):
        if plan.get('kind') != 'targets' or not plan.get('platform_assignment'):
            return None
        doc = record['document'] if isinstance(record['document'], dict) else {}
        envelope = record.get('envelope') or {}
        received_ns = record['system_ns']
        dispatch_stamp = record.get('published_at') or envelope.get('timestamp') or doc.get('timestamp')
        sent = report_second(dispatch_stamp)
        mission = record.get('mission_id') or doc.get('id')
        event = doc.get('commandId') or mission or record.get('message_id') or dispatch_stamp
        with self.lock, self.db:
            listening = self.listening_since is not None and received_ns >= self.listening_since
            if not event and record.get('redelivered') and not any('fod_id' in p for p in plan['points']):
                return '平台派单无可核对的编号或派发时间，重投已留档'
            # Observation time belongs to the inspection car. A later assignment
            # for that observation is new work when the platform dispatches it.
            prior = listening and sent is not None and sent < self.listening_since // 10**9
            added = 0
            for point in plan['points']:
                if 'fod_id' in point:
                    identity_parts = ['platform-fod', plan['vehicle_id'], mission, point['fod_id']]
                elif not event and record.get('redelivered'):
                    continue
                else:
                    identity_parts = ['platform', plan['vehicle_id'], event or ['delivery', received_ns],
                                      point['latitude'], point['longitude']]
                identity = json.dumps(identity_parts, ensure_ascii=False)
                cursor = self.db.execute(
                    'INSERT OR IGNORE INTO reports(identity,point,received_ns,state) VALUES (?,?,?,?)',
                    (identity, json.dumps(point, ensure_ascii=False), received_ns, 'queued' if listening and not prior else 'saved'))
                if not prior:
                    added += cursor.rowcount
                    if listening and cursor.rowcount:
                        self.latest = dict(point=dict(point), received_ns=received_ns, id=cursor.lastrowid)
            if listening:
                if added:
                    self.db.execute('INSERT OR IGNORE INTO assignment_batches VALUES (?,?)',
                                    (received_ns, None if mission is None else str(mission)))
                    message = '平台派给 %s 的 %d 个新 FOD 已按接收顺序排队' % (plan['vehicle_id'], added)
                    if self.first_report_id is None:
                        self.reason = '请在远程页点击「启动首个回收任务」'
                        return message + '，等待手动启动首个任务'
                    return message
                if prior:
                    return '平台派发时间早于本轮联调开启时间，已留档'
                return '平台重复派单，该目标已登记'
            return None

    def _next(self):
        return self.db.execute(self.pending_sql + ' LIMIT 1').fetchone()

    def edit_pending(self, original_ids, ordered_ids):
        for ids in (original_ids, ordered_ids):
            if (not isinstance(ids, list) or any(type(i) is not int or i <= 0 for i in ids)
                    or len(ids) != len(set(ids))):
                raise ValueError('待收队列必须使用无重复的有效点位编号')
        keep = set(ordered_ids)
        if not original_ids or not keep.issubset(original_ids):
            raise ValueError('只能调整打开队列时已有的待收点')
        with self.start_lock, self.lock:
            # New deliveries may append while the operator is deciding. Leave their slots alone.
            prefix = self.db.execute(self.pending_sql + ' LIMIT ?', (len(original_ids),)).fetchall()
            if [row['id'] for row in prefix] != original_ids:
                raise ValueError('待收队列已变化，请重新打开「调整待收队列」查看当前顺序')
            removed = [number for number in original_ids if number not in keep]
            slots = [row['slot'] for row in prefix if row['id'] in keep]
            with self.db:
                self.db.executemany("UPDATE reports SET state='removed' WHERE id=? AND state='queued'",
                                    ((number,) for number in removed))
                self.db.executemany("UPDATE reports SET queue_order=? WHERE id=? AND state='queued'",
                                    zip(slots, ordered_ids))
            message = '已更新待收顺序，移出 %d 个点' % len(removed)
            if self.first_report_id == original_ids[0] and ordered_ids[:1] != original_ids[:1]:
                self.first_report_id = None
                message += '。新队首需点击「启动首个回收任务」'
            self.reason = message
            return message

    def snapshot(self):
        with self.lock:
            # Keep a whole delivery visible while any of its points is outstanding.
            # The receipt keeps deliveries distinct even if the platform reuses a missionId.
            rows = self.db.execute('''SELECT r.id, r.point, r.state, r.received_ns, b.mission_id
                FROM reports AS r LEFT JOIN assignment_batches AS b USING(received_ns)
                WHERE r.received_ns IN (SELECT received_ns FROM reports WHERE state IN ('queued','running'))
                ORDER BY COALESCE(r.queue_order,r.id),r.id''')
            batches = {}
            priority = {}
            pending_order = []
            next_point = None
            for row in rows:
                receipt = row['received_ns']
                batch = batches.setdefault(receipt, dict(
                    first_id=row['id'], received_ns=receipt, mission_id=row['mission_id'], points=[]))
                batch['first_id'] = min(batch['first_id'], row['id'])
                if row['state'] == 'removed':
                    continue
                point = json.loads(row['point'])
                entry = dict(point, report_id=row['id'], state=row['state'])
                if row['state'] == 'queued':
                    if not pending_order:
                        next_point = point
                    pending_order.append(row['id'])
                    entry['queue_position'] = len(pending_order)
                    priority.setdefault(receipt, len(pending_order))
                elif row['state'] == 'running':
                    priority[receipt] = 0
                batch['points'].append(entry)
            return dict(listening=self.listening_since is not None, enabled=self.first_report_id is not None,
                        pending=len(pending_order), pending_order=pending_order, reason=self.reason,
                        assignments=[batches[key] for key in sorted(batches, key=priority.__getitem__)],
                        next_point=next_point, next_id=pending_order[0] if pending_order else None,
                        latest=self.latest)

    def dispatch(self, ready, start):
        # Serialize launches with Qt starts and route takeovers. Group callbacks
        # can arrive inside start(), so never hold the database lock across it.
        with self.start_lock:
            with self.lock:
                if self.first_report_id is None:
                    return
                if self.db.execute("SELECT 1 FROM reports WHERE state='running' LIMIT 1").fetchone():
                    return
                row = self._next()
            if row is None or not ready():
                return
            number = row['id']
            point = json.loads(row['point'])
            label = ('FOD ID %d（队列 #%d）' % (point['fod_id'], number)
                     if 'fod_id' in point else '平台任务 #%d' % number)
            group = dict(source='platform_assignment', report_id=number, key='platform-fod:%d' % number,
                         identifier=label, received_ns=row['received_ns'], points=[point])
            with self.lock, self.db:
                if self.first_report_id is None:
                    return  # A review stop can arrive during ready().
                self.db.execute("UPDATE reports SET state='running' WHERE id=?", (number,))
            try:
                start(group)
            except Exception as exc:
                with self.lock, self.db:
                    self.db.execute("UPDATE reports SET state='queued' WHERE id=? AND state='running'", (number,))
                    self.reason = '目标 #%d 等待启动：%s' % (number, exc)

    def remember_result(self, task):
        report = task.get('point_report')
        if not task.get('owns_status') or not report or report['status'] not in (6, 7):
            return
        with self.lock, self.db:
            self.db.execute('''INSERT OR IGNORE INTO fod_results
                (run_id,point_index,fod_id,status,reason_code) VALUES (?,?,?,?,?)''',
                (task['run_id'], task.get('original_index', 0), report['fod_id'],
                 report['status'], report['reason_code']))

    def finished(self, task):
        self.remember_result(task)
        group = task.get('group') or {}
        if task.get('active'):
            return
        with self.lock, self.db:
            # A manual camera pickup can also run between assignments. Keep
            # listening and retain the FIFO, but revoke this session's auto-start.
            if task.get('pickup_review_required') and task.get('owns_status'):
                self.first_report_id = None
                self.reason = task['reason']
            if group.get('source') != 'platform_assignment':
                return
            number = group['report_id']
            changed = self.db.execute("UPDATE reports SET state=? WHERE id=? AND state='running'",
                                      (task['state'], number)).rowcount
            if changed:
                self.reason = '目标 #%d：%s' % (number, task['reason'])
                if task.get('cancel_fod_requested'):
                    # Disarm this run only. Neither withdraw pending reports nor
                    # advance the receive cutoff for messages arriving during stop.
                    self.first_report_id = None
                elif task['state'] == 'CANCELED' or (task['state'] == 'FAILED' and not task.get('results')):
                    self.listening_since = None
                    self.first_report_id = None
                    self.reason += '；联调已暂停，待收目标保留'

    def pending_result(self):
        with self.lock:
            row = self.db.execute('''SELECT seq,fod_id,status,reason_code FROM fod_results
                WHERE confirmed=0 ORDER BY seq LIMIT 1''').fetchone()
            return dict(row) if row else None

    def confirm_result(self, seq):
        with self.lock, self.db:
            self.db.execute('UPDATE fod_results SET confirmed=1 WHERE seq=?', (seq,))
