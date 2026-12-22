"""Front-camera target selection and pickup progress for reference-line missions.

This module produces navigation goals, never velocity commands. Ground contacts
come only from the ZED front member; the existing planner checks the body and
obstacles. COMPLETE means the measured pickup pass finished, not bin occupancy.
"""
from dataclasses import dataclass
import math
from typing import Optional, Tuple


TRASH_LABELS = frozenset(('cigarette', 'paper', 'leaf', 'stone', 'bottle'))


def observation_stamp(frame):
    """Prefer the ZED SDK capture clock; older bundles expose an estimate."""
    return float(frame.get('front_observed_epoch_s', frame['observed_epoch_s']))


def local_point(pose, point):
    dx, dy = point[0]-pose[0], point[1]-pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c*dx+s*dy, -s*dx+c*dy


def world_point(pose, point):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0]+c*point[0]-s*point[1], pose[1]+s*point[0]+c*point[1]


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def finite_pose(pose):
    return len(pose) == 3 and all(math.isfinite(float(v)) for v in pose)


@dataclass(frozen=True)
class FrontObservation:
    x: float
    y: float
    world_x: float
    world_y: float
    label: str
    confidence: float
    bbox: Tuple[float, float, float, float]
    anchor: Tuple[float, float]
    image_size: Tuple[int, int]
    observed: float

    @property
    def world(self):
        return self.world_x, self.world_y


@dataclass(frozen=True)
class FrontServoConfig:
    lateral_limit_m: float = 3.0
    brush_offset_m: float = 1.22
    brush_width_m: float = .65
    association_radius_m: float = .40
    frame_timeout_s: float = 2.0
    # Current front ZED: x=.96, z=.32, fy=523.828, cy=366.097, H=720.
    # At v/H=.85 the ground contact is at x~=1.644; bottom edge x~=1.435.
    near_max_x_m: float = 1.82
    near_bottom_fraction: float = .85
    # At 1.6 m/s and 9.5 FPS the calibrated near band may contain only one
    # valid frame. Its projected ground contact and brush alignment qualify it.
    near_confirm_frames: int = 1
    loss_confirm_frames: int = 3
    loss_confirm_s: float = .20
    early_loss_timeout_s: float = 1.0
    blind_distance_m: float = .80
    blind_yaw_tolerance_rad: float = .20
    # Aim slightly beyond the measurement boundary so normal goal tolerance
    # does not report arrival before the requested 0.80 m has actually passed.
    blind_goal_margin_m: float = .10
    approach_overrun_m: float = .45
    approach_horizon_m: float = 3.0
    retry_cooldown_s: float = 5.0
    completed_radius_m: float = .20


@dataclass(frozen=True)
class ServoDecision:
    state: str
    reason: str
    selected: Optional[FrontObservation] = None
    goal: Optional[Tuple[float, float, float]] = None
    candidates: Tuple[FrontObservation, ...] = ()
    new_frame: bool = False
    forward_m: float = 0.0
    lateral_m: float = 0.0
    yaw_change_rad: float = 0.0
    near_armed: bool = False
    missing_frames: int = 0


def parse_front_observations(frame, capture_pose, rig_pose=(0., 0., 0.),
                             image_size=(1280, 720)):
    """Read original front members, not fused multi-camera centre coordinates.

    capture_pose is base_link in the navigation frame at observation_stamp(frame).
    The optional image size comes from current front calibration; a payload's
    camera_image_sizes takes precedence when available.
    """
    if not finite_pose(capture_pose) or not finite_pose(rig_pose):
        raise ValueError('camera-time robot/calibration pose is invalid')
    if frame.get('schema') != 'conbine.bev.cleaning.observations.v1':
        raise ValueError('front observation schema mismatch')
    if 'front' not in frame.get('detection_cameras', []):
        raise ValueError('front ZED is not an active detection source')
    stamp = observation_stamp(frame)
    if not math.isfinite(stamp):
        raise ValueError('invalid camera timestamp')
    width, height = frame.get('camera_image_sizes', {}).get('front', image_size)
    width, height = int(width), int(height)
    if not 2 <= min(width, height) <= max(width, height) <= 4096:
        raise ValueError('invalid front image dimensions')
    rows = frame['ground_objects']
    if not isinstance(rows, list) or len(rows) > 100:
        raise ValueError('invalid ground object array')
    observations = []
    for obj in rows:
        # A fused object's chosen label/position may be from a side camera.
        # Deliberately select the original front observation and its own label.
        for member in obj.get('members', []):
            if member.get('camera') != 'front' or member.get('label') not in TRASH_LABELS:
                continue
            try:
                mx, my = float(member['x']), float(member['y'])
                score = float(member['confidence'])
                box = tuple(map(float, member['image_bbox']))
                anchor = tuple(map(float, member['image_anchor']))
                if len(box) != 4 or len(anchor) != 2 or not all(
                        math.isfinite(v) for v in (mx, my, score, *box, *anchor)):
                    continue
                x0, y0, x1, y1 = box
                if not (0 <= score <= 1 and 0 <= x0 < x1 <= width and
                        0 <= y0 < y1 <= height and x0 <= anchor[0] <= x1 and
                        y0 <= anchor[1] <= y1):
                    continue
                bx, by = world_point(rig_pose, (mx, my))
                wx, wy = world_point(capture_pose, (bx, by))
                observations.append(FrontObservation(bx, by, wx, wy,
                    member['label'], score, box, anchor, (width, height), stamp))
            except (KeyError, ValueError, TypeError):
                continue
    return tuple(observations)


class FrontVisualServo:
    """One lock at a time, refreshed from new ZED frames and measured robot pose.

    SEARCH decisions expose candidates. Call lock_nearest(candidates, pose, now)
    when patrol has handed over. Repeated cached frames never count as loss.
    After COMPLETE call mark_finished(now), then patrol/select the next target.
    After LOST call clear_target(now); that point receives a short retry delay.
    STALE cancels the current visual goal at the caller, without changing the
    ordinary navigation stack. tick() can evaluate a pass between camera frames.
    """
    def __init__(self, config=None, rig_pose=(0., 0., 0.), image_size=(1280, 720)):
        self.config = config or FrontServoConfig()
        cfg = self.config
        if (not all(math.isfinite(float(v)) for v in vars(cfg).values()) or
                cfg.lateral_limit_m <= 0 or cfg.brush_width_m <= 0 or
                cfg.frame_timeout_s <= 0 or cfg.association_radius_m <= 0 or
                cfg.blind_distance_m <= 0 or cfg.near_confirm_frames < 1 or
                cfg.loss_confirm_frames < 1 or not 0 < cfg.near_bottom_fraction < 1):
            raise ValueError('invalid front servo configuration')
        self.rig_pose, self.image_size = rig_pose, image_size
        self.reset()

    def reset(self):
        self.completed, self.cooldowns = [], []
        self.identity, self.source_key = None, None
        self.last_frame_stamp = None
        self.candidates = ()
        self.clear_target()

    def clear_target(self, now_s=None, completed=False):
        target = getattr(self, 'selected', None)
        if target is not None:
            if completed:
                self.completed.append(target.world)
            elif now_s is not None:
                self.cooldowns.append((target.world, float(now_s)+self.config.retry_cooldown_s))
        self.selected = None
        self.state, self.reason = 'SEARCH', '等待前视可回收垃圾'
        self.near_hits, self.missing_frames = 0, 0
        self.near_armed = False
        self.loss_stamp = None
        self.loss_pose = None
        self.blind_origin = None

    def mark_finished(self, now_s=None):
        if self.state != 'COMPLETE':
            raise ValueError('pickup pass has not completed')
        self.clear_target(now_s, completed=True)

    def eligible(self, observations, current_pose, now_s):
        self.cooldowns = [(p, end) for p, end in self.cooldowns if end > now_s]
        out = []
        for item in observations:
            x, y = local_point(current_pose, item.world)
            if x <= 0 or abs(y) > self.config.lateral_limit_m:
                continue
            if not -.2 <= now_s-item.observed <= self.config.frame_timeout_s:
                continue
            if any(math.dist(item.world, p) <= self.config.completed_radius_m for p in self.completed):
                continue
            if any(math.dist(item.world, p) <= self.config.association_radius_m for p, _ in self.cooldowns):
                continue
            out.append(item)
        return tuple(sorted(out, key=lambda item: math.dist(item.world, current_pose[:2])))

    def lock_nearest(self, observations, current_pose, now_s):
        if self.selected is not None:
            return self.selected  # New nearer targets never replace a lock.
        eligible = self.eligible(observations, current_pose, now_s)
        if not eligible:
            return None
        self.selected = eligible[0]
        self.near_hits = 1 if self._is_near(self.selected) else 0
        self.near_armed = self.near_hits >= self.config.near_confirm_frames
        self.state, self.reason = 'APPROACH', '前视锁定最近垃圾，按最新接地点接近'
        return self.selected

    def approach_goal(self, current_pose):
        target = self.selected
        if target is None:
            return None
        x, y = local_point(current_pose, target.world)
        cfg = self.config
        if self.near_armed and x <= cfg.brush_offset_m:
            # A delayed picture may still show a target already under the
            # front brush now. Do not turn toward or chase that old position.
            # The caller cancels the approach and waits for fresh loss evidence.
            return None
        # A circle centred at (0,R) carries the front brush (b,0) through the
        # target when x²+(y-R)² = R²+b². This gives a car-heading-compatible
        # endpoint; simply aiming a short diagonal goal along its bearing can
        # force an Ackermann planner to loop just to attain that terminal yaw.
        if abs(y) > 1e-5:
            radius = (x*x+y*y-cfg.brush_offset_m**2)/(2*y)
            heading = angle(math.atan2(y-radius, x)-
                            math.atan2(-radius, cfg.brush_offset_m))
            arc_length = radius*heading
            if abs(radius) > 1e-5 and arc_length > 0:
                if arc_length >= cfg.approach_horizon_m:
                    heading = cfg.approach_horizon_m/radius
                    extra = 0.
                else:
                    extra = min(cfg.approach_overrun_m, cfg.approach_horizon_m-arc_length)
                gx = radius*math.sin(heading)+extra*math.cos(heading)
                gy = radius*(1-math.cos(heading))+extra*math.sin(heading)
                wx, wy = world_point(current_pose, (gx, gy))
                return wx, wy, angle(current_pose[2]+heading)
        yaw = math.atan2(target.world_y-current_pose[1], target.world_x-current_pose[0])
        travel = max(.10, min(cfg.approach_horizon_m,
            math.hypot(x, y)-cfg.brush_offset_m+cfg.approach_overrun_m))
        return current_pose[0]+travel*math.cos(yaw), current_pose[1]+travel*math.sin(yaw), yaw

    def _decision(self, current_pose, new_frame=False, state=None, reason=None):
        state = state or self.state
        goal, forward, lateral, yaw = None, 0., 0., 0.
        if state == 'APPROACH':
            goal = self.approach_goal(current_pose)
        elif state in ('BLIND_ADVANCE', 'COMPLETE') and self.blind_origin is not None:
            forward, lateral = local_point(self.blind_origin, current_pose[:2])
            yaw = angle(current_pose[2]-self.blind_origin[2])
            distance = self.config.blind_distance_m+self.config.blind_goal_margin_m
            gx, gy = world_point(self.blind_origin, (distance, 0.))
            goal = gx, gy, self.blind_origin[2]
        return ServoDecision(state, reason or self.reason, self.selected, goal,
            self.candidates, new_frame, forward, lateral, yaw,
            self.near_armed, self.missing_frames)

    def _is_near(self, target):
        # x/y and the image anchor belong to the same acquisition instant.
        # A receipt-time pose could be >0.8 m ahead under inference latency.
        x, y = target.x, target.y
        return (0 < x <= self.config.near_max_x_m and
                abs(y) <= self.config.brush_width_m/2 and
                target.anchor[1]/(target.image_size[1]-1) >= self.config.near_bottom_fraction)

    def _invalidate_loss_evidence(self):
        self.near_hits, self.missing_frames = 0, 0
        self.near_armed = False
        self.loss_stamp, self.loss_pose = None, None
        if self.state == 'BLIND_ADVANCE':
            self.state, self.reason = 'LOST', '收尾期间图像中断，未记作完成'

    def observe(self, frame, capture_pose, current_pose, now_s):
        if not finite_pose(current_pose):
            raise ValueError('invalid current robot pose')
        try:
            stamp = observation_stamp(frame)
            if not -.2 <= now_s-stamp <= self.config.frame_timeout_s:
                raise ValueError('前视源图像已过期')
            source_id = frame.get('front_source_id', frame['source_id'])
            identity = (str(source_id['session']), int(source_id['sequence']))
            source_key = (identity[0], frame.get('config_sha256'))
            candidates = parse_front_observations(frame, capture_pose, self.rig_pose, self.image_size)
        except (KeyError, ValueError, TypeError) as exc:
            self._invalidate_loss_evidence()
            return self._decision(current_pose, state='STALE', reason=str(exc))
        if self.source_key is not None and source_key != self.source_key:
            self.identity, self.source_key = identity, source_key
            self.last_frame_stamp = stamp
            self.candidates = candidates
            if self.selected is not None:
                self.state, self.reason = 'LOST', '前视采集会话或标定已改变，本次目标结束'
            return self._decision(current_pose, True)
        self.source_key = source_key
        if self.identity == identity or self.last_frame_stamp == stamp:
            return self.tick(current_pose, now_s)
        if self.last_frame_stamp is not None and stamp < self.last_frame_stamp:
            return self._decision(current_pose, state='STALE', reason='前视时间戳回退')
        self.identity, self.last_frame_stamp, self.candidates = identity, stamp, candidates
        if self.selected is None or self.state in ('LOST', 'COMPLETE'):
            return self._decision(current_pose, True)
        if self.state == 'BLIND_ADVANCE':
            return self.tick(current_pose, now_s, new_frame=True)
        matches = sorted((o for o in candidates if
            math.dist(o.world, self.selected.world) <= self.config.association_radius_m),
            key=lambda o: math.dist(o.world, self.selected.world))
        if matches:
            self.selected = matches[0]
            x, y = local_point(current_pose, self.selected.world)
            if x <= 0 or abs(y) > self.config.lateral_limit_m:
                self.state, self.reason = 'LOST', '锁定垃圾已离开前方三米横向范围'
                return self._decision(current_pose, True)
            self.near_hits = self.near_hits+1 if self._is_near(self.selected) else 0
            self.near_armed = self.near_hits >= self.config.near_confirm_frames
            self.missing_frames, self.loss_stamp, self.loss_pose = 0, None, None
            self.state, self.reason = 'APPROACH', '持续用前视目标修正接近位置'
            if self.near_armed and x <= self.config.brush_offset_m:
                self.reason = '目标当前已进入前刷位置，等待新鲜图像确认近端离视野'
        else:
            self.missing_frames += 1
            if self.loss_stamp is None:
                self.loss_stamp, self.loss_pose = stamp, tuple(capture_pose)
            self.state, self.reason = 'LOSS_CONFIRM', '新鲜前视图中未匹配到锁定垃圾'
            # The target must have approached the bottom pickup corridor. A far
            # disappearance or disconnected camera is never a collection pass.
            if (self.near_armed and self.missing_frames >= self.config.loss_confirm_frames and
                    stamp-self.loss_stamp >= self.config.loss_confirm_s):
                self.blind_origin = self.loss_pose
                self.state, self.reason = 'BLIND_ADVANCE', '近端目标离开视野，沿消失时方向完成0.8米收尾'
            elif stamp-self.loss_stamp >= self.config.early_loss_timeout_s:
                self.state, self.reason = 'LOST', '目标在未进入近端回收位置前丢失，返回巡线'
        return self.tick(current_pose, now_s, new_frame=True)

    def tick(self, current_pose, now_s, new_frame=False):
        if (self.last_frame_stamp is None or
                not -.2 <= now_s-self.last_frame_stamp <= self.config.frame_timeout_s):
            self._invalidate_loss_evidence()
            return self._decision(current_pose, new_frame, 'STALE', '等待新鲜前视图像')
        if self.state == 'BLIND_ADVANCE':
            forward, lateral = local_point(self.blind_origin, current_pose[:2])
            yaw = abs(angle(current_pose[2]-self.blind_origin[2]))
            if (abs(lateral) > self.config.brush_width_m/2 or
                    yaw > self.config.blind_yaw_tolerance_rad or forward < -.05):
                self.state, self.reason = 'LOST', '收尾实际轨迹离开前向回收廊道，未记作完成'
            elif forward >= self.config.blind_distance_m:
                self.state, self.reason = 'COMPLETE', '实际前向收尾达到0.8米，待现场确认实物入箱'
        return self._decision(current_pose, new_frame)


@dataclass(frozen=True)
class RememberedTarget:
    identity: int
    world_x: float
    world_y: float
    label: str
    observed: float
    retry_after_stamp: float = float('-inf')

    @property
    def world(self):
        return self.world_x, self.world_y


class ObservedTargetMemory:
    """Keep this mission's real front observations while another target is swept.

    Missing images do not delete pending targets. A remembered point can only
    request an observation pose: it cannot create a detection or certify pickup.
    Mark each reacquisition attempt, and mark it again at failure with that
    failure's time. Only a newer real source image makes that point retryable.
    """
    def __init__(self, radius_m=.25, completed_radius_m=.25,
                 lateral_limit_m=3., minimum_range_m=.20):
        if not all(math.isfinite(v) and v > 0 for v in
                   (radius_m, completed_radius_m, lateral_limit_m, minimum_range_m)):
            raise ValueError('invalid observed target memory geometry')
        self.radius_m = radius_m
        self.completed_radius_m = completed_radius_m
        self.lateral_limit_m = lateral_limit_m
        self.minimum_range_m = minimum_range_m
        self.reset()

    def reset(self):
        self.targets = {}
        self.completed = []
        self.next_id = 1

    @staticmethod
    def _point(value):
        point = value.world if hasattr(value, 'world') else tuple(value)
        if len(point) != 2 or not all(math.isfinite(float(v)) for v in point):
            raise ValueError('invalid remembered world point')
        return tuple(map(float, point))

    def update(self, observations, current_pose=None, now_s=None):
        """Associate distinct real front detections; preserve their source stamps.

        current_pose is accepted for mission-call compatibility; all associations
        use world coordinates, so driving out of the field of view cannot shift
        an old point with the robot. This method never assigns receipt time to a
        cached detection. Empty frames retain pending observations.
        """
        if current_pose is not None and not finite_pose(current_pose):
            raise ValueError('invalid current robot pose')
        used = set()
        for item in observations:
            if item.label not in TRASH_LABELS:
                continue
            point = self._point(item)
            stamp = float(item.observed)
            if not math.isfinite(stamp) or (now_s is not None and stamp > now_s+.2):
                continue
            if any(math.dist(point, p) <= self.completed_radius_m for p in self.completed):
                continue
            matches = [t for t in self.targets.values() if t.identity not in used and
                       math.dist(t.world, point) <= self.radius_m]
            if matches:
                old = min(matches, key=lambda target: math.dist(target.world, point))
                identity, retry_after = old.identity, old.retry_after_stamp
                if stamp <= old.observed:
                    used.add(identity)
                    continue
            else:
                identity, retry_after = self.next_id, float('-inf')
                self.next_id += 1
            self.targets[identity] = RememberedTarget(identity, point[0], point[1],
                                                       item.label, stamp, retry_after)
            used.add(identity)
        return self.pending()

    def pending(self):
        return tuple(self.targets[key] for key in sorted(self.targets))

    @property
    def pending_count(self):
        return len(self.targets)

    def nearest_pending(self, pose, completed=()):
        """Nearest unattempted/newly-seen point inside the +/-3m lateral band.

        Unlike fresh visual acquisition, a remembered target behind the robot
        may receive an observation-pose manoeuvre. It still needs to appear in
        a new front image before the visual controller can take over.
        """
        if not finite_pose(pose):
            raise ValueError('invalid current robot pose')
        finished = self.completed + [self._point(p) for p in completed]
        eligible = []
        for item in self.targets.values():
            x, y = local_point(pose, item.world)
            if abs(y) > self.lateral_limit_m or math.hypot(x, y) <= self.minimum_range_m:
                continue
            if item.observed <= item.retry_after_stamp:
                continue
            if any(math.dist(item.world, p) <= self.completed_radius_m for p in finished):
                continue
            eligible.append(item)
        return min(eligible, key=lambda item: math.dist(item.world, pose[:2])) if eligible else None

    def mark_attempt(self, target, now_s):
        """Consume one attempt; call again with the actual failure time on failure."""
        identity = target.identity if hasattr(target, 'identity') else int(target)
        if identity not in self.targets:
            return False
        now_s = float(now_s)
        if not math.isfinite(now_s):
            raise ValueError('invalid attempt time')
        item = self.targets[identity]
        self.targets[identity] = RememberedTarget(item.identity, item.world_x, item.world_y,
            item.label, item.observed, max(item.retry_after_stamp, item.observed, now_s))
        return True

    def finish(self, point):
        """Remove a completed pickup point and suppress that location this mission."""
        point = self._point(point)
        removed = [identity for identity, target in self.targets.items()
                   if math.dist(target.world, point) <= self.completed_radius_m]
        for identity in removed:
            del self.targets[identity]
        if not any(math.dist(point, p) <= self.completed_radius_m for p in self.completed):
            self.completed.append(point)
        return len(removed)

    def reacquire_goal(self, target, current_pose, stand_off_m=3.5):
        """Observe target from 3.5m away, preferably oriented along nearby litter.

        Aim from this target toward its nearest pending neighbour at 1..4m.
        Otherwise approach along the current robot-to-target bearing. The
        returned goal is only a viewing pose and is not pickup evidence.
        """
        point = self._point(target)
        if not finite_pose(current_pose) or not math.isfinite(stand_off_m) or stand_off_m <= 0:
            raise ValueError('invalid reacquisition geometry')
        identity = target.identity if hasattr(target, 'identity') else None
        neighbours = [item for item in self.targets.values() if item.identity != identity and
                      1. <= math.dist(point, item.world) <= 4.]
        if neighbours:
            following = min(neighbours, key=lambda item: (math.dist(point, item.world), item.identity))
            yaw = math.atan2(following.world_y-point[1], following.world_x-point[0])
        elif math.dist(point, current_pose[:2]) > 1e-8:
            yaw = math.atan2(point[1]-current_pose[1], point[0]-current_pose[0])
        else:
            yaw = current_pose[2]
        return point[0]-stand_off_m*math.cos(yaw), point[1]-stand_off_m*math.sin(yaw), angle(yaw)
