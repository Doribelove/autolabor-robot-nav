"""Group pickup evidence. Pure functions, no actuator or ROS dependencies.

The dimensions describe the small-object ZED profile, not general debris classes.
Never interpret a missing depth, history or person message as evidence of clearance.
"""
from dataclasses import dataclass
import math
from statistics import median

from .gps_recovery import depth_point_in_world

MAX_WIDTH_M = .15
MAX_SHIFT_M = .20
MAX_LOSS_DEPTH_M = .80
# Normalized full-image edges (left, top, right, bottom). Only the experimental
# profile also reviews the five percentage points outside each lateral edge.
GROUP_VERIFICATION_ROI = (.25, .50, .75, .95)
SIDE_ROI = (GROUP_VERIFICATION_ROI[0] - .05, GROUP_VERIFICATION_ROI[1],
            GROUP_VERIFICATION_ROI[2] + .05, GROUP_VERIFICATION_ROI[3])
WAIT_ALERT_SEC = 2.
REVIEW_STATE = 'PICKUP_REVIEW'
SEARCH_STATE = 'GROUP_GPS_SEARCH'
SMALL_WIDTH_M = .08
SMALL_CONFIDENCE = .10


@dataclass(frozen=True)
class ApproachView:
    error_deg: float = None
    hold_reason: str = ''
    central_only: bool = False


def approach_view(x, y, yaw, goal_x, goal_y, speed, requested):
    """Heading relative to the final point, independent of the rolling subgoal."""
    if not all(v is not None and math.isfinite(v) for v in (x,y,yaw,goal_x,goal_y,speed,requested)):
        return ApproachView(None, '等待有效位置、航向和车速')
    dx, dy = goal_x-x, goal_y-y
    delta = math.atan2(dy, dx)-yaw
    angle = math.degrees(math.atan2(math.sin(delta),math.cos(delta)))
    if min(speed, requested) < -.03:
        return ApproachView(angle, '倒车调整中，保持 GPS 导航')
    if abs(angle) > 40.:
        # Inside one metre the bearing changes rapidly as the axle passes
        # the point. A stationary vehicle may use a real frontal observation.
        if math.hypot(dx,dy) < 1. and max(abs(speed),abs(requested)) <= .03:
            return ApproachView(angle, '', True)
        return ApproachView(angle, f'车头偏离本点 {abs(angle):.0f}°，GPS 调整中')
    return ApproachView(angle)


def central_box(d, projection):
    return (projection[0] > 0 and abs(d.x + .5*d.width - projection[2])
            <= projection[0] * math.tan(math.radians(20.)))


def estimated_width(d, fx):
    if d.depth_valid and math.isfinite(fx) and fx > 0 and math.isfinite(d.depth_m) and d.depth_m > 0:
        return d.width * d.depth_m / fx
    return None


def extra_small_candidate(d, fx, threshold):
    """Second choice for the ZED small-object profile, never for reinspection."""
    if not SMALL_CONFIDENCE <= d.confidence < threshold <= .12 or d.track_id <= 0:
        return False
    width = estimated_width(d, fx)
    return width is not None and 0 < width <= SMALL_WIDTH_M


def inside_large_box(d, large):
    x, y = d.x + d.width / 2, d.y + d.height / 2
    return any(b.x <= x <= b.x + b.width and b.y <= y <= b.y + b.height
               and abs(b.depth_m - d.depth_m) < .30 for b in large)


def displacement(target, stamp, frames, odometry, projection, translation, rotation):
    """Past 0.5 s only, using the most recent preceding wheel pose per source frame."""
    samples = []
    origin = None
    for frame in reversed(frames):
        if frame.stamp_sec > stamp or frame.error:
            continue
        if stamp - frame.stamp_sec > .5:
            break
        det = next((r for r in frame.observations if r.track_id == target.track_id and r.depth_valid), None)
        if not det:
            continue
        pose = next((p for p in reversed(odometry) if p.stamp_sec <= frame.stamp_sec), None)
        if pose is None or frame.stamp_sec - pose.stamp_sec > .25:
            continue
        key = (pose.frame_id, pose.child_frame_id)
        if origin is not None and key != origin:
            return None
        origin = key
        x, y, _ = depth_point_in_world(det, projection, translation, rotation)
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        samples.append((frame.stamp_sec, pose.x+c*x-s*y, pose.y+s*x+c*y))
    if len(samples) < 6 or samples[0][0]-samples[-1][0] < .15:
        return None

    def centre(block):
        return tuple(median(r[k] for r in block) for k in (1, 2))
    return math.dist(centre(samples[:3]), centre(samples[-3:]))


@dataclass(frozen=True)
class Assessment:
    width: float = None
    shift: float = None
    reason: str = ''


def screen(candidates, fx, shift_for):
    """Screen before preferred-ID selection. Never let a cover's inner hole win."""
    widths = {d: estimated_width(d, fx) for d in candidates}
    large = [d for d in candidates if (widths[d] or 0) > MAX_WIDTH_M]
    results = {}
    for d in candidates:
        w, shift, reason = widths[d], None, ''
        if w is None:
            reason = '缺少有效测深或相机内参'
        elif d in large:
            reason = f'估计宽度 {w*100:.1f} cm，疑似大面积地面标识'
        elif inside_large_box(d, large):
            reason = '小框嵌在同深度大框内，疑似井盖细节'
        else:
            shift = shift_for(d)
            if shift is not None and shift > MAX_SHIFT_M:
                reason = f'短时位移 {shift*100:.1f} cm，疑似移动物体'
        results[d] = Assessment(w, shift, reason)
    return results


def loss_warning(last_depth, depth_stamp, last_seen):
    if last_depth is None or depth_stamp is None or not 0 <= last_seen - depth_stamp <= .35:
        return '目标消失前缺少近期有效深度'
    if not 0 < last_depth <= MAX_LOSS_DEPTH_M:
        return f'目标消失时光轴深度 {last_depth:.2f} m，尚未确认进入近区'
    return ''


def predicted_travel(speed, blind):
    """Descriptive only. Do not use to shorten the commanded crossing."""
    if speed is None or not math.isfinite(speed) or speed < 0:
        return None
    return round(.6672 * speed if blind else .43007 * speed**2, 3)

