#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import re
import termios
import threading
import time

import rospy
import serial
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64, String
from tf.transformations import euler_from_quaternion, quaternion_from_euler


def parse_nmea_lat_lon(lat_value, lat_dir, lon_value, lon_dir):
    if lat_value == "" or lon_value == "":
        return None

    lat_raw = float(lat_value)
    lat = int(lat_raw / 100) + (lat_raw % 100) / 60.0
    if lat_dir == "S":
        lat = -lat

    lon_raw = float(lon_value)
    lon = int(lon_raw / 100) + (lon_raw % 100) / 60.0
    if lon_dir == "W":
        lon = -lon

    return lat, lon


def parse_gga_quality(sentence):
    """Read display-only GGA diagnostics from the original bytes, including no-fix rows."""
    unknown = {"fix_quality": None, "satellites": None, "differential_age_s": None}
    # Never accept checksum damage masked by the navigation reader's UTF-8 decoding.
    body, _, checksum = sentence.rstrip(b"\r\n").partition(b"*")
    if not re.fullmatch(rb"[0-9A-Fa-f]{2}", checksum) or not body.isascii():
        return unknown
    actual = 0
    for byte in body[1:]:
        actual ^= byte
    if actual != int(checksum, 16):
        return unknown

    fields = body.split(b",")
    if len(fields) != 15 or fields[0] not in (b"$GNGGA", b"$GPGGA"):
        return unknown
    quality, satellites, age = fields[6], fields[7], fields[13]
    if len(quality) != 1 or not quality.isdigit():
        return unknown
    if satellites and not re.fullmatch(rb"\d{1,3}", satellites):
        return unknown
    if fields[1] and not re.fullmatch(rb"\d{6}(?:\.\d+)?", fields[1]):
        return unknown
    for value in (fields[8], age):
        if value and not re.fullmatch(rb"\d+(?:\.\d+)?", value):
            return unknown
    for value in (fields[9], fields[11]):
        if value and not re.fullmatch(rb"[+-]?\d+(?:\.\d+)?", value):
            return unknown
    age_s = float(age) if age else None
    if age_s is not None and not math.isfinite(age_s):
        return unknown

    # A receiver may legitimately send empty position fields with quality zero.
    if quality != b"0":
        if fields[3] not in (b"N", b"S") or fields[5] not in (b"E", b"W"):
            return unknown
        for value, pattern, limit in (
            (fields[2], rb"\d{4}(?:\.\d+)?", 9000),
            (fields[4], rb"\d{5}(?:\.\d+)?", 18000),
        ):
            if not re.fullmatch(pattern, value):
                return unknown
            coord = float(value)
            if coord > limit or coord % 100 >= 60:
                return unknown
    return {
        "fix_quality": int(quality),
        "satellites": int(satellites) if satellites else None,
        "differential_age_s": age_s,
    }


def parse_gga(line):
    parts = line.split(",")
    if len(parts) < 10:
        return None
    if parts[2] == "" or parts[4] == "" or parts[6] == "0":
        return None

    lat_lon = parse_nmea_lat_lon(parts[2], parts[3], parts[4], parts[5])
    if lat_lon is None:
        return None

    lat, lon = lat_lon
    fix_quality = int(parts[6]) if parts[6].isdigit() else 0
    satellites = int(parts[7]) if parts[7].isdigit() else 0
    altitude = float(parts[9]) if parts[9] else 0.0
    return {
        "lat": lat,
        "lon": lon,
        "altitude": altitude,
        "fix_quality": fix_quality,
        "satellites": satellites,
        "course_deg": None,
        "speed_mps": None,
    }


def parse_rmc(line):
    parts = line.split(",")
    if len(parts) < 10:
        return None
    if parts[2] != "A":
        return None

    lat_lon = parse_nmea_lat_lon(parts[3], parts[4], parts[5], parts[6])
    if lat_lon is None:
        return None

    course_deg = None
    if parts[8] != "":
        course_deg = float(parts[8])
    speed_mps = None
    if parts[7] != "":
        speed_mps = float(parts[7]) * 0.514444

    lat, lon = lat_lon
    return {
        "lat": lat,
        "lon": lon,
        "altitude": None,
        "fix_quality": 1,
        "satellites": 0,
        "course_deg": course_deg,
        "speed_mps": speed_mps,
    }


def parse_nmea_fix(line):
    if line.startswith("$GNGGA") or line.startswith("$GPGGA"):
        return parse_gga(line)
    if line.startswith("$GNRMC") or line.startswith("$GPRMC"):
        return parse_rmc(line)
    return None


def parse_uniheadinga(line):
    if not line.startswith("#UNIHEADINGA"):
        return None
    if ";" not in line:
        return None

    _, payload = line.split(";", 1)
    payload = payload.split("*", 1)[0]
    parts = payload.split(",")
    if len(parts) < 5:
        return None

    try:
        sol_status = parts[0]
        position_type = parts[1]
        baseline_length = float(parts[2])
        heading_deg = float(parts[3])
        pitch_deg = float(parts[4])
        heading_std = float(parts[6]) if len(parts) > 6 and parts[6] != "" else None
        pitch_std = float(parts[7]) if len(parts) > 7 and parts[7] != "" else None
    except ValueError:
        return None

    return {
        "solution_status": sol_status,
        "position_type": position_type,
        "baseline_length_m": baseline_length,
        "heading_deg": heading_deg,
        "pitch_deg": pitch_deg,
        "heading_std_deg": heading_std,
        "pitch_std_deg": pitch_std,
    }


def gps_to_xy(lat, lon, origin_lat, origin_lon):
    radius = 6378137.0
    d_lat = math.radians(lat - origin_lat)
    d_lon = math.radians(lon - origin_lon)
    ref_lat = math.radians(origin_lat)
    x = radius * d_lon * math.cos(ref_lat)
    y = radius * d_lat
    return x, y


def yaw_from_course_deg(course_deg):
    # NMEA course is degrees clockwise from north. ROS yaw here is radians
    # counter-clockwise from the local x axis, where x is east and y is north.
    return math.radians(90.0 - course_deg)


def yaw_from_heading_deg(heading_deg):
    # UNIHEADINGA heading is degrees clockwise from north. Convert to the
    # same local ENU yaw convention used for NMEA course.
    return yaw_from_course_deg(heading_deg)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


STRICT_DUAL_ANTENNA_HEADING_SOURCES = frozenset(
    ("dual_antenna", "uniheading", "heading")
)
FALLBACK_HEADING_SOURCES = frozenset(("auto", "gps_course"))
SUPPORTED_HEADING_SOURCES = (
    STRICT_DUAL_ANTENNA_HEADING_SOURCES | FALLBACK_HEADING_SOURCES
)


def validate_heading_source(source):
    """Normalize and validate the configured navigation heading policy."""
    normalized = str(source).strip().lower()
    if normalized not in SUPPORTED_HEADING_SOURCES:
        raise ValueError(
            "heading_source must be one of {} (got {!r})".format(
                ", ".join(sorted(SUPPORTED_HEADING_SOURCES)),
                source,
            )
        )
    return normalized


def heading_solution_is_usable(heading, required_status, required_types):
    """Return whether a parsed dual-antenna solution passes quality checks."""
    if heading is None:
        return False
    if required_status and heading.get("solution_status") != required_status:
        return False
    if required_types and heading.get("position_type") not in required_types:
        return False
    heading_deg = heading.get("heading_deg")
    return heading_deg is not None and math.isfinite(heading_deg)


def evaluate_dual_antenna_heading(
    heading,
    now_sec,
    sample_sec,
    timeout,
    required_status,
    required_types,
):
    """Return ``(yaw, state)`` for a cached dual-antenna measurement."""
    if heading is None or sample_sec is None:
        return None, "missing"
    if not heading_solution_is_usable(heading, required_status, required_types):
        return None, "invalid"
    if not motion_sample_is_fresh(now_sec, sample_sec, timeout):
        return None, "stale"
    return yaw_from_heading_deg(heading["heading_deg"]), "ok"


def navigation_heading_is_ready(heading_source, dual_antenna_yaw):
    """Strict dual-antenna modes require a usable yaw before publishing."""
    if heading_source not in STRICT_DUAL_ANTENNA_HEADING_SOURCES:
        return True
    return dual_antenna_yaw is not None and math.isfinite(dual_antenna_yaw)


def motion_sample_is_fresh(now_sec, sample_sec, timeout):
    """Return whether a cached sensor sample is still safe to reuse."""
    if sample_sec is None:
        return False
    age = now_sec - sample_sec
    return age >= 0.0 and (timeout <= 0.0 or age <= timeout)


def validate_float_parameter(
    name,
    value,
    minimum=None,
    maximum=None,
    minimum_inclusive=True,
    maximum_inclusive=True,
):
    """Validate a numeric ROS parameter and return it as float."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("{} must be finite".format(name))
    if minimum is not None:
        below_minimum = value < minimum if minimum_inclusive else value <= minimum
        if below_minimum:
            operator = ">=" if minimum_inclusive else ">"
            raise ValueError("{} must be {} {}".format(name, operator, minimum))
    if maximum is not None:
        above_maximum = value > maximum if maximum_inclusive else value >= maximum
        if above_maximum:
            operator = "<=" if maximum_inclusive else "<"
            raise ValueError("{} must be {} {}".format(name, operator, maximum))
    return value


def validate_bool_parameter(name, value):
    """Validate a ROS boolean parameter without treating ``"false"`` as true."""
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized == "true":
            return True
        if normalized == "false":
            return False
    raise ValueError("{} must be true or false".format(name))


def validate_int_parameter(name, value, minimum=None):
    """Validate an integer ROS parameter and return it as ``int``."""
    if isinstance(value, bool):
        raise ValueError("{} must be an integer".format(name))
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        raise ValueError("{} must be an integer".format(name))
    if not math.isfinite(numeric) or not numeric.is_integer():
        raise ValueError("{} must be an integer".format(name))
    integer = int(numeric)
    if minimum is not None and integer < minimum:
        raise ValueError("{} must be >= {}".format(name, minimum))
    return integer


class HeadingJumpGuard:
    """Hold a trusted yaw while dual-antenna heading is physically inconsistent.

    The expected yaw is propagated with fresh chassis angular velocity.  This
    lets normal Ackermann turns pass while rejecting a GNSS-only discontinuity.
    During a rejection the guard keeps producing yaw; it never requests a stop.
    """

    def __init__(
        self,
        enabled,
        jump_threshold_rad,
        recovery_tolerance_rad,
        recovery_samples,
        max_prediction_dt,
    ):
        self.enabled = bool(enabled)
        self.jump_threshold_rad = float(jump_threshold_rad)
        self.recovery_tolerance_rad = float(recovery_tolerance_rad)
        self.recovery_samples = int(recovery_samples)
        self.max_prediction_dt = float(max_prediction_dt)
        self.trusted_yaw = None
        self.last_sample_sec = None
        self.holding = False
        self.recovery_count = 0

    def update(self, raw_yaw, sample_sec, wheel_yaw_rate=None):
        """Return ``(navigation_yaw, state, innovation_rad)`` for one sample."""
        raw_yaw = normalize_angle(raw_yaw)
        if self.trusted_yaw is None or self.last_sample_sec is None:
            self.trusted_yaw = raw_yaw
            self.last_sample_sec = sample_sec
            return raw_yaw, "initialized", 0.0

        dt = sample_sec - self.last_sample_sec
        self.last_sample_sec = sample_sec

        if not self.enabled:
            self.trusted_yaw = raw_yaw
            self.holding = False
            self.recovery_count = 0
            return raw_yaw, "disabled", 0.0

        prediction_is_valid = (
            wheel_yaw_rate is not None
            and math.isfinite(wheel_yaw_rate)
            and math.isfinite(dt)
            and dt > 0.0
            and dt <= self.max_prediction_dt
        )

        # A new rejection is only declared when chassis angular velocity can
        # independently confirm that the GNSS change is physically impossible.
        # If wheel feedback is momentarily unavailable, live GNSS remains in use
        # unless a rejection was already active.
        if not prediction_is_valid and not self.holding:
            self.trusted_yaw = raw_yaw
            self.recovery_count = 0
            return raw_yaw, "unmonitored", 0.0

        predicted_yaw = self.trusted_yaw
        if prediction_is_valid:
            predicted_yaw = normalize_angle(
                predicted_yaw + wheel_yaw_rate * dt
            )
        innovation = abs(normalize_angle(raw_yaw - predicted_yaw))

        if self.holding:
            if innovation <= self.recovery_tolerance_rad:
                self.recovery_count += 1
            else:
                self.recovery_count = 0

            if self.recovery_count >= self.recovery_samples:
                self.trusted_yaw = raw_yaw
                self.holding = False
                self.recovery_count = 0
                return raw_yaw, "recovered", innovation

            self.trusted_yaw = predicted_yaw
            return predicted_yaw, "holding", innovation

        if innovation > self.jump_threshold_rad:
            self.trusted_yaw = predicted_yaw
            self.holding = True
            self.recovery_count = 0
            return predicted_yaw, "rejected", innovation

        self.trusted_yaw = raw_yaw
        self.recovery_count = 0
        return raw_yaw, "accepted", innovation


def signed_speed_from_course(
    speed_mps,
    course_yaw,
    vehicle_yaw,
    stationary_speed_threshold=0.05,
    direction_cos_threshold=0.5,
):
    """Convert unsigned GNSS ground speed into body-frame longitudinal speed.

    NMEA RMC speed-over-ground has no forward/reverse sign. The sign is
    recovered by comparing course-over-ground with independently measured
    vehicle heading. Ambiguous near-sideways courses are rejected.
    """
    if speed_mps is None or course_yaw is None or vehicle_yaw is None:
        return None
    if not all(math.isfinite(value) for value in (speed_mps, course_yaw, vehicle_yaw)):
        return None

    speed = abs(speed_mps)
    if speed <= max(0.0, stationary_speed_threshold):
        return 0.0

    direction_cos = math.cos(normalize_angle(course_yaw - vehicle_yaw))
    threshold = max(0.0, min(1.0, direction_cos_threshold))
    if direction_cos >= threshold:
        return speed
    if direction_cos <= -threshold:
        return -speed
    return None


def heading_rate_from_samples(previous_yaw, current_yaw, dt, max_abs_rate=0.0):
    """Calculate a wrap-safe yaw rate, rejecting invalid heading jumps."""
    if previous_yaw is None or current_yaw is None or dt <= 0.0:
        return None
    if not all(math.isfinite(value) for value in (previous_yaw, current_yaw, dt)):
        return None

    angular_velocity = normalize_angle(current_yaw - previous_yaw) / dt
    if max_abs_rate > 0.0 and abs(angular_velocity) > max_abs_rate:
        return None
    return angular_velocity


def longitudinal_speed_from_positions(
    previous_x,
    previous_y,
    current_x,
    current_y,
    vehicle_yaw,
    dt,
    min_dt=0.05,
    max_abs_speed=0.0,
):
    """Estimate signed body-forward speed from GNSS positions."""
    values = (previous_x, previous_y, current_x, current_y, vehicle_yaw, dt)
    if any(value is None or not math.isfinite(value) for value in values):
        return None
    if dt < max(0.0, min_dt):
        return None

    dx = current_x - previous_x
    dy = current_y - previous_y
    speed = (dx * math.cos(vehicle_yaw) + dy * math.sin(vehicle_yaw)) / dt
    if max_abs_speed > 0.0 and abs(speed) > max_abs_speed:
        return None
    return speed


def position_filter_motion_speed(wheel_twist, rmc_speed_mps):
    """Prefer measured wheel speed when deciding whether GPS is stationary."""
    if wheel_twist is not None:
        wheel_speed = wheel_twist[0]
        if math.isfinite(wheel_speed):
            return abs(wheel_speed)
    if rmc_speed_mps is not None and math.isfinite(rmc_speed_mps):
        return abs(rmc_speed_mps)
    return None


def yaw_from_quaternion(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


class HeadingContinuation:
    """Integrate measured chassis yaw between fixed GNSS heading anchors.

    The anchor age is never refreshed by wheel data. A missing wheel interval
    invalidates continuation until another accepted GNSS heading arrives.
    Queries are read-only, so repeated pose/TF calculations cannot integrate
    the same motion twice.
    """

    def __init__(self, timeout=3.0, wheel_timeout=0.5):
        self.timeout = timeout
        self.wheel_timeout = wheel_timeout
        self.lock = threading.Lock()
        self.anchor_stamp = None
        self.yaw = None
        self.yaw_stamp = None
        self.wheel_stamp = None
        self.wheel_rate = None
        self.continuous = False

    def observe_wheel(self, stamp, rate):
        with self.lock:
            if not math.isfinite(stamp) or not math.isfinite(rate):
                self.continuous = False
                self.wheel_stamp = None
                self.wheel_rate = None
                return
            if self.wheel_stamp is not None and stamp <= self.wheel_stamp:
                if stamp < self.wheel_stamp:
                    self.continuous = False
                    self.wheel_stamp = stamp
                    self.wheel_rate = rate
                return
            if self.continuous:
                dt = stamp - self.yaw_stamp
                if (dt < 0.0 or stamp - self.wheel_stamp > self.wheel_timeout):
                    self.continuous = False
                else:
                    self.yaw = math.atan2(
                        math.sin(self.yaw + 0.5 * (self.wheel_rate + rate) * dt),
                        math.cos(self.yaw + 0.5 * (self.wheel_rate + rate) * dt),
                    )
                    self.yaw_stamp = stamp
            self.wheel_stamp = stamp
            self.wheel_rate = rate

    def observe_heading(self, stamp, yaw):
        with self.lock:
            self.anchor_stamp = stamp
            self.yaw = yaw
            self.yaw_stamp = stamp
            self.continuous = (
                math.isfinite(yaw)
                and self.wheel_stamp is not None
                and 0.0 <= stamp - self.wheel_stamp <= self.wheel_timeout
            )

    def predict(self, stamp):
        with self.lock:
            if (not self.continuous or self.timeout <= 0.0
                    or not 0.0 <= stamp - self.anchor_stamp <= self.timeout
                    or not 0.0 <= stamp - self.wheel_stamp <= self.wheel_timeout
                    or stamp < self.yaw_stamp):
                return None
            yaw = self.yaw + self.wheel_rate * (stamp - self.yaw_stamp)
            return math.atan2(math.sin(yaw), math.cos(yaw))


class GpsLocalizationNode:
    def __init__(self):
        self.port = rospy.get_param("~port", "/dev/ttyUSB1")
        self.baud_rate = int(rospy.get_param("~baud_rate", 115200))
        self.map_frame = rospy.get_param("~map_frame", "camera_init")
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.pose_topic = rospy.get_param("~pose_topic", "/gps/pose")
        self.odom_topic = rospy.get_param("~odom_topic", "/gps/odom")
        self.fix_topic = rospy.get_param("~fix_topic", "/gps/fix")
        self.heading_topic = rospy.get_param("~heading_topic", "/gps/heading")
        self.gps_frame = rospy.get_param("~gps_frame", "gps")
        self.origin_lat = rospy.get_param("~origin_lat", None)
        self.origin_lon = rospy.get_param("~origin_lon", None)
        if self.origin_lat == "":
            self.origin_lat = None
        if self.origin_lon == "":
            self.origin_lon = None
        if self.origin_lat is not None:
            self.origin_lat = float(self.origin_lat)
        if self.origin_lon is not None:
            self.origin_lon = float(self.origin_lon)
        if self.origin_lat is not None and self.origin_lon is not None:
            rospy.set_param("/gps/origin_lat", self.origin_lat)
            rospy.set_param("/gps/origin_lon", self.origin_lon)
        self.publish_rate = float(rospy.get_param("~publish_rate", 10.0))
        self.serial_timeout = float(rospy.get_param("~serial_timeout", 0.2))
        self.broadcast_tf = bool(rospy.get_param("~broadcast_tf", True))
        self.heading_source = validate_heading_source(
            rospy.get_param("~heading_source", "dual_antenna")
        )
        self.heading_timeout = validate_float_parameter(
            "~heading_timeout",
            rospy.get_param("~heading_timeout", 1.0),
            minimum=0.0,
            minimum_inclusive=False,
        )
        self.heading_required_solution_status = rospy.get_param(
            "~heading_required_solution_status",
            "SOL_COMPUTED",
        )
        self.heading_required_position_types = self.parse_csv_param(
            rospy.get_param("~heading_required_position_types", "NARROW_INT")
        )
        self.min_course_distance = float(rospy.get_param("~min_course_distance", 0.5))
        self.initial_yaw = float(rospy.get_param("~initial_yaw", 0.0))
        self.position_filter_alpha = float(rospy.get_param("~position_filter_alpha", 0.25))
        self.stationary_filter_alpha = float(rospy.get_param("~stationary_filter_alpha", 0.05))
        self.stationary_speed_threshold = float(rospy.get_param("~stationary_speed_threshold", 0.05))
        self.stationary_hold_radius = float(rospy.get_param("~stationary_hold_radius", 0.8))
        self.max_fix_jump = float(rospy.get_param("~max_fix_jump", 5.0))
        self.heading_min_speed = float(rospy.get_param("~heading_min_speed", 0.15))
        self.use_wheel_odom = bool(rospy.get_param("~use_wheel_odom", False))
        self.use_wheel_twist = bool(rospy.get_param("~use_wheel_twist", True))
        self.wheel_odom_topic = rospy.get_param("~wheel_odom_topic", "/odom")
        self.wheel_twist_timeout = validate_float_parameter(
            "~wheel_twist_timeout",
            rospy.get_param("~wheel_twist_timeout", 0.5),
            minimum=0.0,
        )
        self.heading_continuation_timeout = validate_float_parameter(
            "~heading_continuation_timeout",
            rospy.get_param("~heading_continuation_timeout", 3.0),
            minimum=0.0,
        )
        self.rmc_speed_timeout = validate_float_parameter(
            "~rmc_speed_timeout",
            rospy.get_param("~rmc_speed_timeout", 1.0),
            minimum=0.0,
        )
        self.rmc_direction_cos_threshold = validate_float_parameter(
            "~rmc_direction_cos_threshold",
            rospy.get_param("~rmc_direction_cos_threshold", 0.5),
            minimum=0.0,
            maximum=1.0,
        )
        self.position_speed_min_dt = validate_float_parameter(
            "~position_speed_min_dt",
            rospy.get_param("~position_speed_min_dt", 0.05),
            minimum=0.0,
            minimum_inclusive=False,
        )
        self.position_speed_max_abs = validate_float_parameter(
            "~position_speed_max_abs",
            rospy.get_param("~position_speed_max_abs", 3.5),
            minimum=0.0,
            minimum_inclusive=False,
        )
        self.heading_rate_filter_alpha = validate_float_parameter(
            "~heading_rate_filter_alpha",
            rospy.get_param("~heading_rate_filter_alpha", 0.35),
            minimum=0.0,
            maximum=1.0,
        )
        self.heading_rate_min_dt = validate_float_parameter(
            "~heading_rate_min_dt",
            rospy.get_param("~heading_rate_min_dt", 0.02),
            minimum=0.0,
            minimum_inclusive=False,
        )
        self.heading_rate_max_dt = validate_float_parameter(
            "~heading_rate_max_dt",
            rospy.get_param("~heading_rate_max_dt", 1.0),
            minimum=self.heading_rate_min_dt,
        )
        self.heading_rate_timeout = validate_float_parameter(
            "~heading_rate_timeout",
            rospy.get_param("~heading_rate_timeout", 0.5),
            minimum=0.0,
        )
        self.heading_rate_max_abs = validate_float_parameter(
            "~heading_rate_max_abs",
            rospy.get_param("~heading_rate_max_abs", 3.0),
            minimum=0.0,
            minimum_inclusive=False,
        )
        self.heading_jump_guard_enabled = validate_bool_parameter(
            "~heading_jump_guard_enabled",
            rospy.get_param("~heading_jump_guard_enabled", False),
        )
        self.heading_jump_threshold_deg = validate_float_parameter(
            "~heading_jump_threshold_deg",
            rospy.get_param("~heading_jump_threshold_deg", 1.5),
            minimum=0.0,
            minimum_inclusive=False,
        )
        self.heading_recovery_tolerance_deg = validate_float_parameter(
            "~heading_recovery_tolerance_deg",
            rospy.get_param("~heading_recovery_tolerance_deg", 0.8),
            minimum=0.0,
            minimum_inclusive=False,
        )
        if self.heading_recovery_tolerance_deg > self.heading_jump_threshold_deg:
            raise ValueError(
                "~heading_recovery_tolerance_deg must be <= "
                "~heading_jump_threshold_deg"
            )
        self.heading_recovery_samples = validate_int_parameter(
            "~heading_recovery_samples",
            rospy.get_param("~heading_recovery_samples", 3),
            minimum=1,
        )
        self.gps_antenna_offset_x = float(rospy.get_param("~gps_antenna_offset_x", -0.3))
        self.gps_antenna_offset_y = float(rospy.get_param("~gps_antenna_offset_y", -0.05))
        self.gps_correction_alpha = float(rospy.get_param("~gps_correction_alpha", 0.0))
        self.gps_correction_max_step = float(rospy.get_param("~gps_correction_max_step", 0.05))
        self.gps_correction_reset_distance = float(rospy.get_param("~gps_correction_reset_distance", 20.0))

        self.pose_pub = rospy.Publisher(self.pose_topic, PoseStamped, queue_size=10)
        self.odom_pub = rospy.Publisher(self.odom_topic, Odometry, queue_size=10)
        self.fix_pub = rospy.Publisher(self.fix_topic, NavSatFix, queue_size=10)
        self.gga_quality_pub = rospy.Publisher("/gps/gga_quality", String, queue_size=1, latch=False)
        self.heading_pub = rospy.Publisher(self.heading_topic, Float64, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        self.ser = None
        self._reset_stream_state()
        self.latest_wheel_odom = None
        self.latest_wheel_odom_stamp = None
        self.wheel_odom_sub = None
        if self.use_wheel_odom or self.use_wheel_twist:
            self.wheel_odom_sub = rospy.Subscriber(
                self.wheel_odom_topic, Odometry, self.wheel_odom_cb, queue_size=10
            )

        rospy.loginfo(
            "GPS antenna offset in %s frame: x=%.3f m, y=%.3f m",
            self.base_frame,
            self.gps_antenna_offset_x,
            self.gps_antenna_offset_y,
        )
        if self.use_wheel_odom:
            rospy.loginfo(
                "GPS localization using wheel odom %s for continuous local pose; gps_correction_alpha=%.3f",
                self.wheel_odom_topic,
                self.gps_correction_alpha,
            )
        elif self.use_wheel_twist:
            rospy.loginfo(
                "GPS pose remains GNSS-based; using fresh chassis twist from %s",
                self.wheel_odom_topic,
            )
        if self.heading_jump_guard_enabled:
            rospy.logwarn(
                "GPS cruise heading jump guard enabled: reject mismatch > %.2f deg; "
                "resume live heading after %d samples within %.2f deg. "
                "Rejected samples keep publishing pose/odom/TF and do not request a stop.",
                self.heading_jump_threshold_deg,
                self.heading_recovery_samples,
                self.heading_recovery_tolerance_deg,
            )

    def _reset_stream_state(self):
        # Keep the map origin and the independent wheel subscription. A new
        # serial stream cannot inherit a heading anchor or a motion baseline.
        self.heading_continuation = HeadingContinuation(
            self.heading_continuation_timeout,
            # Continuation always needs bounded wheel measurement intervals,
            # even if a legacy configuration disabled twist expiry with zero.
            self.wheel_twist_timeout or 0.5,
        )
        self.heading_jump_guard = HeadingJumpGuard(
            enabled=self.heading_jump_guard_enabled,
            jump_threshold_rad=math.radians(self.heading_jump_threshold_deg),
            recovery_tolerance_rad=math.radians(
                self.heading_recovery_tolerance_deg
            ),
            recovery_samples=self.heading_recovery_samples,
            max_prediction_dt=self.heading_rate_max_dt,
        )
        self.last_x = None
        self.last_y = None
        self.last_stamp = None
        self.last_altitude = 0.0
        self.last_yaw = self.initial_yaw
        self.last_linear_speed = 0.0
        self.last_gps_speed = None
        self.last_gps_course_deg = None
        self.last_rmc_stamp = None
        self.latest_heading = None
        self.latest_heading_stamp = None
        self.latest_navigation_heading_yaw = None
        self.previous_heading_yaw = None
        self.previous_heading_stamp = None
        self.filtered_heading_rate = None
        self.filtered_heading_rate_stamp = None
        self.filtered_x = None
        self.filtered_y = None
        self.position_recovery = None
        self.last_wheel_x = None
        self.last_wheel_y = None
        self.last_wheel_yaw = None
        self.local_x = None
        self.local_y = None
        self.local_yaw = self.initial_yaw

    @staticmethod
    def parse_csv_param(value):
        if value in (None, ""):
            return set()
        return {item.strip() for item in str(value).split(",") if item.strip()}

    def wheel_odom_cb(self, msg):
        self.latest_wheel_odom = msg
        # Use the chassis measurement timestamp for freshness. A timer-driven
        # publisher can otherwise make old velocity data look perpetually new.
        if msg.header.stamp.to_sec() > 0.0:
            self.latest_wheel_odom_stamp = msg.header.stamp
        else:
            self.latest_wheel_odom_stamp = rospy.Time.now()
        self.heading_continuation.observe_wheel(
            self.latest_wheel_odom_stamp.to_sec(), msg.twist.twist.angular.z
        )

    def heading_is_usable(self, heading):
        return heading_solution_is_usable(
            heading,
            self.heading_required_solution_status,
            self.heading_required_position_types,
        )

    def handle_heading(self, heading, stamp):
        if not self.heading_is_usable(heading):
            heading_std = heading.get("heading_std_deg")
            heading_std_text = (
                "unknown" if heading_std is None else "{:.3f} deg".format(heading_std)
            )
            rospy.logwarn_throttle(
                2.0,
                "Ignoring UNIHEADINGA: solution_status=%s position_type=%s "
                "heading=%.3f deg baseline=%.3f m heading_std=%s",
                heading["solution_status"],
                heading["position_type"],
                heading["heading_deg"],
                heading["baseline_length_m"],
                heading_std_text,
            )
            return

        raw_heading_yaw = yaw_from_heading_deg(heading["heading_deg"])
        wheel_twist = (
            self.latest_wheel_twist(stamp)
            if self.heading_jump_guard_enabled
            else None
        )
        wheel_yaw_rate = wheel_twist[1] if wheel_twist is not None else None
        heading_yaw, guard_state, innovation = self.heading_jump_guard.update(
            raw_heading_yaw,
            stamp.to_sec(),
            wheel_yaw_rate,
        )
        self.latest_navigation_heading_yaw = heading_yaw
        self.heading_continuation.observe_heading(stamp.to_sec(), heading_yaw)

        if guard_state == "rejected":
            rospy.logwarn(
                "GPS cruise heading jump rejected: mismatch=%.2f deg, "
                "raw heading=%.3f deg, chassis yaw rate=%.3f deg/s; "
                "holding the predicted trusted heading without stopping",
                math.degrees(innovation),
                heading["heading_deg"],
                math.degrees(wheel_yaw_rate),
            )
        elif guard_state == "holding":
            rospy.logwarn_throttle(
                1.0,
                "GPS cruise heading guard is holding trusted yaw: "
                "current mismatch=%.2f deg, recovery=%d/%d; navigation continues",
                math.degrees(innovation),
                self.heading_jump_guard.recovery_count,
                self.heading_recovery_samples,
            )
        elif guard_state == "recovered":
            rospy.loginfo(
                "GPS cruise heading recovered after %d stable samples; "
                "resuming live dual-antenna yaw",
                self.heading_recovery_samples,
            )
        elif guard_state == "unmonitored" and self.heading_jump_guard_enabled:
            rospy.logwarn_throttle(
                2.0,
                "GPS cruise heading guard lacks fresh chassis angular velocity; "
                "temporarily accepting live dual-antenna yaw",
            )

        if self.previous_heading_yaw is not None and self.previous_heading_stamp is not None:
            dt = (stamp - self.previous_heading_stamp).to_sec()
            if self.heading_rate_min_dt <= dt <= self.heading_rate_max_dt:
                raw_rate = heading_rate_from_samples(
                    self.previous_heading_yaw,
                    heading_yaw,
                    dt,
                    self.heading_rate_max_abs,
                )
                if raw_rate is not None:
                    alpha = max(0.0, min(1.0, self.heading_rate_filter_alpha))
                    if self.filtered_heading_rate is None:
                        self.filtered_heading_rate = raw_rate
                    else:
                        self.filtered_heading_rate += alpha * (
                            raw_rate - self.filtered_heading_rate
                        )
                    self.filtered_heading_rate_stamp = stamp
                else:
                    rospy.logwarn_throttle(
                        2.0,
                        "Ignoring implausible dual-antenna heading rate",
                    )

        self.previous_heading_yaw = heading_yaw
        self.previous_heading_stamp = stamp
        self.latest_heading = heading
        self.latest_heading_stamp = stamp
        self.heading_pub.publish(Float64(data=heading["heading_deg"]))
        rospy.loginfo_throttle(
            2.0,
            "Dual-antenna heading %.3f deg, pitch %.3f deg, baseline %.3f m, type=%s",
            heading["heading_deg"],
            heading["pitch_deg"],
            heading["baseline_length_m"],
            heading["position_type"],
        )

    def latest_heading_yaw(self, stamp):
        sample_sec = (
            self.latest_heading_stamp.to_sec()
            if self.latest_heading_stamp is not None
            else None
        )
        yaw, state = evaluate_dual_antenna_heading(
            self.latest_heading,
            stamp.to_sec(),
            sample_sec,
            self.heading_timeout,
            self.heading_required_solution_status,
            self.heading_required_position_types,
        )
        if state in ("ok", "stale"):
            continued_yaw = self.heading_continuation.predict(stamp.to_sec())
            if continued_yaw is not None:
                # If wheel feedback disappears before the fixed sample's
                # original expiry, hold the most recent navigation yaw rather
                # than jumping backwards to that sample's older orientation.
                self.latest_navigation_heading_yaw = continued_yaw
                if state == "stale":
                    rospy.logwarn_throttle(
                        1.0,
                        "Dual-antenna heading continuation using measured chassis yaw: "
                        "fixed heading age=%.3f sec, limit=%.1f sec",
                        stamp.to_sec() - sample_sec,
                        self.heading_continuation_timeout,
                    )
                return continued_yaw
        if self.heading_source in STRICT_DUAL_ANTENNA_HEADING_SOURCES:
            if state == "missing":
                rospy.logwarn_throttle(2.0, "Waiting for a valid dual-antenna heading")
            elif state == "invalid":
                rospy.logwarn_throttle(2.0, "Cached dual-antenna heading is invalid")
            elif state == "stale":
                age = stamp.to_sec() - sample_sec
                rospy.logwarn_throttle(
                    2.0,
                    "Dual-antenna heading is stale: age=%.3f sec",
                    age,
                )
        if state == "ok" and self.latest_navigation_heading_yaw is not None:
            return self.latest_navigation_heading_yaw
        return yaw

    def latest_heading_rate(self, stamp):
        if self.filtered_heading_rate is None or self.filtered_heading_rate_stamp is None:
            return 0.0
        age = (stamp - self.filtered_heading_rate_stamp).to_sec()
        if age < 0.0 or (self.heading_rate_timeout > 0.0 and age > self.heading_rate_timeout):
            return 0.0
        return self.filtered_heading_rate

    def latest_wheel_twist(self, stamp):
        # Wheel pose integration remains separately controlled by
        # use_wheel_odom; this path reads only the measured twist.
        if not (self.use_wheel_twist or self.use_wheel_odom):
            return None
        if self.latest_wheel_odom is None or self.latest_wheel_odom_stamp is None:
            return None
        if not motion_sample_is_fresh(
            stamp.to_sec(),
            self.latest_wheel_odom_stamp.to_sec(),
            self.wheel_twist_timeout,
        ):
            rospy.logwarn_throttle(2.0, "Wheel odom twist is stale; using GNSS fallback")
            return None

        twist = self.latest_wheel_odom.twist.twist
        if not math.isfinite(twist.linear.x) or not math.isfinite(twist.angular.z):
            rospy.logwarn_throttle(2.0, "Wheel odom contains a non-finite twist")
            return None
        return twist.linear.x, twist.angular.z

    def latest_rmc_motion(self, stamp):
        if self.last_rmc_stamp is None:
            return None, None
        if not motion_sample_is_fresh(
            stamp.to_sec(),
            self.last_rmc_stamp.to_sec(),
            self.rmc_speed_timeout,
        ):
            rospy.logwarn_throttle(2.0, "RMC speed is stale; discarding cached motion")
            return None, None
        return self.last_gps_speed, self.last_gps_course_deg

    def antenna_to_base_position(self, antenna_x, antenna_y, yaw):
        # The GNSS fix is the main antenna position. Navigation needs the
        # base_link center, so subtract the antenna offset rotated into map.
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        offset_map_x = (
            cos_yaw * self.gps_antenna_offset_x
            - sin_yaw * self.gps_antenna_offset_y
        )
        offset_map_y = (
            sin_yaw * self.gps_antenna_offset_x
            + cos_yaw * self.gps_antenna_offset_y
        )
        return antenna_x - offset_map_x, antenna_y - offset_map_y

    def update_local_pose_from_wheel_odom(self, gps_x, gps_y, gps_yaw, gps_speed):
        if not self.use_wheel_odom:
            return None
        if self.latest_wheel_odom is None:
            rospy.logwarn_throttle(2.0, "Waiting for wheel odom on %s", self.wheel_odom_topic)
            return None

        pose = self.latest_wheel_odom.pose.pose
        wheel_x = pose.position.x
        wheel_y = pose.position.y
        wheel_yaw = yaw_from_quaternion(pose.orientation)

        if self.local_x is None or self.local_y is None:
            self.local_x = gps_x
            self.local_y = gps_y
            self.local_yaw = gps_yaw
            self.last_wheel_x = wheel_x
            self.last_wheel_y = wheel_y
            self.last_wheel_yaw = wheel_yaw
            return self.local_x, self.local_y, self.local_yaw

        dx = wheel_x - self.last_wheel_x
        dy = wheel_y - self.last_wheel_y
        dyaw = normalize_angle(wheel_yaw - self.last_wheel_yaw)
        self.last_wheel_x = wheel_x
        self.last_wheel_y = wheel_y
        self.last_wheel_yaw = wheel_yaw

        self.local_x += dx
        self.local_y += dy
        self.local_yaw = normalize_angle(self.local_yaw + dyaw)

        correction_x = gps_x - self.local_x
        correction_y = gps_y - self.local_y
        correction_distance = math.hypot(correction_x, correction_y)
        if (
            self.gps_correction_reset_distance > 0.0
            and correction_distance > self.gps_correction_reset_distance
        ):
            rospy.logwarn(
                "Wheel/GPS pose diverged by %.3f m; resetting local pose to GPS",
                correction_distance,
            )
            self.local_x = gps_x
            self.local_y = gps_y
        elif self.gps_correction_alpha > 0.0 and correction_distance > self.stationary_hold_radius:
            step_x = self.gps_correction_alpha * correction_x
            step_y = self.gps_correction_alpha * correction_y
            step = math.hypot(step_x, step_y)
            if self.gps_correction_max_step > 0.0 and step > self.gps_correction_max_step:
                scale = self.gps_correction_max_step / step
                step_x *= scale
                step_y *= scale
            self.local_x += step_x
            self.local_y += step_y

        return self.local_x, self.local_y, self.local_yaw

    def filter_position(self, raw_x, raw_y, speed_mps, sample_sec=None):
        if self.filtered_x is None or self.filtered_y is None:
            self.filtered_x = raw_x
            self.filtered_y = raw_y
            self.position_recovery = None
            return self.filtered_x, self.filtered_y

        dx = raw_x - self.filtered_x
        dy = raw_y - self.filtered_y
        distance = math.hypot(dx, dy)

        if self.max_fix_jump > 0.0 and distance > self.max_fix_jump:
            # Comparing every fix only with the held position used to reject
            # ALL later fixes after a relocation or accumulated filter lag.
            # Keep rejecting isolated jumps, but recover from a coherent new
            # stream. This changes the filter anchor, never the ENU/map origin.
            # Monotonic receipt time prevents a wall-clock adjustment or a
            # burst of queued samples from satisfying the observation period.
            now = time.monotonic() if sample_sec is None else sample_sec
            candidate = getattr(self, "position_recovery", None)
            if (candidate is None
                    or not 0.0 < now - candidate["last_sec"] <= 1.0
                    or math.hypot(raw_x - candidate["x"], raw_y - candidate["y"])
                    > self.max_fix_jump):
                candidate = {"first_sec": now, "count": 0}
            candidate.update(x=raw_x, y=raw_y, last_sec=now,
                             count=candidate["count"] + 1)
            self.position_recovery = candidate
            if candidate["count"] >= 5 and now - candidate["first_sec"] >= 0.5:
                rospy.logwarn(
                    "GPS position filter recovered after %d coherent fixes over %.2f s: "
                    "old=(%.3f, %.3f) current=(%.3f, %.3f) correction=%.3f m; map origin unchanged",
                    candidate["count"], now - candidate["first_sec"],
                    self.filtered_x, self.filtered_y, raw_x, raw_y, distance,
                )
                self.filtered_x, self.filtered_y = raw_x, raw_y
                self.position_recovery = None
                # A position correction is not measured vehicle motion.
                self.last_x = self.last_y = self.last_stamp = None
                return self.filtered_x, self.filtered_y
            rospy.logwarn_throttle(
                2.0,
                "GPS fix jump rejected: raw=(%.3f, %.3f) filtered=(%.3f, %.3f) jump=%.3f m",
                raw_x,
                raw_y,
                self.filtered_x,
                self.filtered_y,
                distance,
            )
            return self.filtered_x, self.filtered_y

        self.position_recovery = None
        is_stationary = (
            speed_mps is not None
            and abs(speed_mps) < self.stationary_speed_threshold
        )
        if is_stationary and distance <= self.stationary_hold_radius:
            return self.filtered_x, self.filtered_y

        alpha = self.stationary_filter_alpha if is_stationary else self.position_filter_alpha
        alpha = max(0.0, min(1.0, alpha))
        self.filtered_x += alpha * dx
        self.filtered_y += alpha * dy
        return self.filtered_x, self.filtered_y

    def publish_fix(self, stamp, lat, lon, altitude, fix_quality):
        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = self.gps_frame
        msg.status.status = NavSatStatus.STATUS_FIX if fix_quality > 0 else NavSatStatus.STATUS_NO_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = altitude
        self.fix_pub.publish(msg)

    def update_motion(self, stamp, x, y, course_deg, speed_mps):
        yaw = self.last_yaw
        dual_antenna_yaw = self.latest_heading_yaw(stamp)
        if (
            dual_antenna_yaw is not None
            and self.heading_source in ("dual_antenna", "uniheading", "heading", "auto")
        ):
            yaw = dual_antenna_yaw
        elif (
            course_deg is not None
            and speed_mps is not None
            and speed_mps >= self.heading_min_speed
            and self.heading_source in ("gps_course", "auto")
        ):
            yaw = yaw_from_course_deg(course_deg)
        elif self.last_x is not None and self.last_y is not None:
            dx = x - self.last_x
            dy = y - self.last_y
            distance = math.hypot(dx, dy)
            if (
                self.heading_source in ("gps_course", "auto")
                and distance >= self.min_course_distance
                and (speed_mps is None or speed_mps >= self.stationary_speed_threshold)
            ):
                yaw = math.atan2(dy, dx)

        wheel_twist = self.latest_wheel_twist(stamp)
        if wheel_twist is not None:
            linear_speed, angular_speed = wheel_twist
        else:
            course_yaw = yaw_from_course_deg(course_deg) if course_deg is not None else None
            linear_speed = signed_speed_from_course(
                speed_mps,
                course_yaw,
                yaw,
                self.stationary_speed_threshold,
                self.rmc_direction_cos_threshold,
            )
            if linear_speed is None:
                linear_speed = 0.0
                if self.last_x is not None and self.last_y is not None and self.last_stamp is not None:
                    dt = (stamp - self.last_stamp).to_sec()
                    position_speed = longitudinal_speed_from_positions(
                        self.last_x,
                        self.last_y,
                        x,
                        y,
                        yaw,
                        dt,
                        self.position_speed_min_dt,
                        self.position_speed_max_abs,
                    )
                    if position_speed is not None:
                        linear_speed = position_speed
                    else:
                        rospy.logwarn_throttle(
                            2.0,
                            "GNSS position speed fallback rejected; reporting zero",
                        )
            angular_speed = self.latest_heading_rate(stamp)
            if abs(linear_speed) <= self.stationary_speed_threshold:
                angular_speed = 0.0

        self.last_x = x
        self.last_y = y
        self.last_stamp = stamp
        self.last_yaw = yaw
        self.last_linear_speed = linear_speed
        return yaw, linear_speed, angular_speed

    def publish_pose_and_tf(self, stamp, x, y, yaw, linear_speed, angular_speed):
        q = quaternion_from_euler(0.0, 0.0, yaw)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x = x
        pose.pose.position.y = y
        # Keep the navigation frame planar. GPS altitude is preserved in
        # /gps/fix, but using it in TF places the robot hundreds of meters
        # above the 2D costmap and prevents obstacle marking.
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        self.pose_pub.publish(pose)

        gps_odom = Odometry()
        gps_odom.header = pose.header
        gps_odom.child_frame_id = self.base_frame
        gps_odom.pose.pose = pose.pose
        gps_odom.twist.twist.linear.x = linear_speed
        gps_odom.twist.twist.angular.z = angular_speed
        self.odom_pub.publish(gps_odom)

        if not self.broadcast_tf:
            return

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.map_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = x
        tf_msg.transform.translation.y = y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = q[0]
        tf_msg.transform.rotation.y = q[1]
        tf_msg.transform.rotation.z = q[2]
        tf_msg.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(tf_msg)

    def spin(self):
        # Limit ROS position output, not serial ingestion. GGA and RMC may
        # each arrive at 10 Hz; sleeping after either sentence backlogs the
        # shared stream, including the dual-antenna heading messages.
        publish_period = 1.0 / self.publish_rate
        next_publish_sec = None
        previous_sample_sec = None
        outage_start = None
        while not rospy.is_shutdown():
            # Resolve the configured by-id path again on every open. Linux
            # can assign a different ttyUSB number after a brief disconnect.
            try:
                if self.ser is None:
                    self.ser = serial.Serial(self.port, self.baud_rate, timeout=self.serial_timeout)
                    rospy.loginfo(
                        "GNSS serial opened: %s at %d baud, waiting for data (%s -> %s)",
                        self.port, self.baud_rate, self.map_frame, self.base_frame,
                    )
                sentence = self.ser.readline()
            except (serial.SerialException, OSError, termios.error) as exc:
                if self.ser is not None:
                    self.close()
                    self._reset_stream_state()
                    next_publish_sec = previous_sample_sec = None
                if rospy.is_shutdown():
                    break
                if outage_start is None:
                    outage_start = time.monotonic()
                rospy.logwarn_throttle(
                    5.0, "GNSS serial unavailable (%s): %s. Retrying every 0.5 s.",
                    self.port, exc,
                )
                # Wall time also advances when ROS time is paused.
                time.sleep(0.5)
                continue
            if not sentence:  # An ordinary read timeout is not a USB disconnect.
                continue
            raw = sentence.decode("utf-8", errors="ignore").strip()
            # Independent of fix validity, position throttling and heading quality.
            if raw.startswith(("$GNGGA", "$GPGGA")):
                quality = parse_gga_quality(sentence)
                quality["stamp"] = rospy.Time.now().to_sec()
                try:
                    self.gga_quality_pub.publish(String(data=json.dumps(quality, allow_nan=False)))
                except rospy.ROSException as exc:
                    rospy.logwarn_throttle(5.0, "GGA diagnostics unavailable: %s", exc)
            heading = parse_uniheadinga(raw)
            if heading is not None:
                self.handle_heading(heading, rospy.Time.now())
                continue

            try:
                parsed = parse_nmea_fix(raw)
            except (ValueError, IndexError):
                rospy.logwarn_throttle(2.0, "Ignoring malformed GNSS position sentence")
                continue
            if parsed is None:
                continue

            stamp = rospy.Time.now()

            lat = parsed["lat"]
            lon = parsed["lon"]
            altitude = parsed["altitude"]
            fix_quality = parsed["fix_quality"]
            satellites = parsed["satellites"]
            course_deg = parsed["course_deg"]
            speed_mps = parsed["speed_mps"]
            if raw.startswith("$GNRMC") or raw.startswith("$GPRMC"):
                self.last_gps_speed = speed_mps
                self.last_gps_course_deg = course_deg
                self.last_rmc_stamp = stamp
            else:
                speed_mps, course_deg = self.latest_rmc_motion(stamp)
            if altitude is None:
                altitude = self.last_altitude
            else:
                self.last_altitude = altitude

            # Consume every RMC speed/course and altitude update above, even
            # when this position is between output slots. Keep a fixed cadence
            # with 1% timing slack (1 ms at 10 Hz) so input jitter does not
            # halve the output rate. This never sleeps or delays serial input.
            sample_sec = stamp.to_sec()
            if previous_sample_sec is not None and sample_sec < previous_sample_sec:
                next_publish_sec = None
            previous_sample_sec = sample_sec
            if (
                next_publish_sec is not None
                and sample_sec < next_publish_sec - 0.01 * publish_period
            ):
                continue
            if next_publish_sec is None:
                next_publish_sec = sample_sec + publish_period
            else:
                elapsed_slots = max(
                    1, math.floor((sample_sec - next_publish_sec) / publish_period) + 1
                )
                next_publish_sec += elapsed_slots * publish_period

            # /gps/fix remains available for diagnostics and goal conversion
            # even while strict heading policy suppresses navigation pose.
            self.publish_fix(stamp, lat, lon, altitude, fix_quality)

            if self.origin_lat is None or self.origin_lon is None:
                self.origin_lat = lat
                self.origin_lon = lon
                rospy.set_param("/gps/origin_lat", self.origin_lat)
                rospy.set_param("/gps/origin_lon", self.origin_lon)
                rospy.loginfo(
                    "GPS origin set to lat=%.8f lon=%.8f; satellites=%d",
                    self.origin_lat,
                    self.origin_lon,
                    satellites,
                )

            raw_x, raw_y = gps_to_xy(lat, lon, self.origin_lat, self.origin_lon)
            wheel_twist = self.latest_wheel_twist(stamp)
            filter_speed_mps = position_filter_motion_speed(wheel_twist, speed_mps)
            gps_x, gps_y = self.filter_position(raw_x, raw_y, filter_speed_mps)

            dual_antenna_yaw = self.latest_heading_yaw(stamp)
            if not navigation_heading_is_ready(
                self.heading_source,
                dual_antenna_yaw,
            ):
                rospy.logwarn_throttle(
                    2.0,
                    "Suppressing GPS navigation pose/odom/TF until a fresh, valid dual-antenna heading is available",
                )
                continue

            gps_yaw, gps_linear_speed, gps_angular_speed = self.update_motion(
                stamp,
                gps_x,
                gps_y,
                course_deg,
                speed_mps,
            )
            base_x, base_y = self.antenna_to_base_position(gps_x, gps_y, gps_yaw)
            local_pose = self.update_local_pose_from_wheel_odom(base_x, base_y, gps_yaw, speed_mps)
            if local_pose is None:
                x, y, yaw, linear_speed = base_x, base_y, gps_yaw, gps_linear_speed
            else:
                x, y, yaw = local_pose
                linear_speed = gps_linear_speed
            self.publish_pose_and_tf(
                stamp,
                x,
                y,
                yaw,
                linear_speed,
                gps_angular_speed,
            )

            if outage_start is not None:
                rospy.loginfo(
                    "GNSS navigation pose restored on %s after %.2f s",
                    self.port, time.monotonic() - outage_start,
                )
                outage_start = None

    def close(self):
        port, self.ser = self.ser, None
        if port is not None:
            try:
                port.close()
            except (serial.SerialException, OSError, termios.error) as exc:
                rospy.logwarn("GNSS serial close failed (%s): %s", self.port, exc)


if __name__ == "__main__":
    rospy.init_node("gps_localization_node")
    node = None
    try:
        node = GpsLocalizationNode()
        node.spin()
    finally:
        if node is not None:
            node.close()
