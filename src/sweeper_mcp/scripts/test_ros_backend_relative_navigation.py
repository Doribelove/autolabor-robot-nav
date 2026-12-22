#!/usr/bin/env python3
"""Relative-navigation regression with TF and goal output intercepted in memory."""
import math
from types import SimpleNamespace
from unittest.mock import Mock
from test_ros_backend_map_navigation import _capture_fixture
from sweeper_mcp.tools import ToolResult


def fixture(frame='camera_init', age=.1):
    backend, transform, _ = _capture_fixture(age)
    transform.header.frame_id = frame
    backend._rospy.get_param = lambda key, default=None: frame if key.endswith('/global_frame') else default
    backend._wait_snapshot = lambda *a: SimpleNamespace(header=SimpleNamespace(stamp=transform.header.stamp))
    calls = []
    backend._publish_owned_goal = lambda *args, **kw: (calls.append((args, kw)) or ToolResult('ok'))
    backend._map_navigation_context = Mock(side_effect=AssertionError('mapless must not use ICP'))
    return backend, transform, calls


def test_mapless_two_metres_uses_chassis_tf_not_lidar_odometry():
    backend, transform, calls = fixture()
    transform.transform.rotation.z = math.sin(math.pi/4)
    transform.transform.rotation.w = math.cos(math.pi/4)
    assert not backend.navigate_relative(2, 0).is_error
    args, kw = calls[0]
    assert args[0] == 'camera_init'
    assert math.isclose(args[1], 1.25) and math.isclose(args[2], 4.5)
    assert kw['yaw_free']
    backend._map_navigation_context.assert_not_called()


def test_explicit_turn_is_relative_to_chassis_heading():
    backend, _, calls = fixture()
    assert not backend.navigate_relative(2, 1, 90).is_error
    args, kw = calls[0]
    assert math.isclose(args[3], math.radians(135))
    assert not kw['yaw_free']


def test_stale_odometry_missing_or_invalid_tf_never_submits():
    for problem in ('stale', 'missing', 'quaternion'):
        backend, transform, calls = fixture(age=2 if problem == 'stale' else .1)
        if problem == 'stale':
            backend._wait_snapshot = lambda *a: None
        if problem == 'missing':
            backend._tf_buffer.lookup_transform = Mock(side_effect=RuntimeError('no TF'))
        if problem == 'quaternion':
            transform.transform.rotation.w = 9
        assert backend.navigate_relative(2, 0).is_error
        assert not calls


def test_sensor_clock_offset_uses_the_received_odometry_timestamp():
    backend, transform, calls = fixture(age=1.8)
    lookup = Mock(return_value=transform)
    backend._tf_buffer.lookup_transform = lookup
    assert not backend.navigate_relative(2, 0).is_error
    assert lookup.call_args[0][2] == transform.header.stamp
    assert len(calls) == 1


def test_mapless_does_not_require_static_coverage_manager():
    backend, _, _ = fixture()
    backend._coverage_root = '/some/static/map/directory'
    snapshots = {'odom': object(), 'mode': SimpleNamespace(data='{"state":"GPS_ACTIVE","move_base_goals_allowed":true}')}
    queried = []
    backend._wait_snapshot = lambda key, *args: (queried.append(key) or snapshots.get(key))
    backend._coverage_busy = lambda: False
    for name in ('_action_request_pub','_heartbeat_pub','_cancel_request_pub','_action_goal_sub','_status_sub','_cancel_ack_sub'):
        setattr(backend, name, SimpleNamespace(get_num_connections=lambda: 1))
    assert backend._ordinary_navigation_ready() == ''
    assert 'coverage' not in queried
    backend._rospy.get_param = lambda key, default=None: 'map' if key.endswith('/global_frame') else default
    assert '覆盖管理器' in backend._ordinary_navigation_ready()


def test_mapped_relative_keeps_localization_and_map_identity_checks():
    backend, _, calls = fixture(frame='map')
    backend._capture_map_pose = lambda: (None, 'ICP unavailable')
    assert 'ICP unavailable' in backend.navigate_relative(2, 0).text
    assert not calls
