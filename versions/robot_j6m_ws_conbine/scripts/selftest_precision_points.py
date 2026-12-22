"""Physical measurement marks on the 3.6 x 32 m reference route (metres)."""
import math

from rectangle_track_geometry import transform
from selftest_route_geometry import MEASUREMENT_POINTS


CHECKPOINTS = MEASUREMENT_POINTS


def build_layout(origin=(0.0, 0.0, 0.0)):
    """Coordinates refer to the starting base_link ground projection.

    Markers have no navigation/action semantics. Heading indicates the tangent
    of the reference route, not a separately submitted navigation goal.
    """
    return [dict(point, navigation_pose=list(transform(
        [(point['x'], point['y'], point['yaw'])], origin)[0]))
        for point in CHECKPOINTS]
