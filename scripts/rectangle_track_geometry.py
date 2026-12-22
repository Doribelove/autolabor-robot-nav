"""Metric, forward-tangent rectangle route and bounded progress matching."""
import bisect
import math


def rounded_rectangle(length=32.0, width=3.6, radius=1.8, step=0.15):
    """CCW lap inside x=[0,length], y=[0,width], anchored at a vertex.

    The robot starts at (0,0,0), rounds the three far corners, and
    reaches the same vertex along the final edge, with heading -pi/2.
    Positive y is the robot's left. Dimensions describe centerline bounds.
    """
    if not all(math.isfinite(v) and v > 0 for v in (length, width, radius, step)):
        raise ValueError('Route dimensions must be finite and positive')
    if 2 * radius > min(length, width):
        raise ValueError('Turning diameter must fit the rectangle')
    points = [(0.0, 0.0, 0.0)]

    def line(x, y, yaw):
        a, b, _ = points[-1]
        if math.hypot(x-a,y-b) < 1e-9:
            return
        n = max(1, math.ceil(math.hypot(x-a, y-b)/step))
        points.extend((a+(x-a)*i/n, b+(y-b)*i/n, yaw) for i in range(1, n+1))

    def arc(cx, cy, angle):
        n = max(2, math.ceil(math.pi*radius/(2*step)))
        for i in range(1, n+1):
            t = angle+math.pi*i/(2*n)
            points.append((cx+radius*math.cos(t), cy+radius*math.sin(t),
                           math.atan2(math.sin(t+math.pi/2), math.cos(t+math.pi/2))))

    line(length-radius, 0, 0)
    arc(length-radius, radius, -math.pi/2)
    line(length, width-radius, math.pi/2)
    arc(length-radius, width-radius, 0)
    line(radius, width, math.pi)
    arc(radius, width-radius, math.pi/2)
    line(0, 0, -math.pi/2)
    return points


def transform(points, origin):
    ox, oy, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    return [(ox+c*x-s*y, oy+s*x+c*y,
             math.atan2(math.sin(yaw+a), math.cos(yaw+a))) for x, y, a in points]


def distances(points):
    values = [0.0]
    for a, b in zip(points, points[1:]):
        values.append(values[-1]+math.hypot(b[0]-a[0], b[1]-a[1]))
    return values


def progress_index(points, lengths, current, x, y, window=3.0):
    # Never match the coincident final point at the start of a closed loop.
    end = min(len(points), bisect.bisect_right(lengths, lengths[current]+window))
    return min(range(current, end), key=lambda i: math.hypot(points[i][0]-x, points[i][1]-y))


def chunk_end(lengths, current, horizon=12.0):
    return min(len(lengths)-1, max(current+1, bisect.bisect_left(lengths, lengths[current]+horizon)))
