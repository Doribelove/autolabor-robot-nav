"""Select reference goals clear of the complete vehicle polygon.

This only selects mission waypoints. Live Hybrid A*/IGO remain responsible
for collision checking and navigating between them.
"""
import bisect
import math


def pose_clear(point, grid, footprint):
    if grid is None:
        return True  # The navigation planners still check their own live maps.
    origin = grid.info.origin
    q = origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    pc, ps = math.cos(point[2]), math.sin(point[2])
    polygon = []
    for x, y in footprint:
        dx = point[0]+pc*x-ps*y-origin.position.x
        dy = point[1]+ps*x+pc*y-origin.position.y
        polygon.append((c*dx+s*dy, -s*dx+c*dy))
    res, width, height = grid.info.resolution, grid.info.width, grid.info.height
    if res <= 0 or len(grid.data) != width*height:
        return False
    x0, x1 = math.floor(min(p[0] for p in polygon)/res), math.floor(max(p[0] for p in polygon)/res)
    y0, y1 = math.floor(min(p[1] for p in polygon)/res), math.floor(max(p[1] for p in polygon)/res)
    if x0 < 0 or y0 < 0 or x1 >= width or y1 >= height:
        return False
    # Separating-axis test between each occupied grid square and the polygon.
    axes = [(1.,0.),(0.,1.)]
    axes += [(-(b[1]-a[1]), b[0]-a[0]) for a,b in zip(polygon,polygon[1:]+polygon[:1])]
    projections = [(nx,ny,min(nx*x+ny*y for x,y in polygon),
                    max(nx*x+ny*y for x,y in polygon)) for nx,ny in axes]
    for row in range(y0, y1+1):
        for col in range(x0, x1+1):
            value = grid.data[row*width+col]
            if 0 <= value < 100:
                continue
            cx, cy = (col+.5)*res, (row+.5)*res
            if all(not (nx*cx+ny*cy+(abs(nx)+abs(ny))*res/2 < lo or
                        nx*cx+ny*cy-(abs(nx)+abs(ny))*res/2 > hi)
                   for nx,ny,lo,hi in projections):
                return False
    return True


def reference_goal(points, lengths, index, grid, footprint, horizon=8., maximum=18., approach=0.):
    first = min(len(points)-1, bisect.bisect_left(lengths, lengths[index]+horizon))
    last = min(len(points)-1, bisect.bisect_left(lengths, lengths[index]+maximum))
    clear = {}
    for end in range(first, last+1):
        # Only the destination footprint must be clear by default. The global
        # planner finds an Ackermann approach around obstacles; the original
        # reference approach need not itself be traversable.
        begin = max(index, bisect.bisect_left(lengths, lengths[end]-approach))
        available = True
        for sample in range(end, begin-1, -1):
            if sample not in clear:
                clear[sample] = pose_clear(points[sample], grid, footprint)
            if not clear[sample]:
                available = False
                break
        if available:
            return end
    return None


def tracking_corner_profile(points, lengths, index):
    ahead=min(len(points)-1,bisect.bisect_left(lengths,lengths[index]+5.))
    yaw=points[index][2]
    turn=max(abs(math.atan2(math.sin(p[2]-yaw),math.cos(p[2]-yaw)))
             for p in points[index:ahead+1])>math.radians(20.)
    return dict(turn=turn,horizon=2.8 if turn else 5.,
                maximum=3.3 if turn else 5.5,rearm=1.4 if turn else 3.)


def tracking_destination(points, lengths, index, grid, footprint, current_pose, after=None):
    """A visible rolling destination; the guide may be left to bypass a block.

    P measurement marks have no arrival semantics here. Offset destinations
    are sent through ordinary Hybrid A*, retaining its full collision checks.
    """
    profile=tracking_corner_profile(points,lengths,index)
    first=min(len(points)-1,bisect.bisect_left(lengths,lengths[index]+profile['horizon']))
    last=min(len(points)-1,bisect.bisect_left(lengths,lengths[index]+profile['maximum']))
    if after is not None:
        first=max(first,after+1)

    def available(point):
        c,s=math.cos(point[2]),math.sin(point[2])
        if any(math.hypot(point[0]+c*x-s*y-current_pose[0],
                          point[1]+s*x+c*y-current_pose[1])>6.9 for x,y in footprint):
            return False
        return pose_clear(point,grid,footprint)

    for end in range(first,last+1):
        if available(points[end]):
            return end,tuple(points[end]),0.
    # A parked object can cover every sample on the reference itself. Look
    # for a nearby free destination instead of terminating the lap there.
    for offset in (.8,-.8,1.2,-1.2,1.6,-1.6,2.,-2.):
        for end in range(first,last+1):
            if end==len(points)-1:
                continue  # Return to the actual origin, never a shifted finish.
            x,y,yaw=points[end]
            candidate=(x-offset*math.sin(yaw),y+offset*math.cos(yaw),yaw)
            if available(candidate):
                return end,candidate,offset
    return None
