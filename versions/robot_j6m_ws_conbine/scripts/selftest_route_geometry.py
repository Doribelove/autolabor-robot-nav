"""Shared 3.6 x 32 m reference for the operator-started self-tests.

P1/P2 are on the outbound straight; P3/P4 are on the return straight.
The R1.8 turns and physical S-channel gates remain independent of these stops.
"""
import math
from rectangle_track_geometry import rounded_rectangle, transform

ROUTE_REVISION = '20261115_rectangle_3p6x32_straight_points'
MEASUREMENT_POINTS = (
    dict(id='P1',x=10.,y=0.,yaw=0.),
    dict(id='P2',x=23.,y=0.,yaw=0.),
    dict(id='P3',x=23.,y=3.6,yaw=math.pi),
    dict(id='P4',x=10.,y=3.6,yaw=math.pi))
GUIDE_POINTS = (
    dict(id='P1',point=(10.,0.,0.)),
    dict(id='P2',point=(23.,0.,0.)),
    dict(id='ARC_IN',point=(30.2,0.,0.)),
    dict(id='FAR_TURN',point=(32.,1.8,math.pi/2)),
    dict(id='TURN',point=(30.2,3.6,math.pi)),
    dict(id='P3',point=(23.,3.6,math.pi)),
    dict(id='S_ENTRY',point=(16.,3.6,math.pi)),
    dict(id='P4',point=(10.,3.6,math.pi)),
    dict(id='JOIN',point=(1.8,3.6,math.pi)))
S_ENTRY = (16.,3.6,math.pi)
S_EXIT = (1.8,3.6,math.pi)


def field_reference(step=.15):
    if not math.isfinite(step) or not 0 < step <= .5:
        raise ValueError('Sampling step must be in (0, 0.5] metres')
    points=rounded_rectangle(length=32.,width=3.6,radius=1.8,step=step)
    for guide in GUIDE_POINTS:
        insert_point(points,guide['point'])
    return points


def insert_point(points,point):
    for i,p in enumerate(points):
        if math.hypot(p[0]-point[0],p[1]-point[1])<1e-8:
            points[i]=tuple(point);return i
    for i,(a,b) in enumerate(zip(points,points[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1];length=dx*dx+dy*dy
        if length<1e-14:continue
        q=((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length
        if 0<q<1 and math.hypot(a[0]+q*dx-point[0],a[1]+q*dy-point[1])<1e-8:
            points.insert(i+1,tuple(point));return i+1
    raise ValueError('Point is not on the reference: '+repr(point))


def guide_layout(origin=(0.,0.,0.)):
    return [dict(p,local_point=list(p['point']),point=list(transform([p['point']],origin)[0]))
            for p in GUIDE_POINTS]


def route_index(points,point):
    return next(i for i,p in enumerate(points) if math.hypot(p[0]-point[0],p[1]-point[1])<1e-8)


def patrol_sections(points,origin=(0.,0.,0.)):
    sections=[];start=0
    for guide in guide_layout(origin):
        end=route_index(points,guide['point'])
        sections.append(dict(id='to_'+guide['id'],start_index=start,end_index=end,
                             target=points[end],points=points[start:end+1],
                             pass_radius_m=1. if guide['id'] in ('ARC_IN','ARC_OUT','LEFT_OUT') else None))
        start=end
    sections.append(dict(id='return_origin',start_index=start,end_index=len(points)-1,
                         target=points[-1],points=points[start:]))
    return sections
