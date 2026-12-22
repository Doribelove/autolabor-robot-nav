"""Corner-anchored alternating sweeps; Hybrid A* supplies every drivable path."""
import math


def front_swaths(length, width, brush_width=.65, overlap=None, brush_front=1.22,
                 goal_tolerance=.5, step=.15, lane_spacing=1., planning_width=1.,
                 turning_radius=1.64, footprint=None):
    values=(length,width,brush_width,brush_front,step,lane_spacing,planning_width,turning_radius)
    if not all(math.isfinite(v) and v>0 for v in values):
        raise ValueError('Dimensions must be positive finite metres')
    if overlap is not None and (not math.isfinite(overlap) or not 0<=overlap<1):
        raise ValueError('Overlap must be in [0,1)')
    if not math.isfinite(goal_tolerance) or goal_tolerance<0:
        raise ValueError('Invalid endpoint allowance')
    # Vehicle centre = near-right vertex; +X forward, +Y left. Preserve the
    # Operator-selected planning swath width: a 1 m region is one pass.
    # Lane 0 remains anchored to the start corner and long-edge heading.
    # Measured brush width stays separate from this task scheduling setting.
    count=1+max(0,math.ceil((width-planning_width)/lane_spacing-1e-9))
    offsets=[i*lane_spacing for i in range(count)]
    lanes=[]
    samples=max(1,math.ceil(length/step))
    for lane_index,y in enumerate(offsets):
        start,end=(0.,length) if lane_index%2==0 else (length,0.)
        yaw=0. if lane_index%2==0 else math.pi
        lanes.append([(start+(end-start)*i/samples,y,yaw)
                      for i in range(samples+1)])
    fp=footprint or [(1.32,.45),(1.32,-.45),(-.62,-.45),(-.62,.45)]
    # Layout reserve only. Actual Hybrid paths still check the complete body
    # against the live map; these polygons do not create artificial obstacles.
    # Narrow-lane forward CCC turns bulge beyond a simple semicircle. Reserve
    # three radii plus the front/rear overhang; show actual Hybrid extents too.
    longitudinal=3*turning_radius+max(abs(p[0]) for p in fp)
    lateral=2*turning_radius+max(abs(p[1]) for p in fp)
    return dict(length_m=length,width_m=width,brush_width_m=brush_width,
                planning_width_m=planning_width,
                assigned_bands_m=[[y,min(width,y+planning_width)] for y in offsets],
                lane_spacing_m=lane_spacing,
                actual_lane_spacings_m=[b-a for a,b in zip(offsets,offsets[1:])],
                overlap_ratio=max(0.,1-lane_spacing/planning_width),brush_front_m=brush_front,
                endpoint_allowance_m=goal_tolerance,
                start_anchor='near_right_vertex',lateral_side='left',traversal='alternating_headings_auto_gear',
                minimum_turning_radius_m=turning_radius,
                headland_depth_m=longitudinal,headland_lateral_margin_m=lateral,headland_reserve_only=True,
                headlands=[[(a,-lateral,0.),(b,-lateral,0.),(b,width+lateral,0.),(a,width+lateral,0.)]
                           for a,b in [(-longitudinal,0.),(length,length+longitudinal)]],
                region=[(0.,0.,0.),(length,0.,0.),(length,width,0.),(0.,width,0.)],
                swaths=lanes)
