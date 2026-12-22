#!/usr/bin/env python3
"""Reference route and physical layout for self-test 3.1, in metres.

The route is a navigation reference. Layout points describe where an operator
places real objects; they must never be published as synthetic detections.
"""
import argparse
import csv
import json
import math
from pathlib import Path

from rectangle_track_geometry import distances, rounded_rectangle, transform
from selftest_route_geometry import field_reference, patrol_sections, guide_layout, ROUTE_REVISION


MINIMUM_TURN_RADIUS_M = 1.64
PADDED_FOOTPRINT = ((1.32, .45), (1.32, -.45), (-.62, -.45), (-.62, .45))


def build_plan(length=32.0, width=3.6, radius=1.8, step=.15,
               origin=(0.0, 0.0, 0.0)):
    """Return ``points``, physical ``layout``, and descriptive ``metadata``.

    Relative to the initial pose, x is forward and y is left. The route starts
    at a vertex, follows the shared staircase detour and stops at the same position
    with reference tangent -90 degrees. The task finishes by position only;
    no final heading-reset manoeuvre is appended.
    The first 30.2 m of the default route is straight; the marked test segment
    is x=2..22 m. Twenty singles occupy x=3,5,...,21 and y=+/-1.5 m.
    """
    if len(origin) != 3 or not all(math.isfinite(v) for v in origin):
        raise ValueError('Origin must contain finite x, y and yaw')
    if not math.isfinite(radius) or radius < MINIMUM_TURN_RADIUS_M:
        raise ValueError('Reference radius must respect the 1.64 m vehicle radius')
    # The fixed layout includes a 20 m test segment plus an approach margin.
    if not math.isfinite(length) or length-radius < 22.0:
        raise ValueError('First straight must contain the full x=2..22 m test segment')
    local = rounded_rectangle(length, width, radius, step)
    field_route = (length, width, radius) == (32., 3.6, 1.8)
    if field_route:
        local = field_reference(step)
    points = transform(local, origin)
    left = ('cigarette', 'paper', 'leaf', 'stone', 'bottle') * 2
    right = ('bottle', 'stone', 'leaf', 'paper', 'cigarette') * 2
    local_layout = []
    for side, classes, y in (('L', left, 1.5), ('R', right, -1.5)):
        for number, name in enumerate(classes, 1):
            local_layout.append(dict(id=f'{side}{number:02d}', class_name=name,
                                     group='difficult' if name in ('stone', 'bottle') else 'regular',
                                     x=1.0+2.0*number, y=y))
    # Place mixed piles between single-object rows, not on the same locations.
    for number, x in enumerate((3.0, 7.0, 11.0, 15.0, 19.0), 1):
        local_layout.append(dict(id=f'M{number:02d}', class_name='mixed',
                                 group='mixed', x=x, y=0.0))
    layout = []
    for item in local_layout:
        x, y, _ = transform([(item['x'], item['y'], 0.0)], origin)[0]
        layout.append(dict(item, x=x, y=y))
    return dict(points=points, layout=layout,
        patrol_sections=patrol_sections(points, origin) if field_route else [dict(id="full_loop", points=points)],
        guides=guide_layout(origin) if field_route else [], metadata=dict(
        route_revision=ROUTE_REVISION if field_route else "custom_rectangle",
        anchor_policy="capture start once; fixed world coordinates for this run",
        polyline_reference_not_a_steering_command=field_route,
        selftest_item='3.1', origin=list(origin),
        local_bounds=[0.0, float(length), 0.0, float(width)],
        centerline_length_m=float(length), centerline_width_m=float(width),
        reference_length_m=distances(local)[-1], radius_m=float(radius),
        long_straight_m=float(length-radius), opposite_straight_m=float(length-2*radius),
        cleaning_segment_local=[(2.0, 0.0), (22.0, 0.0)],
        cleaning_segment_length_m=20.0, sample_spacing_m=2.0,
        sample_rows_local_x=[1.0+2.0*number for number in range(1, 11)],
        sample_lateral_m=1.5, side_count=10, regular_count=12,
        difficult_count=8, mixed_count=5, regular_pass_count=11,
        channel_width_m=4.0, reference_field_size_m=[float(length+4), float(width+4)],
        end_relative_heading_rad=-math.pi/2, same_end_heading=False,
        final_heading_required=False,
        contains_s_bend=False, serves_as_detection_source=False,
        padded_footprint=[list(p) for p in PADDED_FOOTPRINT],
        effective_brush_width_m=.65,
        notes=[
            'Layout coordinates are suggested physical placement points, not detections.',
            'Route centerline bounds are not the usable field boundary.',
            'The 4 m clear corridor needs unobstructed space around the reference.',
            'The 4 m corridor and 36 x 7.6 m nominal field describe only the reference loop; servo/reacquisition can leave them and need extra manoeuvring space.',
            'Targets on both sides require visual-servo departures from the reference.',
            'Count actual collected objects after one pass; mixed piles are excluded from the denominator.',
            'This route does not include the S bend required for self-test 3.9.'
        ]))


def render_plan(plan, destination):
    """Save a dimensioned field drawing; matplotlib is only needed for export."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    from shapely.geometry import LineString

    points = plan['points']; meta = plan['metadata']; origin = meta['origin']
    fig, ax = plt.subplots(figsize=(16, 8))
    corridor = LineString([(p[0], p[1]) for p in points]).buffer(
        meta['channel_width_m']/2.0, resolution=64)
    exterior = list(corridor.exterior.coords)
    ax.add_patch(Polygon(exterior, closed=True, facecolor='#e4eef1', edgecolor='#62959d',
                         linewidth=1.2, label='4 m clear corridor'))
    for interior in corridor.interiors:
        ax.add_patch(Polygon(list(interior.coords), closed=True,
                             facecolor='white', edgecolor='#62959d', linewidth=1.2))
    ax.plot([p[0] for p in points], [p[1] for p in points], color='#2563a6',
            lw=1.6, label=f"Reference lap: {meta['reference_length_m']:.2f} m")
    segment = transform([(x, y, 0.) for x, y in meta['cleaning_segment_local']], origin)
    ax.plot([p[0] for p in segment], [p[1] for p in segment], color='#e9aa22',
            lw=6, alpha=.65, label='20 m cleaning test segment')
    for guide in plan.get('guides', []):
        if guide['id'] in ('TURN', 'P3', 'JOIN'):
            x,y,_=guide['point'];lx,ly,_=guide['local_point']
            ax.annotate(f"{guide['id']} ({lx:g},{ly:g})", (x,y), xytext=(0,12),
                        textcoords='offset points',ha='center',fontsize=9)
    colors = {'cigarette':'#bb7722', 'paper':'#773dc9', 'leaf':'#298747',
              'stone':'#526777', 'bottle':'#1eabc2', 'mixed':'#d04a4d'}
    for name, color in colors.items():
        items = [x for x in plan['layout'] if x['class_name'] == name]
        ax.scatter([x['x'] for x in items], [x['y'] for x in items], c=color,
                   marker='s' if name == 'mixed' else 'o', s=54, zorder=5, label=name)
        for item in items:
            ax.annotate(item['id'], (item['x'], item['y']), xytext=(0, 7),
                        textcoords='offset points', fontsize=8, ha='center')
    for index in (0, len(points)//4, len(points)//2, 3*len(points)//4):
        pose = points[index]
        footprint = transform([(x, y, 0.) for x, y in PADDED_FOOTPRINT], pose)
        ax.add_patch(Polygon([(x, y) for x, y, _ in footprint], closed=True,
                             fill=False, edgecolor='#343a40', lw=1.1,
                             label='Padded body 1.94 x 0.90 m' if index == 0 else None))
        ax.arrow(pose[0], pose[1], .9*math.cos(pose[2]), .9*math.sin(pose[2]),
                 head_width=.22, color='#343a40', length_includes_head=True)
    ax.annotate('START / FINISH\nreference final tangent: -90 deg\ntask finish: position only', origin[:2],
                xytext=(-10, -38), textcoords='offset points', fontsize=9, ha='center')
    ax.set_aspect('equal'); ax.grid(True, alpha=.25)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title('Self-test 3.1: 3.6 x 32 m reference loop + ZED-guided collection\n'
                 '30.2 m first straight | rounded rectangle | 20 singles + 5 mixed piles')
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.19), ncol=4, fontsize=9)
    fig.text(.5, .035, 'Physical placement guide only. Counts: 12 regular + 8 difficult; mixed piles excluded. '
             'Objects at +/-1.5 m require departures from the 0.65 m brush strip.',
             ha='center', fontsize=9)
    fig.text(.5, .015, 'The 4 m corridor / 36 x 7.6 m field describe the reference only. '
             'Servo/reacquisition can leave the corridor; keep extra manoeuvring space.',
             ha='center', fontsize=9)
    fig.subplots_adjust(left=.06, right=.98, bottom=.28, top=.87)
    destination = Path(destination); destination.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(destination, dpi=160); plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    plan = build_plan()
    (args.output/'reference_plan.json').write_text(
        json.dumps(plan, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    names = dict(cigarette='烟头', paper='纸屑', leaf='落叶', stone='碎石',
                 bottle='矿泉水瓶', mixed='混合垃圾堆')
    groups = dict(regular='常规类', difficult='难扫类', mixed='混合堆（不计分母）')
    with (args.output/'physical_layout.csv').open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['编号', '类别', '分组', '起点前方x_m', '起点左侧y_m',
                         '实际识别类别', '实际收集情况', '备注'])
        for item in plan['layout']:
            writer.writerow([item['id'], names[item['class_name']], groups[item['group']],
                             item['x'], item['y'], '', '', ''])
    render_plan(plan, args.output/'reference_layout.png')
    print(json.dumps(plan['metadata'], ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
