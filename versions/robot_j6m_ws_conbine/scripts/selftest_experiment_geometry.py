"""Shared anchored field loop: follow its stages, detour with real sensing."""
import argparse
import csv
import json
import math
from pathlib import Path
from rectangle_track_geometry import distances,transform
from selftest_precision_points import CHECKPOINTS
from selftest_route_geometry import field_reference,guide_layout,route_index,ROUTE_REVISION,S_ENTRY,S_EXIT
PADDED_FOOTPRINT=((1.32,.45),(1.32,-.45),(-.62,-.45),(-.62,.45))


def straight_plan(origin, step):
    if not math.isfinite(step) or step <= 0:
        raise ValueError('Positive finite sampling step required')
    count=max(1,math.ceil(20./step))
    points=[list(p) for p in transform([(20.*i/count,0.,0.) for i in range(count+1)],origin)]
    section=dict(id='straight20',kind='rolling_reference',start_index=0,end_index=count,
        points=points,target=points[-1],stop_required=False,direction=0,pass_through=False)
    metadata=dict(experiment='straight20',route_revision='20261115_straight20',origin=list(origin),
        anchor_policy='sample base_link once at start; keep all world coordinates fixed for this run',
        local_bounds=[0.,20.,0.,0.],reference_length_m=20.,corner_radius_m=0.,
        final_heading_required=True,reference_final_tangent_rad=0.,returns_to_origin=False,
        polyline_reference_not_a_steering_command=True,injects_costmap_obstacles=False)
    return dict(points=points,sections=[section],guides=[],gates=[],checkpoints=[],
                cones=[],extended_channel_polygon=[],metadata=metadata)


def build_plan(experiment='3.3',origin=(0.,0.,0.),step=.15,cone_base_width_m=.4):
    experiment=str(experiment)
    if experiment not in ('tracking','fixed_tracking','straight20','3.3','3.5','3.9'):raise ValueError('Unsupported route mode: '+experiment)
    if len(origin)!=3 or not all(math.isfinite(v) for v in origin):raise ValueError('Invalid origin')
    if experiment=='straight20':return straight_plan(origin,step)
    local=field_reference(step);points=[list(p) for p in transform(local,origin)]
    guides=guide_layout(origin);checkpoints=[];gates=[];sections=[]
    if experiment=='3.9':
        # P4 is a measurement stop inside the physical S channel. Keep the
        # entire entry-to-exit guide in one obstacle-avoidance transit.
        guides=[g for g in guides if g['id']!='P4']
    cp_by_id={p['id']:p for p in CHECKPOINTS}
    if experiment=='3.5':
        for p in CHECKPOINTS:
            pose=(p['x'],p['y'],p['yaw'])
            checkpoints.append(dict(id=p['id'],point=list(transform([pose],origin)[0]),
                route_index=route_index(local,pose),stop_required=True))
    start=0
    # Measurement legs retain every geometric sample, including the complete
    # far semicircle. Auxiliary arc labels are not individual docking goals.
    stage_guides=([g for g in guides if g['id'] in cp_by_id]
                  if experiment=='3.5' else guides)
    for guide in stage_guides:
        end=route_index(local,guide['local_point']);identity=guide['id']
        stop=experiment=='3.5' and identity in cp_by_id
        gate_id=('S_ENTRY' if identity=='S_ENTRY' else 'S_EXIT' if identity=='JOIN' else None) if experiment=='3.9' else None
        kind='physical_s_transit' if gate_id=='S_EXIT' else 'measurement_leg' if stop else 'reference_stage'
        section=dict(id='to_'+(gate_id or identity),kind=kind,start_index=start,end_index=end,
            points=points[start:end+1],target=points[end],stop_required=stop,direction=0,
            guide_id=identity,pass_through=not stop,
            pass_radius_m=1. if identity in ('ARC_IN','ARC_OUT','LEFT_OUT') else None)
        if stop:section['checkpoint_id']=identity
        if gate_id:
            section['gate_id']=gate_id
            gates.append(dict(id=gate_id,role='entry' if gate_id=='S_ENTRY' else 'exit',point=points[end],
                local_point=list(guide['local_point']),required=True,tangent_yaw=points[end][2],route_index=end))
        sections.append(section);start=end
    sections.append(dict(id='return_origin',kind='return_origin',start_index=start,end_index=len(points)-1,
        points=points[start:],target=points[-1],stop_required=False,direction=0,pass_through=False))
    if experiment in ('tracking','fixed_tracking'):
        # The ordinary lap is one continuous guide, not the measurement task's
        # fixed P1-P4 destinations. Rolling goals can move beyond an obstacle.
        sections=[dict(id='reference_lap',kind='rolling_reference',start_index=0,
            end_index=len(points)-1,points=points,target=points[-1],
            stop_required=False,direction=0,pass_through=False)]
    metadata=dict(experiment=experiment,route_revision=ROUTE_REVISION,origin=list(origin),
        anchor_policy='sample base_link once at start; keep all world coordinates fixed for this run',
        local_bounds=[0.,32.,0.,3.6],reference_length_m=distances(local)[-1],corner_radius_m=1.8,
        minimum_vehicle_turn_radius_m=1.64,padded_footprint=[list(p) for p in PADDED_FOOTPRINT],
        final_heading_required=True,restore_initial_heading=False,reference_final_tangent_rad=-math.pi/2,
        polyline_reference_not_a_steering_command=True,turn_waypoint_local=[30.2,3.6],approach_turn_radius_m=1.8,
        reconnect_local=[1.8,3.6],physical_layout_only=True,injects_costmap_obstacles=False,
        s_curve=dict(enabled=False,physical_s_section=experiment=='3.9',start_local=list(S_ENTRY[:2]),
            end_local=list(S_EXIT[:2]),reference_is_straight=True,has_prescribed_s_centerline=False,
            requires_corridor_check=False,gate_count=len(gates),cone_count=0,channel_polygon=[]),
        notes=['All stages are ordered; reaching a later measurement point cannot skip a turn stage.',
               'Straight measurement stops: P1 (10,0), P2 (23,0), P3 (23,3.6), P4 (10,3.6).',
               'After P2 follow ARC_IN, FAR_TURN and TURN before P3; S gates remain (16,3.6) and (1.8,3.6).',
               'Real stairs/cones come from lidar. No synthetic obstacle is added.',
               '3.5 arrival estimates do not replace independent physical measurement.'])
    return dict(points=points,sections=sections,guides=guides,gates=gates,checkpoints=checkpoints,
                cones=[],extended_channel_polygon=[],metadata=metadata)


def render_plan(plan,destination,detail=False):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(14,7));meta=plan['metadata'];points=plan['points'];origin=meta['origin']
    ax.plot([p[0] for p in points],[p[1] for p in points],color='#165ea5',lw=2,label='Anchored reference; follow stages in order')
    arc_section=next((s for s in plan['sections'] if s.get('guide_id')=='ARC_IN'),None)
    join_section=next((s for s in plan['sections'] if s.get('guide_id')=='JOIN'),None)
    if arc_section and join_section:
        changed=points[arc_section['start_index']:join_section['end_index']+1]
        ax.plot([p[0] for p in changed],[p[1] for p in changed],color='#edb640',lw=6,alpha=.6,label='Updated staircase detour')
    for guide in plan['guides']:
        p=guide['point'];local=guide['local_point'];identity=guide['id']
        ax.scatter(*p[:2],s=35,color='#48515c',zorder=5)
        if identity in ('P1','P2','TURN','P3','JOIN','P4'):
            ax.annotate(identity+f' ({local[0]:g}, {local[1]:g})',p[:2],xytext=(0,12),textcoords='offset points',ha='center',fontsize=10)
    for gate in plan['gates']:
        p=gate['point'];ax.scatter(*p[:2],s=100,facecolors='none',edgecolors='#059b85',lw=2,zorder=6)
        ax.annotate(gate['id'],p[:2],xytext=(0,-22),textcoords='offset points',ha='center',color='#057763')
    for index in (40,120,185,230,280,330):
        if index>=len(points):continue
        p=points[index];ax.arrow(p[0],p[1],.7*math.cos(p[2]),.7*math.sin(p[2]),head_width=.18,color='#165ea5',length_includes_head=True)
    ax.scatter(*origin[:2],marker='*',s=120,color='#143c68',label='O: captured start position and heading')
    ax.annotate('O / START / FINISH',origin[:2],xytext=(0,-22),textcoords='offset points',ha='center',fontsize=9)
    ax.set_aspect('equal');ax.grid(alpha=.2);ax.set_xlabel('Initial-body X / m');ax.set_ylabel('Initial-body Y / m')
    ax.set_title(f"Self-test {meta['experiment']} | anchored field route | {meta['reference_length_m']:.2f} m reference")
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.17),ncol=2,fontsize=9)
    footer='P1 (10,0) -> P2 (23,0) -> R1.8 far turn -> P3 (23,3.6) -> P4 (10,3.6) -> O.\nAll measurement stops are on straight segments; S ENTRY (16,3.6), EXIT (1.8,3.6).'
    fig.text(.5,.025,footer,ha='center',fontsize=9);fig.subplots_adjust(left=.07,right=.98,bottom=.25,top=.85)
    destination=Path(destination);destination.parent.mkdir(parents=True,exist_ok=True);fig.savefig(destination,dpi=160);plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    for experiment in ('3.3','3.5','3.9'):
        plan=build_plan(experiment);stem=experiment.replace('.','_')
        (args.output/('plan_'+stem+'.json')).write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
        render_plan(plan,args.output/('route_'+stem+'.png'))
    with (args.output/'required_waypoints.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.writer(stream);writer.writerow(['测试项','分段','目标编号','起点前方x_m','起点左侧y_m','参考航向_deg','到位行为'])
        for experiment in ('3.3','3.5','3.9'):
            for section in build_plan(experiment)['sections']:
                x,y,yaw=section['target'];behavior='停车测量，手动继续' if section['stop_required'] else '经过后自动进入下一段'
                if section['id']=='return_origin':behavior='停车结束'
                writer.writerow([experiment,section['id'],section.get('checkpoint_id',section.get('guide_id','O')),x,y,math.degrees(yaw),behavior])
    print(json.dumps(build_plan('3.9')['metadata'],ensure_ascii=False,indent=2))

if __name__=='__main__':main()
