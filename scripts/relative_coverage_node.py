#!/usr/bin/env python3
"""Front-region coverage and a separately acknowledged return to its start.

Reuses the rectangle task's move_base goals; all executable paths come from Hybrid A*.
No velocity publisher, map fabrication, brush actuator command, or auto-start.
"""
import json
import math
import threading
import time

import rospy
from actionlib_msgs.msg import GoalStatus
from autolabor_coverage.msg import EnforcedPath
from geometry_msgs.msg import Point
from nav_msgs.msg import Path as RosPath
from visualization_msgs.msg import Marker, MarkerArray
from sweeper_mcp.srv import RelativeCoverageCommand, RelativeCoverageCommandResponse

from rectangle_track_node import RectangleTrack, TERMINAL_BAD
from rectangle_track_geometry import transform, distances, progress_index, chunk_end
from relative_coverage_geometry import front_swaths


class RelativeCoverage(RectangleTrack):
    use_direct_reference = False  # Every sweep, forward transfer and return uses Hybrid A*.
    transit_position_tolerance = .30
    coverage_yaw_tolerance = math.radians(30.)
    def __init__(self):
        super().__init__('/selftest/relative_coverage', create_services=False)
        self.origin=None
        # Reuse the Qt coverage marker display; separate namespaces leave other
        # coverage/rectangle drawings intact and no executable path is published here.
        self.ui_marker_pub=rospy.Publisher('/coverage/ui_markers',MarkerArray,queue_size=1,latch=True)
        self.data=dict(state='IDLE',active=False,detail='等待语音前方区域覆盖指令',frame_id=self.frame,
                       completion_meaning='coverage_navigation',brush_actuation='manual',pickup_verified=False)
        self.command_service=rospy.Service('/selftest/relative_coverage/command',RelativeCoverageCommand,self.command)
        self.hybrid_sub=rospy.Subscriber('/move_base/CoverageGlobalPlanner/ordinary_plan',RosPath,self.hybrid_plan_seen,queue_size=1)
        self.publish(None)

    def idle_preview(self):
        pass

    def direction(self, value, precise=False):
        # Coverage lane entry is a navigation handoff, not precision parking.
        # The recorded forward-only turn stopped 5 cm / 21 degrees from entry;
        # the inherited 8.6-degree cusp tolerance prevented the next swath.
        target=dict(self.original_profile)
        target.update(motion_direction_mode=value,global_plan_overwrite_orientation=False,
                      yaw_goal_tolerance=max(target['yaw_goal_tolerance'],self.coverage_yaw_tolerance))
        if precise:target['xy_goal_tolerance']=self.transit_position_tolerance
        self.profile_client.update_configuration(target)
        self.applied_goal_tolerances=(target['xy_goal_tolerance'],target['yaw_goal_tolerance'])
        with self.lock:
            self.data.update(arrival_position_tolerance_m=target['xy_goal_tolerance'],
                             arrival_yaw_tolerance_deg=math.degrees(target['yaw_goal_tolerance']))

    def command(self, request):
        with self.lock:
            run_id=self.data.get('run_id','')
            def response(ok,message):
                return RelativeCoverageCommandResponse(ok,self.data.get('run_id',''),message)
            if request.operation=='cancel':
                if not request.run_id or request.run_id!=run_id:
                    return response(False,'任务编号不匹配，未取消其他任务')
                if self.active:
                    self.reason='AI/操作者取消本次区域任务';self.stop.set()
                    if self.goal_active:self.client.cancel_goal()
                elif self.data['state'] in ('COVERED','PREPARED'):
                    self.data.update(state='CANCELED',detail='已取消后续返回')
                return response(True,'已请求取消本次区域任务')
            if self.active:
                if request.run_id==run_id and request.operation=='start':
                    return response(True,'同一任务已接收')
                return response(False,'当前区域任务仍在执行')
            if self.other_goal_active:
                return response(False,'已有其他导航任务正在执行')
            if request.operation=='return':
                if request.run_id!=run_id or self.data['state']!='COVERED' or self.origin is None:
                    return response(False,'没有本次已完成覆盖的起点，未发送返回目标')
                self.active=True;self.stop.clear();self.reason=''
                self.data.update(state='RETURNING',active=True,detail='覆盖完成，返回本次记录起点')
                self.publish(None)
                self.worker=threading.Thread(target=self.execute_return,daemon=True);self.worker.start()
                return response(True,'正在返回本次覆盖起点')
            if request.operation not in ('start','prepare'):
                return response(False,'未知任务操作')
            if request.run_id==run_id and run_id:
                if request.operation=='start' and self.data['state']=='PREPARED':
                    if (request.width_m!=self.data['width_m'] or request.length_m!=self.data['length_m']):
                        return response(False,'尺寸与已固定首帧路线不一致')
                    self.active=True;self.stop.clear();self.reason=''
                    self.data.update(state='PREPARING',active=True,detail='使用本任务已固定的首帧路线，开始覆盖及换行转场')
                    self.publish(None)
                    self.worker=threading.Thread(target=self.execute_coverage,args=(self.prepared_geometry,),daemon=True)
                    self.worker.start()
                    return response(True,'按已固定路线开始覆盖')
                return response(True,'同一任务已接收，保留原状态和起点')
            if not request.run_id or any(c not in '0123456789abcdef' for c in request.run_id) or len(request.run_id)!=32:
                return response(False,'任务编号无效')
            try:
                if not self.client.wait_for_server(rospy.Duration(2)):
                    raise RuntimeError('move_base未连接')
                rospy.wait_for_service('/move_base/CoverageGlobalPlanner/set_enforced_path',timeout=2)
                origin=self.pose()
                ns=rospy.get_param('/move_base/local_planner_namespace','/move_base/IGOLocalPlannerROS')
                radius=float(rospy.get_param(ns+'/min_turning_radius',1.23))
                yaw_response=float(rospy.get_param(ns+'/yaw_response',1.))
                if 0<yaw_response<=1:radius/=yaw_response
                geometry=front_swaths(request.length_m,request.width_m,
                    goal_tolerance=rospy.get_param(ns+'/xy_goal_tolerance',.5),
                    lane_spacing=rospy.get_param('~lane_spacing_m',1.),
                    planning_width=rospy.get_param('~planning_width_m',1.),
                    turning_radius=radius,footprint=self.footprint)
            except Exception as exc:
                return response(False,str(exc))
            prepared=request.operation=='prepare'
            self.origin=origin;self.active=not prepared;self.stop.clear();self.reason=''
            self.prepared_geometry=geometry
            self.run_dir=self.output/(time.strftime('%Y%m%d_%H%M%S')+'_'+request.run_id[:8]);self.run_dir.mkdir()
            self.data=dict(state='PREPARED' if prepared else 'PREPARING',active=self.active,run_id=request.run_id,frame_id=self.frame,
                origin=list(origin),length_m=request.length_m,width_m=request.width_m,
                swath_count=len(geometry['swaths']),completed_swaths=0,
                detail='生成前方区域清扫线，记录本次返回起点',started_at=time.time(),
                brush_actuation='manual',pickup_verified=False,completion_meaning='coverage_navigation',
                output=str(self.run_dir))
            self.data.update(reference_frozen=True,transit_count=len(geometry['swaths'])-1,
                completed_transits=0,global_route_source='hybrid_astar_all_segments',
                start_anchor=geometry['start_anchor'],lateral_side='left',
                lane_spacing_m=geometry['lane_spacing_m'],
                planning_width_m=geometry['planning_width_m'],
                actual_lane_spacings_m=geometry['actual_lane_spacings_m'],
                minimum_turning_radius_m=radius,headland_depth_m=geometry['headland_depth_m'],
                headland_lateral_margin_m=geometry['headland_lateral_margin_m'],
                forward_only=False,motion_direction_mode=0,direction_policy='ordinary_auto',
                brush_actuation='ai_cycle' if prepared else 'manual',
                detail='首帧路线及本次返回点已固定' if prepared else self.data['detail'])
            lanes=[transform(lane,self.origin) for lane in geometry['swaths']]
            region=transform(geometry['region'],self.origin)
            (self.run_dir/'plan.json').write_text(json.dumps(dict(geometry,origin=self.origin,frame_id=self.frame,
                swaths_world=lanes,region_world=region,
                transit_endpoints_world=[[a[-1],b[0]] for a,b in zip(lanes,lanes[1:])],
                transit_policy='Ordinary AUTO Hybrid A* for sweep, transfer and return; forward and reverse permitted; corner and endpoints frozen'),ensure_ascii=False,indent=2)+'\n')
            self.preview_swaths(lanes,region)
            self.publish(None)
            if prepared:
                return response(True,'首帧起点、覆盖线及转场端点已固定；尚未发车')
            self.worker=threading.Thread(target=self.execute_coverage,args=(geometry,),daemon=True);self.worker.start()
            return response(True,'区域覆盖已接收；完成后可返回本次起点')

    def preview_swaths(self, lanes, region):
        # Never connect opposing lane headings with a fake straight turn.
        # The actual path is published by Hybrid A* when each goal is planned.
        self.route_pub.publish(self.path([]))
        m=Marker();m.header.frame_id=self.frame;m.header.stamp=rospy.Time.now()
        m.ns='front_region';m.id=0;m.type=Marker.LINE_STRIP;m.action=Marker.ADD;m.pose.orientation.w=1
        m.scale.x=.08;m.color.r=1;m.color.g=.65;m.color.a=1
        m.points=[Point(x=p[0],y=p[1],z=.05) for p in region+[region[0]]]
        lines=Marker();lines.header=m.header;lines.ns='front_swaths';lines.id=0
        lines.type=Marker.LINE_LIST;lines.action=Marker.ADD;lines.pose.orientation.w=1
        # Dim guides show coverage order, never an executable planner path.
        lines.scale.x=.025;lines.color.r=.65;lines.color.g=.75;lines.color.b=.75;lines.color.a=.45
        lines.points=[Point(x=p[0],y=p[1],z=.07) for lane in lanes for p in (lane[0],lane[-1])]
        transfers=Marker();transfers.header=m.header;transfers.ns='front_transit_reference';transfers.id=0
        transfers.type=Marker.LINE_LIST;transfers.action=Marker.ADD;transfers.pose.orientation.w=1
        transfers.scale.x=.035;transfers.color.r=.75;transfers.color.b=1;transfers.color.a=.7
        # Replace the old reverse-transfer dashes with actual forward-turn
        # space. This is a display reserve, not an obstacle ring or hard fence.
        markers=MarkerArray(markers=[m,lines,transfers])
        geometry=getattr(self,'prepared_geometry',{})
        for i,local in enumerate(geometry.get('headlands',[])):
            polygon=transform(local,self.origin)
            reserve=Marker();reserve.header=m.header;reserve.ns='front_headland';reserve.id=i
            reserve.type=Marker.LINE_STRIP;reserve.action=Marker.ADD;reserve.pose.orientation.w=1
            reserve.scale.x=.045;reserve.color.r=1;reserve.color.g=.35;reserve.color.a=.75
            reserve.points=[Point(x=p[0],y=p[1],z=.06) for p in polygon+[polygon[0]]]
            markers.markers.append(reserve)
        # Delete stale lane arrows when a subsequent region has fewer lanes.
        old_count=getattr(self,'preview_lane_count',0)
        for i in range(max(old_count,len(lanes))):
            arrow=Marker();arrow.header=m.header;arrow.ns='front_lane_direction';arrow.id=i
            arrow.type=Marker.ARROW;arrow.action=Marker.ADD if i<len(lanes) else Marker.DELETE
            arrow.pose.orientation.w=1;arrow.scale.x=.08;arrow.scale.y=.18;arrow.scale.z=.18
            arrow.color.g=1;arrow.color.b=1;arrow.color.a=1
            if i<len(lanes):
                x,y,yaw=lanes[i][len(lanes[i])//2]
                arrow.points=[Point(x=x,y=y,z=.1),Point(x=x+.7*math.cos(yaw),y=y+.7*math.sin(yaw),z=.1)]
            markers.markers.append(arrow)
        self.preview_lane_count=len(lanes)
        label=Marker();label.header=m.header;label.ns='front_corner';label.id=0
        label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD;label.pose.orientation.w=1
        label.pose.position=Point(x=self.origin[0],y=self.origin[1],z=.35)
        label.scale.z=.26;label.color.r=label.color.g=label.color.b=label.color.a=1
        label.text='START / %.2fm / GREY: LANES / PURPLE: HYBRID A*'%geometry.get('lane_spacing_m',1.)
        markers.markers.append(label)
        old_extent=Marker();old_extent.header=m.header;old_extent.ns='front_hybrid_extent';old_extent.id=0
        old_extent.action=Marker.DELETE;markers.markers.append(old_extent)
        old_plan=Marker();old_plan.header=m.header;old_plan.ns='front_hybrid_plan';old_plan.id=0
        old_plan.action=Marker.DELETE;markers.markers.append(old_plan)
        self.marker_pub.publish(markers);self.ui_marker_pub.publish(markers)

    def hybrid_plan_seen(self,message):
        if not self.active or self.origin is None or message.header.frame_id!=self.frame:
            return
        actual=Marker();actual.header=message.header;actual.ns='front_hybrid_plan';actual.id=0
        actual.type=Marker.LINE_STRIP;actual.pose.orientation.w=1
        actual.scale.x=.10;actual.color.r=.85;actual.color.g=.2;actual.color.b=1;actual.color.a=1
        actual.action=Marker.ADD if message.poses else Marker.DELETE
        actual.points=[Point(x=p.pose.position.x,y=p.pose.position.y,z=.13) for p in message.poses]
        if not message.poses:
            old_extent=Marker();old_extent.header=message.header;old_extent.ns='front_hybrid_extent';old_extent.id=0
            old_extent.action=Marker.DELETE
            self.ui_marker_pub.publish(MarkerArray(markers=[actual,old_extent]))
            self.route_pub.publish(message)
            with self.lock:self.data.pop('hybrid_planned_body_bounds_relative_m',None)
            return
        ox,oy,a=self.origin;c,s=math.cos(a),math.sin(a);xs=[];ys=[]
        for pose in message.poses:
            p,q=pose.pose.position,pose.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            pc,ps=math.cos(yaw),math.sin(yaw)
            for x,y in self.footprint:
                dx=p.x+pc*x-ps*y-ox;dy=p.y+ps*x+pc*y-oy
                xs.append(c*dx+s*dy);ys.append(-s*dx+c*dy)
        bounds=[min(xs),min(ys),max(xs),max(ys)]
        with self.lock:self.data['hybrid_planned_body_bounds_relative_m']=bounds
        x0,y0,x1,y1=bounds
        polygon=transform([(x0,y0,0),(x1,y0,0),(x1,y1,0),(x0,y1,0),(x0,y0,0)],self.origin)
        box=Marker();box.header=message.header;box.ns='front_hybrid_extent';box.id=0
        box.type=Marker.LINE_STRIP;box.action=Marker.ADD;box.pose.orientation.w=1
        box.scale.x=.04;box.color.r=.8;box.color.b=1;box.color.a=.9
        box.points=[Point(x=p[0],y=p[1],z=.09) for p in polygon]
        self.ui_marker_pub.publish(MarkerArray(markers=[box,actual]))
        self.route_pub.publish(message)

    def follow_swath(self, points, log, generation):
        # Fixed guide supplies rolling destinations only. Hybrid searches on
        # every segment; the guide is never handed directly to IGO.
        self.follow_reference(points,log,state='SWEEPING',direction=0)

    def execute_coverage(self, geometry):
        success=False
        try:
            self.begin_profile()
            lanes=[transform(lane,self.origin) for lane in geometry['swaths']]
            region=transform(geometry['region'],self.origin)
            self.preview_swaths(lanes,region)
            with (self.run_dir/'trajectory.jsonl').open('a') as log:
                for index,lane in enumerate(lanes):
                    if index:
                        self.state('TRANSIT','自动前后档转场进入第%d/%d条清扫线'%(index+1,len(lanes)),current_swath=index+1)
                        self.release_reference();self.arm();self.direction(0,precise=True);self.send(lane[0]);self.wait_goal(log)
                        with self.lock:self.data['completed_transits']=index
                    else:
                        self.data['current_swath']=1
                    self.direction(0)
                    self.state('SWEEPING','沿第%d/%d条清扫线导航'%(index+1,len(lanes)))
                    self.follow_swath(lane,log,(index+1)*1000)
                    with self.lock:self.data['completed_swaths']=index+1
            success=True
        except Exception as exc:
            self.state('CANCELED' if self.stop.is_set() else 'FAILED',self.reason or str(exc))
        finally:
            self.finish_worker('COVERED' if success else None,'区域覆盖导航完成，等待返回步骤')

    def return_to_pose(self,target,log):
        # Use ordinary navigation's AUTO gear selection for the entire return.
        self.release_reference();self.arm();self.direction(0)
        self.send(target);self.wait_goal(log)
        p=self.pose();xy=math.hypot(p[0]-target[0],p[1]-target[1])
        yaw=abs(math.atan2(math.sin(p[2]-target[2]),math.cos(p[2]-target[2])))
        self.data.update(return_position_error_m=xy,return_yaw_error_rad=yaw)
        xy_limit,yaw_limit=self.applied_goal_tolerances
        if xy>xy_limit or yaw>yaw_limit:
            raise RuntimeError('返回动作结束，但未进入本次起点位置/朝向容差')

    def execute_return(self):
        success=False
        try:
            self.begin_profile()
            with (self.run_dir/'trajectory.jsonl').open('a') as log:
                self.return_to_pose(self.origin,log)
                p=self.pose()
                with self.lock:self.data.update(return_position_error_m=math.hypot(p[0]-self.origin[0],p[1]-self.origin[1]))
            success=True
        except Exception as exc:
            self.state('CANCELED' if self.stop.is_set() else 'FAILED',self.reason or str(exc))
        finally:
            self.finish_worker('COMPLETE' if success else None,'区域覆盖及返回起点导航完成')

    def finish_worker(self, state, detail):
        if self.goal_active:self.client.cancel_goal();self.goal_active=False
        try:
            self.release_reference();self.arm()
        except Exception as exc:
            state='FAILED';detail='释放清扫参考路径失败：'+str(exc)
        try:self.restore_profile()
        except Exception as exc:
            state='FAILED';detail='恢复导航参数失败：'+str(exc)
        with self.lock:
            self.active=False;self.data.update(active=False,updated_at=time.time())
            if state:self.data.update(state=state,detail=detail)
        self.publish(None)


if __name__=='__main__':
    rospy.init_node('relative_coverage')
    RelativeCoverage();rospy.spin()
