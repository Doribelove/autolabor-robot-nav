#pragma once
#include <autolabor_coverage/polygon_collision.h>
#include <geometry_msgs/PoseStamped.h>
#include <limits>
#include <string>

namespace autolabor_coverage {
struct OrdinaryPathProgress {size_t phase=0,cursor=0;};
struct OrdinaryCacheCheck {
  bool valid=false;
  size_t nearest=0;
  double distance=0.,heading_error=0.;
  std::string reason="empty";
};
inline double cacheYaw(const geometry_msgs::PoseStamped& p) {
  const auto& q=p.pose.orientation;
  return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
}
inline double cacheAngle(double a) {return std::atan2(std::sin(a),std::cos(a));}

// Keep the selected route while its untravelled part is feasible. The original
// geometry/sequence is returned unchanged so the local planner retains its cusp.
// Obstacles appearing in a travelled prefix cannot invalidate a future route.
inline OrdinaryCacheCheck checkRemainingOrdinaryPath(
    const costmap_2d::Costmap2D& map,const std::vector<geometry_msgs::Point>& footprint,
    const std::vector<geometry_msgs::PoseStamped>& path,
    const geometry_msgs::PoseStamped& start,OrdinaryPathProgress& progress,
    double max_distance=.60,double max_heading=.60,
    double cusp_distance=.2,double cusp_heading=.15,
    double goal_distance=.5,double goal_heading=.3) {
  OrdinaryCacheCheck result;
  if(path.empty()) return result;
  struct Phase {size_t begin,end;};std::vector<Phase> phases;
  size_t begin=0;int gear=0;
  for(size_t i=0;i+1<path.size();++i) {
    const double dx=path[i+1].pose.position.x-path[i].pose.position.x;
    const double dy=path[i+1].pose.position.y-path[i].pose.position.y;
    if(std::hypot(dx,dy)<1e-8) continue;
    const double yaw=cacheYaw(path[i]);const int next=dx*std::cos(yaw)+dy*std::sin(yaw)<0?-1:1;
    if(gear && gear!=next) {phases.push_back({begin,i});begin=i;}
    gear=next;
  }
  phases.push_back({begin,path.size()-1});
  progress.phase=std::min(progress.phase,phases.size()-1);
  const double x=start.pose.position.x,y=start.pose.position.y,yaw=cacheYaw(start);
  const auto& cusp=path[phases[progress.phase].end];
  double phase_length=0.;
  for(size_t i=phases[progress.phase].begin;i<phases[progress.phase].end;++i)
    phase_length+=std::hypot(path[i+1].pose.position.x-path[i].pose.position.x,
                             path[i+1].pose.position.y-path[i].pose.position.y);
  // This advances collision-check progress only, never commands a gear change.
  if(progress.phase+1<phases.size() &&
     std::hypot(cusp.pose.position.x-x,cusp.pose.position.y-y)<=std::min(cusp_distance,.25*phase_length) &&
     std::abs(cacheAngle(cacheYaw(cusp)-yaw))<=cusp_heading) ++progress.phase;
  const auto phase=phases[progress.phase];
  progress.cursor=std::max(phase.begin,std::min(progress.cursor,phase.end));
  size_t lower=progress.cursor;double behind=0.;
  while(lower>phase.begin && behind<max_distance) {
    behind+=std::hypot(path[lower].pose.position.x-path[lower-1].pose.position.x,
                       path[lower].pose.position.y-path[lower-1].pose.position.y);--lower;
  }
  double best=std::numeric_limits<double>::infinity();
  for(size_t i=lower;i<=phase.end;++i) {
    const double distance=std::hypot(path[i].pose.position.x-x,path[i].pose.position.y-y);
    const double heading=std::abs(cacheAngle(cacheYaw(path[i])-yaw));
    const double score=distance+.35*heading;
    if(score<best) {best=score;result.nearest=i;result.distance=distance;result.heading_error=heading;}
  }
  if(result.distance>max_distance || result.heading_error>max_heading) {
    result.reason="pose_deviation";return result;
  }
  // Consuming the final reference sample is not the same as reaching the goal.
  // A lateral/heading miss has no drivable suffix left: the collision-free
  // straight interpolation below cannot prove an Ackermann connection. Search
  // again from the real pose instead of retaining a spent forward-only path.
  if(progress.phase+1==phases.size() && result.nearest+1==path.size() &&
     (result.distance>goal_distance || result.heading_error>goal_heading)) {
    result.reason="terminal_pose_missed";return result;
  }
  PolygonCollision collision(map,footprint);
  if(!collision.clear(x,y,yaw)) {result.reason="current_collision";return result;}
  double radius=0.;for(const auto& p:footprint) radius=std::max(radius,std::hypot(p.x,p.y));
  auto previous=start;
  for(size_t i=result.nearest;i<path.size();++i) {
    const auto& next=path[i];
    const double dx=next.pose.position.x-previous.pose.position.x;
    const double dy=next.pose.position.y-previous.pose.position.y;
    const double da=cacheAngle(cacheYaw(next)-cacheYaw(previous));
    const int steps=std::max(1,int(std::ceil((std::hypot(dx,dy)+radius*std::abs(da))/(.45*map.getResolution()))));
    for(int j=1;j<=steps;++j) {
      const double t=double(j)/steps;
      if(!collision.clear(previous.pose.position.x+t*dx,previous.pose.position.y+t*dy,cacheYaw(previous)+t*da)) {
        result.reason="remaining_collision";return result;
      }
    }
    previous=next;
  }
  progress.cursor=result.nearest;result.valid=true;result.reason="remaining_path_clear";return result;
}
} // namespace autolabor_coverage
