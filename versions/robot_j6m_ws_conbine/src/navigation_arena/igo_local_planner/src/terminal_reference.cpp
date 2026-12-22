#include "igo_local_planner/terminal_reference.h"
#include "igo_local_planner/reeds_shepp.h"
#include <algorithm>
#include <cmath>
namespace igo_local_planner { namespace {
struct Segment { double length,curvature; };
double positive(double v) { v=std::fmod(v,2*M_PI);return v<0?v+2*M_PI:v; }
State move(State s,double distance,double curvature) {
  if(std::abs(curvature)<1e-9) { s.x+=distance*std::cos(s.yaw);s.y+=distance*std::sin(s.yaw); }
  else { double t=s.yaw+distance*curvature;s.x+=(std::sin(t)-std::sin(s.yaw))/curvature;
    s.y+=(-std::cos(t)+std::cos(s.yaw))/curvature;s.yaw=angle(t); }
  return s;
}
bool make(const State& start,const State& goal,const std::vector<Segment>& segments,
          const Grid& grid,const std::vector<Point>& fp,const Parameters& p,ReferenceRoute& route) {
  // Reject the existing reverse-distance budget before geometric sampling.
  // Use the same segment order and zero-length rule as the full traversal.
  double reverse=0;
  for(const auto& segment:segments) {
    if(std::abs(segment.length)<1e-8) continue;
    if(segment.length<0) reverse+=std::abs(segment.length);
    if(reverse>1.5*p.radius) return false;
  }
  State s=start;int previous=0;double maximum=0;
  for(auto point:fp) maximum=std::max(maximum,std::hypot(point.x,point.y));
  for(auto u:segments) {
    if(std::abs(u.length)<1e-8) continue;
    const int gear=u.length>0?1:-1;
    if(gear<0 && !p.allow_reverse) return false;
    if(previous!=gear) {
      route.stages.push_back({s});route.score+=previous?1.5:0;previous=gear;
    }
    s.v=gear;route.stages.back().back().v=gear;
    const double speed=std::min(gear>0?p.forward:p.reverse,
                      std::abs(u.curvature)>1e-9?p.angular*p.yaw_response/std::abs(u.curvature):1e6);
    if(speed<=0) return false;
    route.length+=std::abs(u.length);
    if(gear<0) route.reverse+=std::abs(u.length);
    route.score+=std::abs(u.length)/speed;
    const double count=std::ceil(std::abs(u.length)*(1+maximum*std::abs(u.curvature))/(.4*grid.resolution));
    if(!std::isfinite(count) || count>std::numeric_limits<int>::max()) return false;
    const int n=std::max(1,int(count));
    for(int i=0;i<n;++i) {
      s=move(s,u.length/n,u.curvature);s.v=gear;
      if(!grid.footprint(s,fp)) return false;
      route.stages.back().push_back(s);
    }
  }
  if(route.stages.empty() || route.reverse>1.5*p.radius) return false;
  if(std::hypot(s.x-goal.x,s.y-goal.y)>1e-5 || std::abs(angle(s.yaw-goal.yaw))>1e-5) return false;
  // Keep final reverse corrections available, while preferring forward docking.
  if(previous<0) route.score+=1.5;
  // Curvature changes, not another terminal-stop controller, set the speed
  // envelope. The optimizer retains its existing final-approach braking law.
  for(auto& stage:route.stages) {
    const double direction=stage.back().v>0?1.:-1.;
    std::vector<double> arc(stage.size(),0),speed(stage.size(),direction>0?p.forward:p.reverse);
    for(size_t i=1;i<stage.size();++i) {
      const double ds=std::hypot(stage[i].x-stage[i-1].x,stage[i].y-stage[i-1].y);
      arc[i]=arc[i-1]+ds;
      if(ds>1e-8) {
        const double curvature=std::abs(angle(stage[i].yaw-stage[i-1].yaw))/ds;
        if(curvature>1e-8) speed[i-1]=std::min(speed[i-1],p.angular*p.yaw_response/curvature);
      }
    }
    if(stage.size()>1) speed.back()=speed[stage.size()-2];
    for(size_t i=0;i<stage.size();++i) {
      double bound=speed[i];
      for(size_t j=i+1;j<stage.size();++j) if(speed[j]<bound) {
        const double ad=p.deceleration*p.stopping_delay;
        const double allowed=std::max(speed[j],std::sqrt(ad*ad+speed[j]*speed[j]+2*p.deceleration*(arc[j]-arc[i]))-ad);
        bound=std::min(bound,allowed);
      }
      stage[i].v=direction*bound;
    }
  }
  return true;
}
std::vector<std::vector<Segment>> dubins(const State& s,const State& g,double r) {
  std::vector<std::vector<Segment>> result;
  for(int a:{-1,1}) for(int b:{-1,1}) {
    Point cs{s.x-a*r*std::sin(s.yaw),s.y+a*r*std::cos(s.yaw)};
    Point cg{g.x-b*r*std::sin(g.yaw),g.y+b*r*std::cos(g.yaw)};
    const double dx=cg.x-cs.x,dy=cg.y-cs.y,d=std::hypot(dx,dy);
    if(d>1e-8 && std::abs((b-a)*r)<=d) {
      const double phi=std::atan2(dy,dx)-std::asin((b-a)*r/d);
      result.push_back({{r*positive(a*(phi-s.yaw)),a/r},{std::sqrt(std::max(0.,d*d-(b-a)*(b-a)*r*r)),0},
                        {r*positive(b*(g.yaw-phi)),b/r}});
    }
    if(a==b && d>1e-8 && d<=4*r) for(int side:{-1,1}) {
      const double h=std::sqrt(std::max(0.,4*r*r-.25*d*d));
      Point cm{(cs.x+cg.x)/2-side*h*dy/d,(cs.y+cg.y)/2+side*h*dx/d};
      const double first=std::atan2(cm.y-cs.y,cm.x-cs.x)+a*M_PI/2;
      const double last=std::atan2(cg.y-cm.y,cg.x-cm.x)-a*M_PI/2;
      result.push_back({{r*positive(a*(first-s.yaw)),a/r},{r*positive(-a*(last-first)),-a/r},
                        {r*positive(a*(g.yaw-last)),a/r}});
    }
  }
  return result;
}
} // namespace
std::vector<ReferenceRoute> terminalReferences(const State& start,const State& goal,
 const Grid& grid,const std::vector<Point>& fp,const Parameters& p) {
  std::vector<ReferenceRoute> routes;
  // This helper is callable independently of Optimizer::solve.
  if(!std::isfinite(p.radius) || p.radius<=0 || !std::isfinite(p.yaw_response) ||
     p.yaw_response<=0 || p.yaw_response>1 || !std::isfinite(p.forward) || p.forward<0 ||
     !std::isfinite(p.reverse) || p.reverse<0 || !std::isfinite(p.angular) || p.angular<=0 ||
     !std::isfinite(grid.resolution) || grid.resolution<=0 ||
     p.worker_threads<1 || p.worker_threads>6 ||
     !grid.footprint(start,fp) || !grid.footprint(goal,fp)) return routes;
  // Use positions inside the existing acceptance region for short parking
  // manoeuvres. The requested body yaw and the caller's goal stay unchanged.
  std::vector<State> docking_goals{goal};
  if(std::hypot(start.x-goal.x,start.y-goal.y)<2*p.radius/p.yaw_response) {
    const double offset=.5*p.xy_tolerance;
    for(double side:{-1.,1.}) for(double axis:{0.,M_PI/2}) {
      State docking=goal;
      docking.x+=side*offset*std::cos(goal.yaw+axis);
      docking.y+=side*offset*std::sin(goal.yaw+axis);
      if(grid.footprint(docking,fp)) docking_goals.push_back(docking);
    }
  }
  // The accepted heading is a region too. Exact-centre yaw can introduce a
  // tiny reversing cusp even when a short forward arc reaches the existing
  // position/yaw tolerances. Sample inside that region without changing the
  // caller's requested goal or success test.
  if(p.goal_yaw_required && p.xy_tolerance>=.3 && std::hypot(start.x-goal.x,start.y-goal.y)<2*p.radius/p.yaw_response) {
    for(double side:{-1.,1.}) for(double along:{-.5,0.,.5}) {
      State docking=goal;docking.yaw=angle(goal.yaw+side*.75*p.yaw_tolerance);
      docking.x+=along*p.xy_tolerance*std::cos(goal.yaw);
      docking.y+=along*p.xy_tolerance*std::sin(goal.yaw);
      if(grid.footprint(docking,fp)) docking_goals.push_back(docking);
    }
  }
  struct Job {State goal;std::vector<Segment> curve;ReferenceRoute route;bool valid=false;};
  std::vector<Job> jobs;
  for(const auto& docking_goal:docking_goals) for(double scale:{1.,1.2,1.5}) {
    const double r=p.radius/p.yaw_response*scale;
    auto curves=dubins(start,docking_goal,r);
    for(double docking:{0.,.7}) {
      State before=docking_goal;before.x-=docking*std::cos(goal.yaw);before.y-=docking*std::sin(goal.yaw);
      for(const auto& rs:allReedsSheppPaths(start.x,start.y,start.yaw,before.x,before.y,before.yaw,r)) {
        std::vector<Segment> curve;
        for(int i=0;i<5;++i) {
          double k=rs.types[i]==ReedsSheppSegmentType::LEFT?1/r:
                   (rs.types[i]==ReedsSheppSegmentType::RIGHT?-1/r:0);
          curve.push_back({rs.lengths[i]*r,k});
        }
        if(docking>0) curve.push_back({docking,0});
        curves.push_back(curve);
      }
    }
    for(auto& curve:curves) jobs.push_back({docking_goal,std::move(curve),{},false});
  }
  #ifdef _OPENMP
  #pragma omp parallel for schedule(dynamic, 4) num_threads(p.worker_threads) if(p.worker_threads>1)
  #endif
  for(size_t i=0;i<jobs.size();++i) {
    auto& job=jobs[i];job.valid=make(start,job.goal,job.curve,grid,fp,p,job.route);
  }
  // Preserve insertion order, including ties, before the original sort.
  for(auto& job:jobs) if(job.valid) routes.push_back(std::move(job.route));
  std::sort(routes.begin(),routes.end(),[](const ReferenceRoute& a,const ReferenceRoute& b){return a.score<b.score;});
  return routes;
}
}
