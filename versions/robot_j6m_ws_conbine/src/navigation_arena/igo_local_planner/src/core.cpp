#include "igo_local_planner/core.h"
#include "igo_local_planner/terminal_reference.h"
#include <algorithm>
#include <sstream>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>

namespace igo_local_planner {
namespace {
double clamp(double x,double a,double b) { return std::max(a,std::min(b,x)); }
double sq(double x) { return x*x; }
double wheel_angle(const State& s,const Parameters& p) {
  if(std::isfinite(s.steering)) return s.steering;
  return std::abs(s.v)>1e-8?std::atan(p.wheelbase*s.omega/s.v):0.;
}
bool overlap(const Point* p,size_t count,double x,double y,double half) {
  // SAT for a convex footprint and a closed grid cell, including cell interior.
  for(size_t i=0;i<count;++i) {
    const auto &a=p[i], &b=p[(i+1)%count];
    const double nx=-(b.y-a.y),ny=b.x-a.x;
    double lo=1e100,hi=-1e100;
    for(size_t j=0;j<count;++j) {const auto& q=p[j];double d=q.x*nx+q.y*ny;lo=std::min(lo,d);hi=std::max(hi,d);}
    const double center=x*nx+y*ny,r=half*(std::abs(nx)+std::abs(ny));
    if(center+r<lo-1e-9 || center-r>hi+1e-9) return false;
  }
  return true; // world X/Y axes already tested by the cell bounding box
}
struct Match { double distance=0,yaw=0,arc=0; size_t index=0; };
Match nearest(const State& s,const std::vector<State>& path,const std::vector<double>& arc,
              size_t previous=0) {
  Match best; best.distance=1e100; best.index=previous;
  if(path.size()==1) return {std::hypot(s.x-path[0].x,s.y-path[0].y),path[0].yaw,0,0};
  // Local monotone matching avoids shortcuts at crossing/returning sweep lines.
  for(size_t j=previous;j+1<path.size();++j) {
    if(arc[j]-arc[previous]>2.) break;
    const double dx=path[j+1].x-path[j].x,dy=path[j+1].y-path[j].y;
    const double t=clamp(((s.x-path[j].x)*dx+(s.y-path[j].y)*dy)/(sq(dx)+sq(dy)+1e-15),0,1);
    const double d=std::hypot(s.x-path[j].x-t*dx,s.y-path[j].y-t*dy);
    if(d<best.distance) best={d,angle(path[j].yaw+t*angle(path[j+1].yaw-path[j].yaw)),
                              arc[j]+t*(arc[j+1]-arc[j]),j};
  }
  return best;
}
Control sampled(const std::vector<double>& u,double time,const Parameters& p) {
  const double f=clamp(time/(p.horizon/(p.knots-1)),0,p.knots-1.);
  const int a=int(f),b=std::min(a+1,p.knots-1);const double t=f-a;
  return {(1-t)*u[2*a]+t*u[2*b],(1-t)*u[2*a+1]+t*u[2*b+1]};
}
bool sweep(const State& a,const State& b,const Grid& grid,const std::vector<Point>& polygon,
           double radius,double* soft) {
  // Bound displacement of every footprint point, including the front brush.
  const double motion=std::hypot(b.x-a.x,b.y-a.y)+radius*std::abs(angle(b.yaw-a.yaw));
  const int n=std::max(1,int(std::ceil(motion/(.45*grid.resolution))));
  double maximum=0;
  for(int i=1;i<=n;++i) {
    const double t=double(i)/n;
    State s=a;s.x+=t*(b.x-a.x);s.y+=t*(b.y-a.y);s.yaw=angle(a.yaw+t*angle(b.yaw-a.yaw));
    double c=0;if(!grid.footprint(s,polygon,&c)) return false;maximum=std::max(maximum,c);
  }
  if(soft) *soft=maximum;
  return true;
}
// Integrate every queued activation boundary, including short requests that
// begin and end between two optimizer samples. Midpoint-only selection loses
// those physical pulses and can hide movement in the stopping continuation.
bool delayed_step(State& state,double begin,double duration,
                  const std::vector<std::pair<double,Control>>& queue,size_t& applied,
                  const Parameters& p,const Grid& grid,const std::vector<Point>& polygon,
                  double radius,double* soft=nullptr) {
  const double end=begin+duration;double t=begin,maximum=0.;
  while(t<end-1e-12) {
    while(applied+1<queue.size() && queue[applied+1].first+p.command_delay<=t+1e-12) ++applied;
    double until=end;
    if(applied+1<queue.size()) until=std::min(until,queue[applied+1].first+p.command_delay);
    if(until<=t+1e-12) {++applied;continue;}
    const auto next=Optimizer::predict(state,queue[applied].second,until-t,p);
    double obstacle=0;
    if(!sweep(state,next,grid,polygon,radius,&obstacle)) return false;
    maximum=std::max(maximum,obstacle);state=next;t=until;
  }
  if(soft) *soft=maximum;
  return true;
}
struct Evaluation { double score=1e100;std::vector<State> path;Control first; double omega=0;bool valid=false; };
double approach_speed(double distance,const Parameters& p) {
  // v * delay + v^2/(2*a) fits in the remaining distance. Aim inside, rather
  // than at the outer edge of, the existing positional goal tolerance.
  const double remaining=std::max(0.,distance-std::min(.2,.4*p.xy_tolerance));
  const double ad=p.deceleration*p.stopping_delay;
  return std::max(0.,std::sqrt(ad*ad+2*p.deceleration*remaining)-ad);
}
Control approach(Control u,const State& s,const State& goal,double remaining,const Parameters& p) {
  // Heading-infeasible parking approaches still need room to manoeuvre.
  // Exact coverage orientations are not silently relaxed to accept a stop.
  if(remaining>2*p.xy_tolerance || !p.goal_yaw_required ||
     std::abs(angle(s.yaw-goal.yaw))<=p.yaw_tolerance) {
    const double limit=approach_speed(remaining,p);
    // A distance-only ceiling below the identified actuation deadband cannot
    // complete an Ackermann heading correction. Leave that manoeuvre to the
    // bounded rollout, including its complete stopping continuation.
    if(p.goal_yaw_required && std::abs(angle(s.yaw-goal.yaw))>p.yaw_tolerance &&
       limit<p.speed_deadband) return u;
    u.v=clamp(u.v,-limit,limit);
  }
  return u;
}
Evaluation evaluate(const std::vector<double>& u,const State& start,const State& command_start,
                    const std::vector<TimedCommand>& pending,double now,double request_dt,
                    const std::vector<State>& ref,const std::vector<double>& arc,
                    const Grid& grid,const std::vector<Point>& polygon,const Parameters& p,
                    bool terminal,bool geometric=false,bool prefer_forward=false) {
  Evaluation out;State s=start,requested=command_start;double score=0,t=0,radius=0;
  std::vector<std::pair<double,Control>> queue;
  queue.reserve(pending.size()+size_t(std::ceil(p.horizon/.2))+4);
  out.path.reserve(size_t(std::ceil(p.horizon/.2))+3);
  const Control measured{start.v,std::tan(wheel_angle(start,p))/p.wheelbase};
  queue.push_back({-1e6,measured});
  for(const auto& item:pending)
    queue.push_back({item.time-now,item.command});
  size_t applied=0;
  for(auto q:polygon) radius=std::max(radius,std::hypot(q.x,q.y));
  size_t index=0;out.path.push_back(s);double last_progress=0;
  while(t<p.horizon-1e-9) {
    const double dt=std::min(t==0?p.period:.2,p.horizon-t);
    Control control=sampled(u,t,p);
    if(geometric) {
      const auto projection=nearest(s,ref,arc,index);
      const double limit=std::abs(ref[projection.index].v);
      control.v=clamp(control.v,-limit,limit);
    }
    if(terminal) {
      const auto match=nearest(s,ref,arc,index);
      const double remaining=std::max(arc.back()-match.arc,std::hypot(s.x-ref.back().x,s.y-ref.back().y));
      control=approach(control,s,ref.back(),remaining,p);
    }
    // Remove sustained non-propulsive commands from the candidate domain, not
    // from feedback or collision prediction. Zero/braking remains available;
    // emitted requests still ramp through small speeds with the existing slew
    // bounds. Raising the physical deadband instead would hide real motion.
    if(std::abs(control.v)>1e-6 && p.drive_speed_floor>0.) {
      const double limit=control.v>0?p.forward:p.reverse;
      const double floor=std::min(p.drive_speed_floor,limit);
      control.v=std::copysign(std::max(std::abs(control.v),floor),control.v);
    }
    // The speed setpoint and the predicted physical speed are different while
    // braking. Applying the weak physical brake rate to the setpoint as well
    // creates a feedback staircase and substantially lengthens the real stop.
    auto command_limits=p;command_limits.deceleration=p.acceleration;
    const double slew_dt=t==0?request_dt:dt;
    State command=Optimizer::advance(requested,control,slew_dt,command_limits);
    // A request can reach zero before delayed wheel odometry does. Wait for
    // that physical zero crossing before requesting the opposite gear.
    if(s.v*command.v<0 && std::abs(s.v)>2*p.velocity_resolution)
      command=Optimizer::advance(requested,{0,std::tan(wheel_angle(requested,p))/p.wheelbase},slew_dt,command_limits);
    requested=command;
    const Control setpoint{command.v,std::abs(command.v)>1e-9?command.omega/command.v:0};
    queue.push_back({t,setpoint});
    State next=s;double obstacle=0;
    if(!delayed_step(next,t,dt,queue,applied,p,grid,polygon,radius,&obstacle)) {
      // Infeasible samples can guide the distribution towards longer feasible
      // prefixes, but are NEVER eligible for an output command.
      out.score=1e6+1000.*(p.horizon-t);return out;
    }
    if(t==0) {out.first=setpoint;out.omega=command.omega;}
    const auto match=nearest(next,ref,arc,index);index=match.index;last_progress=match.arc;
    double heading=angle(next.yaw-match.yaw);
    if(p.overwrite_orientation && next.v<0) heading=angle(heading+M_PI);
    score+=dt*(p.path_weight*sq(match.distance)+p.heading_weight*sq(heading)+
               p.obstacle_weight*sq(obstacle/252.)+.04*sq(next.omega)+.02*sq(next.v-s.v)+
               p.steering_weight*sq((next.steering-wheel_angle(s,p))/dt));
    // Score progress throughout the rollout as well as at its last sample.
    // A manoeuvre that waits now and drives only near the horizon must not
    // keep winning every control tick and indefinitely postpone departure.
    score+=dt*p.progress_weight*std::max(0.,arc.back()-match.arc)/p.horizon;
    if(prefer_forward && next.v<0) score+=dt*2.*std::abs(next.v);
    s=next;t+=dt;out.path.push_back(s);
  }
  score-=p.progress_weight*last_progress;
  if(terminal) {
    const auto& goal=ref.back();double distance=std::hypot(s.x-goal.x,s.y-goal.y);
    if(geometric) {
      const auto match=nearest(s,ref,arc,index);
      score+=7.*(arc.back()-match.arc)+5.*sq(match.distance)+3.*sq(angle(s.yaw-match.yaw));
    } else score+=7.*sq(distance)+(p.goal_yaw_required?3.*sq(angle(s.yaw-goal.yaw)):0.);
    score+=8.*sq(s.v);
  }
  // Flush requests already in flight, even when the predicted chassis is
  // momentarily stationary at the horizon. A queued request may still launch it.
  queue.push_back({p.horizon,{0,std::tan(wheel_angle(s,p))/p.wheelbase}});
  for(double delay=0;delay<p.command_delay-1e-9;) {
    const double dt=std::min(.1,p.command_delay-delay);
    State next=s;
    if(!delayed_step(next,p.horizon+delay,dt,queue,applied,p,grid,polygon,radius)) {
      out.score=1e6+std::abs(s.v)*1000.;return out;
    }
    s=next;delay+=dt;
  }
  // stopping_delay is a TOTAL stop-response allowance, not another transport
  // delay in addition to the queue above.
  const double remaining_delay=std::max(0.,p.stopping_delay-p.command_delay);
  for(double delay=0;delay<remaining_delay-1e-9 && std::abs(s.v)>1e-6;) {
    const double dt=std::min(.1,remaining_delay-delay);
    State next=s;
    next.x+=s.v*std::cos(s.yaw+.5*s.omega*dt)*dt;
    next.y+=s.v*std::sin(s.yaw+.5*s.omega*dt)*dt;
    next.yaw=angle(s.yaw+s.omega*dt);
    if(!sweep(s,next,grid,polygon,radius,nullptr)) {out.score=1e6+std::abs(s.v)*1000.;return out;}
    s=next;delay+=dt;
  }
  while(std::abs(s.v)>1e-6) {
    const double dt=std::min(.1,std::abs(s.v)/p.deceleration);
    Control stop{0,std::tan(wheel_angle(s,p))/p.wheelbase};
    auto braking=p;braking.speed_time_constant=0;braking.steering_time_constant=0;
    State next=Optimizer::predict(s,stop,dt,braking);
    if(!sweep(s,next,grid,polygon,radius,nullptr)) {out.score=1e6+std::abs(s.v)*1000.;return out;}
    s=next;
  }
  out.valid=true;out.score=score;return out;
}
std::vector<double> seed(const State& start,const std::vector<State>& path,
                         const std::vector<double>& arc,const Parameters& p,int gear,bool terminal,bool geometric=false) {
  std::vector<double> u(2*p.knots);State s=start;size_t index=0;
  for(int k=0;k<p.knots;++k) {
    const auto m=nearest(s,path,arc,index);index=m.index;
    const double look=.7+std::abs(s.v)*.5;
    size_t j=index;while(j+1<path.size() && arc[j]<m.arc+look) ++j;
    double dx=path[j].x-s.x,dy=path[j].y-s.y;
    const double lateral=-std::sin(s.yaw)*dx+std::cos(s.yaw)*dy;
    double curvature=clamp(2*lateral/(p.yaw_response*std::max(.15,sq(dx)+sq(dy))),-1/p.radius,1/p.radius);
    double speed=gear>0?p.forward:-p.reverse;
    if(geometric) speed=std::copysign(std::min(std::abs(speed),std::abs(path[m.index].v)),speed);
    if(terminal) {
      const double remaining=std::max(arc.back()-m.arc,std::hypot(s.x-path.back().x,s.y-path.back().y));
      speed=approach({speed,curvature},s,path.back(),remaining,p).v;
    }
    u[2*k]=speed;u[2*k+1]=curvature;
    s=Optimizer::predict(s,{speed,curvature},p.horizon/(p.knots-1),p);
  }
  return u;
}
// In a terminal manoeuvre, both directions may follow the same geometric
// tangent while the final body orientation remains fixed. Re-score that term
// after the original bounded/collision-checked rollout; dynamics are unchanged.
void manoeuvre_score(Evaluation& e,const std::vector<State>& ref,
                     const std::vector<double>& arc,const Parameters& p) {
  if(!e.valid || !p.overwrite_orientation) return;
  size_t index=0;double t=0;
  for(size_t i=1;i<e.path.size();++i) {
    const auto& s=e.path[i];const auto m=nearest(s,ref,arc,index);index=m.index;
    const double body=angle(s.yaw-m.yaw),back=angle(body+M_PI);
    const double old=s.v<0?back:body;
    const double dt=std::min(i==1?p.period:.2,p.horizon-t);t+=dt;
    e.score+=dt*p.heading_weight*(std::min(sq(body),sq(back))-sq(old));
  }
}
std::vector<std::vector<double>> manoeuvre_seeds(const Parameters& p,int first) {
  std::vector<std::vector<double>> result;
  // Coherent gear/steering phases retain their cusps before stochastic search.
  for(double speed:{.3,.5}) for(int cut:{2,4,6})
    for(double side:{-1.,1.}) for(double finish:{-1.,1.}) {
      std::vector<double> u(2*p.knots);
      for(int k=0;k<p.knots;++k) {
        const int gear=k<cut?first:-first;
        u[2*k]=k==cut?0:(gear>0?std::min(p.forward,speed):-p.reverse);
        u[2*k+1]=(k<cut?side:finish)/p.radius;
      }result.push_back(std::move(u));
    }
  for(double speed:{.3,.5}) for(int cut:{2,3}) for(double side:{-1.,1.}) {
    std::vector<double> u(2*p.knots);
    const int second=p.knots-1-cut;
    for(int k=0;k<p.knots;++k) {
      const int gear=(k<cut||k>=second)?first:-first;
      u[2*k]=(k==cut||k==second)?0:(gear>0?std::min(p.forward,speed):-p.reverse);
      u[2*k+1]=(k<cut||k>=second?side:-side)/p.radius;
    }result.push_back(std::move(u));
    // The middle forward/reverse leg may need an S-shaped lateral shift.
    for(int k=cut+1;k<second;++k)
      if(k>=(cut+second)/2) result.back()[2*k+1]*=-1;
  }
  return result;
}
} // namespace
std::string Optimizer::terminalStatus(const State& s) const {
  std::ostringstream o;o<<"{\"phases\":"<<terminal_stages_.size()<<",\"phase\":"<<terminal_stage_;
  if(!terminal_stages_.empty()) {
    const auto& phase=terminal_stages_[terminal_stage_];const auto& end=phase.back();double remaining=0;
    for(size_t i=terminal_cursor_+1;i<phase.size();++i) remaining+=std::hypot(phase[i].x-phase[i-1].x,phase[i].y-phase[i-1].y);
    o<<",\"cursor\":"<<terminal_cursor_<<",\"points\":"<<phase.size()<<",\"remaining\":"<<remaining
     <<",\"end_x\":"<<end.x<<",\"end_y\":"<<end.y<<",\"end_yaw\":"<<end.yaw
     <<",\"distance\":"<<std::hypot(s.x-end.x,s.y-end.y)<<",\"yaw_error\":"<<std::abs(angle(s.yaw-end.yaw));
  }
  o<<"}";return o.str();
}
double angle(double x) { return std::atan2(std::sin(x),std::cos(x)); }
void Grid::prepare() {
  integral.assign((width+1)*(height+1),0);
  for(unsigned y=0;y<height;++y) {
    unsigned row=0;
    for(unsigned x=0;x<width;++x) {
      row+=blocked(x,y);integral[(y+1)*(width+1)+x+1]=integral[y*(width+1)+x+1]+row;
    }
  }
}
bool Grid::blocked(int x,int y) const {
  if(x<0||y<0||x>=int(width)||y>=int(height)) return true;
  unsigned c=cells[y*width+x];return c==254 || (c==255 && unknown_obstacle);
}
bool Grid::footprint(const State& s,const std::vector<Point>& polygon,double* cost) const {
  if(polygon.size()<3 || width==0 || height==0 ||
     !std::isfinite(resolution) || resolution<=0 || !std::isfinite(origin_x+origin_y) ||
     cells.size()!=size_t(width)*height || integral.size()!=(size_t(width)+1)*(size_t(height)+1) ||
     width>=unsigned(std::numeric_limits<int>::max()) || height>=unsigned(std::numeric_limits<int>::max()) ||
     !std::isfinite(s.x+s.y+s.yaw)) return false;
  // Most footprints have four vertices. Avoid a heap allocation for every
  // swept pose; retain arbitrary polygon sizes and the identical SAT check.
  std::array<Point,17> local;
  std::vector<Point> large;
  if(polygon.size()+1>local.size()) large.resize(polygon.size()+1);
  Point* world=large.empty()?local.data():large.data();size_t count=0;
  const double c=std::cos(s.yaw),sn=std::sin(s.yaw);
  double xmin=1e100,xmax=-1e100,ymin=1e100,ymax=-1e100;
  for(auto p:polygon) {
    if(!std::isfinite(p.x+p.y)) return false;
    Point q{s.x+c*p.x-sn*p.y,s.y+sn*p.x+c*p.y};world[count++]=q;
    xmin=std::min(xmin,q.x);xmax=std::max(xmax,q.x);ymin=std::min(ymin,q.y);ymax=std::max(ymax,q.y);
  }
  const double gx0=(xmin-origin_x)/resolution,gx1=(xmax-origin_x)/resolution;
  const double gy0=(ymin-origin_y)/resolution,gy1=(ymax-origin_y)/resolution;
  if(!(gx0>=0 && gy0>=0 && gx1<double(width) && gy1<double(height))) return false;
  const int x0=int(std::floor(gx0)),x1=int(std::floor(gx1));
  const int y0=int(std::floor(gy0)),y1=int(std::floor(gy1));
  if(x0<0||y0<0||x1>=int(width)||y1>=int(height)) return false;
  const unsigned stride=width+1;
  const auto sum=integral[(y1+1)*stride+x1+1]+integral[y0*stride+x0]-
                 integral[y0*stride+x1+1]-integral[(y1+1)*stride+x0];
  if(sum) for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x)
    if(blocked(x,y) && overlap(world,count,origin_x+(x+.5)*resolution,origin_y+(y+.5)*resolution,resolution*.5)) return false;
  if(cost) {
    *cost=0;
    world[count++]={s.x,s.y};
    for(size_t i=0;i<count;++i) {const auto& p=world[i];
      const int x=int((p.x-origin_x)/resolution),y=int((p.y-origin_y)/resolution);
      if(x>=0&&y>=0&&x<int(width)&&y<int(height)) *cost=std::max(*cost,double(std::min<int>(cells[y*width+x],252)));
    }
  }
  return true;
}
State Optimizer::advance(const State& s,Control u,double dt,const Parameters& p) {
  State n=s;
  const double lo=(p.allow_reverse && p.direction<=0)?-p.reverse:0;
  const double hi=p.direction>=0?p.forward:0;
  // A gear change first reaches zero. Never jump across zero in one command.
  u.v=clamp(u.v,lo,hi);if(s.v*u.v<0) u.v=0;
  const double acceleration=std::abs(u.v)<std::abs(s.v)?std::min(p.acceleration,p.deceleration):p.acceleration;
  n.v=clamp(u.v,s.v-acceleration*dt,s.v+acceleration*dt);
  // Brake along a curve slowly enough to respect BOTH yaw acceleration and
  // minimum radius. Clipping yaw after aggressive linear braking violates the
  // yaw acceleration bound and is especially visible at a reversing cusp.
  const double minimum_speed=p.radius*std::max(0.,std::abs(s.omega)-p.angular_acceleration*dt);
  if(std::abs(n.v)<minimum_speed && std::abs(s.v)>1e-9)
    n.v=std::copysign(std::min(std::abs(s.v),minimum_speed),s.v);
  double limit=std::min(p.angular,std::abs(n.v)/p.radius);
  const double maximum_angle=std::atan(p.wheelbase/p.radius);
  const double previous_angle=wheel_angle(s,p);
  const double angle_lo=std::max(-maximum_angle,previous_angle-p.steering_rate*dt);
  const double angle_hi=std::min(maximum_angle,previous_angle+p.steering_rate*dt);
  const double omega_lo=std::max(-p.angular,s.omega-p.angular_acceleration*dt);
  const double omega_hi=std::min(p.angular,s.omega+p.angular_acceleration*dt);
  auto curvature_interval=[&](double velocity,double& low,double& high) {
    if(angle_lo>angle_hi) return false;
    low=std::tan(angle_lo)/p.wheelbase;high=std::tan(angle_hi)/p.wheelbase;
    if(std::abs(velocity)<1e-9) return omega_lo<=0 && omega_hi>=0;
    low=std::max(low,std::min(omega_lo/velocity,omega_hi/velocity));
    high=std::min(high,std::max(omega_lo/velocity,omega_hi/velocity));
    return low<=high;
  };
  double low=0,high=0;
  bool feasible=curvature_interval(n.v,low,high);
  if(!feasible && curvature_interval(s.v,low,high)) {
    // When accelerating/braking on a curve, preserve wheel-rate AND yaw-rate
    // bounds by reducing the velocity change, rather than snapping the wheels.
    double valid=s.v,invalid=n.v;
    for(int i=0;i<40;++i) {
      const double mid=.5*(valid+invalid);
      if(curvature_interval(mid,low,high)) valid=mid;else invalid=mid;
    }
    n.v=valid;feasible=curvature_interval(n.v,low,high);
  }
  if(feasible) {
    if(std::abs(n.v)<1e-9) {
      n.omega=0;n.steering=previous_angle;
    } else {
      const double curvature=clamp(u.curvature,low,high);
      n.omega=n.v*curvature;n.steering=std::atan(p.wheelbase*curvature);
    }
  } else {
    // An already inconsistent measured state can lie outside the configured
    // envelope. Retain geometric limits, as before, while returning to it.
    n.omega=clamp(n.v*clamp(u.curvature,-1/p.radius,1/p.radius),-limit,limit);
    n.omega=clamp(n.omega,s.omega-p.angular_acceleration*dt,s.omega+p.angular_acceleration*dt);
    n.omega=clamp(n.omega,-limit,limit);
    n.steering=std::abs(n.v)>1e-9?std::atan(p.wheelbase*n.omega/n.v):previous_angle;
  }
  // M2 Twist conversion holds the physical wheel for |v| <= 1e-4 and
  // |omega| <= 1e-2. Numerical near-zero requests must not secretly steer the
  // optimizer's command history while the real driver keeps its old wheel.
  if(std::abs(n.v)<=1e-4 && std::abs(s.v)<=acceleration*dt+1e-12 &&
     std::abs(s.omega)<=p.angular_acceleration*dt+1e-12) {
    n.v=0.;n.omega=0.;n.steering=previous_angle;
  }
  const double yaw_mid=s.yaw+.5*n.omega*dt;
  n.x+=n.v*std::cos(yaw_mid)*dt;n.y+=n.v*std::sin(yaw_mid)*dt;n.yaw=angle(s.yaw+n.omega*dt);
  return n;
}
State Optimizer::predict(const State& s,Control command,double dt,const Parameters& p) {
  const double v_alpha=p.speed_time_constant>0?-std::expm1(-dt/p.speed_time_constant):1.;
  const double steering_alpha=p.steering_time_constant>0?-std::expm1(-dt/p.steering_time_constant):1.;
  const double measured_angle=wheel_angle(s,p);
  const double requested_angle=std::abs(command.v)>1e-9?
    std::atan(p.wheelbase*command.curvature):measured_angle;
  const double response_angle=measured_angle+steering_alpha*(requested_angle-measured_angle);
  State actuator=s;actuator.omega=s.v*std::tan(measured_angle)/p.wheelbase;
  // A new guide gear/stop request cannot erase commands already in flight.
  // These limits describe the observed physical actuator, not new requests.
  auto physical=p;physical.direction=0;physical.allow_reverse=true;
  physical.forward=std::max({p.forward,s.v,command.v,0.});
  physical.reverse=std::max({p.reverse,-s.v,-command.v,0.});
  // A new radius/yaw limit does not physically recenter a wheel or erase an
  // older steering request. Keep the observed/in-flight envelope until the
  // actuator has slewed back; this does not loosen any NEW command bound.
  const double existing_curvature=std::max(std::abs(std::tan(measured_angle)/p.wheelbase),
                                            std::abs(command.curvature));
  if(existing_curvature>1e-9) physical.radius=std::min(p.radius,1./existing_curvature);
  physical.angular=std::max({p.angular,std::abs(actuator.omega),std::abs(command.v*command.curvature)});
  const double effective_v=std::abs(command.v)<p.speed_deadband?0.:command.v;
  State next=advance(actuator,{s.v+v_alpha*(effective_v-s.v),std::tan(response_angle)/p.wheelbase},dt,physical);
  // A nonzero request can still move the steering actuator while translation
  // lies in the optional deadband. A true zero request keeps holding the wheel.
  if(effective_v==0 && std::abs(command.v)>1e-4 && std::abs(next.v)<1e-9) {
    const double maximum=std::atan(p.wheelbase/physical.radius);
    next.steering=clamp(response_angle,std::max(-maximum,measured_angle-p.steering_rate*dt),
                       std::min(maximum,measured_angle+p.steering_rate*dt));
  }
  next.omega*=p.yaw_response;
  next.x=s.x+next.v*std::cos(s.yaw+.5*next.omega*dt)*dt;
  next.y=s.y+next.v*std::sin(s.yaw+.5*next.omega*dt)*dt;
  next.yaw=angle(s.yaw+next.omega*dt);
  return next;
}
void Optimizer::reset(bool actuators) {
  warm_.clear();warm_horizon_=0;terminal_stages_.clear();terminal_stage_=terminal_cursor_=0;
  if(actuators) {has_command_=false;pending_commands_.clear();last_command_time_=last_solve_time_=std::numeric_limits<double>::quiet_NaN();}
}
void Optimizer::commitCommand(Control command,const Parameters& p,double now) {
  if(!std::isfinite(now) || !std::isfinite(command.v) || !std::isfinite(command.curvature)) {
    reset();return;
  }
  if(std::isfinite(last_command_time_) && now<last_command_time_) reset();
  command_state_.v=command.v;command_state_.omega=command.v*command.curvature;
  if(std::abs(command.v)>1e-9) command_state_.steering=std::atan(p.wheelbase*command.curvature);
  has_command_=std::isfinite(command_state_.steering);
  last_command_time_=now;
  if(!pending_commands_.empty() && now==pending_commands_.back().time)
    pending_commands_.back().command=command;
  else pending_commands_.push_back({now,command});
  // Keep the hold command immediately before the delay window as well as
  // all newer requests. Two seconds also covers dynamic delay adjustment.
  size_t first=0;
  while(first+1<pending_commands_.size() && pending_commands_[first+1].time<now-2.) ++first;
  if(first) pending_commands_.erase(pending_commands_.begin(),pending_commands_.begin()+first);
}
Result Optimizer::solve(const State& start,const std::vector<State>& incoming,const Grid& grid,
                        const std::vector<Point>& polygon,const Parameters& requested,bool terminal,double monotonic_time,
                        const std::function<double()>& output_clock) {
  const auto begin=std::chrono::steady_clock::now();Result result;
  auto p=requested;
  auto ref=incoming;
  const bool automatic_clock=std::isnan(monotonic_time);
  const double now=automatic_clock?virtual_time_:monotonic_time;
  if(automatic_clock && std::isfinite(requested.period) && requested.period>0) virtual_time_+=requested.period;
  if(std::isfinite(last_command_time_) && (now<last_command_time_ ||
      now-last_command_time_>std::max(.5,3*requested.period))) reset();
  const double request_dt=std::isfinite(last_solve_time_)?
    std::max(0.,now-last_solve_time_):requested.period;
  last_solve_time_=now;
  // Validate arithmetic inputs before geometric sampling or grid index casts.
  const auto finite=[](std::initializer_list<double> values) {
    for(double value:values) if(!std::isfinite(value)) return false;
    return true;
  };
  bool valid=finite({p.wheelbase,p.radius,p.forward,p.reverse,p.angular,
    p.acceleration,p.angular_acceleration,p.period,p.horizon,p.deceleration,
    p.stopping_delay,p.steering_rate,p.steering_weight,p.command_delay,
    p.speed_time_constant,p.steering_time_constant,p.yaw_response,p.velocity_resolution,p.speed_deadband,p.drive_speed_floor,
    p.xy_tolerance,p.yaw_tolerance,p.lookahead,p.path_weight,p.heading_weight,
    p.obstacle_weight,p.progress_weight,p.mean_rate,p.variance_rate,p.elite_fraction,
    now,request_dt,grid.resolution,grid.origin_x,grid.origin_y,start.x,start.y,start.yaw,start.v,start.omega}) &&
    (std::isfinite(start.steering)||std::isnan(start.steering)) &&
    !ref.empty() && polygon.size()>=3 && p.knots>=2 && p.samples>=4 && p.iterations>=1 &&
    p.direction>=-1 && p.direction<=1 && p.worker_threads>=1 && p.worker_threads<=6 && p.radius>0 && p.wheelbase>0 &&
    p.forward>=0 && p.reverse>=0 && p.angular>0 && p.acceleration>0 && p.angular_acceleration>0 &&
    p.period>0 && p.horizon>=p.period && p.steering_rate>0 && p.deceleration>0 &&
    p.stopping_delay>=0 && p.command_delay>=0 && p.command_delay<=p.stopping_delay &&
    p.speed_time_constant>=0 && p.steering_time_constant>=0 && p.yaw_response>0 && p.yaw_response<=1 &&
    p.velocity_resolution>=0 && p.speed_deadband>=0 && p.speed_deadband<=.3 &&
    p.drive_speed_floor>=0 && p.drive_speed_floor<=.5 && p.xy_tolerance>0 && p.yaw_tolerance>0 && p.lookahead>0 &&
    p.path_weight>=0 && p.heading_weight>=0 && p.obstacle_weight>=0 && p.progress_weight>=0 &&
    p.steering_weight>=0 && p.mean_rate>0 && p.mean_rate<=1 && p.variance_rate>=0 &&
    p.variance_rate<=1 && p.elite_fraction>0 && p.elite_fraction<=1 &&
    grid.resolution>0 && grid.width>0 && grid.height>0 &&
    grid.width<unsigned(std::numeric_limits<int>::max()) && grid.height<unsigned(std::numeric_limits<int>::max()) &&
    grid.cells.size()==size_t(grid.width)*grid.height &&
    grid.integral.size()==(size_t(grid.width)+1)*(size_t(grid.height)+1);
  for(const auto& v:ref) valid=valid&&finite({v.x,v.y,v.yaw});
  for(const auto& v:polygon) valid=valid&&finite({v.x,v.y});
  if(!valid || !grid.footprint(start,polygon)) {
    reset(false);result.reason="invalid input or current footprint in collision";return result;
  }
  const double goal_dx=ref.back().x-start.x,goal_dy=ref.back().y-start.y;
  const bool short_reverse=p.direction==0 && p.allow_reverse &&
    std::hypot(goal_dx,goal_dy)<=std::max(2.,1.5*p.radius) &&
    std::cos(start.yaw)*goal_dx+std::sin(start.yaw)*goal_dy<0 &&
    std::abs(-std::sin(start.yaw)*goal_dx+std::cos(start.yaw)*goal_dy)<=p.xy_tolerance &&
    std::abs(angle(start.yaw-ref.back().yaw))<=p.yaw_tolerance;
  const bool prefer_forward=p.direction==0 && p.allow_reverse && !short_reverse;
  if(short_reverse) {
    terminal_stages_.clear();terminal_stage_=terminal_cursor_=0;
    p.overwrite_orientation=false;
    for(auto& point:ref) point.yaw=ref.back().yaw;
  }
  std::vector<double> configuration={p.radius,p.wheelbase,p.yaw_response,p.angular,
    p.forward,p.reverse,p.acceleration,p.deceleration,p.stopping_delay,p.command_delay,
    p.speed_time_constant,p.steering_time_constant,p.speed_deadband,p.drive_speed_floor,p.steering_rate,p.xy_tolerance,p.yaw_tolerance,
    grid.resolution,double(p.direction),double(p.allow_reverse),double(p.goal_yaw_required),double(p.overwrite_orientation)};
  for(auto point:polygon) {configuration.push_back(point.x);configuration.push_back(point.y);}
  if(p.forward==0 && p.reverse==0 && terminal_configuration_.size()==configuration.size()) {
    configuration[4]=terminal_configuration_[4];configuration[5]=terminal_configuration_[5];
  }
  if(configuration!=terminal_configuration_) {
    terminal_stages_.clear();terminal_stage_=terminal_cursor_=0;warm_.clear();
    terminal_configuration_=configuration;
  }
  if(prefer_forward) p.overwrite_orientation=false;
  const bool backward_cruise=!terminal && prefer_forward &&
    std::cos(start.yaw)*goal_dx+std::sin(start.yaw)*goal_dy<0;
  // A task-supplied guide may cross a sensed obstacle. Generate local curved
  // seeds using the existing collision-checked Dubins/Reeds-Shepp helper;
  // no grid search or replacement of the task's global guide is involved.
  const bool reference_obstructed=p.direction==0 && p.allow_reverse &&
    std::any_of(ref.begin(),ref.end(),[&](const State& q){return !grid.footprint(q,polygon);});
  const bool parking=terminal && std::hypot(goal_dx,goal_dy)<2*p.radius/p.yaw_response;
  bool geometric=false;
  if(!short_reverse && !ref.empty() && p.direction==0 && p.allow_reverse &&
     (p.goal_yaw_required || backward_cruise) && (parking || backward_cruise || reference_obstructed || !terminal_stages_.empty())) {
    const auto goal=ref.back();
    if(!terminal_stages_.empty() && (std::hypot(goal.x-terminal_goal_.x,goal.y-terminal_goal_.y)>(terminal?.05:p.lookahead) ||
        std::abs(angle(goal.yaw-terminal_goal_.yaw))>(terminal?.05:.5))) {
      terminal_stages_.clear();terminal_stage_=terminal_cursor_=0;warm_.clear();
    }
    const double dx=goal.x-start.x,dy=goal.y-start.y;
    const bool difficult=reference_obstructed || std::abs(angle(start.yaw-goal.yaw))>p.yaw_tolerance ||
                         std::abs(-std::sin(start.yaw)*dx+std::cos(start.yaw)*dy)>p.xy_tolerance ||
                         std::cos(start.yaw)*dx+std::sin(start.yaw)*dy<0;
    const auto cusp_yaw=[](const std::vector<State>& phase) {
      return std::min(.3,std::max(.05,.5*std::abs(angle(phase.back().yaw-phase.front().yaw))));
    };
    if(!terminal_stages_.empty() && (!terminal || std::abs(start.v)<.05)) {
      const auto& active=terminal_stages_[terminal_stage_];
      const bool final_phase=terminal_stage_+1==terminal_stages_.size();
      double remaining=0;
      for(size_t i=terminal_cursor_+1;i<active.size();++i)
        remaining+=std::hypot(active[i].x-active[i-1].x,active[i].y-active[i-1].y);
      const bool phase_missed=std::hypot(start.x-active.back().x,start.y-active.back().y)>=.15 ||
        std::abs(angle(start.yaw-active.back().yaw))>=cusp_yaw(active);
      const bool no_drive=!has_command_ || std::abs(command_state_.v)<=std::max(2*p.velocity_resolution,p.speed_deadband);
      const bool replan=final_phase?
        (std::hypot(dx,dy)>p.xy_tolerance || std::abs(angle(start.yaw-goal.yaw))>p.yaw_tolerance):
        (no_drive && phase_missed);
      // A complete short first phase can fit inside this distance while its
      // nearest point is still the origin. It must be replannable at cursor
      // zero too; otherwise a stationary solution retains that phase forever.
      if(remaining<=2*p.xy_tolerance && replan) {
        terminal_stages_.clear();terminal_stage_=terminal_cursor_=0;warm_.clear();
      }
    }
    if(terminal_stages_.empty() && difficult && p.forward>0 && p.reverse>0) {
      auto routes=terminalReferences(start,goal,grid,polygon,p);
      if(routes.empty() && reference_obstructed && !terminal) {
        // Find a nearby clear rejoin seed when the horizon endpoint lies on
        // a cone. These offsets are local candidates, never global targets.
        for(double look:{3.,5.,8.}) {
          size_t join=0;double length=0.;
          while(join+1<ref.size() && length<look) {
            length+=std::hypot(ref[join+1].x-ref[join].x,ref[join+1].y-ref[join].y);++join;
          }
          for(double offset:{-.8,.8,-1.2,1.2,-1.6,1.6}) {
            State candidate=ref[join];candidate.x-=offset*std::sin(candidate.yaw);candidate.y+=offset*std::cos(candidate.yaw);
            if(!grid.footprint(candidate,polygon)) continue;
            auto detours=terminalReferences(start,candidate,grid,polygon,p);
            if(!detours.empty() && (routes.empty() || detours.front().score<routes.front().score)) routes=std::move(detours);
          }
          if(!routes.empty()) break;
        }
      }
      if(!routes.empty()) {terminal_stages_=routes.front().stages;terminal_stage_=terminal_cursor_=0;
        terminal_goal_=goal;warm_.clear();}
    }
    if(!terminal_stages_.empty()) {
      auto& stage=terminal_stages_[terminal_stage_];
      const auto end=stage.back();
      if(terminal_stage_+1<terminal_stages_.size() && std::hypot(start.x-end.x,start.y-end.y)<.15 && std::abs(angle(start.yaw-end.yaw))<cusp_yaw(stage) && std::abs(start.v)<.05) {
        ++terminal_stage_;terminal_cursor_=0;warm_.clear();
      }
      const auto& active=terminal_stages_[terminal_stage_];
      double nearest_distance=1e100,walk=0;size_t next_cursor=terminal_cursor_;
      for(size_t i=terminal_cursor_;i<active.size();++i) {
        if(i>terminal_cursor_) walk+=std::hypot(active[i].x-active[i-1].x,active[i].y-active[i-1].y);
        if(walk>2.) break;
        double distance=std::hypot(start.x-active[i].x,start.y-active[i].y);
        if(distance<nearest_distance) {nearest_distance=distance;next_cursor=i;}
      }
      terminal_cursor_=next_cursor;
      const bool stopped_off_reference=std::abs(start.v)<.05 &&
        (nearest_distance>std::max(.05,p.xy_tolerance) ||
         std::abs(angle(start.yaw-active[terminal_cursor_].yaw))>std::max(.05,std::min(p.yaw_tolerance,2*p.xy_tolerance/p.radius)));
      bool clear=nearest_distance<.9 && !stopped_off_reference;
      for(size_t i=terminal_cursor_;clear && i<active.size();++i) clear=grid.footprint(active[i],polygon);
      if(clear) {
        ref.assign(active.begin()+terminal_cursor_,active.end());geometric=true;terminal=true;
        p.direction=active.back().v>0?1:-1;p.overwrite_orientation=false;
        if(terminal_stage_+1<terminal_stages_.size()) {
          p.goal_yaw_required=true;p.xy_tolerance=.05;p.yaw_tolerance=cusp_yaw(active);
          if(std::hypot(start.x-active.back().x,start.y-active.back().y)<.15 && std::abs(angle(start.yaw-active.back().yaw))<p.yaw_tolerance) p.forward=p.reverse=0;
        }
      } else {terminal_stages_.clear();terminal_stage_=terminal_cursor_=0;warm_.clear();}
    }
  }
  const double dx=ref.empty()?0:ref.back().x-start.x,dy=ref.empty()?0:ref.back().y-start.y;
  const bool manoeuvre=terminal && !ref.empty() && p.direction==0 && p.allow_reverse &&
    p.forward>0 && p.reverse>0 && std::hypot(dx,dy)<2*p.radius &&
    (std::abs(-std::sin(start.yaw)*dx+std::cos(start.yaw)*dy)>p.xy_tolerance ||
     (p.goal_yaw_required && std::abs(angle(start.yaw-ref.back().yaw))>p.yaw_tolerance));
  if(manoeuvre) {
    p.horizon=std::max(p.horizon,8.);
    // Longer physical lookahead, bounded total optimisation work.
    p.samples=std::min(p.samples,24);p.iterations=std::min(p.iterations,2);
  }
  if(warm_horizon_!=p.horizon) warm_.clear();
  warm_horizon_=p.horizon;
  std::vector<double> arc(ref.size(),0);
  for(size_t i=1;i<ref.size();++i) arc[i]=arc[i-1]+std::hypot(ref[i].x-ref[i-1].x,ref[i].y-ref[i-1].y);
  Evaluation best;std::vector<double> best_u;
  State command_start=has_command_?command_state_:start;
  if(!has_command_) {
    command_start.omega=start.v*std::tan(wheel_angle(start,p))/p.wheelbase;
    command_start.steering=wheel_angle(start,p);command_state_=command_start;
  }
  command_start.x=start.x;command_start.y=start.y;command_start.yaw=start.yaw;
  // An external reversal invalidates the previous actuator request history.
  if(command_start.v*start.v<0 && std::abs(start.v)>2*p.velocity_resolution) {
    command_start=start;command_start.omega=start.v*std::tan(wheel_angle(start,p))/p.wheelbase;
  }
  auto evaluate_only=[&](const std::vector<double>& u) {
    auto e=evaluate(u,start,command_start,pending_commands_,now,request_dt,ref,arc,grid,polygon,p,terminal,geometric,prefer_forward);
    if(manoeuvre) manoeuvre_score(e,ref,arc,p);
    return e;
  };
  auto collect=[&](const std::vector<double>& u,Evaluation&& e) {
    ++result.evaluations;const double score=e.score;
    if(e.valid && e.score<best.score) {best=std::move(e);best_u=u;}return score;
  };
  auto consider=[&](const std::vector<double>& u) {
    return collect(u,evaluate_only(u));
  };
  std::vector<int> gears;
  if(p.direction>=0) gears.push_back(1);
  if(p.direction<=0 && p.allow_reverse && p.reverse>0) gears.push_back(-1);
  std::normal_distribution<double> normal(0,1);
  for(int gear:gears) {
    auto mean=seed(start,ref,arc,p,gear,terminal,geometric);
    double initial=consider(mean);
    // A short reversing phase needs an early drive pulse followed by a stop.
    // Continuous-speed seeds overshoot it; independent knot noise seldom
    // produces the coherent pulse, leaving zero as the best sampled control.
    // These are ordinary candidates with the same actuator, swept-footprint
    // and stopping-tail evaluation, never a command override.
    const double pulse_speed=std::min(gear>0?p.forward:p.reverse,
                                     std::max(p.drive_speed_floor,2*p.speed_deadband));
    const double pulse_distance=pulse_speed*p.stopping_delay+
                                pulse_speed*pulse_speed/(2*p.deceleration);
    if(terminal && geometric && pulse_speed>0 &&
       arc.back()<=std::max(2*p.xy_tolerance,2*pulse_distance)) {
      const auto pulse_shape=mean;
      for(int drive_knots=1;drive_knots<p.knots;++drive_knots) {
        auto pulse=pulse_shape;
        for(int k=0;k<p.knots;++k) pulse[2*k]=k<drive_knots?gear*pulse_speed:0.;
        const double value=consider(pulse);
        if(value<initial) {initial=value;mean=std::move(pulse);}
      }
    }
    // Distinct local detour seeds keep a straight reference from trapping the
    // distribution at a symmetric obstacle. The global path itself is untouched.
    for(double side:{-1.,1.}) {
      auto detour=mean;
      for(int k=0;k<p.knots;++k) {
        const double f=double(k)/(p.knots-1);
        detour[2*k+1]=side*(f<.5?1.:-1.)/p.radius;
      }
      double value=consider(detour);if(value<initial) {initial=value;mean=detour;}
    }
    // A single full-speed seed is a poor starting distribution when the M2
    // needs a long braking distance. Include coherent slower approaches;
    // random independent knot noise rarely creates one over the whole horizon.
    for(double scale:{.5,.25}) {
      auto limits=p;limits.forward*=scale;limits.reverse*=scale;
      auto slow=seed(start,ref,arc,limits,gear,terminal,geometric);
      double value=consider(slow);if(value<initial) {initial=value;mean=slow;}
      for(double side:{-1.,1.}) {
        auto detour=slow;
        for(int k=0;k<p.knots;++k)
          detour[2*k+1]=side*(double(k)/(p.knots-1)<.5?1.:-1.)/p.radius;
        value=consider(detour);if(value<initial) {initial=value;mean=detour;}
      }
    }
    if(manoeuvre) for(const auto& mixed:manoeuvre_seeds(p,gear)) {
      const double value=consider(mixed);if(value<initial) {initial=value;mean=mixed;}
    }
    if(warm_.size()==mean.size()) {
      std::vector<double> shifted(mean.size());
      for(int k=0;k<p.knots;++k) {auto u=sampled(warm_,k*p.horizon/(p.knots-1)+p.period,p);shifted[2*k]=u.v;shifted[2*k+1]=u.curvature;}
      if(consider(shifted)<initial) mean=shifted;
    }
    std::vector<double> variance(mean.size());
    for(size_t d=0;d<mean.size();++d) variance[d]=(d%2)?sq(.38/p.radius):sq(gear>0?.38:.22);
    for(int it=0;it<p.iterations;++it) {
      std::vector<std::vector<double>> population(p.samples,mean);
      std::vector<double> scores(p.samples);std::vector<int> order(p.samples);
      std::vector<Evaluation> evaluations(p.samples);
      for(int i=0;i<p.samples;++i) {
        // Independent Gaussian coordinates. Do not clamp samples before the
        // natural-gradient update: the bounded rollout is the objective map.
        for(size_t d=0;d<mean.size();++d) population[i][d]+=std::sqrt(variance[d])*normal(rng_);
        order[i]=i;
      }
      // RNG and reductions stay in original sample order. Workers only read
      // this coherent snapshot and write their own result, never ROS or RNG.
      #ifdef _OPENMP
      #pragma omp parallel for schedule(static) num_threads(p.worker_threads) if(p.worker_threads>1)
      #endif
      for(int i=0;i<p.samples;++i) evaluations[i]=evaluate_only(population[i]);
      for(int i=0;i<p.samples;++i) scores[i]=collect(population[i],std::move(evaluations[i]));
      std::stable_sort(order.begin(),order.end(),[&](int a,int b){return scores[a]<scores[b];});
      const int elite=std::max(1,int(p.samples*p.elite_fraction));
      if(scores[order[0]]>=1e99) break;
      // Gaussian IGO Euler step in (mean, diagonal variance) coordinates.
      // Rank utility is uniform on the best quantile, normalized to sum 1.
      // Tied ranks receive their mean utility, preventing arbitrary movement
      // on a flat objective (including equally infeasible trajectories).
      std::vector<double> weights(p.samples,0);
      for(int a=0;a<p.samples;) {
        int b=a+1;while(b<p.samples && scores[order[b]]==scores[order[a]]) ++b;
        double w=double(std::max(0,std::min(b,elite)-a))/(elite*(b-a));
        for(int j=a;j<b;++j) weights[order[j]]=w;
        a=b;
      }
      for(size_t d=0;d<mean.size();++d) {
        double dm=0,dv=0;
        for(int i=0;i<p.samples;++i) {double delta=population[i][d]-mean[d];dm+=weights[i]*delta;dv+=weights[i]*(delta*delta-variance[d]);}
        mean[d]+=p.mean_rate*dm;
        variance[d]=clamp(variance[d]+p.variance_rate*dv,sq(d%2?.025:.025),sq(d%2?1/p.radius:p.forward+p.reverse));
      }
      consider(mean);
    }
  }
  // A stop trajectory is a candidate in the same optimizer, never an extra
  // external command gate. If no feasible control exists, report failure to move_base.
  std::vector<double> stop(2*p.knots,0);consider(stop);
  // Braking along the measured wheel angle can remain feasible beside an
  // obstacle even when straightening the wheels during braking would collide.
  const double held_curvature=std::tan(wheel_angle(start,p))/p.wheelbase;
  for(int k=0;k<p.knots;++k) stop[2*k+1]=held_curvature;
  consider(stop);
  for(double curvature:{-1/p.radius,1/p.radius}) {
    for(int k=0;k<p.knots;++k) stop[2*k+1]=curvature;
    consider(stop);
  }
  // Actual emission spacing includes computation. Sampling uses call-to-call
  // spacing; final evaluation uses the output clock, not start-last_commit
  // (which would lose every solve's CPU time and recreate a slow ramp).
  if(!automatic_clock && output_clock && best.valid) {
    const double output_time=output_clock();
    if(!std::isfinite(output_time) || output_time<now) {
      reset();result.reason="non-monotonic output clock";return result;
    }
    State emitted_start=start;
    std::vector<State> prefix{start};
    double radius=0;for(const auto& q:polygon) radius=std::max(radius,std::hypot(q.x,q.y));
    const Control measured{start.v,std::tan(wheel_angle(start,p))/p.wheelbase};
    size_t held=0;
    std::vector<std::pair<double,Control>> queued{{-std::numeric_limits<double>::infinity(),measured}};
    for(const auto& item:pending_commands_) queued.push_back({item.time,item.command});
    bool prefix_clear=true;
    for(double t=now;t<output_time-1e-9;) {
      const double dt=std::min(.02,output_time-t);
      if(!delayed_step(emitted_start,t,dt,queued,held,p,grid,polygon,radius)) {prefix_clear=false;break;}
      prefix.push_back(emitted_start);t+=dt;
    }
    if(!prefix_clear) {
      reset(false);result.reason="in-flight motion intersects an obstacle before output";return result;
    }
    const double actual_dt=std::isfinite(last_command_time_)?
      std::max(0.,output_time-last_command_time_):p.period;
    auto final=evaluate(best_u,emitted_start,command_start,pending_commands_,output_time,actual_dt,
                        ref,arc,grid,polygon,p,terminal,geometric,prefer_forward);++result.evaluations;
    if(manoeuvre) manoeuvre_score(final,ref,arc,p);
    if(!final.valid) {
      // Reuse the optimizer's existing stopping candidates, with exactly the
      // same final-time response and collision checks. Never emit a stale path.
      for(double curvature:{std::tan(wheel_angle(emitted_start,p))/p.wheelbase,0.}) {
        std::vector<double> braking(2*p.knots,0.);
        for(int k=0;k<p.knots;++k) braking[2*k+1]=curvature;
        auto trial=evaluate(braking,emitted_start,command_start,pending_commands_,output_time,actual_dt,
                            ref,arc,grid,polygon,p,terminal,geometric,prefer_forward);++result.evaluations;
        if(trial.valid && (!final.valid || trial.score<final.score)) {final=trial;best_u=braking;}
      }
    }
    best=final;
    if(best.valid) {
      prefix.insert(prefix.end(),best.path.begin()+1,best.path.end());best.path=std::move(prefix);
    }
  }
  result.valid=best.valid;
  if(best.valid) {
    result.command=best.first;result.omega=best.omega;result.cost=best.score;result.trajectory=best.path;warm_=best_u;
    // Standalone fixed-step users preserve their historical automatic commit.
    // ROS callers supply a monotonic clock and commit after the Twist is ready.
    if(automatic_clock) commitCommand(best.first,requested,now);
  }
  else {reset(false);result.reason="no collision-free Ackermann rollout including stopping tail";}
  result.elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  return result;
}
} // namespace igo_local_planner
