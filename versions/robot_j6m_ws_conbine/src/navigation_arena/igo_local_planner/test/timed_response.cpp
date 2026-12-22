// Offline API contract tests. No ROS, publishers, devices, sleep or wall clock.
#include "igo_local_planner/core.h"
#include "igo_local_planner/directed_reference.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using namespace igo_local_planner;
namespace {
void require(bool value,const std::string& reason) {
  if(!value) throw std::runtime_error(reason);
}
struct Fixture {
  Parameters p;
  State state{0,0,0,0,0,0};
  Grid grid;
  std::vector<Point> footprint{{1.32,.5},{1.32,-.5},{-.62,-.5},{-.62,.5}};
  std::vector<State> reference;
  Fixture() {
    p.forward=1.7;p.radius=1.23;p.direction=1;p.allow_reverse=false;
    p.samples=8;p.iterations=1;p.knots=6;p.horizon=2.;
    p.command_delay=.2;
    grid.width=grid.height=600;grid.resolution=.1;
    grid.origin_x=grid.origin_y=-30;grid.cells.assign(360000,0);grid.prepare();
    for(int i=0;i<=60;++i) reference.push_back({i*.2,0,0,0,0,0});
  }
  Result solve(Optimizer& o,double observation,double output) {
    return o.solve(state,reference,grid,footprint,p,false,observation,[output](){return output;});
  }
};
void valid(const Result& r) {require(r.valid,"expected valid: "+r.reason);}
void short_reversing_phase_requires_travel() {
  std::vector<State> path{{0,0,0},{-.1,0,0},{-.2,0,0},{-.3,0,0},{0,0,0},{1,0,0}};
  const auto phases=directedPhases(path);require(phases.size()==2,"two direction phases");
  const double tolerance=cuspPositionTolerance(path,phases[0],.2);
  require(std::abs(tolerance-.075)<1e-9,"short cusp cannot use final .5 m tolerance");
  require(.3>tolerance && .06<tolerance,"reverse start is not completion; endpoint approach is");
}
void bounded(const Result& r,Control previous,double dt,const Parameters& p) {
  const double omega0=previous.v*previous.curvature;
  require(std::isfinite(r.command.v)&&std::isfinite(r.omega),"non-finite output");
  require(std::abs(r.command.v-previous.v)<=p.acceleration*dt+1e-6,"request linear slew exceeds elapsed OUTPUT interval");
  require(std::abs(r.omega-omega0)<=p.angular_acceleration*dt+1e-6,"request angular slew exceeds elapsed OUTPUT interval");
  require(std::abs(r.omega)<=p.angular+1e-6,"request yaw cap");
  require(std::abs(r.omega)<=std::abs(r.command.v)/p.radius+1e-6,"request curvature cap");
}
double travel(const Result& r) {
  double out=0;
  for(size_t i=1;i<r.trajectory.size();++i)
    out+=std::hypot(r.trajectory[i].x-r.trajectory[i-1].x,r.trajectory[i].y-r.trajectory[i-1].y);
  return out;
}
void irregular_output_intervals() {
  Fixture f;Optimizer o(17);Control previous{.3,0};double last=100.;
  o.commitCommand(previous,f.p,last);
  for(double now:{100.01,100.04,100.16,100.23,100.25,100.36}) {
    auto r=f.solve(o,now,now);valid(r);bounded(r,previous,now-last,f.p);
    o.commitCommand(r.command,f.p,now);previous=r.command;last=now;
  }
  require(previous.v>.7,"timestamps must not repeatedly restart the startup ramp from zero feedback");
}
void no_commit_does_not_advance_ramp() {
  Fixture f;Optimizer o(17);o.commitCommand({.3,0},f.p,100.);
  for(int i=0;i<4;++i) {
    auto r=f.solve(o,100.025,100.025);valid(r);bounded(r,{.3,0},.025,f.p);
  }
  // A speculative solve is not a chassis command. Repeated same-time solves
  // cannot accumulate four acceleration increments.
}
void solve_work_does_not_reduce_10hz_request_slew() {
  Fixture f;Optimizer o(17);Control previous{0,0};double last=100.0;
  o.commitCommand(previous,f.p,last);
  for(int i=0;i<7;++i) {
    const double observation=100.03+i*.1,output=observation+.07;
    auto r=f.solve(o,observation,output);valid(r);bounded(r,previous,output-last,f.p);
    o.commitCommand(r.command,f.p,output);previous=r.command;last=output;
  }
  require(previous.v>1.0,"70 ms solve work must not turn a 10 Hz ramp into 30 ms increments");
}
void output_jitter_is_rate_bounded() {
  Fixture f;Optimizer o(17);Control previous{.2,0};double last=100.07;
  o.commitCommand(previous,f.p,last);
  const std::vector<std::pair<double,double>> times{{100.10,100.17},{100.20,100.21},{100.30,100.37},{100.40,100.41}};
  for(auto time:times) {
    auto r=f.solve(o,time.first,time.second);valid(r);bounded(r,previous,time.second-last,f.p);
    o.commitCommand(r.command,f.p,time.second);previous=r.command;last=time.second;
  }
}
void soft_reset_keeps_inflight_request() {
  Fixture f;Optimizer kept(17),cleared(17);
  kept.commitCommand({.6,0},f.p,100.);cleared.commitCommand({.6,0},f.p,100.);
  kept.reset(false);cleared.reset(true);
  f.p.forward=f.p.reverse=0;
  auto a=f.solve(kept,100.19,100.19),b=f.solve(cleared,100.19,100.19);valid(a);valid(b);
  require(travel(a)>1e-5,"new goal/cache reset erased already issued motion");
  require(travel(b)<1e-9,"full reset failed to forget old actuator requests");
}
void invalid_input_does_not_discard_uncommitted_physical_history() {
  Fixture f;Optimizer o(17);o.commitCommand({.6,0},f.p,100.);
  const double resolution=f.grid.resolution;f.grid.resolution=0;
  require(!f.solve(o,100.10,100.10).valid,"invalid grid accepted");
  f.grid.resolution=resolution;f.p.forward=f.p.reverse=0;
  auto r=f.solve(o,100.19,100.19);valid(r);
  require(travel(r)>1e-5,"invalid speculative solve silently erased old actuator request");
}
void short_queued_pulse_is_not_skipped() {
  Fixture f;Optimizer o(17);f.p.forward=f.p.reverse=0;
  o.commitCommand({.6,0},f.p,10.00);
  o.commitCommand({0,0},f.p,10.02);
  auto r=f.solve(o,10.02,10.02);valid(r);
  // +.6 arrives at 10.20; zero arrives at 10.22. Midpoint sampling of the
  // entire .1-.3 prediction interval can otherwise erase this real 20 ms pulse.
  require(travel(r)>1e-6,"20 ms already-issued positive pulse disappeared from prediction");
}
void tightened_radius_does_not_snap_existing_wheel() {
  Fixture f;const double old_radius=1.23;
  State s{0,0,0,.6,.6/old_radius,std::atan(f.p.wheelbase/old_radius)};
  f.p.radius=3.;f.p.angular=.2;f.p.direction=-1;f.p.forward=0;
  auto next=Optimizer::predict(s,{.6,1/old_radius},.1,f.p);
  require(std::abs(next.steering-s.steering)<1e-9,"new radius instantaneously recentered actual wheel");
  require(next.v>0,"new gear erased old positive physical command");
  require(std::abs(next.omega-s.omega)<1e-9,"new yaw cap erased already executing yaw rate");
  auto stopped=Optimizer::predict(s,{0,0},.1,f.p);
  require(std::abs(stopped.steering-s.steering)<=f.p.steering_rate*.1+1e-9,"braking teleported wheel after limit change");
}
void backward_clock_clears_old_requests() {
  Fixture f;Optimizer o(17);o.commitCommand({.6,0},f.p,100.);f.p.forward=f.p.reverse=0;
  auto r=f.solve(o,99.9,99.9);valid(r);
  require(travel(r)<1e-9,"old-clock pending request survived time reversal");
}
void legacy_invalid_period_recovers() {
  Fixture f;Optimizer o(17);const double period=f.p.period;
  f.p.period=std::numeric_limits<double>::quiet_NaN();
  auto bad=o.solve(f.state,f.reference,f.grid,f.footprint,f.p,false);
  require(!bad.valid,"NaN period accepted");
  f.p.period=period;
  auto good=o.solve(f.state,f.reference,f.grid,f.footprint,f.p,false);
  valid(good);
}
void twenty_hz_parallel_output_slew() {
  Fixture f;Optimizer o(17);f.p.period=.05;f.p.worker_threads=3;
  f.p.speed_deadband=.12;Control previous{0,0};double last=100.;
  o.commitCommand(previous,f.p,last);
  for(int i=0;i<14;++i) {
    const double now=100.02+i*.05,output=now+.03;
    auto r=f.solve(o,now,output);valid(r);bounded(r,previous,output-last,f.p);
    o.commitCommand(r.command,f.p,output);previous=r.command;last=output;
  }
  require(previous.v>1.0,"20 Hz reintroduced low-speed startup stall");
}
void drive_floor_preserves_request_ramp_and_stop() {
  Fixture f;Optimizer o(17);f.p.period=.05;f.p.drive_speed_floor=.22;
  f.p.speed_deadband=.12;Control previous{0,0};double last=100.;
  o.commitCommand(previous,f.p,last);
  for(int i=1;i<=8;++i) {
    double now=100.+i*.05;auto r=f.solve(o,now,now);valid(r);
    bounded(r,previous,now-last,f.p);
    if(i==1) require(r.command.v<=.100001,"drive floor bypassed startup slew");
    o.commitCommand(r.command,f.p,now);previous=r.command;last=now;
  }
  require(previous.v>.22,"effective drive candidate did not leave low-speed band");
  f.p.forward=f.p.reverse=0;
  for(int i=1;i<=12;++i) {
    double now=last+.05;auto r=f.solve(o,now,now);valid(r);bounded(r,previous,.05,f.p);
    o.commitCommand(r.command,f.p,now);previous=r.command;last=now;
  }
  require(std::abs(previous.v)<1e-9,"drive floor interfered with requested zero speed");
}
void drive_floor_retains_small_physical_motion() {
  Fixture f;f.p.speed_deadband=.12;f.p.drive_speed_floor=.22;
  f.p.speed_time_constant=.5;State s{0,0,0,.19,0,0};
  const auto predicted=Optimizer::predict(s,{.19,0},.2,f.p);
  require(predicted.x>.03 && predicted.v>.18,"drive candidate floor hid sub-floor physical motion");
}
}
int main() {
  const std::vector<std::pair<std::string,std::function<void()>>> tests{
    {"short_reverse_requires_travel",short_reversing_phase_requires_travel},
    {"irregular_output_intervals",irregular_output_intervals},
    {"uncommitted_solves_keep_request_ramp",no_commit_does_not_advance_ramp},
    {"10hz_with_70ms_solve_time",solve_work_does_not_reduce_10hz_request_slew},
    {"variable_solve_time_output_slew",output_jitter_is_rate_bounded},
    {"new_goal_soft_reset_retains_inflight",soft_reset_keeps_inflight_request},
    {"invalid_trial_retains_inflight",invalid_input_does_not_discard_uncommitted_physical_history},
    {"short_inflight_pulse",short_queued_pulse_is_not_skipped},
    {"tightened_radius_retains_physical_wheel",tightened_radius_does_not_snap_existing_wheel},
    {"backward_clock_reset",backward_clock_clears_old_requests},
    {"legacy_invalid_period_recovers",legacy_invalid_period_recovers},
    {"20hz_parallel_output_slew",twenty_hz_parallel_output_slew},
    {"drive_floor_slew_and_zero",drive_floor_preserves_request_ramp_and_stop},
    {"drive_floor_retains_physical_motion",drive_floor_retains_small_physical_motion}
  };
  unsigned failures=0;
  std::cout<<"[\n";
  for(size_t i=0;i<tests.size();++i) {
    bool passed=true;std::string error;
    try {tests[i].second();} catch(const std::exception& e) {passed=false;error=e.what();++failures;}
    std::cout<<"  {\"name\":\""<<tests[i].first<<"\",\"passed\":"<<(passed?"true":"false")<<",\"error\":\""<<error<<"\"}"<<(i+1<tests.size()?",":"")<<"\n";
  }
  std::cout<<"]\n";
  return failures?1:0;
}
