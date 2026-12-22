// Same random populations, actuator history and collision checks must produce
// exactly the same decisions regardless of CPU scheduling or worker count.
#include "igo_local_planner/core.h"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace igo_local_planner;
void require(bool ok,const char* msg) {if(!ok) throw std::runtime_error(msg);}
void same(const Result& a,const Result& b) {
  require(a.valid==b.valid && a.reason==b.reason,"validity/reason changed");
  require(a.command.v==b.command.v && a.command.curvature==b.command.curvature &&
          a.omega==b.omega && a.cost==b.cost && a.evaluations==b.evaluations,"decision changed");
  require(a.trajectory.size()==b.trajectory.size(),"path length changed");
  for(size_t i=0;i<a.trajectory.size();++i) {
    const auto& x=a.trajectory[i];const auto& y=b.trajectory[i];
    require(x.x==y.x && x.y==y.y && x.yaw==y.yaw && x.v==y.v &&
            x.omega==y.omega && x.steering==y.steering,"predicted motion changed");
  }
}
int main() {
  try {
    Grid grid;grid.width=grid.height=400;grid.resolution=.1;
    grid.origin_x=grid.origin_y=-20;grid.cells.assign(160000,0);
    const std::vector<Point> fp{{1.32,.5},{1.32,-.5},{-.62,-.5},{-.62,.5}};
    unsigned checks=0;
    for(unsigned seed:{17,31}) for(int scenario=0;scenario<4;++scenario) {
      Optimizer serial(seed),parallel(seed);Parameters p;
      p.forward=1.6;p.reverse=.8;p.angular=1.4;p.angular_acceleration=1.;p.radius=1.23;
      p.period=.05;p.lookahead=8;p.command_delay=.15;p.speed_time_constant=.5;
      p.steering_time_constant=.2;p.yaw_response=.75;p.speed_deadband=.12;
      grid.cells.assign(160000,0);
      if(scenario==1) for(int y=190;y<=201;++y) for(int x=232;x<=240;++x) grid.cells[y*400+x]=254;
      grid.prepare();State s{0,0,0,0,0,0};std::vector<State> ref;
      double goal=scenario==2?-2.:6.;double yaw=scenario==3?M_PI/2:0.;
      for(int i=0;i<=60;++i) ref.push_back({goal*i/60.,0,yaw,0,0,0});
      for(int step=0;step<16;++step) {
        if(step==5) {serial.reset(false);parallel.reset(false);}
        if(step==11) {serial.reset();parallel.reset();}
        auto q=p;q.worker_threads=2+step%3;
        // Identical explicit output times exercise the queued-command API too.
        const double now=100.+step*p.period,output=now+.02;
        auto clock=[output](){return output;};
        const auto a=serial.solve(s,ref,grid,fp,p,true,now,clock);
        const auto b=parallel.solve(s,ref,grid,fp,q,true,now,clock);
        same(a,b);++checks;
        if(a.valid) {
          serial.commitCommand(a.command,p,output);parallel.commitCommand(b.command,q,output);
          s=Optimizer::predict(s,a.command,p.period,p);
        }
      }
    }
    std::cout<<checks<<" serial/parallel decisions and complete trajectories identical\n";
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
