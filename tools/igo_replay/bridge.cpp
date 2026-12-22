// Standalone offline binding: no ROS, publishers, TF, or device access.
#include "igo_local_planner/core.h"
#include <algorithm>
#include <exception>
using namespace igo_local_planner;
extern "C" {
void* igo_create(unsigned seed) {return new Optimizer(seed);}
void igo_destroy(void* p) {delete static_cast<Optimizer*>(p);}
int igo_solve(void* handle,const double* state,const double* reference,int count,
              const unsigned char* cells,int width,int height,const double* grid_info,
              const double* polygon,int vertices,const double* config,int terminal,
              double* result,double* trajectory,int capacity) {
  try {
    Parameters p;
    p.forward=config[0];p.reverse=config[1];p.angular=config[2];p.acceleration=config[3];
    p.angular_acceleration=config[4];p.wheelbase=config[5];p.radius=config[6];
    p.xy_tolerance=config[7];p.yaw_tolerance=config[8];p.lookahead=config[9];
    p.horizon=config[10];p.period=config[11];p.deceleration=config[12];p.stopping_delay=config[13];
    p.steering_rate=config[14];p.steering_weight=config[15];p.direction=int(config[16]);
    p.samples=int(config[17]);p.iterations=int(config[18]);p.knots=int(config[19]);
    p.allow_reverse=config[20];p.overwrite_orientation=config[21];p.goal_yaw_required=config[22];
    p.path_weight=config[23];p.heading_weight=config[24];p.obstacle_weight=config[25];p.progress_weight=config[26];
    State s{state[0],state[1],state[2],state[3],state[4],state[5]};
    std::vector<State> ref;for(int i=0;i<count;++i)ref.push_back({reference[6*i],reference[6*i+1],reference[6*i+2],0,0});
    std::vector<Point> fp;for(int i=0;i<vertices;++i)fp.push_back({polygon[2*i],polygon[2*i+1]});
    Grid grid;grid.width=width;grid.height=height;grid.resolution=grid_info[0];grid.origin_x=grid_info[1];grid.origin_y=grid_info[2];grid.cells.assign(cells,cells+width*height);grid.prepare();
    auto r=static_cast<Optimizer*>(handle)->solve(s,ref,grid,fp,p,terminal);
    result[0]=r.valid;result[1]=r.command.v;result[2]=r.omega;result[3]=r.elapsed_ms;result[4]=r.cost;result[5]=r.evaluations;result[6]=grid.footprint(s,fp);result[7]=r.trajectory.size();
    for(int i=0;i<std::min<int>(capacity,r.trajectory.size());++i) {
      const auto& v=r.trajectory[i];double* t=trajectory+6*i;t[0]=v.x;t[1]=v.y;t[2]=v.yaw;t[3]=v.v;t[4]=v.omega;t[5]=v.steering;
    }
    return 0;
  } catch(const std::exception&) {return -1;}
}
}
