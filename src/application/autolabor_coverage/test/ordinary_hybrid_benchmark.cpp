// Pure planner benchmark: frozen maps and poses, no ROS master or actuation.
#include <autolabor_coverage/hybrid_a_star.h>
#include <autolabor_coverage/polygon_collision.h>
#include <ros/time.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace autolabor_coverage;
template<class T> void read(std::istream& in,T* p,size_t n) {
  if(!in.read(reinterpret_cast<char*>(p),n*sizeof(T))) throw std::runtime_error("truncated fixture");
}
geometry_msgs::PoseStamped pose(double x,double y,double yaw) {
  geometry_msgs::PoseStamped p;p.header.frame_id="map";p.pose.position.x=x;p.pose.position.y=y;
  p.pose.orientation.z=std::sin(yaw/2);p.pose.orientation.w=std::cos(yaw/2);return p;
}
double yaw(const geometry_msgs::PoseStamped& p) {return 2*std::atan2(p.pose.orientation.z,p.pose.orientation.w);}
struct Fixture {std::string name;costmap_2d::Costmap2D map;geometry_msgs::PoseStamped start,goal;int direction=0;bool expected=true;};
int main(int argc,char**argv) {
  if(argc<3) return 2;ros::Time::init();std::ifstream in(argv[1],std::ios::binary);
  uint32_t count;read(in,&count,1);std::vector<Fixture> cases;cases.reserve(count);
  for(unsigned i=0;i<count;++i) {
    uint32_t shape[5];double a[9];read(in,shape,5);read(in,a,9);
    Fixture f;f.name.resize(shape[0]);read(in,&f.name[0],shape[0]);f.direction=int(shape[3])-1;f.expected=shape[4];
    f.map.resizeMap(shape[1],shape[2],a[0],a[1],a[2]);read(in,f.map.getCharMap(),shape[1]*shape[2]);
    f.start=pose(a[3],a[4],a[5]);f.goal=pose(a[6],a[7],a[8]);cases.push_back(f);
  }
  HybridAStarConfig config;config.minimum_turning_radius=1.23/.75;config.full_polygon_collision=true;
  config.planning_timeout=.8;config.heuristic_weight=1.15;config.max_expansions=120000;
  config.collision_check_step=.05;config.analytic_improvement_timeout=.03;
  config.analytic_gearchange_improvement_timeout=.08;config.analytic_connector_improvement_timeout=.06;
  HybridAStarProfile profile;profile.max_forward_speed=1.6;profile.max_reverse_speed=.8;
  profile.max_angular_speed=1.4;profile.linear_acceleration=2.;profile.angular_acceleration=1.;
  profile.goal_position_tolerance=.15;profile.goal_yaw_tolerance=.15;
  std::vector<geometry_msgs::Point> fp(4);const double points[8]={1.32,.5,1.32,-.5,-.62,-.5,-.62,.5};
  for(int i=0;i<4;++i) {fp[i].x=points[i*2];fp[i].y=points[i*2+1];}
  bool passed=true;std::cout<<std::setprecision(14);
  for(int repeat=0;repeat<std::stoi(argv[2]);++repeat) for(auto& f:cases) {
    profile.direction=f.direction;profile.reverse_cost_weight=f.direction==0?4.:1.;
    std::vector<geometry_msgs::PoseStamped> path;HybridAStarStatistics stats;std::string reason;
    const auto begin=std::chrono::steady_clock::now();
    bool ok=HybridAStarPlanner().makePlan(&f.map,fp,f.start,f.goal,config,profile,path,stats,reason);
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    PolygonCollision collision(f.map,fp);unsigned violations=0;double length=0.;
    for(size_t i=0;i<path.size();++i) {
      const auto& p=path[i];if(!collision.clear(p.pose.position.x,p.pose.position.y,yaw(p))) ++violations;
      if(i) {
        const auto& a=path[i-1];const double dx=p.pose.position.x-a.pose.position.x,dy=p.pose.position.y-a.pose.position.y;
        const double ds=std::hypot(dx,dy),da=std::atan2(std::sin(yaw(p)-yaw(a)),std::cos(yaw(p)-yaw(a)));length+=ds;
        if(ds>1e-6 && 2*std::sin(std::abs(da)/2)/ds>1/config.minimum_turning_radius+1e-5) ++violations;
        if(f.direction && f.direction*(dx*std::cos(yaw(a))+dy*std::sin(yaw(a)))<-1e-7) ++violations;
        const int n=std::max(1,int(std::ceil((ds+1.42*std::abs(da))/.01)));
        for(int j=1;j<n;++j) {const double t=double(j)/n;
          if(!collision.clear(a.pose.position.x+t*dx,a.pose.position.y+t*dy,yaw(a)+t*da)) ++violations;}
      }
    }
    passed=passed && ok==f.expected && !violations;
    std::cout<<"{\"case\":\""<<f.name<<"\",\"repeat\":"<<repeat<<",\"success\":"<<(ok?"true":"false")
      <<",\"expected\":"<<(f.expected?"true":"false")<<",\"ms\":"<<ms<<",\"violations\":"<<violations
      <<",\"length\":"<<length<<",\"reverse\":"<<stats.reverse_distance<<",\"changes\":"<<stats.direction_changes
      <<",\"expansions\":"<<stats.expansions<<",\"reason\":\""<<reason<<"\",\"path\":[";
    for(size_t i=0;i<path.size();++i) {if(i)std::cout<<',';const auto& p=path[i];
      std::cout<<'['<<p.pose.position.x<<','<<p.pose.position.y<<','<<yaw(p)<<']';}
    std::cout<<"]}"<<std::endl;
  }
  return passed?0:1;
}
