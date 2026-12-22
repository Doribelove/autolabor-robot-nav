// Regression fixtures extracted from the two 2026-11-10 stopped approaches.
// Coordinates are rigidly transformed into each initial base frame. Only the
// measured start steering and the short reference remain; no bag/map is needed.
// Source: validation/igo_repair_20261110/replay_cases/{leg1_stall,leg2_stall}.
// The empty grid isolates terminal planning; scenarios.cpp covers obstacles,
// full-footprint interiors and the stopping continuation separately.
#include "igo_local_planner/core.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace igo_local_planner;
namespace {
struct Fixture { const char* name; double steering; std::vector<State> reference; };
const std::vector<Point> footprint{{1.32,.5},{1.32,-.5},{-.62,-.5},{-.62,.5}};
void require(bool ok,const char* reason) { if(!ok) throw std::runtime_error(reason); }
std::vector<Fixture> fixtures() {
  return {
    {"leg1_stall", -0.3781546652317047, {
      {0.04434045746422391, 0.08456611105613178, -0.4775149953524016, 0, 0},
      {0.1037087501645279, 0.0538456086836185, -0.4842702066960989, 0, 0},
      {0.1479601600582139, 0.03056712993571999, -0.480027379449899, 0, 0},
      {0.1923085965138517, 0.007477309635005508, -0.4760596065440825, 0, 0},
      {0.2367488582090103, -0.01543665328772839, -0.4705955910569146, 0, 0},
      {0.281313884399575, -0.03810756819026392, -0.4654663624247743, 0, 0},
      {0.3259943366589301, -0.06054946529617811, -0.8372462604288213, 0, 0},
      {0.3594708434726984, -0.09769064941619403, -0.8256653324696974, 0, 0},
      {0.3933733512324423, -0.1344396312874248, -0.8287146137919565, 0, 0},
      {0.4271652066804091, -0.1712935251883445, -0.8226251595866074, 0, 0},
      {0.4611803228937585, -0.2079403905694309, -0.8273735355218588, 0, 0},
      {0.4950201521550306, -0.2447473895923901, -0.5237023349875358, 0, 0},
      {0.5383188786139528, -0.2697518999794126, -0.6696098785928716, 0, 0},
      {0.5775223073792681, -0.3007860940810692, -0.805987306825708, 0, 0},
      {0.6121420690815468, -0.3368616168460214, -1.281997599451012, 0, 0},
      {0.65241899959206, -0.4724262467044441, -1.177110855188944, 0, 0},
      {0.6853193226943782, -0.5516335794775915, -1.021149095031361, 0, 0},
    }},
    {"leg2_stall", 0.3997894823551178, {
      {-0.0905957046922361, 0.02741938686779551, 1.452483493086853, 0, 0},
      {-0.08360443888261804, 0.08623476668584978, 1.450402580248863, 0, 0},
      {-0.07759924625224901, 0.1358731435058544, 1.451592745603524, 0, 0},
      {-0.07165310668962051, 0.1855188748673438, 1.452844112268077, 0, 0},
      {-0.06576923713516679, 0.2351708237450678, 1.454431002241034, 0, 0},
      {-0.05996410500436763, 0.2848325786781051, 1.456078886152823, 0, 0},
      {-0.05424073865966894, 0.3345045168224279, 1.458001692692337, 0, 0},
      {-0.04861295431007631, 0.3841868211986958, 1.46007711009649, 0, 0},
      {-0.04308832286170873, 0.4338804346968406, 1.462366139284827, 0, 0},
      {-0.03767744358313598, 0.4835866773627701, 1.464746683713989, 0, 0},
      {-0.0323848590180309, 0.5333061149304464, 1.467402391440455, 0, 0},
      {-0.02722438537539787, 0.5830389304205243, 1.470119153163054, 0, 0},
      {-0.02219905101768238, 0.6327855009889789, 1.473049453502538, 0, 0},
      {-0.01731945521345449, 0.6825471466817161, 1.254513032674555, 0, 0},
      {-0.001767876055293563, 0.7300663163054155, 1.255697982095027, 0, 0},
      {0.0137276728402448, 0.7776047653424049, 1.259271138674957, 0, 0},
      {0.02905323961072032, 0.8251982128348058, 1.27307474528253, 0, 0},
      {0.04372027055340023, 0.8729982262104812, 1.284749544144048, 0, 0},
      {0.05782871274373218, 0.9209677552667426, 1.291698459410411, 0, 0},
      {0.07160306438817793, 0.9690327107128764, 1.296886466830529, 0, 0},
      {0.08512793661462954, 1.017168715972617, 1.298211370238931, 0, 0},
      {0.09858883051636635, 1.065321915173135, 1.297719433347001, 0, 0},
      {0.112073574161715, 1.113469068763416, 1.293645131405046, 0, 0},
      {0.1257544181689092, 1.161561046434958, 1.287343430156037, 0, 0},
      {0.139738120650246, 1.209566100398024, 1.277229096900702, 0, 0},
      {0.1542067771805764, 1.257427723573308, 1.264143459714903, 0, 0},
      {0.1693000862604848, 1.305094689065134, 0.6614949097755485, 0, 0},
      {0.2808921139058166, 1.391969422825899, 0.661494909775564, 0, 0},
      {0.3924841415511447, 1.478844156586664, -0.5805255641559086, 0, 0},
      {0.4576897642233361, 1.436074493178678, 0.01179982750341702, 0, 0},
    }},
  };
}

bool run(const Fixture& f,unsigned seed,int startup_delay) {
  Parameters p;
  p.radius=1.23;p.wheelbase=.65;p.forward=1.7;p.reverse=.3;p.angular=.6;
  p.acceleration=2.;p.angular_acceleration=.5;p.deceleration=.18;
  p.stopping_delay=1.2;p.steering_rate=.6;p.steering_weight=.5;
  p.period=.1;p.horizon=4.;p.knots=10;p.samples=48;p.iterations=4;
  p.xy_tolerance=.5;p.yaw_tolerance=.3;p.lookahead=12.;
  p.direction=0;p.allow_reverse=true;p.overwrite_orientation=true;
  p.goal_yaw_required=true;
  Grid grid;grid.width=400;grid.height=400;grid.resolution=.1;
  grid.origin_x=-20;grid.origin_y=-20;grid.cells.assign(400*400,0);grid.prepare();
  State s;s.steering=f.steering;const auto goal=f.reference.back();
  Optimizer optimizer(seed);size_t cursor=0;bool braking=false,reached=false;
  int forward=0,reverse=0;std::vector<double> times;std::string reason;
  try {
    for(int step=0;step<400;++step) {
      const bool inside=std::hypot(s.x-goal.x,s.y-goal.y)<=p.xy_tolerance &&
                        std::abs(angle(s.yaw-goal.yaw))<=p.yaw_tolerance;
      const bool stopped=std::abs(s.v)<=.05 && std::abs(s.omega)<=.05;
      if(braking && stopped && !inside) braking=false;
      if(inside) braking=true;
      if(inside && stopped) {reached=true;break;}
      double nearest=1e100;size_t match=cursor;
      for(size_t i=cursor;i<f.reference.size();++i) {
        const double distance=std::hypot(s.x-f.reference[i].x,s.y-f.reference[i].y);
        if(distance<nearest) {nearest=distance;match=i;}
      }
      cursor=match;
      std::vector<State> ref(f.reference.begin()+cursor,f.reference.end());
      auto limits=p;if(braking) limits.forward=limits.reverse=0;
      auto r=optimizer.solve(s,ref,grid,footprint,limits,true);
      require(r.valid,"no feasible terminal trajectory");times.push_back(r.elapsed_ms);
      require(std::abs(r.omega)<=std::abs(r.command.v)/p.radius+1e-8,"command radius violation");
      require(r.command.v<=p.forward+1e-8 && r.command.v>=-p.reverse-1e-8,"command speed violation");
      // Near-zero CAN feedback may change sign by one or two encoder units.
      // An opposite request may brake this residual; the physical state below
      // must still pass through zero before reversing.
      require(r.command.v*s.v>=-1e-8 || std::abs(s.v)<=2*p.velocity_resolution,
              "request reversed while physical feedback is clearly moving");
      if(r.command.v>.01) ++forward;
      if(r.command.v<-.01) ++reverse;
      // Optional startup-only lag tests persistent command ramps without
      // postulating a new minimum-speed rule or altering the controller.
      State next=step<startup_delay?s:Optimizer::advance(s,r.command,p.period,p);
      require(std::abs(next.omega)<=std::abs(next.v)/p.radius+1e-8,"physical radius violation");
      require(std::abs(next.v-s.v)<=p.acceleration*p.period+1e-8,"physical acceleration violation");
      require(std::abs(next.omega-s.omega)<=p.angular_acceleration*p.period+1e-8,"physical yaw acceleration violation");
      require(std::abs(next.steering-s.steering)<=p.steering_rate*p.period+1e-8,"physical steering rate violation");
      require(next.v*s.v>=-1e-8,"physical reversal skipped zero");
      require(grid.footprint(next,footprint),"physical footprint collision");
      s=next;
    }
    if(!reached) reason="terminal pose and stopped tolerances not reached in 40 simulated seconds";
  } catch(const std::exception& e) {reason=e.what();}
  std::sort(times.begin(),times.end());
  const double p95=times.empty()?0:times[std::min(times.size()-1,size_t(times.size()*.95))];
  std::cout<<"{\"case\":\""<<f.name<<"\",\"reached\":"<<(reached?"true":"false")
    <<",\"steps\":"<<times.size()<<",\"distance_m\":"<<std::hypot(s.x-goal.x,s.y-goal.y)
    <<",\"yaw_error\":"<<std::abs(angle(s.yaw-goal.yaw))<<",\"end_v\":"<<s.v
    <<",\"forward_commands\":"<<forward<<",\"reverse_commands\":"<<reverse
    <<",\"p95_ms\":"<<p95<<",\"startup_delay_steps\":"<<startup_delay
    <<",\"reason\":\""<<reason<<"\"}"<<std::endl;
  return reached && reason.empty();
}
} // namespace
int main(int argc,char** argv) {
  try {
    const unsigned seed=argc>1?static_cast<unsigned>(std::stoul(argv[1])):17;
    const int startup_delay=argc>2?std::stoi(argv[2]):0;
    require(startup_delay>=0 && startup_delay<=20,"startup delay must be 0..20 steps");
    bool passed=true;
    for(const auto& f:fixtures()) passed=run(f,seed,startup_delay)&&passed;
    std::cout<<"{\"terminal_manoeuvres\":\""<<(passed?"passed":"failed")
             <<"\",\"hardware_motion\":false}"<<std::endl;
    return passed?0:1;
  } catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;return 1;}
}
