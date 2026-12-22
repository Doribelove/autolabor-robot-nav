#pragma once
#include "igo_local_planner/core.h"
#include <algorithm>
#include <cmath>
namespace igo_local_planner {
struct DirectedPhase {size_t begin=0,end=0;int gear=1;};
inline double cuspPositionTolerance(const std::vector<State>& path,const DirectedPhase& phase,double configured) {
  double length=0.;
  for(size_t i=phase.begin;i<phase.end;++i)
    length+=std::hypot(path[i+1].x-path[i].x,path[i+1].y-path[i].y);
  // A short reverse adjustment must actually be travelled. Final-goal
  // tolerance can be larger than the complete reversing phase.
  return std::min(configured,.25*length);
}
inline std::vector<DirectedPhase> directedPhases(const std::vector<State>& path) {
  std::vector<DirectedPhase> phases;
  if(path.empty()) return phases;
  size_t begin=0;int gear=0;
  for(size_t i=0;i+1<path.size();++i) {
    const double dx=path[i+1].x-path[i].x,dy=path[i+1].y-path[i].y;
    if(std::hypot(dx,dy)<1e-8) continue;
    const int next=dx*std::cos(path[i].yaw)+dy*std::sin(path[i].yaw)<0?-1:1;
    if(gear && next!=gear) {phases.push_back({begin,i,gear});begin=i;}
    gear=next;
  }
  phases.push_back({begin,path.size()-1,gear?gear:1});return phases;
}
}
