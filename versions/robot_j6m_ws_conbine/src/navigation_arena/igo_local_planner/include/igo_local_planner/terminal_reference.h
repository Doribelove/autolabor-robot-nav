#pragma once
#include "igo_local_planner/core.h"
namespace igo_local_planner {
struct ReferenceRoute {
  std::vector<std::vector<State>> stages;
  double length=0,reverse=0,score=0;
};
// Geometry is an optimizer reference, never an actuator command. Body yaw is
// stored in every pose; v stores the signed curvature speed bound (its sign selects the gear).
std::vector<ReferenceRoute> terminalReferences(const State& start,const State& goal,
  const Grid&,const std::vector<Point>&,const Parameters&);
}
