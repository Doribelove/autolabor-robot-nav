#pragma once

#include <autolabor_operator_gui/status_view.h>

namespace autolabor_operator_gui
{
// Arrival times use one monotonic clock, independent of GNSS and ROS time.
struct SteeringSample
{
  double value = 0;
  double stamp = -1;
};

struct SteeringInput
{
  SteeringSample angle;  // Front wheel feedback, degrees, positive left
  SteeringSample left, right;  // m/s
  SteeringSample linear;  // Final Twist, m/s
  double angular = 0;  // rad/s, received together with linear
};

enum class SteeringState
{
  Waiting, Unavailable, Observing, Centered, OffCenter, Tracking, Mismatch,
  CheckControl, Opposed, SustainedTurn, Prepositioning, StoppedMismatch
};

struct SteeringResult
{
  SteeringState state;
  Health health;
  QString title;
  QString detail;
  bool logEvent = false;
};

// Only the GUI refresh loop owns the debounce and event history.
class SteeringCheck
{
public:
  SteeringResult evaluate(const SteeringInput& input, double now);

private:
  SteeringResult report(SteeringResult result, double now);
  SteeringState candidate_ = SteeringState::Waiting;
  SteeringState lastAlert_ = SteeringState::Waiting;
  double previous_ = -1;
  double since_ = 0;
  double goodSince_ = -1;
  int direction_ = 0;
};
}  // namespace autolabor_operator_gui
