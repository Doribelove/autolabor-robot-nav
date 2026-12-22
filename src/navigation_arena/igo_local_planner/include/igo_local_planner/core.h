#pragma once
#include <cstdint>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace igo_local_planner {
struct Point { double x=0, y=0; };
struct State {
  double x=0, y=0, yaw=0, v=0, omega=0;
  // Wheel angle remains observable at zero velocity, unlike omega / v.
  double steering=std::numeric_limits<double>::quiet_NaN();
};
struct Control { double v=0, curvature=0; };
struct TimedCommand { double time=0; Control command; };
struct Parameters {
  double wheelbase=.65, radius=1.35, forward=.8, reverse=.3, angular=.6;
  double acceleration=2., angular_acceleration=.5, period=.1, horizon=4.;
  double deceleration=.18, stopping_delay=1.2;
  double steering_rate=.6, steering_weight=.5;
  // Optional identified actuator model. Zero retains the kinematic baseline.
  double command_delay=0., speed_time_constant=0., steering_time_constant=0.;
  double yaw_response=1.;
  double velocity_resolution=.00618501054;
  // Optional low-speed actuator response hypothesis; 0 disables deadband.
  double speed_deadband=0.;
  // Minimum nonzero desired drive setpoint in the search, before slew limits.
  // This is separate from the physical prediction's low-speed response.
  double drive_speed_floor=0.;
  double xy_tolerance=.5, yaw_tolerance=.3, lookahead=4.;
  double path_weight=5., heading_weight=1., obstacle_weight=5., progress_weight=5.;
  double mean_rate=.65, variance_rate=.25, elite_fraction=.25;
  int knots=10, samples=48, iterations=4, direction=0, worker_threads=1;
  bool allow_reverse=true, unknown_obstacle=true, overwrite_orientation=true, goal_yaw_required=true;
};
// A coherent local costmap snapshot. The integral image only accelerates hard
// obstacle queries; an intersecting box is checked against the whole polygon.
struct Grid {
  unsigned width=0, height=0;
  double resolution=.1, origin_x=0, origin_y=0;
  bool unknown_obstacle=true;
  std::vector<unsigned char> cells;
  std::vector<unsigned> integral;
  void prepare();
  bool blocked(int x,int y) const;
  bool footprint(const State&,const std::vector<Point>&,double* cost=nullptr) const;
};
struct Result {
  bool valid=false;
  Control command;
  double omega=0, cost=0, elapsed_ms=0;
  unsigned evaluations=0;
  std::vector<State> trajectory;
  std::string reason;
};
class Optimizer {
 public:
  explicit Optimizer(unsigned seed=17): rng_(seed) {}
  std::string terminalStatus(const State&) const;
  Result solve(const State&,const std::vector<State>& reference,const Grid&,
               const std::vector<Point>& footprint,const Parameters&,bool terminal,
               double monotonic_time=std::numeric_limits<double>::quiet_NaN(),
               const std::function<double()>& output_clock={});
  // Explicit-clock callers commit only the Twist they actually return to ROS.
  void commitCommand(Control,const Parameters&,double monotonic_time);
  void reset(bool actuators=true);
  static State advance(const State&,Control,double,const Parameters&);
  static State predict(const State&,Control,double,const Parameters&);
 private:
  std::mt19937 rng_;
  std::vector<double> warm_;
  // Slew the actuator request from the last request, while predicting motion
  // from measured feedback. A delayed plant must not restart the request ramp.
  State command_state_;
  bool has_command_=false;
  double warm_horizon_=0;
  std::vector<TimedCommand> pending_commands_;
  double virtual_time_=0.;
  double last_command_time_=std::numeric_limits<double>::quiet_NaN();
  double last_solve_time_=std::numeric_limits<double>::quiet_NaN();
  std::vector<std::vector<State>> terminal_stages_;
  size_t terminal_stage_=0, terminal_cursor_=0;
  State terminal_goal_;
  std::vector<double> terminal_configuration_;
};
double angle(double);
} // namespace igo_local_planner
