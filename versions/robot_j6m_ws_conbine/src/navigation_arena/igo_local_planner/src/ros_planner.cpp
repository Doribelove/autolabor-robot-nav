#include "igo_local_planner/ros_planner.h"
#include "igo_local_planner/directed_reference.h"
#include <pluginlib/class_list_macros.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/utils.h>
#include <std_msgs/String.h>
#include <cmath>
#include <sstream>
#include <chrono>

PLUGINLIB_EXPORT_CLASS(igo_local_planner::IGOLocalPlannerROS,nav_core::BaseLocalPlanner)
namespace igo_local_planner {
namespace {
double steady_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}
void IGOLocalPlannerROS::initialize(std::string name,tf2_ros::Buffer* tf,costmap_2d::Costmap2DROS* map) {
  if(initialized_) return;
  tf_=tf;costmap_=map;frame_=map->getGlobalFrameID();ros::NodeHandle nh("~/"+name),parent("~");
  // Preserve the resolved existing launch profile (including CLI overrides).
  // These are shared chassis/navigation settings, not a TEB solver dependency.
  ros::NodeHandle old("~/TebLocalPlannerROS");
  for(const std::string& key:{"max_vel_x","max_vel_x_backwards","max_vel_theta","acc_lim_x","acc_lim_theta",
      "wheelbase","min_turning_radius","xy_goal_tolerance","yaw_goal_tolerance","max_global_plan_lookahead_dist"}) {
    XmlRpc::XmlRpcValue value;if(!nh.hasParam(key)&&old.getParam(key,value)) nh.setParam(key,value);
  }
  double hz=10.;parent.param("controller_frequency",hz,10.);params_.period=1./std::max(1.,hz);
  // Existing coverage verification reads these compatibility semantics.
  nh.setParam("use_proportional_saturation",true);nh.setParam("cmd_angle_instead_rotvel",false);
  std::string odom="/odom";old.param("odom_topic",odom,odom);nh.param("odom_topic",odom,odom);
  odom_sub_=nh.subscribe(odom,1,&IGOLocalPlannerROS::odometry,this);
  std::string steering_topic="/m2_driver/wheel_angle";
  nh.param("steering_topic",steering_topic,steering_topic);
  steering_sub_=nh.subscribe(steering_topic,1,&IGOLocalPlannerROS::steering,this);
  local_pub_=nh.advertise<nav_msgs::Path>("local_plan",1);
  global_pub_=nh.advertise<nav_msgs::Path>("global_plan",1);
  // The existing embedded RViz files subscribe to these two legacy display
  // names. Only path visualization is aliased; all control/config is IGO.
  legacy_local_pub_=old.advertise<nav_msgs::Path>("local_plan",1);
  legacy_global_pub_=old.advertise<nav_msgs::Path>("global_plan",1);
  status_pub_=nh.advertise<std_msgs::String>("status",1,true);
  server_.reset(new dynamic_reconfigure::Server<IGOConfig>(nh));
  server_->setCallback(boost::bind(&IGOLocalPlannerROS::reconfigure,this,_1,_2));
  initialized_=true;
  nh.setParam("yaw_free_goal_protocol",1);
  std_msgs::String status;status.data="{\"planner\":\"IGO\",\"state\":\"initialized\",\"compute_unit\":\"CPU\"}";
  status_pub_.publish(status);
  ROS_INFO("IGO local planner initialized: Gaussian natural gradient, Ackermann forward/reverse; odom=%s",odom.c_str());
}
void IGOLocalPlannerROS::reconfigure(IGOConfig& c,uint32_t) {
  std::lock_guard<std::mutex> lock(mutex_);
  // Tuning changes geometry/warm seeds, never commands already sent.
  if(params_.direction!=c.motion_direction_mode || params_.knots!=c.knots || params_.horizon!=c.horizon)
    optimizer_.reset(false);
  if(c.command_delay>c.stopping_delay) {
    c.stopping_delay=c.command_delay;
    ROS_WARN("IGO stopping_delay includes command_delay; increased stopping_delay to %.3f s",c.stopping_delay);
  }
  params_.forward=c.max_vel_x;params_.reverse=c.max_vel_x_backwards;params_.angular=c.max_vel_theta;
  params_.acceleration=c.acc_lim_x;params_.angular_acceleration=c.acc_lim_theta;
  params_.deceleration=c.decel_lim_x;params_.stopping_delay=c.stopping_delay;
  params_.command_delay=c.command_delay;params_.speed_time_constant=c.speed_time_constant;
  params_.steering_time_constant=c.steering_time_constant;params_.yaw_response=c.yaw_response;
  params_.speed_deadband=c.speed_deadband;params_.velocity_resolution=c.velocity_resolution;
  params_.wheelbase=c.wheelbase;params_.radius=c.min_turning_radius;
  params_.steering_rate=c.max_steering_rate;params_.steering_weight=c.steering_change_weight;
  params_.xy_tolerance=c.xy_goal_tolerance;params_.yaw_tolerance=c.yaw_goal_tolerance;
  cusp_xy_tolerance_=c.cusp_xy_tolerance;cusp_yaw_tolerance_=c.cusp_yaw_tolerance;
  params_.lookahead=c.max_global_plan_lookahead_dist;params_.direction=c.motion_direction_mode;
  params_.allow_reverse=c.allow_init_with_backwards_motion;params_.unknown_obstacle=c.treat_unknown_as_obstacle;
  params_.overwrite_orientation=c.global_plan_overwrite_orientation;
  params_.samples=c.samples;params_.iterations=c.iterations;params_.knots=c.knots;params_.horizon=c.horizon;
  params_.worker_threads=c.worker_threads;
  params_.mean_rate=c.mean_rate;params_.variance_rate=c.variance_rate;params_.elite_fraction=c.elite_fraction;
  params_.path_weight=c.path_weight;params_.heading_weight=c.heading_weight;
  params_.obstacle_weight=c.obstacle_weight;params_.progress_weight=c.progress_weight;
  params_.drive_speed_floor=c.drive_speed_floor;
}
void IGOLocalPlannerROS::odometry(const nav_msgs::Odometry::ConstPtr& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(std::isfinite(msg->twist.twist.linear.x)&&std::isfinite(msg->twist.twist.angular.z)) {
    twist_.v=msg->twist.twist.linear.x;twist_.omega=msg->twist.twist.angular.z;
  }
}
void IGOLocalPlannerROS::steering(const std_msgs::Float64::ConstPtr& msg) {
  if(!std::isfinite(msg->data)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  twist_.steering=msg->data;steering_received_=steady_seconds();
}
bool IGOLocalPlannerROS::setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) {
  std::lock_guard<std::mutex> lock(mutex_);if(!initialized_||plan.empty()) return false;
  for(const auto& p:plan) if(!std::isfinite(p.pose.position.x+p.pose.position.y+tf2::getYaw(p.pose.orientation))) return false;
  bool changed=plan_.empty() || plan.front().header.seq!=plan_.front().header.seq;
  bool new_target=plan_.empty();
  if(!plan_.empty()) {
    const auto& a=plan.back().pose;const auto& b=plan_.back().pose;
    new_target=std::hypot(a.position.x-b.position.x,a.position.y-b.position.y)>.05 ||
            std::abs(angle(tf2::getYaw(a.orientation)-tf2::getYaw(b.orientation)))>.05;
    changed=changed || new_target;
  }
  bool new_origin=plan_.empty() || std::hypot(plan.front().pose.position.x-plan_.front().pose.position.x,
                                            plan.front().pose.position.y-plan_.front().pose.position.y)>.05;
  if(changed) optimizer_.reset(false);
  if(new_target) goal_braking_=false;
  kinematic_reference_=(plan.front().header.seq&0xC0000000u)==0x40000000u &&
    std::all_of(plan.begin(),plan.end(),[&](const geometry_msgs::PoseStamped& p){return p.header.seq==plan.front().header.seq;});
  const bool same_kinematic_path=kinematic_reference_ && plan.size()==plan_.size() &&
    std::equal(plan.begin(),plan.end(),plan_.begin(),[](const geometry_msgs::PoseStamped& a,const geometry_msgs::PoseStamped& b){return a.pose==b.pose && a.header.seq==b.header.seq;});
  if(kinematic_reference_ && !same_kinematic_path) {
    reference_phase_=0;reference_cusp_=false;reference_correction_=false;cursor_=0;
    // A replaced cusp is no longer the old braking target. Keep issued actuator
    // history, but do not carry a parking latch into a different geometric route.
    goal_braking_=false;
  }
  if(!kinematic_reference_) reference_correction_=false;
  cursor_=(changed||new_origin)?0:std::min(cursor_,plan.size()-1);
  plan_=plan;reached_=false;return true;
}
bool IGOLocalPlannerROS::reference(const geometry_msgs::PoseStamped& pose,std::vector<State>& out,bool& terminal) {
  if(plan_.empty()) return false;
  std::vector<State> transformed;transformed.reserve(plan_.size());
  try {
    // Path geometry is static within its frame. Resolve frame transforms at the
    // current control time, not at the obsolete global-plan publication time.
    std::string source;geometry_msgs::TransformStamped transform;
    for(auto p:plan_) {
      p.header.stamp=ros::Time(0);
      if(p.header.frame_id!=frame_) {
        if(source!=p.header.frame_id) {
          source=p.header.frame_id;transform=tf_->lookupTransform(frame_,source,ros::Time(0),ros::Duration(.05));
        }
        tf2::doTransform(p,p,transform);
      }
      transformed.push_back({p.pose.position.x,p.pose.position.y,tf2::getYaw(p.pose.orientation),0,0});
    }
  } catch(const tf2::TransformException& e) {ROS_WARN_THROTTLE(1.,"IGO reference TF: %s",e.what());return false;}
  final_goal_=transformed.back();
  size_t phase_end=transformed.size()-1;
  reference_cusp_=false;reference_gear_=0;
  reference_xy_tolerance_=params_.xy_tolerance;reference_yaw_tolerance_=params_.yaw_tolerance;
  if(kinematic_reference_) {
    const auto phases=directedPhases(transformed);
    reference_phase_=std::min(reference_phase_,phases.size()-1);
    const auto& end=transformed[phases[reference_phase_].end];
    if(reference_phase_+1<phases.size() &&
       std::hypot(pose.pose.position.x-end.x,pose.pose.position.y-end.y)<=
         cuspPositionTolerance(transformed,phases[reference_phase_],cusp_xy_tolerance_) &&
       std::abs(angle(tf2::getYaw(pose.pose.orientation)-end.yaw))<=std::min(cusp_yaw_tolerance_,params_.yaw_tolerance) &&
       std::abs(twist_.v)<=.05 && std::abs(twist_.omega)<=.05) {
      ++reference_phase_;goal_braking_=false;reference_correction_=false;optimizer_.reset(false);
    }
    const auto& phase=phases[reference_phase_];phase_end=phase.end;reference_gear_=phase.gear;
    reference_cusp_=reference_phase_+1<phases.size();
    if(reference_cusp_) {
      reference_xy_tolerance_=cuspPositionTolerance(transformed,phase,cusp_xy_tolerance_);
      reference_yaw_tolerance_=std::min(cusp_yaw_tolerance_,params_.yaw_tolerance);
    }
    cursor_=std::max(phase.begin,std::min(cursor_,phase.end));
  }
  double best=1e100,walk=0;size_t nearest=cursor_;
  // Do not match a nearby point beyond a reversing cusp or overwrite body yaw.
  for(size_t i=cursor_;i<=phase_end;++i) {
    if(i>cursor_) walk+=std::hypot(transformed[i].x-transformed[i-1].x,transformed[i].y-transformed[i-1].y);
    if(walk>params_.lookahead+2.) break;
    double d=std::hypot(transformed[i].x-pose.pose.position.x,transformed[i].y-pose.pose.position.y);
    if(d<best) {best=d;nearest=i;}
  }
  cursor_=nearest;double length=0;size_t end=nearest;
  out.push_back(transformed[nearest]);
  for(size_t i=nearest+1;i<=phase_end;++i) {
    length+=std::hypot(transformed[i].x-transformed[i-1].x,transformed[i].y-transformed[i-1].y);
    out.push_back(transformed[i]);end=i;if(length>=params_.lookahead) break;
  }
  terminal=end==phase_end;
  if(params_.overwrite_orientation && !kinematic_reference_) for(size_t i=0;i+1<out.size();++i)
    if(std::hypot(out[i+1].x-out[i].x,out[i+1].y-out[i].y)>1e-6)
      out[i].yaw=std::atan2(out[i+1].y-out[i].y,out[i+1].x-out[i].x);
  return true;
}
void IGOLocalPlannerROS::publish(const Result& r,const std::vector<State>& ref,const ros::Time& stamp) {
  auto path=[&](const std::vector<State>& states) {
    nav_msgs::Path msg;msg.header.frame_id=frame_;msg.header.stamp=stamp;
    for(const auto& s:states) {
      geometry_msgs::PoseStamped p;p.header=msg.header;p.pose.position.x=s.x;p.pose.position.y=s.y;
      tf2::Quaternion q;q.setRPY(0,0,s.yaw);p.pose.orientation=tf2::toMsg(q);msg.poses.push_back(p);
    }return msg;
  };
  auto local=path(r.trajectory),global=path(ref);
  local_pub_.publish(local);global_pub_.publish(global);legacy_local_pub_.publish(local);legacy_global_pub_.publish(global);
  std::ostringstream out;out<<"{\"planner\":\"IGO\",\"valid\":"<<(r.valid?"true":"false")
    <<",\"solve_ms\":"<<r.elapsed_ms<<",\"evaluations\":"<<r.evaluations
    <<",\"worker_threads\":"<<params_.worker_threads<<",\"controller_hz\":"<<1./params_.period
    <<",\"kinematic_reference\":"<<(kinematic_reference_?"true":"false")
    <<",\"reference_gear\":"<<reference_gear_<<",\"reference_cusp\":"<<(reference_cusp_?"true":"false")
    <<",\"reference_phase\":"<<reference_phase_<<",\"reference_xy_tolerance\":"<<reference_xy_tolerance_
    <<",\"reference_yaw_tolerance\":"<<reference_yaw_tolerance_
    <<",\"reference_correction\":"<<(reference_correction_?"true":"false")
    <<",\"reference_end_x\":"<<(ref.empty()?0.:ref.back().x)
    <<",\"reference_end_y\":"<<(ref.empty()?0.:ref.back().y)
    <<",\"reference_end_yaw\":"<<(ref.empty()?0.:ref.back().yaw)
    <<",\"cost\":"<<r.cost<<",\"v\":"<<r.command.v<<",\"omega\":"<<r.omega
    <<",\"max_steering_rate\":"<<params_.steering_rate
    <<",\"input_v\":"<<twist_.v<<",\"goal_braking\":"<<(goal_braking_?"true":"false")
    <<",\"decel_lim_x\":"<<params_.deceleration
    <<",\"command_delay\":"<<params_.command_delay
    <<",\"speed_time_constant\":"<<params_.speed_time_constant
    <<",\"steering_time_constant\":"<<params_.steering_time_constant
    <<",\"yaw_response\":"<<params_.yaw_response
    <<",\"speed_deadband\":"<<params_.speed_deadband
    <<",\"drive_speed_floor\":"<<params_.drive_speed_floor
    <<",\"direction_mode\":"<<params_.direction<<",\"goal_reached\":"<<(reached_?"true":"false")
    <<",\"terminal\":"<<(r.valid && !r.reason.empty()?r.reason:"{}")
    <<",\"reason\":\""<<(r.valid?"":r.reason)<<"\"}";
  std_msgs::String msg;msg.data=out.str();status_pub_.publish(msg);
}
bool IGOLocalPlannerROS::computeVelocityCommands(geometry_msgs::Twist& cmd) {
  const auto begin=std::chrono::steady_clock::now();std::lock_guard<std::mutex> lock(mutex_);cmd=geometry_msgs::Twist();
  if(!initialized_) return false;
  const double now=steady_seconds();
  // Cancel/recovery/paused control breaks actuator history. The next solve
  // starts its request ramp from feedback, without delaying the control call.
  if(!std::isfinite(last_control_time_) || now-last_control_time_>std::max(.5,3*params_.period)) optimizer_.reset();
  last_control_time_=now;
  geometry_msgs::PoseStamped pose;if(!costmap_->getRobotPose(pose)) {
    optimizer_.reset(false);optimizer_.commitCommand({},params_,steady_seconds());return false;
  }
  std::vector<State> ref;bool terminal=false;if(!reference(pose,ref,terminal)) {
    optimizer_.reset(false);optimizer_.commitCommand({},params_,steady_seconds());return false;
  }
  State s{pose.pose.position.x,pose.pose.position.y,tf2::getYaw(pose.pose.orientation),twist_.v,twist_.omega};
  // Use existing physical wheel feedback, including while stopped. Simulators
  // without this topic retain the odometry-based estimate; no new readiness gate.
  if(std::isfinite(steering_received_) && now-steering_received_>=0 && now-steering_received_<.5) {
    s.steering=twist_.steering;
    s.omega=s.v*std::tan(s.steering)/params_.wheelbase;
  }
  Grid grid;
  {
    auto* map=costmap_->getCostmap();boost::unique_lock<costmap_2d::Costmap2D::mutex_t> guard(*map->getMutex());
    grid.width=map->getSizeInCellsX();grid.height=map->getSizeInCellsY();grid.resolution=map->getResolution();
    grid.origin_x=map->getOriginX();grid.origin_y=map->getOriginY();grid.unknown_obstacle=params_.unknown_obstacle;
    grid.cells.assign(map->getCharMap(),map->getCharMap()+grid.width*grid.height);
  }
  grid.prepare();std::vector<Point> footprint;
  for(auto p:costmap_->getRobotFootprint()) footprint.push_back({p.x,p.y});
  const State goal=ref.back();
  // Preserve the global planner's existing per-goal yaw-free protocol, while
  // exact coverage/Hybrid actions retain their terminal body orientation.
  const bool final_yaw_free=params_.direction==0 &&
    ((plan_.front().header.seq&0xC0000000u)==0x80000000u ||
     (kinematic_reference_ && (plan_.front().header.seq&0x20000000u))) &&
    std::all_of(plan_.begin(),plan_.end(),[&](const geometry_msgs::PoseStamped& p){return p.header.seq==plan_.front().header.seq;});
  const bool yaw_free=!reference_cusp_ && final_yaw_free;
  const double xy_tolerance=reference_xy_tolerance_;
  // A parking path may still contain an intermediate reversing cusp although
  // the chassis has already entered the requested final acceptance region.
  // Stop at the actual destination instead of finishing an unnecessary cusp.
  const bool in_final_goal=kinematic_reference_ &&
      std::hypot(s.x-final_goal_.x,s.y-final_goal_.y)<=params_.xy_tolerance &&
      (final_yaw_free || std::abs(angle(s.yaw-final_goal_.yaw))<=params_.yaw_tolerance);
  const bool in_goal=in_final_goal || (terminal && std::hypot(s.x-goal.x,s.y-goal.y)<=xy_tolerance &&
                     (yaw_free || std::abs(angle(s.yaw-goal.yaw))<=reference_yaw_tolerance_));
  const bool stopped=std::abs(s.v)<=.05 && std::abs(s.omega)<=.05;
  // Finish a goal-related braking manoeuvre before reconsidering the approach.
  // Crossing the tolerance boundary while still rolling must not reaccelerate
  // or alternate gears. A stop outside tolerance still requires a correction.
  if(goal_braking_ && stopped && !in_goal) goal_braking_=false;
  if(in_goal) goal_braking_=true;
  Result result;
  if(in_goal && stopped) {
    reached_=in_final_goal || !reference_cusp_;result.valid=true;result.trajectory={s};optimizer_.reset(false);
  } else {
    auto p=params_;
    if(kinematic_reference_) {
      p.direction=params_.direction?params_.direction:reference_gear_;
      // A geometric phase guides cruising. Near its endpoint an automatic
      // task still permits the existing IGO parking correction in either
      // direction; forcing the phase's gear can trap a small yaw residual.
      // Precise parking must not shrink the region where an AUTO task can
      // recover a lateral miss. Ordinary path caching allows a 0.60 m tracking
      // deviation; an 0.08 m stop tolerance previously stranded misses above
      // 0.16 m from a pending cusp. Its approach tolerance is independent of
      // the final measurement tolerance; both retain full collision checks.
      const double correction_distance = std::max(.60, 2*params_.xy_tolerance);
      if(params_.direction==0 && terminal && stopped && !in_goal &&
         std::hypot(s.x-goal.x,s.y-goal.y)<=correction_distance)
        reference_correction_=true;
      if(params_.direction==0 && reference_correction_) p.direction=0;
      p.overwrite_orientation=false;p.xy_tolerance=xy_tolerance;p.yaw_tolerance=reference_yaw_tolerance_;
    }
    p.goal_yaw_required=!yaw_free;
    // Braking in the goal region remains a collision-checked feasible rollout.
    if(goal_braking_) {p.forward=0;p.reverse=0;}
    result=optimizer_.solve(s,ref,grid,footprint,p,terminal,now,steady_seconds);
    if(result.valid) {cmd.linear.x=result.command.v;cmd.angular.z=result.omega;}
  }
  // This is the actual returned request, including zero on failure/reached.
  optimizer_.commitCommand({cmd.linear.x,std::abs(cmd.linear.x)>1e-9?
                           cmd.angular.z/cmd.linear.x:0.},params_,steady_seconds());
  result.elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  if(result.valid) result.reason=optimizer_.terminalStatus(s);
  publish(result,ref,ros::Time::now());return result.valid;
}
bool IGOLocalPlannerROS::isGoalReached() {std::lock_guard<std::mutex> lock(mutex_);return reached_;}
} // namespace
