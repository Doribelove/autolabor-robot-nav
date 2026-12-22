#include "autolabor_coverage/coverage_global_planner.h"
#include "autolabor_coverage/tuning_store.h"
#include "autolabor_coverage/polygon_collision.h"

#include <base_local_planner/costmap_model.h>
#include <costmap_2d/cost_values.h>
#include <costmap_2d/footprint.h>
#include <pluginlib/class_list_macros.h>
#include <boost/bind.hpp>
#include <nav_msgs/Path.h>
#include <std_msgs/String.h>
#include <sstream>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <regex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace autolabor_coverage
{
namespace
{

// PoseStamped is the only per-plan metadata preserved by move_base when it
// hands a BaseGlobalPlanner result to a BaseLocalPlanner.  Reserve the high
// two bits of Header.seq and use the remainder as a coverage-action counter.
// Each synchronous path installation advances it, including a resume of the
// same swath. Repeated 1 Hz validation and topic lease refresh keep it stable.
// TEB uses this marker to discard an old elastic band exactly once at an
// action boundary instead of clearing it on every controller cycle.
constexpr std::uint32_t kCoverageActionSequencePrefix = 0xC0000000u;
constexpr std::uint32_t kCoverageActionSequencePayload = 0x3FFFFFFFu;
// High bits 10 identify an ordinary plan with no terminal yaw requirement.
// This marker is generated only after matching a synchronous per-goal policy.
constexpr std::uint32_t kYawFreePlanPrefix = 0x80000000u;

void stampCoverageActionSequence(
    const autolabor_coverage::EnforcedPath& message,
    std::vector<geometry_msgs::PoseStamped>& plan)
{
  for (geometry_msgs::PoseStamped& pose : plan)
    pose.header.seq = message.path.header.seq;
}

costmap_2d::Costmap2D snapshotCostmap(
    costmap_2d::Costmap2DROS* costmap_ros)
{
  costmap_2d::Costmap2D* live = costmap_ros->getCostmap();
  std::lock_guard<costmap_2d::Costmap2D::mutex_t> lock(*live->getMutex());
  return costmap_2d::Costmap2D(*live);
}

bool cropCostmapWindow(const costmap_2d::Costmap2D& source,
                       const geometry_msgs::PoseStamped& start,
                       const geometry_msgs::PoseStamped& goal,
                       const std::vector<geometry_msgs::Point>& footprint,
                       double window_size,
                       costmap_2d::Costmap2D& output,
                       std::string& reason)
{
  const double resolution = source.getResolution();
  if (!std::isfinite(window_size) || window_size <= 0.0 ||
      !std::isfinite(resolution) || resolution <= 0.0)
  {
    reason = "Hybrid A* search window is invalid";
    return false;
  }
  double footprint_radius = 0.0;
  for (const geometry_msgs::Point& point : footprint)
    footprint_radius = std::max(footprint_radius, std::hypot(point.x, point.y));
  const double padding = footprint_radius + resolution;
  const double minimum_x = std::min(start.pose.position.x, goal.pose.position.x);
  const double maximum_x = std::max(start.pose.position.x, goal.pose.position.x);
  const double minimum_y = std::min(start.pose.position.y, goal.pose.position.y);
  const double maximum_y = std::max(start.pose.position.y, goal.pose.position.y);
  if (maximum_x - minimum_x + 2.0 * padding > window_size + 1.0e-9 ||
      maximum_y - minimum_y + 2.0 * padding > window_size + 1.0e-9)
  {
    reason = "Hybrid A* endpoints do not fit inside the bounded search window";
    return false;
  }

  const unsigned int cells = std::max(
      1u, static_cast<unsigned int>(std::ceil(window_size / resolution)));
  const double actual_size = static_cast<double>(cells) * resolution;
  const double desired_origin_x = 0.5 * (minimum_x + maximum_x) -
                                  0.5 * actual_size;
  const double desired_origin_y = 0.5 * (minimum_y + maximum_y) -
                                  0.5 * actual_size;
  const double origin_x = source.getOriginX() + resolution * std::floor(
      (desired_origin_x - source.getOriginX()) / resolution);
  const double origin_y = source.getOriginY() + resolution * std::floor(
      (desired_origin_y - source.getOriginY()) / resolution);
  output.resizeMap(cells, cells, resolution, origin_x, origin_y);
  output.resetMap(0, 0, cells, cells);
  for (unsigned int y = 0; y < cells; ++y)
  {
    for (unsigned int x = 0; x < cells; ++x)
    {
      double world_x = 0.0;
      double world_y = 0.0;
      output.mapToWorld(x, y, world_x, world_y);
      unsigned int source_x = 0;
      unsigned int source_y = 0;
      const unsigned char cost = source.worldToMap(
          world_x, world_y, source_x, source_y)
              ? source.getCost(source_x, source_y)
              : costmap_2d::NO_INFORMATION;
      output.setCost(x, y, cost);
    }
  }
  reason.clear();
  return true;
}

struct HybridSearchAttempt
{
  bool success = false;
  std::vector<geometry_msgs::PoseStamped> path;
  HybridAStarStatistics statistics;
  std::string reason;
};

bool normalizedYaw(const geometry_msgs::Quaternion& quaternion, double& yaw)
{
  const double squared_norm = quaternion.x * quaternion.x +
                              quaternion.y * quaternion.y +
                              quaternion.z * quaternion.z +
                              quaternion.w * quaternion.w;
  if (!std::isfinite(squared_norm) || squared_norm < 1.0e-12)
    return false;
  const double inverse_norm = 1.0 / std::sqrt(squared_norm);
  const double x = quaternion.x * inverse_norm;
  const double y = quaternion.y * inverse_norm;
  const double z = quaternion.z * inverse_norm;
  const double w = quaternion.w * inverse_norm;
  yaw = std::atan2(2.0 * (w * z + x * y),
                   1.0 - 2.0 * (y * y + z * z));
  return std::isfinite(yaw);
}

double yawError(double first, double second)
{
  return std::abs(std::atan2(std::sin(second - first),
                            std::cos(second - first)));
}

HybridAStarProfile hybridProfile(
    const autolabor_coverage::TransitProfile& message)
{
  HybridAStarProfile profile;
  profile.allow_reverse = message.allow_reverse;
  profile.max_forward_speed = message.max_forward_speed_mps;
  profile.max_reverse_speed = message.max_reverse_speed_mps;
  profile.max_angular_speed = message.max_angular_speed_rps;
  profile.linear_acceleration = message.linear_accel_mps2;
  profile.angular_acceleration = message.angular_accel_rps2;
  profile.direction_change_penalty = message.direction_change_penalty_sec;
  profile.goal_position_tolerance = message.goal_position_tolerance_m;
  profile.goal_yaw_tolerance = message.goal_yaw_tolerance_rad;
  return profile;
}

bool validHybridProfile(const HybridAStarProfile& profile)
{
  const auto positive = [](double value) {
    return std::isfinite(value) && value > 0.0;
  };
  return positive(profile.max_forward_speed) &&
         positive(profile.max_angular_speed) &&
         positive(profile.linear_acceleration) &&
         positive(profile.angular_acceleration) &&
         positive(profile.goal_position_tolerance) &&
         positive(profile.goal_yaw_tolerance) &&
         std::isfinite(profile.direction_change_penalty) &&
         profile.direction_change_penalty >= 0.0 &&
         (!profile.allow_reverse || positive(profile.max_reverse_speed));
}

bool validReplanPeriod(double value)
{
  return std::isfinite(value) && value >= 0.0 && value <= 10.0;
}

bool selectRollingGoal(
    const std::vector<geometry_msgs::PoseStamped>& topology,
    double horizon,
    geometry_msgs::PoseStamped& goal,
    bool& reaches_final_goal,
    std::string& reason)
{
  if (topology.size() < 2 || !std::isfinite(horizon) || horizon <= 0.0)
  {
    reason = "rolling topology or horizon is invalid";
    return false;
  }
  double accumulated = 0.0;
  for (std::size_t index = 1; index < topology.size(); ++index)
  {
    const auto& previous = topology[index - 1].pose.position;
    const auto& next = topology[index].pose.position;
    const double dx = next.x - previous.x;
    const double dy = next.y - previous.y;
    const double edge_length = std::hypot(dx, dy);
    if (!std::isfinite(edge_length))
    {
      reason = "rolling topology contains a non-finite edge";
      return false;
    }
    if (edge_length > 1.0e-9 && accumulated + edge_length >= horizon)
    {
      const double fraction = std::max(
          0.0, std::min(1.0, (horizon - accumulated) / edge_length));
      goal = topology[index];
      goal.pose.position.x = previous.x + fraction * dx;
      goal.pose.position.y = previous.y + fraction * dy;
      goal.pose.position.z = previous.z +
          fraction * (next.z - previous.z);
      const double yaw = std::atan2(dy, dx);
      goal.pose.orientation.x = 0.0;
      goal.pose.orientation.y = 0.0;
      goal.pose.orientation.z = std::sin(0.5 * yaw);
      goal.pose.orientation.w = std::cos(0.5 * yaw);
      reaches_final_goal = index + 1 == topology.size() &&
          fraction >= 1.0 - 1.0e-9;
      reason.clear();
      return true;
    }
    accumulated += edge_length;
  }
  goal = topology.back();
  reaches_final_goal = true;
  reason.clear();
  return true;
}

}  // namespace

CoverageGlobalPlanner::CoverageGlobalPlanner(std::string name,
                                             costmap_2d::Costmap2DROS* costmap_ros)
{
  initialize(std::move(name), costmap_ros);
}

void CoverageGlobalPlanner::initialize(std::string name,
                                       costmap_2d::Costmap2DROS* costmap_ros)
{
  if (initialized_)
    return;
  if (!costmap_ros)
    throw std::invalid_argument("CoverageGlobalPlanner requires a costmap");
  costmap_ros_ = costmap_ros;
  private_nh_ = ros::NodeHandle("~/" + name);
  private_nh_.param("goal_match_tolerance", goal_match_tolerance_, 0.35);
  private_nh_.param("goal_yaw_match_tolerance", goal_yaw_match_tolerance_, 0.20);
  private_nh_.param("path_timeout", path_timeout_, 1.0);
  private_nh_.param("sweep_collision_check_horizon",
                    sweep_collision_check_horizon_, 5.0);
  private_nh_.param("hybrid_cache_max_deviation",
                    hybrid_cache_max_deviation_, 0.60);
  private_nh_.param("hybrid_cache_collision_check_horizon",
                    hybrid_cache_collision_check_horizon_, 3.00);
  private_nh_.param("hybrid_online_kinematic_horizon",
                    hybrid_online_kinematic_horizon_, 12.0);
  private_nh_.param("hybrid_replan_every_cycle",
                    hybrid_replan_every_cycle_, false);
  private_nh_.param("hybrid_minimum_turning_radius",
                    hybrid_config_.minimum_turning_radius, 1.35);
  private_nh_.param("hybrid_motion_step", hybrid_config_.motion_step, 0.30);
  private_nh_.param("hybrid_collision_check_step",
                    hybrid_config_.collision_check_step, 0.10);
  private_nh_.param("hybrid_state_resolution",
                    hybrid_config_.state_resolution, 0.15);
  private_nh_.param("hybrid_heading_bins", hybrid_config_.heading_bins, 72);
  private_nh_.param("hybrid_steering_samples",
                    hybrid_config_.steering_samples, 5);
  private_nh_.param("hybrid_max_expansions",
                    hybrid_config_.max_expansions, 80000);
  private_nh_.param("hybrid_planning_timeout",
                    hybrid_config_.planning_timeout, 1.50);
  private_nh_.param("hybrid_heuristic_weight",
                    hybrid_config_.heuristic_weight, 1.05);
  private_nh_.param("hybrid_steering_penalty",
                    hybrid_config_.steering_penalty, 0.04);
  private_nh_.param("hybrid_steering_change_penalty",
                    hybrid_config_.steering_change_penalty, 0.10);
  private_nh_.param("hybrid_obstacle_cost_scale",
                    hybrid_config_.obstacle_cost_scale, 0.25);
  private_nh_.param("hybrid_use_obstacle_heuristic",
                    hybrid_config_.use_obstacle_heuristic, true);
  private_nh_.param("hybrid_use_nonholonomic_heuristic",
                    hybrid_config_.use_nonholonomic_heuristic, true);
  private_nh_.param("hybrid_use_analytic_expansion",
                    hybrid_config_.use_analytic_expansion, true);
  private_nh_.param("hybrid_analytic_improvement_timeout",
                    hybrid_config_.analytic_improvement_timeout, 0.20);
  private_nh_.param("hybrid_analytic_gearchange_improvement_timeout",
                    hybrid_config_.analytic_gearchange_improvement_timeout,
                    0.65);
  private_nh_.param("hybrid_analytic_connector_improvement_timeout",
                    hybrid_config_.analytic_connector_improvement_timeout,
                    0.50);
  private_nh_.param("hybrid_analytic_expansion_interval",
                    hybrid_config_.analytic_expansion_interval, 200);
  private_nh_.param("hybrid_primary_window_size",
                    hybrid_primary_window_size_, 6.0);
  private_nh_.param("hybrid_fallback_window_size",
                    hybrid_fallback_window_size_, 10.0);
  private_nh_.param("hybrid_primary_window_timeout",
                    hybrid_primary_window_timeout_, 0.75);
  private_nh_.param("hybrid_fallback_window_timeout",
                    hybrid_fallback_window_timeout_, 1.25);
  private_nh_.param("hybrid_parallel_searches",
                    hybrid_parallel_searches_, 2);
  private_nh_.param("hybrid_parallel_heuristic_weight",
                    hybrid_parallel_heuristic_weight_, 1.35);
  private_nh_.param("hybrid_parallel_improvement_timeout",
                    hybrid_parallel_improvement_timeout_, 0.10);
  const auto positive = [](double value) {
    return std::isfinite(value) && value > 0.0;
  };
  if (!positive(goal_match_tolerance_) ||
      !positive(goal_yaw_match_tolerance_) || !positive(path_timeout_) ||
      !positive(sweep_collision_check_horizon_) ||
      !positive(hybrid_cache_max_deviation_) ||
      !positive(hybrid_cache_collision_check_horizon_) ||
      !positive(hybrid_online_kinematic_horizon_) ||
      !positive(hybrid_primary_window_size_) ||
      !positive(hybrid_fallback_window_size_) ||
      hybrid_fallback_window_size_ <= hybrid_primary_window_size_ ||
      !positive(hybrid_primary_window_timeout_) ||
      !positive(hybrid_fallback_window_timeout_) ||
      hybrid_parallel_searches_ < 1 || hybrid_parallel_searches_ > 2 ||
      !std::isfinite(hybrid_parallel_heuristic_weight_) ||
      hybrid_parallel_heuristic_weight_ < 1.0 ||
      hybrid_parallel_heuristic_weight_ > 3.0 ||
      !positive(hybrid_parallel_improvement_timeout_))
  {
    throw std::invalid_argument(
        "CoverageGlobalPlanner cache and hand-off parameters must be positive");
  }
  fallback_.initialize(name + "_navfn", costmap_ros);
  private_nh_.param<std::string>("ordinary_planner",ordinary_planner_,"navfn");
  if(ordinary_planner_!="navfn" && ordinary_planner_!="hybrid_astar")
    throw std::invalid_argument("ordinary_planner must be navfn or hybrid_astar");
  ros::NodeHandle ordinary(private_nh_,"ordinary_hybrid");
  ordinary.param("planning_timeout",ordinary_hybrid_config_.planning_timeout,.8);
  ordinary.param("motion_step",ordinary_hybrid_config_.motion_step,.3);
  ordinary.param("collision_check_step",ordinary_hybrid_config_.collision_check_step,.05);
  ordinary.param("state_resolution",ordinary_hybrid_config_.state_resolution,.15);
  ordinary.param("heading_bins",ordinary_hybrid_config_.heading_bins,72);
  ordinary.param("steering_samples",ordinary_hybrid_config_.steering_samples,5);
  ordinary.param("max_expansions",ordinary_hybrid_config_.max_expansions,120000);
  ordinary.param("heuristic_weight",ordinary_hybrid_config_.heuristic_weight,1.15);
  ordinary.param("analytic_improvement_timeout",ordinary_hybrid_config_.analytic_improvement_timeout,.03);
  ordinary.param("analytic_gearchange_improvement_timeout",ordinary_hybrid_config_.analytic_gearchange_improvement_timeout,.08);
  ordinary.param("analytic_connector_improvement_timeout",ordinary_hybrid_config_.analytic_connector_improvement_timeout,.06);
  ordinary.param("reverse_cost_weight",ordinary_reverse_cost_weight_,4.);
  ordinary.param("cache_max_deviation",ordinary_cache_distance_,.60);
  ordinary.param("cache_max_heading_error",ordinary_cache_heading_,.60);
  if(!std::isfinite(ordinary_cache_distance_) || ordinary_cache_distance_<=0 ||
     !std::isfinite(ordinary_cache_heading_) || ordinary_cache_heading_<=0)
    throw std::invalid_argument("ordinary Hybrid cache tolerances must be positive");
  ordinary_hybrid_config_.full_polygon_collision=true;
  ordinary_plan_publisher_=private_nh_.advertise<nav_msgs::Path>("ordinary_plan",1,true);
  ordinary_status_publisher_=private_nh_.advertise<std_msgs::String>("ordinary_status",1,true);
  path_subscriber_ = private_nh_.subscribe(
      "/coverage/enforced_path", 1, &CoverageGlobalPlanner::pathCallback, this);
  // A topic is retained for freshness refreshes, while the service provides a
  // synchronous mode hand-off before coverage_manager submits a move_base
  // goal.  This prevents a transit goal from racing the previous sweep path
  // (and prevents a sweep goal from briefly falling back to Navfn).
  set_path_service_ = private_nh_.advertiseService(
      "set_enforced_path", &CoverageGlobalPlanner::setPathCallback, this);
  reference_path_service_ = private_nh_.advertiseService(
      "set_reference_path", &CoverageGlobalPlanner::setReferencePathCallback, this);
  precompute_service_ = private_nh_.advertiseService(
      "precompute_transitions", &CoverageGlobalPlanner::precomputeCallback,
      this);
  navfn_preview_service_ = private_nh_.advertiseService(
      "make_navfn_plan", &CoverageGlobalPlanner::navfnPreviewCallback, this);
  ordinary_goal_policy_service_ = private_nh_.advertiseService(
      "set_ordinary_goal_policy", &CoverageGlobalPlanner::setOrdinaryGoalPolicyCallback, this);
  private_nh_.setParam("yaw_free_goal_protocol", 1);
  hybrid_action_server_.reset(new actionlib::SimpleActionServer<
      autolabor_coverage::PlanHybridTransitionsAction>(
          private_nh_, "plan_hybrid_transitions",
          boost::bind(&CoverageGlobalPlanner::planHybridExecute, this, _1),
          false));
  hybrid_action_server_->start();
  hybrid_path_safe_publisher_ = private_nh_.advertise<std_msgs::Bool>(
      "hybrid_path_safe", 1, true);
  publishHybridPathSafety(false);
  ROS_INFO("coverage sweep collision check horizon: %.2fm",
           sweep_collision_check_horizon_);
  private_nh_.param("tuning_state_file", tuning_state_file_,
                    defaultTuningFile("hybrid_tuning.json"));
  dynamic_reconfigure::Server<HybridTuningConfig>::CallbackType tuning_callback =
      [this](HybridTuningConfig& config, uint32_t) {
        std::lock_guard<std::recursive_mutex> guard(tuning_mutex_);
        if (!std::isfinite(config.hybrid_motion_step)) config.hybrid_motion_step = hybrid_config_.motion_step;
        if (!std::isfinite(config.hybrid_collision_check_step)) config.hybrid_collision_check_step = hybrid_config_.collision_check_step;
        if (!std::isfinite(config.hybrid_state_resolution)) config.hybrid_state_resolution = hybrid_config_.state_resolution;
        if (!std::isfinite(config.hybrid_planning_timeout)) config.hybrid_planning_timeout = hybrid_config_.planning_timeout;
        if (!std::isfinite(config.hybrid_heuristic_weight)) config.hybrid_heuristic_weight = hybrid_config_.heuristic_weight;
        if (!std::isfinite(config.hybrid_steering_penalty)) config.hybrid_steering_penalty = hybrid_config_.steering_penalty;
        if (!std::isfinite(config.hybrid_steering_change_penalty)) config.hybrid_steering_change_penalty = hybrid_config_.steering_change_penalty;
        if (!std::isfinite(config.hybrid_obstacle_cost_scale)) config.hybrid_obstacle_cost_scale = hybrid_config_.obstacle_cost_scale;
        if (config.hybrid_steering_samples % 2 == 0)
          --config.hybrid_steering_samples;
        if (!sameTuning(config, last_tuning_config_)) {
          try { saveTuning(tuning_state_file_, config); }
          catch (const std::exception& error) {
            config = last_tuning_config_;
            ROS_ERROR("Hybrid tuning rejected: could not persist: %s", error.what());
            return;
          }
        }
        last_tuning_config_ = config;
        hybrid_config_.motion_step = config.hybrid_motion_step;
        hybrid_config_.collision_check_step = config.hybrid_collision_check_step;
        hybrid_config_.state_resolution = config.hybrid_state_resolution;
        hybrid_config_.heading_bins = config.hybrid_heading_bins;
        hybrid_config_.steering_samples = config.hybrid_steering_samples;
        hybrid_config_.max_expansions = config.hybrid_max_expansions;
        hybrid_config_.planning_timeout = config.hybrid_planning_timeout;
        hybrid_config_.heuristic_weight = config.hybrid_heuristic_weight;
        hybrid_config_.steering_penalty = config.hybrid_steering_penalty;
        hybrid_config_.steering_change_penalty = config.hybrid_steering_change_penalty;
        hybrid_config_.obstacle_cost_scale = config.hybrid_obstacle_cost_scale;
        // Clear search retry throttling; retain the validated enforced path.
        std::lock_guard<std::mutex> cache_guard(mutex_);
        hybrid_last_search_ = ros::WallTime();
        hybrid_last_search_failed_ = false;
      };
  HybridTuningConfig initial = HybridTuningConfig::__getDefault__();
  initial.hybrid_motion_step = hybrid_config_.motion_step;
  initial.hybrid_collision_check_step = hybrid_config_.collision_check_step;
  initial.hybrid_state_resolution = hybrid_config_.state_resolution;
  initial.hybrid_heading_bins = hybrid_config_.heading_bins;
  initial.hybrid_steering_samples = hybrid_config_.steering_samples;
  initial.hybrid_max_expansions = hybrid_config_.max_expansions;
  initial.hybrid_planning_timeout = hybrid_config_.planning_timeout;
  initial.hybrid_heuristic_weight = hybrid_config_.heuristic_weight;
  initial.hybrid_steering_penalty = hybrid_config_.steering_penalty;
  initial.hybrid_steering_change_penalty = hybrid_config_.steering_change_penalty;
  initial.hybrid_obstacle_cost_scale = hybrid_config_.obstacle_cost_scale;
  initial = loadTuning(tuning_state_file_, initial);
  if (initial.hybrid_steering_samples % 2 == 0)
    throw std::runtime_error("saved Hybrid steering sample count must be odd");
  saveTuning(tuning_state_file_, initial);
  last_tuning_config_ = initial;
  initial.__toServer__(private_nh_);
  tuning_server_.reset(new dynamic_reconfigure::Server<HybridTuningConfig>(private_nh_));
  tuning_server_->updateConfig(initial);
  tuning_server_->setCallback(tuning_callback);
  private_nh_.setParam("tuning_persistence_protocol", 1);
  initialized_ = true;
}

void CoverageGlobalPlanner::publishHybridPathSafety(bool safe)
{
  std_msgs::Bool message;
  message.data = safe;
  hybrid_path_safe_publisher_.publish(message);
}

bool CoverageGlobalPlanner::makeNavfnPlan(
    const geometry_msgs::PoseStamped& start,
    const geometry_msgs::PoseStamped& goal,
    std::vector<geometry_msgs::PoseStamped>& plan)
{
  std::lock_guard<std::mutex> lock(navfn_mutex_);
  return fallback_.makePlan(start, goal, plan);
}

bool CoverageGlobalPlanner::makeNavfnPlanWithTolerance(
    const geometry_msgs::PoseStamped& start,
    const geometry_msgs::PoseStamped& goal,
    double tolerance,
    std::vector<geometry_msgs::PoseStamped>& plan)
{
  std::lock_guard<std::mutex> lock(navfn_mutex_);
  return fallback_.makePlan(start, goal, tolerance, plan);
}

bool CoverageGlobalPlanner::navfnPreviewCallback(
    nav_msgs::GetPlan::Request& request,
    nav_msgs::GetPlan::Response& response)
{
  response.plan.header.frame_id = request.start.header.frame_id;
  response.plan.header.stamp = ros::Time::now();
  std::vector<geometry_msgs::PoseStamped> plan;
  if (!initialized_ || !makeNavfnPlanWithTolerance(
          request.start, request.goal, request.tolerance, plan))
  {
    ROS_WARN("coverage display-only Navfn preview found no path");
    return true;
  }
  response.plan.poses = std::move(plan);
  for (geometry_msgs::PoseStamped& pose : response.plan.poses)
  {
    pose.header.frame_id = response.plan.header.frame_id;
    pose.header.stamp = response.plan.header.stamp;
  }
  return true;
}

void CoverageGlobalPlanner::pathCallback(
    const autolabor_coverage::EnforcedPath::ConstPtr& message)
{
  std::string reason;
  if (!updateEnforcedPath(*message, reason))
    ROS_ERROR_THROTTLE(1.0, "coverage rejected enforced-path refresh: %s",
                       reason.c_str());
}

bool CoverageGlobalPlanner::setPathCallback(
    autolabor_coverage::SetEnforcedPath::Request& request,
    autolabor_coverage::SetEnforcedPath::Response& response)
{
  return applyPath(request,response,false);
}

bool CoverageGlobalPlanner::setReferencePathCallback(
    autolabor_coverage::SetEnforcedPath::Request& request,
    autolabor_coverage::SetEnforcedPath::Response& response)
{
  return applyPath(request,response,true);
}

bool CoverageGlobalPlanner::applyPath(
    autolabor_coverage::SetEnforcedPath::Request& request,
    autolabor_coverage::SetEnforcedPath::Response& response, bool reference_only)
{
  if(reference_only && request.coverage_active) {
    ros::NodeHandle parent(ros::names::parentNamespace(private_nh_.getNamespace()));
    std::string planner;parent.getParam("base_local_planner",planner);
    if(planner!="igo_local_planner/IGOLocalPlannerROS" ||
       request.enforced_path.planner_mode!=autolabor_coverage::EnforcedPath::MODE_ENFORCED_SWEEP ||
       request.enforced_path.expected_gear!=autolabor_coverage::EnforcedPath::GEAR_AUTO) {
      response.success=false;response.message="reference path requires IGO and AUTO sweep reference";return true;
    }
  }
  if (!validateEnforcedPath(request.enforced_path, response.message))
  {
    response.success = false;
    return true;
  }
  const std::uint8_t mode = request.enforced_path.planner_mode;
  const bool ordinary =
      mode == autolabor_coverage::EnforcedPath::MODE_ORDINARY_NAVFN;
  const bool entry =
      mode == autolabor_coverage::EnforcedPath::MODE_COVERAGE_NAVFN;
  const bool hybrid =
      mode == autolabor_coverage::EnforcedPath::MODE_HYBRID_TRANSIT;
  const bool sweep =
      mode == autolabor_coverage::EnforcedPath::MODE_ENFORCED_SWEEP;
  if ((!request.coverage_active && !ordinary) ||
      (request.coverage_active && ordinary))
  {
    response.success = false;
    response.message = "planner mode does not match coverage ownership";
    return true;
  }
  if (request.enforced_path.active != sweep)
  {
    response.success = false;
    response.message = "only ENFORCED_SWEEP may arm the enforced-path flag";
    return true;
  }
  const HybridAStarProfile requested_profile = hybridProfile(
      request.transit_profile);
  if (hybrid && (!validHybridProfile(requested_profile) ||
                 !validReplanPeriod(
                     request.transit_profile.replan_period_sec)))
  {
    response.success = false;
    response.message =
        "coverage Hybrid A* transit profile or replan period is invalid";
    return true;
  }
  std::uint32_t action_sequence;
  {
    // Mission ownership and planner mode are one transaction.  move_base can
    // therefore never observe a newly armed sweep with stale ownership (or a
    // new transit with the previous sweep still armed).
    std::lock_guard<std::mutex> lock(mutex_);
    // A delayed task cleanup cannot release another task's path.
    if(reference_only && !request.coverage_active &&
       (!reference_only_ || enforced_path_.plan_id!=request.enforced_path.plan_id)) {
      response.success=true;response.message="reference path already released or replaced";return true;
    }
    reference_only_ = reference_only && request.coverage_active;
    coverage_active_ = request.coverage_active;
    action_sequence = kCoverageActionSequencePrefix |
        ((enforced_path_.path.header.seq + 1u) & kCoverageActionSequencePayload);
    enforced_path_ = request.enforced_path;
    enforced_path_.path.header.seq = action_sequence;
    if (hybrid)
    {
      transit_profile_ = requested_profile;
      hybrid_replan_period_ = request.transit_profile.replan_period_sec;
    }
    enforced_path_received_ = ros::WallTime::now();
    hybrid_last_search_ = hybrid ? ros::WallTime::now() : ros::WallTime();
    hybrid_last_search_failed_ = false;
  }
  // A latched true from the previous connector must never authorize a newly
  // armed path before move_base has checked it against the latest costmap.
  publishHybridPathSafety(false);
  response.success = true;
  const char* mode_name = ordinary ? (ordinary_planner_=="hybrid_astar"?"ORDINARY_HYBRID_ASTAR":"ORDINARY_NAVFN") :
                          entry ? "COVERAGE_ENTRY_NAVFN" :
                          hybrid ? "KINEMATIC_HYBRID_ASTAR_TRANSIT" :
                                   (reference_only ? "IGO_REFERENCE_PATH" : "ENFORCED_SWEEP");
  response.message = std::string("coverage planner mode armed: ") + mode_name;
  ROS_INFO("coverage planner hand-off: plan=%s segment=%u mode=%s action=%u",
           request.enforced_path.plan_id.c_str(),
           request.enforced_path.segment_index + 1,
           mode_name, action_sequence);
  return true;
}

bool CoverageGlobalPlanner::precomputeCallback(
    autolabor_coverage::PrecomputeTransitions::Request& request,
    autolabor_coverage::PrecomputeTransitions::Response& response)
{
  response.success = computeTransitions(
      request.plan_id, request.transitions, request.transit_profile,
      request.total_timeout_sec, response.results, response.message,
      std::function<bool()>(),
      std::function<void(
          const autolabor_coverage::HybridTransitionRequest&,
          std::uint8_t, const std::string&)>());
  return true;
}

void CoverageGlobalPlanner::planHybridExecute(
    const autolabor_coverage::PlanHybridTransitionsGoalConstPtr& goal)
{
  autolabor_coverage::PlanHybridTransitionsResult action_result;
  const ros::WallTime started = ros::WallTime::now();
  const auto canceled = [this]() {
    return !ros::ok() || hybrid_action_server_->isPreemptRequested();
  };
  const auto feedback = [this, started](
      const autolabor_coverage::HybridTransitionRequest& transition,
      std::uint8_t stage, const std::string& stage_name) {
    autolabor_coverage::PlanHybridTransitionsFeedback message;
    message.candidate_index = transition.candidate_index;
    message.transition_index = transition.transition_index;
    message.search_stage = stage;
    message.stage_name = stage_name;
    message.elapsed_sec = (ros::WallTime::now() - started).toSec();
    hybrid_action_server_->publishFeedback(message);
  };
  action_result.success = computeTransitions(
      goal->plan_id, goal->transitions, goal->transit_profile,
      goal->total_timeout_sec, action_result.results, action_result.message,
      canceled, feedback);
  if (canceled())
  {
    action_result.success = false;
    action_result.message = "Hybrid transition planning was canceled";
    hybrid_action_server_->setPreempted(action_result, action_result.message);
  }
  else if (!action_result.success)
  {
    hybrid_action_server_->setAborted(action_result, action_result.message);
  }
  else
  {
    hybrid_action_server_->setSucceeded(action_result, action_result.message);
  }
}

bool CoverageGlobalPlanner::makeStagedHybridPlan(
    const costmap_2d::Costmap2D& snapshot,
    const std::vector<geometry_msgs::Point>& footprint,
    const geometry_msgs::PoseStamped& start,
    const geometry_msgs::PoseStamped& goal,
    const HybridAStarConfig& config,
    const HybridAStarProfile& profile,
    const ros::WallTime& batch_deadline,
    const std::function<bool()>& cancel_requested,
    const std::function<void(std::uint8_t, const std::string&)>& feedback,
    std::vector<geometry_msgs::PoseStamped>& plan,
    HybridAStarStatistics& statistics,
    std::string& reason) const
{
  struct Stage
  {
    double size;
    double timeout;
    const char* name;
    bool full;
  };
  const Stage stages[] = {
      {hybrid_primary_window_size_, hybrid_primary_window_timeout_,
       "6x6 local search", false},
      {hybrid_fallback_window_size_, hybrid_fallback_window_timeout_,
       "10x10 fallback search", false},
      {0.0, config.planning_timeout, "full-map fallback search", true},
  };
  std::string last_reason;
  for (std::uint8_t stage_index = 0; stage_index < 3; ++stage_index)
  {
    if (cancel_requested && cancel_requested())
    {
      reason = "Hybrid A* planning canceled";
      return false;
    }
    const double batch_remaining =
        (batch_deadline - ros::WallTime::now()).toSec();
    if (batch_remaining <= 0.0)
    {
      reason = "Hybrid A* staged planning timeout: batch deadline reached";
      return false;
    }
    const Stage& stage = stages[stage_index];
    if (feedback)
      feedback(stage_index + 1, stage.name);

    costmap_2d::Costmap2D local_map;
    costmap_2d::Costmap2D* search_map = nullptr;
    if (stage.full)
    {
      search_map = const_cast<costmap_2d::Costmap2D*>(&snapshot);
    }
    else
    {
      std::string crop_reason;
      if (!cropCostmapWindow(snapshot, start, goal, footprint, stage.size,
                             local_map, crop_reason))
      {
        last_reason = std::string(stage.name) + ": " + crop_reason;
        continue;
      }
      search_map = &local_map;
    }

    HybridAStarConfig stage_config = config;
    stage_config.planning_timeout = std::max(
        0.05, std::min(stage.timeout, batch_remaining));
    const int lane_count = std::max(1, hybrid_parallel_searches_);
    std::atomic<bool> stop_lanes(false);
    std::vector<std::future<HybridSearchAttempt>> futures;
    futures.reserve(static_cast<std::size_t>(lane_count));
    for (int lane = 0; lane < lane_count; ++lane)
    {
      HybridAStarConfig lane_config = stage_config;
      if (lane > 0)
      {
        lane_config.heuristic_weight = std::max(
            lane_config.heuristic_weight,
            hybrid_parallel_heuristic_weight_);
      }
      futures.push_back(std::async(
          std::launch::async,
          [this, search_map, &footprint, &start, &goal, lane_config,
           &profile, &stop_lanes, &cancel_requested]() {
            HybridSearchAttempt attempt;
            const auto lane_canceled = [&]() {
              return stop_lanes.load(std::memory_order_relaxed) ||
                  (cancel_requested && cancel_requested());
            };
            attempt.success = hybrid_planner_.makePlan(
                search_map, footprint, start, goal, lane_config, profile,
                attempt.path, attempt.statistics, attempt.reason,
                lane_canceled);
            return attempt;
          }));
    }

    std::vector<HybridSearchAttempt> attempts(
        static_cast<std::size_t>(lane_count));
    std::vector<bool> completed(static_cast<std::size_t>(lane_count), false);
    int remaining_lanes = lane_count;
    bool found = false;
    ros::WallTime first_success;
    while (remaining_lanes > 0)
    {
      for (int lane = 0; lane < lane_count; ++lane)
      {
        if (completed[static_cast<std::size_t>(lane)] ||
            futures[static_cast<std::size_t>(lane)].wait_for(
                std::chrono::milliseconds(0)) != std::future_status::ready)
          continue;
        attempts[static_cast<std::size_t>(lane)] =
            futures[static_cast<std::size_t>(lane)].get();
        completed[static_cast<std::size_t>(lane)] = true;
        --remaining_lanes;
        if (attempts[static_cast<std::size_t>(lane)].success && !found)
        {
          found = true;
          first_success = ros::WallTime::now();
        }
      }
      if (remaining_lanes == 0)
        break;
      if ((cancel_requested && cancel_requested()) ||
          ros::WallTime::now() >= batch_deadline ||
          (found &&
           (ros::WallTime::now() - first_success).toSec() >=
               hybrid_parallel_improvement_timeout_))
        stop_lanes.store(true, std::memory_order_relaxed);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    stop_lanes.store(true, std::memory_order_relaxed);
    for (int lane = 0; lane < lane_count; ++lane)
    {
      if (!completed[static_cast<std::size_t>(lane)])
        attempts[static_cast<std::size_t>(lane)] =
            futures[static_cast<std::size_t>(lane)].get();
    }
    if (cancel_requested && cancel_requested())
    {
      reason = "Hybrid A* planning canceled";
      return false;
    }

    std::size_t total_expansions = 0;
    std::string stage_reason;
    const HybridSearchAttempt* selected = nullptr;
    for (const HybridSearchAttempt& attempt : attempts)
    {
      total_expansions += attempt.statistics.expansions;
      if (attempt.success &&
          (!selected || attempt.statistics.direction_changes <
                            selected->statistics.direction_changes ||
           (attempt.statistics.direction_changes ==
                selected->statistics.direction_changes &&
            attempt.statistics.estimated_time <
                selected->statistics.estimated_time)))
        selected = &attempt;
      if (!attempt.reason.empty())
        stage_reason = attempt.reason;
    }
    if (selected)
    {
      plan = selected->path;
      statistics = selected->statistics;
      statistics.expansions = total_expansions;
      reason = std::string(stage.name) + ": " + selected->reason;
      return true;
    }
    if (ros::WallTime::now() >= batch_deadline)
    {
      reason = std::string(stage.name) +
          ": Hybrid A* staged planning timeout at batch deadline";
      return false;
    }
    last_reason = std::string(stage.name) + ": " +
        (stage_reason.empty() ? "Hybrid A* found no path" : stage_reason);
  }
  reason = last_reason.empty()
      ? "Hybrid A* exhausted 6x6, 10x10 and full-map searches"
      : last_reason;
  return false;
}

bool CoverageGlobalPlanner::computeTransitions(
    const std::string& plan_id,
    const std::vector<autolabor_coverage::HybridTransitionRequest>& transitions,
    const autolabor_coverage::TransitProfile& transit_profile,
    double total_timeout_sec,
    std::vector<autolabor_coverage::HybridTransitionResult>& results,
    std::string& message,
    const std::function<bool()>& cancel_requested,
    const std::function<void(
        const autolabor_coverage::HybridTransitionRequest&,
        std::uint8_t, const std::string&)>& feedback)
{
  std::lock_guard<std::recursive_mutex> tuning_guard(tuning_mutex_);
  const HybridAStarProfile base_profile = hybridProfile(transit_profile);
  if (plan_id.empty() || transitions.empty() ||
      !validHybridProfile(base_profile) ||
      !validReplanPeriod(transit_profile.replan_period_sec) ||
      !std::isfinite(total_timeout_sec) || total_timeout_sec <= 0.0)
  {
    message = "Hybrid transition planning request is invalid";
    return false;
  }
  const std::string frame = costmap_ros_->getGlobalFrameID();
  // This service can run while the layered costmap update thread is writing.
  // Freeze one internally consistent generation for the complete batch.
  costmap_2d::Costmap2D snapshot = snapshotCostmap(costmap_ros_);
  const auto footprint = costmap_ros_->getRobotFootprint();
  const ros::WallTime deadline = ros::WallTime::now() +
      ros::WallDuration(total_timeout_sec);
  std::size_t successes = 0;
  results.clear();
  results.reserve(transitions.size());
  for (const auto& transition : transitions)
  {
    if (cancel_requested && cancel_requested())
    {
      message = "Hybrid transition planning was canceled";
      return false;
    }
    HybridAStarProfile profile = base_profile;
    profile.accept_goal_region = transition.accept_goal_region;
    autolabor_coverage::HybridTransitionResult result;
    result.candidate_index = transition.candidate_index;
    result.transition_index = transition.transition_index;
    result.path.header.frame_id = frame;
    result.path.header.stamp = ros::Time::now();
    result.planned_goal = transition.goal;
    result.reaches_final_goal = true;
    const double remaining = (deadline - ros::WallTime::now()).toSec();
    if (remaining <= 0.0)
    {
      result.outcome =
          autolabor_coverage::HybridTransitionResult::OUTCOME_TIMEOUT;
      result.reason = "Hybrid transition precompute batch deadline reached";
      results.push_back(std::move(result));
      continue;
    }
    if (transition.start.header.frame_id != frame ||
        transition.goal.header.frame_id != frame ||
        (transition.rolling &&
         (!std::isfinite(transition.rolling_horizon_m) ||
          transition.rolling_horizon_m <= 0.0)))
    {
      result.outcome =
          autolabor_coverage::HybridTransitionResult::OUTCOME_INVALID;
      result.reason = "Hybrid transition endpoints use the wrong frame";
      results.push_back(std::move(result));
      continue;
    }

    geometry_msgs::PoseStamped planning_goal = transition.goal;
    std::string reason;
    if (transition.rolling)
    {
      std::vector<geometry_msgs::PoseStamped> topology;
      bool reaches_final_goal = false;
      if (!makeNavfnPlan(transition.start, transition.goal, topology) ||
          !selectRollingGoal(
              topology, transition.rolling_horizon_m, planning_goal,
              reaches_final_goal, reason))
      {
        result.outcome =
            autolabor_coverage::HybridTransitionResult::OUTCOME_NO_PATH;
        result.reason = reason.empty()
            ? "rolling Navfn topology has no known-free path" : reason;
        results.push_back(std::move(result));
        continue;
      }
      result.reaches_final_goal = reaches_final_goal;
      if (result.reaches_final_goal)
        planning_goal = transition.goal;
      result.planned_goal = planning_goal;
    }

    HybridAStarConfig bounded_config = hybrid_config_;
    bounded_config.planning_timeout = std::min(
        bounded_config.planning_timeout, remaining);
    HybridAStarStatistics statistics;
    std::vector<geometry_msgs::PoseStamped> path;
    const auto stage_feedback = [&](std::uint8_t stage,
                                    const std::string& stage_name) {
      if (feedback)
        feedback(transition, stage, stage_name);
    };
    if (makeStagedHybridPlan(
            snapshot, footprint, transition.start, planning_goal,
            bounded_config, profile, deadline, cancel_requested,
            stage_feedback, path, statistics, reason))
    {
      result.outcome =
          autolabor_coverage::HybridTransitionResult::OUTCOME_SUCCESS;
      result.path.poses = std::move(path);
      if (profile.accept_goal_region && !result.path.poses.empty())
        result.planned_goal = result.path.poses.back();
      result.estimated_time_sec = statistics.estimated_time;
      result.reverse_distance_m = statistics.reverse_distance;
      result.direction_changes = statistics.direction_changes;
      ++successes;
    }
    else
    {
      const bool resource_limit =
          reason.find("timeout") != std::string::npos ||
          reason.find("expansion limit") != std::string::npos;
      const bool invalid = reason.find("invalid") != std::string::npos ||
          reason.find("outside") != std::string::npos ||
          reason.find("occupied") != std::string::npos ||
          reason.find("unknown") != std::string::npos ||
          reason.find("footprint") != std::string::npos;
      result.outcome = resource_limit
          ? autolabor_coverage::HybridTransitionResult::OUTCOME_TIMEOUT
          : (invalid
                 ? autolabor_coverage::HybridTransitionResult::OUTCOME_INVALID
                 : autolabor_coverage::HybridTransitionResult::OUTCOME_NO_PATH);
    }
    result.expansions = statistics.expansions;
    result.reason = reason;
    results.push_back(std::move(result));
  }
  message = "planned " + std::to_string(successes) + " of " +
      std::to_string(transitions.size()) + " Hybrid transitions";
  return true;
}

bool CoverageGlobalPlanner::validateEnforcedPath(
    const autolabor_coverage::EnforcedPath& message, std::string& reason) const
{
  const std::string global_frame = costmap_ros_->getGlobalFrameID();
  if (message.header.frame_id != global_frame)
  {
    reason = "enforced-path header is not in the global costmap frame";
    return false;
  }
  if (message.planner_mode >
      autolabor_coverage::EnforcedPath::MODE_ENFORCED_SWEEP)
  {
    reason = "unknown coverage planner mode";
    return false;
  }
  const bool hybrid = message.planner_mode ==
      autolabor_coverage::EnforcedPath::MODE_HYBRID_TRANSIT;
  const bool sweep = message.planner_mode ==
      autolabor_coverage::EnforcedPath::MODE_ENFORCED_SWEEP;
  const bool path_required = hybrid || sweep;
  const bool path_supplied = !message.path.poses.empty();
  if ((path_required || path_supplied) &&
      (message.path.header.frame_id != global_frame ||
       message.path.poses.size() < 2))
  {
    reason = "planner path is empty or uses the wrong frame";
    return false;
  }
  if (message.active != sweep)
  {
    reason = "enforced-path flag does not match the explicit planner mode";
    return false;
  }
  if ((hybrid && message.expected_gear !=
                     autolabor_coverage::EnforcedPath::GEAR_FORWARD &&
                 message.expected_gear !=
                     autolabor_coverage::EnforcedPath::GEAR_REVERSE) ||
      (!hybrid && message.expected_gear !=
                      autolabor_coverage::EnforcedPath::GEAR_AUTO))
  {
    reason = "planner mode and expected fixed gear are inconsistent";
    return false;
  }
  return true;
}

bool CoverageGlobalPlanner::updateEnforcedPath(
    const autolabor_coverage::EnforcedPath& message, std::string& reason)
{
  if (!validateEnforcedPath(message, reason))
    return false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // The topic is only a freshness channel.  Cross-transport scheduling must
    // not allow a delayed refresh from the previous segment to undo the mode
    // selected by the synchronous service transaction.
    if (message.plan_id != enforced_path_.plan_id ||
        message.segment_index != enforced_path_.segment_index ||
        message.path_generation != enforced_path_.path_generation ||
        message.planner_mode != enforced_path_.planner_mode ||
        message.expected_gear != enforced_path_.expected_gear ||
        message.active != enforced_path_.active)
    {
      reason = "refresh does not match the synchronously armed coverage segment";
      return false;
    }
    // A refresh only renews the lease.  In Hybrid mode the plugin may have
    // replaced the manager-supplied connector or rolling chunk after a
    // persistent live blockage; a delayed topic copy must not roll it back.
    enforced_path_.header.stamp = message.header.stamp;
    enforced_path_.path.header.stamp = message.path.header.stamp;
    enforced_path_received_ = ros::WallTime::now();
  }
  reason = "coverage planner-mode lease refreshed";
  return true;
}

bool CoverageGlobalPlanner::setOrdinaryGoalPolicyCallback(
    autolabor_coverage::SetOrdinaryGoalPolicy::Request& request,
    autolabor_coverage::SetOrdinaryGoalPolicy::Response& response)
{
  const auto& p = request.goal.pose.position;
  const auto& q = request.goal.pose.orientation;
  const double age = (ros::Time::now() - request.goal.header.stamp).toSec();
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  std::lock_guard<std::mutex> lock(mutex_);
  const bool reference_owner=coverage_active_ && reference_only_ &&
      request.goal_id==enforced_path_.plan_id;
  const bool ordinary_owner=!coverage_active_ &&
      std::regex_match(request.goal_id,std::regex("(sweeper-ai|tracking)-[0-9a-f]{32}"));
  if (!(reference_owner || ordinary_owner) ||
      request.goal.header.frame_id != costmap_ros_->getGlobalFrameID() ||
      request.goal.header.stamp.isZero() || age < -0.1 || age > 2.0 ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(norm) || std::abs(norm-1.0) > 1e-3 ||
      std::abs(q.x) > 1e-6 || std::abs(q.y) > 1e-6 || std::abs(p.z) > 1e-6 ||
      request.goal.header.stamp <= ordinary_policy_goal_.header.stamp)
  {
    response.success = false;
    response.message = "ordinary goal policy rejected: invalid goal, timestamp or ownership";
    return true;
  }
  ordinary_policy_goal_ = request.goal;
  ordinary_policy_yaw_free_ = request.yaw_free;
  ordinary_policy_sequence_ = kYawFreePlanPrefix |
      ((ordinary_policy_sequence_ + 1u) & kCoverageActionSequencePayload);
  response.success = true;
  response.message = "ordinary goal policy bound to navigation-frame pose and timestamp";
  return true;
}

bool CoverageGlobalPlanner::makeOrdinaryHybridPlan(
    const geometry_msgs::PoseStamped& start,const geometry_msgs::PoseStamped& goal,
    bool yaw_free,std::vector<geometry_msgs::PoseStamped>& plan,bool reference_guided,
    const std::vector<geometry_msgs::PoseStamped>* guide)
{
  const auto begin=std::chrono::steady_clock::now();
  auto snapshot=snapshotCostmap(costmap_ros_);
  const auto footprint=costmap_ros_->getRobotFootprint();
  auto config=ordinary_hybrid_config_;HybridAStarProfile profile;
  if(guide) {
    config.reference_path=*guide;
    config.reference_distance_weight=2.5;
    config.reference_heading_weight=.5;
  }
  ros::NodeHandle parent(ros::names::parentNamespace(private_nh_.getNamespace()));
  std::string local_name;parent.param<std::string>("local_planner_namespace",local_name,
      parent.getNamespace()+"/TebLocalPlannerROS");
  ros::NodeHandle local(local_name);
  local.param("min_turning_radius",config.minimum_turning_radius,1.35);
  double yaw_response=1.;local.param("yaw_response",yaw_response,1.);
  // Match IGO's identified physical curvature: yaw_response / request_radius.
  // TEB has no identified response parameter and keeps its configured radius.
  if(std::isfinite(yaw_response) && yaw_response>0 && yaw_response<=1)
    config.minimum_turning_radius/=yaw_response;
  local.param("max_vel_x",profile.max_forward_speed,.8);
  local.param("max_vel_x_backwards",profile.max_reverse_speed,.3);
  local.param("max_vel_theta",profile.max_angular_speed,.6);
  local.param("acc_lim_x",profile.linear_acceleration,1.);
  local.param("acc_lim_theta",profile.angular_acceleration,.5);
  local.param("allow_init_with_backwards_motion",profile.allow_reverse,true);
  local.param("motion_direction_mode",profile.direction,0);
  profile.allow_reverse=profile.allow_reverse && profile.max_reverse_speed>0.;
  profile.reverse_cost_weight=profile.direction==0?ordinary_reverse_cost_weight_:1.;
  profile.accept_goal_region=false;
  profile.goal_position_tolerance=.15;profile.goal_yaw_tolerance=.15;
  HybridAStarStatistics stats;std::string reason;
  bool success=false,cached=false;
  std::vector<double> settings{config.minimum_turning_radius,profile.max_forward_speed,
    profile.max_reverse_speed,profile.max_angular_speed,profile.linear_acceleration,
    profile.angular_acceleration,double(profile.allow_reverse),double(profile.direction),
    profile.reverse_cost_weight,double(yaw_free),snapshot.getResolution(),double(reference_guided)};
  settings.push_back(config.reference_distance_weight);settings.push_back(config.reference_heading_weight);
  for(const auto& pose:config.reference_path) {
    settings.push_back(pose.pose.position.x);settings.push_back(pose.pose.position.y);
    settings.push_back(cacheYaw(pose));
  }
  for(const auto& point:footprint) {settings.push_back(point.x);settings.push_back(point.y);}
  OrdinaryCacheCheck cache_check;cache_check.reason="new_goal_or_settings";
  if(!ordinary_hybrid_cache_.empty() && ordinary_hybrid_goal_.pose==goal.pose &&
     ordinary_hybrid_goal_.header.frame_id==goal.header.frame_id && settings==ordinary_hybrid_cache_settings_) {
    double xy=.5,yaw=.3;local.param("xy_goal_tolerance",xy,.5);local.param("yaw_goal_tolerance",yaw,.3);
    double cusp_xy=xy,cusp_yaw=yaw;
    local.param("cusp_xy_tolerance",cusp_xy,xy);local.param("cusp_yaw_tolerance",cusp_yaw,yaw);
    cache_check=checkRemainingOrdinaryPath(snapshot,footprint,ordinary_hybrid_cache_,start,
        ordinary_hybrid_progress_,ordinary_cache_distance_,ordinary_cache_heading_,cusp_xy,std::min(yaw,cusp_yaw),xy,yaw_free?M_PI:yaw);
    if(cache_check.valid) {
      plan=ordinary_hybrid_cache_;stats=ordinary_hybrid_cache_statistics_;success=cached=true;
    }
  }
  if(start.header.frame_id==costmap_ros_->getGlobalFrameID() &&
     goal.header.frame_id==costmap_ros_->getGlobalFrameID()) {
    if(!cached) success=hybrid_planner_.makePlan(&snapshot,footprint,start,goal,config,profile,plan,stats,reason);
  }
  else {plan.clear();reason="Hybrid A* pose frame differs from global costmap";}
  if(success) {
    if(!cached) {
      ordinary_hybrid_sequence_=(ordinary_hybrid_sequence_+1)&0x1FFFFFFFu;
      ordinary_hybrid_goal_=goal;
    }
    // 01 = ordinary kinematic path with body headings; bit 29 is yaw-free.
    // Existing coverage 11 and ordinary Navfn yaw-free 10 protocols are intact.
    const bool igo=local_name.find("IGOLocalPlannerROS")!=std::string::npos;
    const auto sequence=(igo?(0x40000000u|(yaw_free?0x20000000u:0u)):
                             (yaw_free?0x80000000u:0u))|ordinary_hybrid_sequence_;
    for(auto& point:plan) {point.header.seq=sequence;point.header.stamp=ros::Time::now();}
    if(!cached) {ordinary_hybrid_cache_=plan;ordinary_hybrid_cache_settings_=settings;ordinary_hybrid_cache_statistics_=stats;
      ordinary_hybrid_progress_=OrdinaryPathProgress();}
  }
  else ordinary_hybrid_cache_.clear();
  nav_msgs::Path message;message.header.frame_id=costmap_ros_->getGlobalFrameID();
  message.header.stamp=ros::Time::now();message.poses=plan;ordinary_plan_publisher_.publish(message);
  const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  double hz=1.;parent.param("planner_frequency",hz,1.);
  std::ostringstream out;
  out<<"{\"algorithm\":\"hybrid_astar\",\"compute_unit\":\"CPU\",\"success\":"<<(success?"true":"false")
     <<",\"plan_ms\":"<<ms<<",\"configured_hz\":"<<hz<<",\"expansions\":"<<stats.expansions
     <<",\"poses\":"<<plan.size()<<",\"minimum_turning_radius\":"<<config.minimum_turning_radius
     <<",\"direction_mode\":"<<profile.direction<<",\"reverse_cost_weight\":"<<profile.reverse_cost_weight
     <<",\"cached\":"<<(cached?"true":"false")
     <<",\"reference_guided\":"<<(reference_guided?"true":"false")
     <<",\"reference_detour\":"<<(reference_guided?"true":"false")
     <<",\"reference_distance_weight\":"<<config.reference_distance_weight
     <<",\"reference_heading_weight\":"<<config.reference_heading_weight
     <<",\"cache_reason\":\""<<cache_check.reason<<"\",\"cache_cursor\":"<<ordinary_hybrid_progress_.cursor
     <<",\"cache_distance\":"<<cache_check.distance<<",\"cache_heading_error\":"<<cache_check.heading_error
     <<",\"reverse_distance\":"<<stats.reverse_distance<<",\"direction_changes\":"<<stats.direction_changes
     <<",\"analytic\":"<<(stats.used_analytic_expansion?"true":"false")<<"}";
  std_msgs::String status;status.data=out.str();ordinary_status_publisher_.publish(status);
  if(!success) ROS_WARN_THROTTLE(1.,"Ordinary Hybrid A*: %s",reason.c_str());
  return success;
}

bool CoverageGlobalPlanner::makePlan(
    const geometry_msgs::PoseStamped& start,
    const geometry_msgs::PoseStamped& goal,
    std::vector<geometry_msgs::PoseStamped>& plan)
{
  std::lock_guard<std::recursive_mutex> tuning_guard(tuning_mutex_);
  if (!initialized_)
    return false;
  autolabor_coverage::EnforcedPath path;
  HybridAStarProfile transit_profile;
  double hybrid_replan_period = 1.0;
  bool active = false;
  bool reference_only = false;
  bool yaw_free = false;
  std::uint32_t yaw_free_sequence = 0;
  double age = std::numeric_limits<double>::infinity();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active = coverage_active_;
    reference_only = reference_only_;
    // move_base drops Header.seq during TF conversion, but a map->map
    // transform retains the stamp and pose. Never match by coordinates alone.
    yaw_free = ordinary_policy_yaw_free_ &&
        goal.header.stamp == ordinary_policy_goal_.header.stamp &&
        goal.header.frame_id == ordinary_policy_goal_.header.frame_id &&
        goal.pose == ordinary_policy_goal_.pose;
    yaw_free_sequence = ordinary_policy_sequence_;
    path = enforced_path_;
    transit_profile = transit_profile_;
    hybrid_replan_period = hybrid_replan_period_;
    if (!enforced_path_received_.isZero())
      age = (ros::WallTime::now() - enforced_path_received_).toSec();
  }
  if (!active)
  {
    if (path.planner_mode !=
        autolabor_coverage::EnforcedPath::MODE_ORDINARY_NAVFN)
    {
      ROS_ERROR_THROTTLE(
          1.0, "ordinary navigation ownership has a task-only planner mode");
      return false;
    }
    if(ordinary_planner_=="hybrid_astar")
      return makeOrdinaryHybridPlan(start,goal,yaw_free,plan);
    ROS_DEBUG_THROTTLE(2.0, "ordinary navigation is using Navfn");
    const bool success = makeNavfnPlan(start, goal, plan);
    if (success && yaw_free)
      for (auto& pose : plan)
        pose.header.seq = yaw_free_sequence;
    return success;
  }
  if (age > path_timeout_)
  {
    if (path.planner_mode ==
        autolabor_coverage::EnforcedPath::MODE_HYBRID_TRANSIT)
      publishHybridPathSafety(false);
    ROS_ERROR_THROTTLE(
        1.0, "coverage planner hand-off is stale; refusing any planner fallback");
    return false;
  }
  switch (path.planner_mode)
  {
    case autolabor_coverage::EnforcedPath::MODE_COVERAGE_NAVFN:
      if(ordinary_planner_=="hybrid_astar")
        return makeOrdinaryHybridPlan(start,goal,false,plan);
      ROS_DEBUG_THROTTLE(
          2.0, "coverage entry/inter-region navigation is using Navfn + TEB");
      return makeNavfnPlan(start, goal, plan);
    case autolabor_coverage::EnforcedPath::MODE_HYBRID_TRANSIT:
      return makeHybridPlan(start, goal, path, transit_profile,
                            hybrid_replan_period, plan);
    case autolabor_coverage::EnforcedPath::MODE_ENFORCED_SWEEP:
      if(reference_only) return makeReferencePlan(start,goal,path,plan,yaw_free);
      // A distant stale obstacle must not prevent entering a clear swath.
      // Re-anchor the check at the live start on every planner cycle so an
      // obstacle becomes blocking as it enters the forward horizon. Keep
      // the full remaining line for TEB and the existing sweep endpoint.
      return makeEnforcedPlan(start, goal, path, plan,
                              std::numeric_limits<double>::infinity(),
                              sweep_collision_check_horizon_);
    default:
      ROS_ERROR_THROTTLE(
          1.0, "coverage ownership has an invalid or ordinary planner mode");
      return false;
  }
}

bool CoverageGlobalPlanner::makeReferencePlan(
    const geometry_msgs::PoseStamped& start,
    const geometry_msgs::PoseStamped& goal,
    const autolabor_coverage::EnforcedPath& message,
    std::vector<geometry_msgs::PoseStamped>& plan,bool yaw_free)
{
  const auto& points=message.path.poses;
  if(points.size()<2 || goal.header.frame_id!=message.path.header.frame_id ||
     start.header.frame_id!=message.path.header.frame_id) return false;
  const auto& end=points.back().pose.position;
  double expected_yaw=0.,goal_yaw=0.;
  if(!normalizedYaw(points.back().pose.orientation,expected_yaw) ||
     !normalizedYaw(goal.pose.orientation,goal_yaw) ||
     std::hypot(goal.pose.position.x-end.x,goal.pose.position.y-end.y)>goal_match_tolerance_ ||
     yawError(expected_yaw,goal_yaw)>goal_yaw_match_tolerance_) return false;
  for(const auto& point:points) {
    double yaw=0.;
    if(point.header.frame_id!=message.path.header.frame_id ||
       !std::isfinite(point.pose.position.x) || !std::isfinite(point.pose.position.y) ||
       !normalizedYaw(point.pose.orientation,yaw)) return false;
  }
  const bool new_reference=reference_sequence_!=message.path.header.seq;
  if(new_reference) {
    reference_sequence_=message.path.header.seq;
    reference_progress_=OrdinaryPathProgress();reference_detour_=false;
    reference_begin_=0;
    ordinary_hybrid_cache_.clear();
  }
  const bool precision35=message.plan_id.rfind("precision35-",0)==0;
  if(!reference_detour_ || precision35) {
    const auto snapshot=snapshotCostmap(costmap_ros_);
    const auto footprint=costmap_ros_->getRobotFootprint();
    ros::NodeHandle parent(ros::names::parentNamespace(private_nh_.getNamespace()));
    std::string local_name;parent.param<std::string>("local_planner_namespace",local_name,
        parent.getNamespace()+"/IGOLocalPlannerROS");
    ros::NodeHandle local(local_name);
    double xy=.5,yaw=.3;local.param("xy_goal_tolerance",xy,.5);local.param("yaw_goal_tolerance",yaw,.3);
    auto progress=reference_progress_;
    const auto check=checkRemainingOrdinaryPath(snapshot,footprint,points,start,progress,
        ordinary_cache_distance_,ordinary_cache_heading_,.2,.15,xy,yaw);
    if(check.valid) {
      reference_progress_=progress;
      if(new_reference || reference_detour_) reference_begin_=check.nearest;
      if(reference_detour_ && precision35) {
        reference_detour_=false;ordinary_hybrid_cache_.clear();
        ROS_INFO("3.5 reference is clear; resuming remaining guide from sample %zu/%zu",
                 reference_begin_,points.size());
      }
    }
    else {
      if(!reference_detour_) ROS_INFO("Reference guide needs a global detour: %s; retaining destination (%.2f, %.2f)",
          check.reason.c_str(),goal.pose.position.x,goal.pose.position.y);
      reference_detour_=true;
    }
  }
  // Other tasks retain one collision-checked detour until destination handoff.
  // For precision 3.5, the check above can return to the original guide once
  // its whole remaining footprint sweep is clear and the car is nearby and
  // aligned. A lease refresh alone never switches sides or clears obstacles.
  if(reference_detour_) return makeOrdinaryHybridPlan(start,goal,yaw_free,plan,true,precision35?&points:nullptr);
  // A clear guide remains the preferred route; IGO checks its live stopping
  // continuation. Obstacles are retained in both global and local costmaps.
  // IGO resets its local cursor on a detour/reference switch and searches a
  // bounded forward window. Returning the whole P2->P3 loop here makes that
  // window land on the old outbound/turn section even when already near P3.
  // Keep the chosen suffix stable across normal 4 Hz refreshes; the complete
  // guide remains in the task's visualization and collision/progress checks.
  plan.assign(points.begin()+std::min(reference_begin_,points.size()-1),points.end());
  stampCoverageActionSequence(message,plan);
  if(yaw_free) for(auto& point:plan)
    point.header.seq=kYawFreePlanPrefix|(message.path.header.seq&kCoverageActionSequencePayload);
  nav_msgs::Path output;output.header=message.path.header;output.header.stamp=ros::Time::now();output.poses=plan;
  ordinary_plan_publisher_.publish(output);
  std_msgs::String status;status.data="{\"algorithm\":\"reference_path\",\"local_planner\":\"IGO\",\"hybrid_search\":false,\"success\":true,\"reference_start_index\":"+
      std::to_string(reference_begin_)+",\"reference_total_points\":"+std::to_string(points.size())+"}";
  ordinary_status_publisher_.publish(status);
  return true;
}

bool CoverageGlobalPlanner::makeHybridPlan(
    const geometry_msgs::PoseStamped& start,
    const geometry_msgs::PoseStamped& goal,
    const autolabor_coverage::EnforcedPath& message,
    const HybridAStarProfile& transit_profile,
    double replan_period,
    std::vector<geometry_msgs::PoseStamped>& plan)
{
  if (!validReplanPeriod(replan_period))
  {
    ROS_ERROR_THROTTLE(1.0, "coverage Hybrid A* replan period is invalid");
    return false;
  }
  const ros::WallTime now = ros::WallTime::now();
  std::vector<geometry_msgs::PoseStamped> cached_plan;
  const bool cache_valid = !hybrid_replan_every_cycle_ &&
      message.path.poses.size() >= 2 &&
      makeEnforcedPlan(start, goal, message, cached_plan,
                       hybrid_cache_max_deviation_,
                       hybrid_cache_collision_check_horizon_);

  // In the production event-triggered mode, the manager-supplied connector
  // is the single path authority.  This plugin validates it at move_base's
  // global-planner rate and publishes a fail-closed permit for the TEB command
  // mux.  It must not silently create a different path that only TEB can see
  // while the mux is still validating the old EnforcedPath generation.
  if (!hybrid_replan_every_cycle_)
  {
    publishHybridPathSafety(cache_valid);
    if (cache_valid)
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        hybrid_last_search_failed_ = false;
      }
      plan = std::move(cached_plan);
      ROS_DEBUG_THROTTLE(
          2.0, "coverage Hybrid A* reused its validated transition cache");
      return true;
    }
    ROS_WARN_THROTTLE(
        1.0,
        "Hybrid transition cache is unsafe or deviated; holding the "
        "TEB command mux at zero until the coverage manager replans");
    return false;
  }

  // The unconditional-search mode is retained only for isolated comparison.
  // It cannot authorize the production TEB command mux because its newly
  // generated path is not the manager's EnforcedPath.
  publishHybridPathSafety(false);

  bool failed_search_cooling_down = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double elapsed = hybrid_last_search_.isZero()
        ? std::numeric_limits<double>::infinity()
        : (now - hybrid_last_search_).toSec();
    failed_search_cooling_down =
        hybrid_last_search_failed_ && elapsed < replan_period;
  }
  // The manager-supplied Hybrid connector or rolling chunk is the active
  // kinematic reference.  Replacing a still-safe path periodically can flip
  // between forward/reverse or different homotopy classes while TEB tracks it.
  // Replan only when the immediate commitment horizon is blocked or the
  // vehicle has materially departed from the connector.  TEB already checks
  // its complete local horizon at 10 Hz; rejecting the whole remaining cache
  // here would make a distant live obstacle stop the vehicle before TEB has a
  // chance to leave the reference path.  The Qt period is therefore a retry
  // cooldown after an unsuccessful recovery search, not a timer that
  // invalidates a healthy path.
  if (failed_search_cooling_down)
  {
    ROS_WARN_THROTTLE(
        1.0,
        "Hybrid transition search failed; online search will retry "
        "after the %.1fs configured period",
        replan_period);
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (enforced_path_.plan_id != message.plan_id ||
        enforced_path_.segment_index != message.segment_index ||
        enforced_path_.planner_mode != message.planner_mode)
      return false;
    hybrid_last_search_ = now;
  }

  // Keep a blocked/deviation recovery search shorter than its retry period.
  // At the 1 s setting this bounds the planner thread to 0.8 s and
  // proportionally cuts the expansion budget; longer settings retain the
  // normal 1.5 s / 80000 ceiling.
  HybridAStarConfig online_config = hybrid_config_;
  online_config.planning_timeout = std::min(
      hybrid_config_.planning_timeout, std::max(0.20, 0.80 * replan_period));
  if (hybrid_config_.planning_timeout > 0.0)
  {
    const double fraction = std::min(
        1.0, online_config.planning_timeout / hybrid_config_.planning_timeout);
    online_config.max_expansions = std::min(
        hybrid_config_.max_expansions,
        std::max(
            10000, static_cast<int>(std::ceil(
                hybrid_config_.max_expansions * fraction))));
  }

  costmap_2d::Costmap2D snapshot = snapshotCostmap(costmap_ros_);
  HybridAStarStatistics statistics;
  std::string reason;
  std::vector<geometry_msgs::PoseStamped> replanned;
  geometry_msgs::PoseStamped kinematic_goal = goal;
  std::vector<geometry_msgs::PoseStamped> topology_plan;
  std::size_t topology_join_index = 0;
  bool rolling_horizon = false;
  if (hybrid_replan_every_cycle_)
  {
    const double direct_distance = std::hypot(
        goal.pose.position.x - start.pose.position.x,
        goal.pose.position.y - start.pose.position.y);
    if (direct_distance > hybrid_online_kinematic_horizon_)
    {
      if (!makeNavfnPlan(start, goal, topology_plan) ||
          topology_plan.size() < 2)
      {
        reason = "online topology guide has no known-free path";
      }
      else
      {
        double distance = 0.0;
        topology_join_index = topology_plan.size() - 1;
        for (std::size_t index = 1; index < topology_plan.size(); ++index)
        {
          distance += std::hypot(
              topology_plan[index].pose.position.x -
                  topology_plan[index - 1].pose.position.x,
              topology_plan[index].pose.position.y -
                  topology_plan[index - 1].pose.position.y);
          if (distance >= hybrid_online_kinematic_horizon_)
          {
            topology_join_index = index;
            break;
          }
        }
        if (topology_join_index + 1 < topology_plan.size())
        {
          rolling_horizon = true;
          kinematic_goal = topology_plan[topology_join_index];
          const geometry_msgs::PoseStamped& next =
              topology_plan[topology_join_index + 1];
          const double yaw = std::atan2(
              next.pose.position.y - kinematic_goal.pose.position.y,
              next.pose.position.x - kinematic_goal.pose.position.x);
          kinematic_goal.pose.orientation.x = 0.0;
          kinematic_goal.pose.orientation.y = 0.0;
          kinematic_goal.pose.orientation.z = std::sin(0.5 * yaw);
          kinematic_goal.pose.orientation.w = std::cos(0.5 * yaw);
        }
      }
    }
  }
  const bool topology_failed = hybrid_replan_every_cycle_ &&
      !reason.empty();
  if (topology_failed || !hybrid_planner_.makePlan(
          &snapshot, costmap_ros_->getRobotFootprint(), start, kinematic_goal,
          online_config, transit_profile, replanned, statistics, reason))
  {
    bool still_current = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      still_current = enforced_path_.plan_id == message.plan_id &&
          enforced_path_.segment_index == message.segment_index &&
          enforced_path_.planner_mode == message.planner_mode;
      if (still_current)
        hybrid_last_search_failed_ = true;
    }
    if (!still_current)
      return false;
    ROS_WARN_THROTTLE(
        1.0, "coverage Hybrid A* blocked-path replan failed: %s",
        reason.c_str());
    return false;
  }
  const std::size_t kinematic_pose_count = replanned.size();
  if (rolling_horizon)
  {
    // Keep the true action goal as the plan endpoint so move_base cannot
    // report success at the rolling waypoint.  TEB only consumes its bounded
    // lookahead, which remains inside the collision-checked Hybrid prefix;
    // the static Navfn suffix supplies topology and is regenerated next tick.
    replanned.insert(
        replanned.end(),
        topology_plan.begin() + static_cast<std::ptrdiff_t>(
            topology_join_index + 1),
        topology_plan.end());
  }
  bool still_current = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    still_current = enforced_path_.plan_id == message.plan_id &&
        enforced_path_.segment_index == message.segment_index &&
        enforced_path_.planner_mode == message.planner_mode;
    if (still_current)
    {
      enforced_path_.path.header.frame_id = start.header.frame_id;
      enforced_path_.path.header.stamp = ros::Time::now();
      enforced_path_.path.poses = replanned;
      hybrid_last_search_failed_ = false;
    }
  }
  if (!still_current)
    return false;
  stampCoverageActionSequence(message, replanned);
  plan = std::move(replanned);
  ROS_INFO(
      "coverage Hybrid A* %s replan (%.1fs retry cooldown): "
      "poses=%zu kinematic_prefix=%zu rolling=%s expansions=%zu "
      "cost=%.2fs reverse=%.2fm switches=%u analytic=%s",
      hybrid_replan_every_cycle_ ? "1 Hz online" : "blocked/deviation",
      replan_period,
      plan.size(), kinematic_pose_count, rolling_horizon ? "yes" : "no",
      statistics.expansions, statistics.estimated_time,
      statistics.reverse_distance, statistics.direction_changes,
      statistics.used_analytic_expansion ? "yes" : "no");
  return true;
}

bool CoverageGlobalPlanner::makeEnforcedPlan(
    const geometry_msgs::PoseStamped& start,
    const geometry_msgs::PoseStamped& goal,
    const autolabor_coverage::EnforcedPath& message,
    std::vector<geometry_msgs::PoseStamped>& plan,
    double maximum_start_deviation,
    double maximum_lethal_check_distance)
{
  const auto& poses = message.path.poses;
  if (poses.size() < 2 || message.path.header.frame_id.empty() ||
      start.header.frame_id != message.path.header.frame_id ||
      goal.header.frame_id != message.path.header.frame_id)
    return false;
  const geometry_msgs::Point& expected = poses.back().pose.position;
  const double goal_error = std::hypot(goal.pose.position.x - expected.x,
                                       goal.pose.position.y - expected.y);
  if (!std::isfinite(goal_error) || goal_error > goal_match_tolerance_)
  {
    ROS_ERROR_THROTTLE(1.0, "coverage goal does not match enforced path endpoint");
    return false;
  }
  double expected_yaw = 0.0;
  double goal_yaw = 0.0;
  if (!normalizedYaw(poses.back().pose.orientation, expected_yaw) ||
      !normalizedYaw(goal.pose.orientation, goal_yaw) ||
      yawError(expected_yaw, goal_yaw) > goal_yaw_match_tolerance_)
  {
    ROS_ERROR_THROTTLE(1.0,
                       "coverage goal yaw does not match enforced path endpoint");
    return false;
  }
  const auto& footprint = costmap_ros_->getRobotFootprint();
  if (footprint.size() < 3)
  {
    ROS_ERROR_THROTTLE(1.0, "coverage costmap footprint is unavailable");
    return false;
  }
  double inscribed_radius = 0.0;
  double circumscribed_radius = 0.0;
  costmap_2d::calculateMinAndMaxDistances(
      footprint, inscribed_radius, circumscribed_radius);
  // Validate every pose against one costmap generation.  Reading the live
  // layered map pose-by-pose could otherwise combine cells from two updates
  // and spuriously accept or reject a cached connector.
  costmap_2d::Costmap2D snapshot = snapshotCostmap(costmap_ros_);
  base_local_planner::CostmapModel world_model(snapshot);
  std::size_t nearest = 0;
  double nearest_squared = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < poses.size(); ++index)
  {
    const auto& point = poses[index].pose.position;
    const double dx = start.pose.position.x - point.x;
    const double dy = start.pose.position.y - point.y;
    const double squared = dx * dx + dy * dy;
    if (squared < nearest_squared)
    {
      nearest_squared = squared;
      nearest = index;
    }
  }
  if (!std::isfinite(nearest_squared) ||
      std::sqrt(nearest_squared) > maximum_start_deviation)
  {
    ROS_WARN_THROTTLE(
        1.0, "vehicle deviated %.2fm from the cached Hybrid transition",
        std::sqrt(nearest_squared));
    return false;
  }
  double start_yaw = 0.0;
  if (!normalizedYaw(start.pose.orientation, start_yaw))
    return false;
  unsigned int start_mx = 0;
  unsigned int start_my = 0;
  if (!snapshot.worldToMap(start.pose.position.x, start.pose.position.y,
                           start_mx, start_my) ||
      snapshot.getCost(start_mx, start_my) == costmap_2d::NO_INFORMATION ||
      world_model.footprintCost(
          start.pose.position.x, start.pose.position.y, start_yaw, footprint,
          inscribed_radius, circumscribed_radius) < 0.0)
  {
    ROS_WARN_THROTTLE(
        1.0, "coverage vehicle footprint is not in currently known free space");
    return false;
  }
  plan.clear();
  geometry_msgs::PoseStamped normalized_start = start;
  normalized_start.header.frame_id = message.path.header.frame_id;
  plan.push_back(normalized_start);
  const ros::Time stamp = ros::Time::now();
  double distance_from_start = 0.0;
  double previous_x = start.pose.position.x;
  double previous_y = start.pose.position.y;
  for (std::size_t index = nearest; index < poses.size(); ++index)
  {
    geometry_msgs::PoseStamped pose = poses[index];
    pose.header.stamp = stamp;
    if (!std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y))
      return false;
    double pose_yaw = 0.0;
    if (!normalizedYaw(pose.pose.orientation, pose_yaw))
      return false;
    distance_from_start += std::hypot(
        pose.pose.position.x - previous_x,
        pose.pose.position.y - previous_y);
    previous_x = pose.pose.position.x;
    previous_y = pose.pose.position.y;
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!snapshot.worldToMap(pose.pose.position.x,
                             pose.pose.position.y, mx, my))
      return false;
    const unsigned char cost = snapshot.getCost(mx, my);
    if (cost == costmap_2d::NO_INFORMATION)
      return false;
    const double footprint_cost = world_model.footprintCost(
        pose.pose.position.x, pose.pose.position.y, pose_yaw, footprint,
        inscribed_radius, circumscribed_radius);
    // Unknown space and map-boundary crossings remain forbidden over the
    // entire connector.  A live lethal obstacle only invalidates the stable
    // cache once it enters the near commitment horizon; until then the local
    // controller is allowed to form a collision-free homotopy around it.
    if (footprint_cost == -2.0 || footprint_cost == -3.0)
      return false;
    const bool check_lethal =
        !std::isfinite(maximum_lethal_check_distance) ||
        distance_from_start <= maximum_lethal_check_distance;
    if (check_lethal &&
        (cost == costmap_2d::LETHAL_OBSTACLE || footprint_cost == -1.0))
    {
      if (message.planner_mode ==
          autolabor_coverage::EnforcedPath::MODE_ENFORCED_SWEEP)
      {
        ROS_WARN_THROTTLE(
            1.0, "coverage sweep path is blocked %.2fm ahead "
                 "(%.2fm collision check horizon)",
            distance_from_start, maximum_lethal_check_distance);
      }
      else if (std::isfinite(maximum_lethal_check_distance))
      {
        ROS_WARN_THROTTLE(
            1.0,
            "coverage path is blocked inside the %.2fm commitment horizon",
            maximum_lethal_check_distance);
      }
      else
      {
        ROS_WARN_THROTTLE(1.0, "coverage enforced path is blocked");
      }
      return false;
    }
    // The live start pose already replaces the nearest cache anchor.  Sending
    // that anchor again can make TEB backtrack to a cusp that the previous
    // zero-velocity action has just accepted.  Validate it above, but continue
    // toward the next signed-motion sample whenever one exists.
    if (index == nearest && nearest + 1 < poses.size())
      continue;
    plan.push_back(std::move(pose));
  }
  if (plan.size() < 2)
    return false;
  stampCoverageActionSequence(message, plan);
  return true;
}

}  // namespace autolabor_coverage

PLUGINLIB_EXPORT_CLASS(autolabor_coverage::CoverageGlobalPlanner,
                       nav_core::BaseGlobalPlanner)
