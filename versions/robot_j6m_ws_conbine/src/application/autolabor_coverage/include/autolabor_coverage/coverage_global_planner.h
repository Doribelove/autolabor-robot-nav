#ifndef AUTOLABOR_COVERAGE_COVERAGE_GLOBAL_PLANNER_H
#define AUTOLABOR_COVERAGE_COVERAGE_GLOBAL_PLANNER_H

#include <autolabor_coverage/EnforcedPath.h>
#include <autolabor_coverage/HybridTuningConfig.h>
#include <dynamic_reconfigure/server.h>
#include <autolabor_coverage/PlanHybridTransitionsAction.h>
#include <autolabor_coverage/PrecomputeTransitions.h>
#include <autolabor_coverage/SetEnforcedPath.h>
#include <autolabor_coverage/SetOrdinaryGoalPolicy.h>
#include <autolabor_coverage/TransitProfile.h>
#include <autolabor_coverage/hybrid_a_star.h>
#include <autolabor_coverage/ordinary_path_cache.h>
#include <actionlib/server/simple_action_server.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/GetPlan.h>
#include <navfn/navfn_ros.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace autolabor_coverage
{

class CoverageGlobalPlanner : public nav_core::BaseGlobalPlanner
{
public:
  CoverageGlobalPlanner() = default;
  CoverageGlobalPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);

  void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) override;
  bool makePlan(const geometry_msgs::PoseStamped& start,
                const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override;

private:
  bool setOrdinaryGoalPolicyCallback(
      autolabor_coverage::SetOrdinaryGoalPolicy::Request& request,
      autolabor_coverage::SetOrdinaryGoalPolicy::Response& response);
  geometry_msgs::PoseStamped ordinary_policy_goal_;
  bool ordinary_policy_yaw_free_ = false;
  std::uint32_t ordinary_policy_sequence_ = 0;
  ros::ServiceServer ordinary_goal_policy_service_;
  void pathCallback(const autolabor_coverage::EnforcedPath::ConstPtr& message);
  bool setPathCallback(autolabor_coverage::SetEnforcedPath::Request& request,
                       autolabor_coverage::SetEnforcedPath::Response& response);
  bool setReferencePathCallback(autolabor_coverage::SetEnforcedPath::Request& request,
                                autolabor_coverage::SetEnforcedPath::Response& response);
  bool applyPath(autolabor_coverage::SetEnforcedPath::Request& request,
                 autolabor_coverage::SetEnforcedPath::Response& response, bool reference_only);
  bool makeReferencePlan(const geometry_msgs::PoseStamped& start,
      const geometry_msgs::PoseStamped& goal,
      const autolabor_coverage::EnforcedPath& message,
      std::vector<geometry_msgs::PoseStamped>& plan,bool yaw_free);
  std::uint32_t reference_sequence_=0;
  bool reference_detour_=false;
  OrdinaryPathProgress reference_progress_;
  // Stable suffix origin for each reference handoff; do not re-send travelled
  // loop prefixes when the local planner returns from a Hybrid detour.
  size_t reference_begin_=0;
  bool precomputeCallback(
      autolabor_coverage::PrecomputeTransitions::Request& request,
      autolabor_coverage::PrecomputeTransitions::Response& response);
  bool navfnPreviewCallback(nav_msgs::GetPlan::Request& request,
                            nav_msgs::GetPlan::Response& response);
  bool makeNavfnPlan(
      const geometry_msgs::PoseStamped& start,
      const geometry_msgs::PoseStamped& goal,
      std::vector<geometry_msgs::PoseStamped>& plan);
  bool makeOrdinaryHybridPlan(const geometry_msgs::PoseStamped& start,
      const geometry_msgs::PoseStamped& goal,bool yaw_free,
      std::vector<geometry_msgs::PoseStamped>& plan,bool reference_guided=false,
      const std::vector<geometry_msgs::PoseStamped>* guide=nullptr);
  std::string ordinary_planner_="navfn";
  HybridAStarConfig ordinary_hybrid_config_;
  double ordinary_reverse_cost_weight_=4.;
  ros::Publisher ordinary_plan_publisher_,ordinary_status_publisher_;
  geometry_msgs::PoseStamped ordinary_hybrid_goal_;
  std::uint32_t ordinary_hybrid_sequence_=0;
  std::vector<geometry_msgs::PoseStamped> ordinary_hybrid_cache_;
  std::vector<double> ordinary_hybrid_cache_settings_;
  HybridAStarStatistics ordinary_hybrid_cache_statistics_;
  OrdinaryPathProgress ordinary_hybrid_progress_;
  double ordinary_cache_distance_=.60,ordinary_cache_heading_=.60;
  bool makeNavfnPlanWithTolerance(
      const geometry_msgs::PoseStamped& start,
      const geometry_msgs::PoseStamped& goal,
      double tolerance,
      std::vector<geometry_msgs::PoseStamped>& plan);
  void planHybridExecute(
      const autolabor_coverage::PlanHybridTransitionsGoalConstPtr& goal);
  bool computeTransitions(
      const std::string& plan_id,
      const std::vector<autolabor_coverage::HybridTransitionRequest>& transitions,
      const autolabor_coverage::TransitProfile& transit_profile,
      double total_timeout_sec,
      std::vector<autolabor_coverage::HybridTransitionResult>& results,
      std::string& message,
      const std::function<bool()>& cancel_requested,
      const std::function<void(const autolabor_coverage::HybridTransitionRequest&,
                               std::uint8_t, const std::string&)>& feedback);
  bool makeStagedHybridPlan(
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
      std::string& reason) const;
  bool validateEnforcedPath(const autolabor_coverage::EnforcedPath& message,
                            std::string& reason) const;
  bool updateEnforcedPath(const autolabor_coverage::EnforcedPath& message,
                          std::string& reason);
  bool makeEnforcedPlan(const geometry_msgs::PoseStamped& start,
                        const geometry_msgs::PoseStamped& goal,
                        const autolabor_coverage::EnforcedPath& message,
                        std::vector<geometry_msgs::PoseStamped>& plan,
                        double maximum_start_deviation =
                            std::numeric_limits<double>::infinity(),
                        double maximum_lethal_check_distance =
                            std::numeric_limits<double>::infinity());
  bool makeHybridPlan(const geometry_msgs::PoseStamped& start,
                      const geometry_msgs::PoseStamped& goal,
                      const autolabor_coverage::EnforcedPath& message,
                      const HybridAStarProfile& transit_profile,
                      double replan_period,
                      std::vector<geometry_msgs::PoseStamped>& plan);
  void publishHybridPathSafety(bool safe);

  std::string tuning_state_file_;
  HybridTuningConfig last_tuning_config_;
  std::recursive_mutex tuning_mutex_;
  std::unique_ptr<dynamic_reconfigure::Server<HybridTuningConfig>> tuning_server_;
  bool initialized_ = false;
  bool coverage_active_ = false;
  double goal_match_tolerance_ = 0.35;
  double goal_yaw_match_tolerance_ = 0.20;
  double path_timeout_ = 1.0;
  double sweep_collision_check_horizon_ = 5.0;
  double hybrid_cache_max_deviation_ = 0.60;
  double hybrid_cache_collision_check_horizon_ = 3.00;
  double hybrid_online_kinematic_horizon_ = 12.0;
  double hybrid_replan_period_ = 1.0;
  bool hybrid_replan_every_cycle_ = false;
  ros::NodeHandle private_nh_;
  ros::Subscriber path_subscriber_;
  ros::ServiceServer set_path_service_, reference_path_service_;
  bool reference_only_ = false;
  ros::ServiceServer precompute_service_;
  ros::ServiceServer navfn_preview_service_;
  std::unique_ptr<actionlib::SimpleActionServer<
      autolabor_coverage::PlanHybridTransitionsAction>> hybrid_action_server_;
  ros::Publisher hybrid_path_safe_publisher_;
  navfn::NavfnROS fallback_;
  HybridAStarPlanner hybrid_planner_;
  HybridAStarConfig hybrid_config_;
  double hybrid_primary_window_size_ = 6.0;
  double hybrid_fallback_window_size_ = 10.0;
  double hybrid_primary_window_timeout_ = 0.75;
  double hybrid_fallback_window_timeout_ = 1.25;
  int hybrid_parallel_searches_ = 2;
  double hybrid_parallel_heuristic_weight_ = 1.35;
  double hybrid_parallel_improvement_timeout_ = 0.10;
  HybridAStarProfile transit_profile_;
  costmap_2d::Costmap2DROS* costmap_ros_ = nullptr;
  autolabor_coverage::EnforcedPath enforced_path_;
  ros::WallTime enforced_path_received_;
  ros::WallTime hybrid_last_search_;
  bool hybrid_last_search_failed_ = false;
  std::mutex mutex_;
  std::mutex navfn_mutex_;
};

}  // namespace autolabor_coverage

#endif
