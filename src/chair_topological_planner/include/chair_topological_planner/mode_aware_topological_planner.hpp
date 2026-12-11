#ifndef CHAIR_TOPOLOGICAL_PLANNER__MODE_AWARE_TOPOLOGICAL_PLANNER_HPP_
#define CHAIR_TOPOLOGICAL_PLANNER__MODE_AWARE_TOPOLOGICAL_PLANNER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "chair_topological_planner/route_graph.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

namespace chair_topological_planner
{

class ModeAwareTopologicalPlanner : public nav2_core::GlobalPlanner
{
public:
  ModeAwareTopologicalPlanner();
  ~ModeAwareTopologicalPlanner() override;

  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  void profileCallback(const std_msgs::msg::Int32MultiArray::SharedPtr message);

  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::unique_ptr<nav2_smac_planner::SmacPlannerLattice> lattice_configurator_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr profile_subscription_;
  std::string name_;
  std::string global_frame_;
  std::unique_ptr<RouteGraph> graph_;
  std::vector<double> preferred_clearance_;
  std::vector<double> clearance_weight_;
  std::vector<double> risk_weight_;
  std::vector<double> tracking_error_margin_;
  std::vector<double> heading_change_weight_;
  std::vector<double> reverse_cost_penalty_;
  std::vector<int64_t> allow_reverse_;
  double localization_uncertainty_{0.005};
  double localization_sigma_multiplier_{2.0};
  int max_iterations_{100000};
  double max_planning_time_{2.0};
  bool allow_reverse_expansion_{false};
  bool admissible_heuristic_{false};
  double heuristic_weight_{1.25};
  double portal_capture_radius_{0.35};
  double goal_capture_radius_{0.60};
  bool prune_open_space_turns_{true};
  mutable std::mutex profile_mutex_;
  std::mutex planning_mutex_;
  int mode_{1};
};

}  // namespace chair_topological_planner

#endif  // CHAIR_TOPOLOGICAL_PLANNER__MODE_AWARE_TOPOLOGICAL_PLANNER_HPP_
