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
  class LatticePlanner;
  struct ScoredPath;

  void profileCallback(const std_msgs::msg::Int32MultiArray::SharedPtr message);
  ProfileCost profileCost(int & selected_mode) const;
  geometry_msgs::msg::PoseStamped nodePose(
    double x, double y, double yaw) const;
  bool pathIsClear(const std::vector<double> & path_xyyaw) const;
  bool joinIsClear(const geometry_msgs::msg::Pose & from, const geometry_msgs::msg::Pose & to) const;
  ScoredPath planOnMap(const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal, const ProfileCost & profile);
  ScoredPath planThroughGraph(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::string & start_region,
    const std::string & goal_region,
    const ProfileCost & profile);

  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::unique_ptr<LatticePlanner> smac_planner_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr profile_subscription_;
  std::string name_;
  std::string global_frame_;
  std::unique_ptr<RouteGraph> graph_;
  std::vector<double> minimum_width_;
  std::vector<double> preferred_width_;
  std::vector<double> narrow_weight_;
  std::vector<double> risk_weight_;
  std::vector<double> turn_weight_;
  std::vector<double> reverse_penalty_;
  std::vector<double> maximum_turn_;
  std::vector<double> speed_level_mps_;
  std::vector<int64_t> allow_reverse_;
  mutable std::mutex profile_mutex_;
  std::mutex planning_mutex_;
  int mode_{0};
  int speed_level_{1};
};

}  // namespace chair_topological_planner

#endif  // CHAIR_TOPOLOGICAL_PLANNER__MODE_AWARE_TOPOLOGICAL_PLANNER_HPP_
