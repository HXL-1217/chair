#include "chair_topological_planner/mode_aware_topological_planner.hpp"

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>
#include <nav2_core/exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace chair_topological_planner
{
namespace
{
constexpr std::size_t kProfileCount = 3;

template<typename ValueT>
void declareAndRead(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & parameter_name,
  const std::vector<ValueT> & default_value,
  std::vector<ValueT> & output)
{
  output = node->declare_parameter<std::vector<ValueT>>(parameter_name, default_value);
  if (output.size() != kProfileCount) {
    throw std::runtime_error(parameter_name + " must contain exactly three entries");
  }
}

double distance(const geometry_msgs::msg::Pose & first, const geometry_msgs::msg::Pose & second)
{
  return std::hypot(
    first.position.x - second.position.x,
    first.position.y - second.position.y);
}
}  // namespace

void ModeAwareTopologicalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  parent_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("Planner lifecycle node expired during configuration");
  }
  name_ = std::move(name);
  costmap_ros_ = std::move(costmap_ros);
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();

  const auto graph_file = node->declare_parameter<std::string>(name_ + ".graph_file", "");
  if (!graph_file.empty()) {
    graph_ = std::make_unique<RouteGraph>(RouteGraph::load(graph_file));
  }

  declareAndRead(node, name_ + ".minimum_width", std::vector<double>(3, 0.0), minimum_width_);
  declareAndRead(node, name_ + ".preferred_width", std::vector<double>(3, 0.0), preferred_width_);
  declareAndRead(node, name_ + ".narrow_weight", std::vector<double>(3, 0.0), narrow_weight_);
  declareAndRead(node, name_ + ".risk_weight", std::vector<double>(3, 0.0), risk_weight_);
  declareAndRead(node, name_ + ".turn_weight", std::vector<double>(3, 0.0), turn_weight_);
  declareAndRead(node, name_ + ".reverse_penalty", std::vector<double>(3, 0.0), reverse_penalty_);
  declareAndRead(node, name_ + ".maximum_turn", std::vector<double>(3, 6.283185307179586), maximum_turn_);
  declareAndRead(node, name_ + ".speed_level_mps", std::vector<double>(3, 0.50), speed_level_mps_);
  declareAndRead(node, name_ + ".allow_reverse", std::vector<int64_t>(3, 0), allow_reverse_);
  for (std::size_t i = 0; i < kProfileCount; ++i) {
    const bool invalid =
      !std::isfinite(minimum_width_[i]) || minimum_width_[i] < 0.0 ||
      !std::isfinite(preferred_width_[i]) || preferred_width_[i] < minimum_width_[i] ||
      !std::isfinite(narrow_weight_[i]) || narrow_weight_[i] < 0.0 ||
      !std::isfinite(risk_weight_[i]) || risk_weight_[i] < 0.0 ||
      !std::isfinite(turn_weight_[i]) || turn_weight_[i] < 0.0 ||
      !std::isfinite(reverse_penalty_[i]) || reverse_penalty_[i] < 0.0 ||
      !std::isfinite(maximum_turn_[i]) || maximum_turn_[i] < 0.0 ||
      (allow_reverse_[i] != 0 && allow_reverse_[i] != 1);
    if (invalid) {
      throw std::runtime_error("Invalid route scoring parameters for profile_" + std::to_string(i));
    }
  }
  for (const double speed : speed_level_mps_) {
    if (!std::isfinite(speed) || speed <= 0.0) {
      throw std::runtime_error("Speed level values must be finite and greater than zero");
    }
  }

  smac_planner_ = std::make_unique<nav2_smac_planner::SmacPlannerLattice>();
  smac_planner_->configure(parent, name_ + ".Smac", std::move(tf), costmap_ros_);

  const auto profile_topic = node->declare_parameter<std::string>(
    name_ + ".profile_topic", "/drive_profile");
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
  qos.reliable().transient_local();
  profile_subscription_ = node->create_subscription<std_msgs::msg::Int32MultiArray>(
    profile_topic, qos,
    std::bind(&ModeAwareTopologicalPlanner::profileCallback, this, std::placeholders::_1));

  if (graph_) {
    RCLCPP_INFO(node->get_logger(), "Loaded %zu topological nodes and %zu route edges",
      graph_->nodes().size(), graph_->edges().size());
  } else {
    RCLCPP_INFO(node->get_logger(), "No annotated route graph configured, using Smac Lattice directly");
  }
}

void ModeAwareTopologicalPlanner::cleanup()
{
  profile_subscription_.reset();
  graph_.reset();
  if (smac_planner_) {
    smac_planner_->cleanup();
    smac_planner_.reset();
  }
  costmap_ = nullptr;
  costmap_ros_.reset();
}

void ModeAwareTopologicalPlanner::activate()
{
  if (smac_planner_) {
    smac_planner_->activate();
  }
}

void ModeAwareTopologicalPlanner::deactivate()
{
  if (smac_planner_) {
    smac_planner_->deactivate();
  }
}

void ModeAwareTopologicalPlanner::profileCallback(
  const std_msgs::msg::Int32MultiArray::SharedPtr message)
{
  if (message->data.size() < 2 || message->data[0] < 0 || message->data[0] >= 3 ||
    message->data[1] < 0 || message->data[1] >= 3)
  {
    auto node = parent_.lock();
    if (node) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
        "Ignoring invalid /drive_profile message. Expected [mode, speed_level] in [0, 2]");
    }
    return;
  }
  std::lock_guard<std::mutex> lock(profile_mutex_);
  mode_ = message->data[0];
  speed_level_ = message->data[1];
}

ProfileCost ModeAwareTopologicalPlanner::profileCost(int & selected_mode) const
{
  std::lock_guard<std::mutex> lock(profile_mutex_);
  const auto index = static_cast<std::size_t>(mode_);
  const auto speed_index = static_cast<std::size_t>(speed_level_);
  selected_mode = mode_;
  return {
    minimum_width_.at(index), preferred_width_.at(index), narrow_weight_.at(index),
    risk_weight_.at(index), turn_weight_.at(index), reverse_penalty_.at(index),
    maximum_turn_.at(index), speed_level_mps_.at(speed_index), allow_reverse_.at(index) != 0};
}

geometry_msgs::msg::PoseStamped ModeAwareTopologicalPlanner::nodePose(
  const RouteNode & route_node, const std::string & frame) const
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame;
  if (auto node = parent_.lock()) {
    pose.header.stamp = node->now();
  }
  pose.pose.position.x = route_node.x;
  pose.pose.position.y = route_node.y;
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, route_node.yaw);
  pose.pose.orientation = tf2::toMsg(quaternion);
  return pose;
}

bool ModeAwareTopologicalPlanner::edgePathIsClear(const RouteEdge & edge) const
{
  if (!costmap_) {
    return false;
  }
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap_);
  const auto footprint = costmap_ros_->getRobotFootprint();
  const double step = std::max(0.02, costmap_->getResolution() * 0.5);
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());

  for (std::size_t i = 0; i < edge.path_xyyaw.size(); i += 3) {
    if (i == 0) {
      const double footprint_cost = checker.footprintCostAtPose(
        edge.path_xyyaw[i], edge.path_xyyaw[i + 1], edge.path_xyyaw[i + 2], footprint);
      if (footprint_cost < 0.0 ||
        footprint_cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
      {
        return false;
      }
      continue;
    }
    const double x0 = edge.path_xyyaw[i - 3];
    const double y0 = edge.path_xyyaw[i - 2];
    const double yaw0 = edge.path_xyyaw[i - 1];
    const double x1 = edge.path_xyyaw[i];
    const double y1 = edge.path_xyyaw[i + 1];
    const double yaw1 = edge.path_xyyaw[i + 2];
    const double length = std::hypot(x1 - x0, y1 - y0);
    const auto steps = std::max(1, static_cast<int>(std::ceil(length / step)));
    const double yaw_delta = std::remainder(yaw1 - yaw0, 2.0 * 3.14159265358979323846);
    for (int step_index = 1; step_index <= steps; ++step_index) {
      const double fraction = static_cast<double>(step_index) / steps;
      const double x = x0 + fraction * (x1 - x0);
      const double y = y0 + fraction * (y1 - y0);
      const double yaw = yaw0 + fraction * yaw_delta;
      const double footprint_cost = checker.footprintCostAtPose(x, y, yaw, footprint);
      if (footprint_cost < 0.0 ||
        footprint_cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
      {
        return false;
      }
    }
  }
  return true;
}

nav_msgs::msg::Path ModeAwareTopologicalPlanner::planThroughGraph(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::string & start_region,
  const std::string & goal_region)
{
  int selected_mode;
  const auto profile = profileCost(selected_mode);
  const auto start_nodes = graph_->nodesInRegion(start_region);
  const auto goal_nodes = graph_->nodesInRegion(goal_region);
  std::vector<bool> edge_available;
  edge_available.reserve(graph_->edges().size());
  for (const auto & edge : graph_->edges()) {
    edge_available.push_back(edgePathIsClear(edge));
  }
  struct Candidate
  {
    RouteResult route;
    nav_msgs::msg::Path entry_path;
    nav_msgs::msg::Path exit_path;
    double estimated_cost;
  };
  std::vector<Candidate> candidates;

  for (const auto start_index : start_nodes) {
    for (const auto goal_index : goal_nodes) {
      auto route = graph_->shortestRoute(start_index, goal_index, profile, edge_available);
      if (!std::isfinite(route.cost)) {
        continue;
      }
      try {
        const auto start_pose = nodePose(graph_->node(start_index), global_frame_);
        const auto goal_pose = nodePose(graph_->node(goal_index), global_frame_);
        auto entry_path = smac_planner_->createPlan(start, start_pose);
        auto exit_path = smac_planner_->createPlan(goal_pose, goal);
        const auto pathLength = [](const nav_msgs::msg::Path & path) {
            double length = 0.0;
            for (std::size_t i = 1; i < path.poses.size(); ++i) {
              length += distance(path.poses[i - 1].pose, path.poses[i].pose);
            }
            return length;
          };
        const double connector_cost =
          (pathLength(entry_path) + pathLength(exit_path)) / profile.speed;
        const double estimated_cost = route.cost + connector_cost;
        candidates.push_back({std::move(route),
          std::move(entry_path), std::move(exit_path), estimated_cost});
      } catch (const std::exception &) {
        continue;
      }
    }
  }

  std::sort(candidates.begin(), candidates.end(), [](const Candidate & first, const Candidate & second) {
    return first.estimated_cost < second.estimated_cost;
  });

  for (const auto & candidate : candidates) {
    nav_msgs::msg::Path result;
    result.header.frame_id = global_frame_;
    if (auto node = parent_.lock()) {
      result.header.stamp = node->now();
    }
    const auto append_pose = [&result](geometry_msgs::msg::PoseStamped pose) {
        if (!result.poses.empty()) {
          const auto & previous = result.poses.back().pose;
          const double yaw_difference = std::remainder(
            tf2::getYaw(previous.orientation) - tf2::getYaw(pose.pose.orientation),
            2.0 * 3.14159265358979323846);
          if (distance(previous, pose.pose) < 1e-4 && std::abs(yaw_difference) < 1e-3) {
            return;
          }
        }
        result.poses.push_back(std::move(pose));
      };
    for (const auto & pose : candidate.entry_path.poses) {
      append_pose(pose);
    }
    for (const auto edge_index : candidate.route.edge_indices) {
      const auto & edge = graph_->edge(edge_index);
      for (std::size_t i = 0; i < edge.path_xyyaw.size(); i += 3) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = result.header;
        pose.pose.position.x = edge.path_xyyaw[i];
        pose.pose.position.y = edge.path_xyyaw[i + 1];
        tf2::Quaternion quaternion;
        quaternion.setRPY(0.0, 0.0, edge.path_xyyaw[i + 2]);
        pose.pose.orientation = tf2::toMsg(quaternion);
        append_pose(std::move(pose));
      }
    }
    for (const auto & pose : candidate.exit_path.poses) {
      append_pose(pose);
    }
    if (auto node = parent_.lock()) {
      RCLCPP_INFO(node->get_logger(), "Selected topological route for profile_%d with estimated cost %.3f",
        selected_mode, candidate.estimated_cost);
    }
    return result;
  }
  throw nav2_core::PlannerException(
          "No collision-free topological route connects the start and goal regions");
}

nav_msgs::msg::Path ModeAwareTopologicalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  if (!graph_) {
    return smac_planner_->createPlan(start, goal);
  }
  const auto start_region = graph_->regionAt(start.pose.position.x, start.pose.position.y);
  const auto goal_region = graph_->regionAt(goal.pose.position.x, goal.pose.position.y);
  if (start_region.empty() || goal_region.empty() || start_region == goal_region) {
    return smac_planner_->createPlan(start, goal);
  }
  if (graph_->nodesInRegion(start_region).empty() || graph_->nodesInRegion(goal_region).empty()) {
    return smac_planner_->createPlan(start, goal);
  }
  return planThroughGraph(start, goal, start_region, goal_region);
}

}  // namespace chair_topological_planner

PLUGINLIB_EXPORT_CLASS(
  chair_topological_planner::ModeAwareTopologicalPlanner, nav2_core::GlobalPlanner)
