#include "chair_topological_planner/mode_aware_topological_planner.hpp"

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_core/exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace chair_topological_planner
{
namespace
{
constexpr std::size_t kProfileCount = 3;
constexpr double kTwoPi = 6.28318530717958647692;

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

double pathLength(const nav_msgs::msg::Path & path)
{
  double length = 0.0;
  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    length += distance(path.poses[i - 1].pose, path.poses[i].pose);
  }
  return length;
}

void blockPassage(nav2_costmap_2d::Costmap2D & costmap, const RouteEdge & edge)
{
  const auto & points = edge.path_xyyaw;
  double to_midpoint = routeLength(edge) * 0.5;
  for (std::size_t i = 3; i < points.size(); i += 3) {
    const double dx = points[i] - points[i - 3];
    const double dy = points[i + 1] - points[i - 2];
    const double span = std::hypot(dx, dy);
    if (span == 0.0 || to_midpoint > span) {
      to_midpoint -= span;
      continue;
    }
    const double ux = dx / span;
    const double uy = dy / span;
    const double midpoint_x = points[i - 3] + ux * to_midpoint;
    const double midpoint_y = points[i - 2] + uy * to_midpoint;
    const double resolution = costmap.getResolution();
    const double half_depth = 1.5 * resolution;
    const double half_width = 0.5 * edge.width + 2.0 * resolution;
    const double reach = std::hypot(half_depth, half_width);
    int min_x, min_y, max_x, max_y;
    costmap.worldToMapEnforceBounds(midpoint_x - reach, midpoint_y - reach, min_x, min_y);
    costmap.worldToMapEnforceBounds(midpoint_x + reach, midpoint_y + reach, max_x, max_y);
    for (int mx = min_x; mx <= max_x; ++mx) {
      for (int my = min_y; my <= max_y; ++my) {
        double x, y;
        costmap.mapToWorld(mx, my, x, y);
        x -= midpoint_x;
        y -= midpoint_y;
        if (std::abs(x * ux + y * uy) <= half_depth &&
          std::abs(x * uy - y * ux) <= half_width)
        {
          costmap.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
    return;
  }
}
}  // namespace

class ModeAwareTopologicalPlanner::LatticePlanner : public nav2_smac_planner::SmacPlannerLattice
{
public:
  void setPlanningMap(nav2_costmap_2d::Costmap2D & live, const RouteGraph * graph = nullptr)
  {
    std::lock_guard<std::mutex> planner_lock(_mutex);
    _costmap = &live;
    if (graph && !graph->edges().empty()) {
      {
        std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*live.getMutex());
        planning_map_ = live;
      }
      // Metric searches share this copy. Annotated edges are checked against the live map.
      for (const auto & edge : graph->edges()) {
        blockPassage(planning_map_, edge);
      }
      _costmap = &planning_map_;
      // The obstacle heuristic is map-dependent and cannot be reused across this mask.
      _search_info.cache_obstacle_heuristic = false;
    }
    _collision_checker.setCostmap(_costmap);
  }

private:
  nav2_costmap_2d::Costmap2D planning_map_;
};

struct ModeAwareTopologicalPlanner::ScoredPath
{
  nav_msgs::msg::Path path;
  double cost{std::numeric_limits<double>::infinity()};
};

ModeAwareTopologicalPlanner::ModeAwareTopologicalPlanner() = default;
ModeAwareTopologicalPlanner::~ModeAwareTopologicalPlanner() = default;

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

  smac_planner_ = std::make_unique<LatticePlanner>();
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
  double x, double y, double yaw) const
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = global_frame_;
  if (auto node = parent_.lock()) {
    pose.header.stamp = node->now();
  }
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, yaw);
  pose.pose.orientation = tf2::toMsg(quaternion);
  return pose;
}

bool ModeAwareTopologicalPlanner::pathIsClear(const std::vector<double> & path_xyyaw) const
{
  if (!costmap_) {
    return false;
  }
  const auto footprint = costmap_ros_->getRobotFootprint();
  if (footprint.size() < 3) {
    return false;
  }
  const double step = std::max(0.02, costmap_->getResolution() * 0.5);
  double footprint_radius = 0.0;
  for (const auto & point : footprint) {
    footprint_radius = std::max(footprint_radius, std::hypot(point.x, point.y));
  }
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
  std::vector<geometry_msgs::msg::Point> oriented_footprint;
  std::vector<nav2_costmap_2d::MapLocation> polygon(footprint.size());
  std::vector<nav2_costmap_2d::MapLocation> covered_cells;

  const auto pose_is_clear = [&](double x, double y, double yaw) {
      unsigned int mx, my;
      if (!costmap_->worldToMap(x, y, mx, my) ||
        costmap_->getCost(mx, my) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
      {
        return false;
      }

      nav2_costmap_2d::transformFootprint(x, y, yaw, footprint, oriented_footprint);
      for (std::size_t i = 0; i < oriented_footprint.size(); ++i) {
        if (!costmap_->worldToMap(
            oriented_footprint[i].x, oriented_footprint[i].y, polygon[i].x, polygon[i].y))
        {
          return false;
        }
      }
      // The inscribed inflation cost applies at the robot center. Checking it again on the
      // footprint would count the robot's radius twice. Test occupied and unknown cells here.
      covered_cells.clear();
      costmap_->convexFillCells(polygon, covered_cells);
      return std::none_of(covered_cells.begin(), covered_cells.end(), [&](const auto & cell) {
               return costmap_->getCost(cell.x, cell.y) >= nav2_costmap_2d::LETHAL_OBSTACLE;
             });
    };
  if (!pose_is_clear(path_xyyaw[0], path_xyyaw[1], path_xyyaw[2])) {
    return false;
  }
  for (std::size_t i = 3; i < path_xyyaw.size(); i += 3) {
    const double x0 = path_xyyaw[i - 3];
    const double y0 = path_xyyaw[i - 2];
    const double yaw0 = path_xyyaw[i - 1];
    const double dx = path_xyyaw[i] - x0;
    const double dy = path_xyyaw[i + 1] - y0;
    const double dyaw = std::remainder(path_xyyaw[i + 2] - yaw0, kTwoPi);
    const double travel = std::hypot(dx, dy) + footprint_radius * std::abs(dyaw);
    const int steps = std::max(1, static_cast<int>(std::ceil(travel / step)));
    for (int step_index = 1; step_index <= steps; ++step_index) {
      const double fraction = static_cast<double>(step_index) / steps;
      if (!pose_is_clear(x0 + fraction * dx, y0 + fraction * dy, yaw0 + fraction * dyaw)) {
        return false;
      }
    }
  }
  return true;
}

bool ModeAwareTopologicalPlanner::joinIsClear(
  const geometry_msgs::msg::Pose & from, const geometry_msgs::msg::Pose & to) const
{
  // Smac returns grid positions. Larger gaps can indicate a tolerance-based partial plan.
  return distance(from, to) <= std::sqrt(2.0) * costmap_->getResolution() && pathIsClear({
    from.position.x, from.position.y, tf2::getYaw(from.orientation),
    to.position.x, to.position.y, tf2::getYaw(to.orientation)});
}

ModeAwareTopologicalPlanner::ScoredPath ModeAwareTopologicalPlanner::planThroughGraph(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::string & start_region,
  const std::string & goal_region,
  const ProfileCost & profile)
{
  const auto start_nodes = graph_->nodesInRegion(start_region);
  const auto goal_nodes = graph_->nodesInRegion(goal_region);
  std::vector<bool> edge_available;
  edge_available.reserve(graph_->edges().size());
  for (const auto & edge : graph_->edges()) {
    edge_available.push_back(pathIsClear(edge.path_xyyaw));
  }
  struct Candidate
  {
    RouteResult route;
    nav_msgs::msg::Path entry_path;
    nav_msgs::msg::Path exit_path;
  };
  std::vector<Candidate> candidates;

  for (const auto start_index : start_nodes) {
    for (const auto goal_index : goal_nodes) {
      auto route = graph_->shortestRoute(start_index, goal_index, profile, edge_available);
      if (!std::isfinite(route.cost) || route.edge_indices.empty()) {
        continue;
      }
      try {
        const auto & first_edge = graph_->edge(route.edge_indices.front());
        const auto & last_edge = graph_->edge(route.edge_indices.back());
        const auto & entry = graph_->node(start_index);
        const auto & exit = graph_->node(goal_index);
        const double entry_yaw = first_edge.straight_from_endpoints ?
          first_edge.path_xyyaw[2] : entry.yaw;
        const double exit_yaw = last_edge.straight_from_endpoints ?
          last_edge.path_xyyaw.back() : exit.yaw;
        const auto start_pose = nodePose(entry.x, entry.y, entry_yaw);
        const auto goal_pose = nodePose(exit.x, exit.y, exit_yaw);
        auto entry_path = smac_planner_->createPlan(start, start_pose);
        if (entry_path.poses.empty() || (first_edge.straight_from_endpoints &&
          !joinIsClear(entry_path.poses.back().pose, start_pose.pose)))
        {
          continue;
        }
        auto exit_path = smac_planner_->createPlan(goal_pose, goal);
        if (exit_path.poses.empty() || !joinIsClear(exit_path.poses.back().pose, goal.pose) ||
          (last_edge.straight_from_endpoints &&
          !joinIsClear(goal_pose.pose, exit_path.poses.front().pose)))
        {
          continue;
        }
        candidates.push_back({std::move(route), std::move(entry_path), std::move(exit_path)});
      } catch (const nav2_core::PlannerException &) {
        continue;
      }
    }
  }

  ScoredPath best;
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
            kTwoPi);
          if (distance(previous, pose.pose) < 1e-4 && std::abs(yaw_difference) < 1e-3) {
            return;
          }
        }
        result.poses.push_back(std::move(pose));
      };
    for (const auto & pose : candidate.entry_path.poses) {
      append_pose(pose);
    }
    bool joins_clear = true;
    bool previous_edge_straight = false;
    double annotated_length = 0.0;
    for (const auto edge_index : candidate.route.edge_indices) {
      const auto & edge = graph_->edge(edge_index);
      annotated_length += routeLength(edge);
      const auto & points = edge.path_xyyaw;
      const auto first = nodePose(points[0], points[1], points[2]);
      if ((previous_edge_straight || edge.straight_from_endpoints) &&
        !joinIsClear(result.poses.back().pose, first.pose))
      {
        joins_clear = false;
        break;
      }
      previous_edge_straight = edge.straight_from_endpoints;
      if (edge.straight_from_endpoints) {
        const double dx = points[3] - points[0];
        const double dy = points[4] - points[1];
        const int steps = std::max(1, static_cast<int>(
          std::ceil(std::hypot(dx, dy) / costmap_->getResolution())));
        for (int i = 0; i < steps; ++i) {
          const double fraction = static_cast<double>(i) / steps;
          append_pose(nodePose(points[0] + fraction * dx, points[1] + fraction * dy, points[2]));
        }
        append_pose(nodePose(points[3], points[4], points[5]));
      } else {
        for (std::size_t i = 0; i < points.size(); i += 3) {
          append_pose(nodePose(points[i], points[i + 1], points[i + 2]));
        }
      }
    }
    if (!joins_clear) {
      continue;
    }
    for (const auto & pose : candidate.exit_path.poses) {
      append_pose(pose);
    }
    const double cost = candidate.route.cost + (pathLength(result) - annotated_length) / profile.speed;
    if (cost < best.cost) {
      best = {std::move(result), cost};
    }
  }
  return best;
}

ModeAwareTopologicalPlanner::ScoredPath ModeAwareTopologicalPlanner::planOnMap(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const ProfileCost & profile)
{
  smac_planner_->setPlanningMap(*costmap_, graph_.get());
  nav_msgs::msg::Path path;
  try {
    path = smac_planner_->createPlan(start, goal);
  } catch (const nav2_core::PlannerException & error) {
    smac_planner_->setPlanningMap(*costmap_);
    if (auto node = parent_.lock()) {
      RCLCPP_DEBUG(node->get_logger(), "Map-layer route unavailable: %s", error.what());
    }
    return {nav_msgs::msg::Path(), std::numeric_limits<double>::infinity()};
  } catch (...) {
    smac_planner_->setPlanningMap(*costmap_);
    throw;
  }
  smac_planner_->setPlanningMap(*costmap_);
  if (path.poses.empty() || !joinIsClear(path.poses.back().pose, goal.pose)) {
    return {nav_msgs::msg::Path(), std::numeric_limits<double>::infinity()};
  }
  const double cost = pathLength(path) / profile.speed;
  return {std::move(path), cost};
}

nav_msgs::msg::Path ModeAwareTopologicalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  std::lock_guard<std::mutex> planning_lock(planning_mutex_);
  if (!graph_ || graph_->edges().empty()) {
    return smac_planner_->createPlan(start, goal);
  }
  int selected_mode;
  const auto profile = profileCost(selected_mode);
  const auto start_region = graph_->regionAt(start.pose.position.x, start.pose.position.y);
  const auto goal_region = graph_->regionAt(goal.pose.position.x, goal.pose.position.y);
  if (start_region.empty() || goal_region.empty() || start_region == goal_region) {
    return smac_planner_->createPlan(start, goal);
  }
  ScoredPath topological, map_path;
  try {
    topological = planThroughGraph(start, goal, start_region, goal_region, profile);
    map_path = planOnMap(start, goal, profile);
  } catch (...) {
    smac_planner_->setPlanningMap(*costmap_);
    throw;
  }
  smac_planner_->setPlanningMap(*costmap_);
  if (topological.path.poses.empty() && map_path.path.poses.empty()) {
    throw nav2_core::PlannerException(
            "No collision-free map route or annotated topological route connects the start and goal");
  }
  const bool select_map = topological.path.poses.empty() ||
    (!map_path.path.poses.empty() && map_path.cost <= topological.cost);
  const double map_cost = map_path.cost;
  const double topological_cost = topological.cost;
  auto selected = select_map ? std::move(map_path) : std::move(topological);
  if (auto node = parent_.lock()) {
    RCLCPP_INFO(node->get_logger(),
      "Route candidates for profile_%d: map %.3f s, topology %.3f s. Selected %s route at %.3f s",
      selected_mode, map_cost, topological_cost,
      select_map ? "map-layer" : "topological", selected.cost);
  }
  return std::move(selected.path);
}

}  // namespace chair_topological_planner

PLUGINLIB_EXPORT_CLASS(
  chair_topological_planner::ModeAwareTopologicalPlanner, nav2_core::GlobalPlanner)
