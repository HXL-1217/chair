#include "chair_topological_planner/mode_aware_topological_planner.hpp"

#include "chair_topological_planner/costmap_geometry.hpp"
#include "chair_topological_planner/unified_search.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_smac_planner/node_lattice.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace chair_topological_planner
{
namespace
{
constexpr std::size_t kProfileCount = 3;
constexpr unsigned int kFootprintHeadingBins = 64;
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

struct PoseSample
{
  double x;
  double y;
  double yaw;
  bool arrives_in_reverse{false};
};

struct PathMetrics
{
  double cost{0.0};
  double length{0.0};
  double minimum_geometric_clearance{std::numeric_limits<double>::infinity()};
  double minimum_effective_clearance{std::numeric_limits<double>::infinity()};
  double risk_integral{0.0};
  double total_heading_change{0.0};
};

struct MacroEdgeData
{
  std::vector<PoseSample> core_trajectory;
  PoseSample entry;
  PoseSample exit;
  double core_cost;
  PoseEvaluation entry_eval;
  PoseEvaluation exit_eval;
  unsigned int source_heading;
  unsigned int target_heading;
  double entry_direction_x;
  double entry_direction_y;
  unsigned int target_x;
  unsigned int target_y;
  bool backwards;
};

struct RotationStep
{
  unsigned int source_heading;
  unsigned int target_heading;
  std::size_t primitive_index;
};

enum class SearchActionKind : std::uint8_t
{
  MotionPrimitive,
  TopologicalMacro,
  GoalCapture,
  GoalConnector
};

struct SearchAction
{
  std::uint64_t source_state{0};
  std::size_t transition_index{0};
  unsigned int source_heading{0};
  unsigned int primitive_heading{0};
  bool backwards{false};
  SearchActionKind kind{SearchActionKind::MotionPrimitive};
};

void declareAndRead(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & parameter_name,
  const std::vector<double> & default_value,
  std::vector<double> & output)
{
  output = node->declare_parameter<std::vector<double>>(parameter_name, default_value);
  if (output.size() != kProfileCount) {
    throw std::runtime_error(parameter_name + " must contain exactly three entries");
  }
  for (const double value : output) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::runtime_error(parameter_name + " values must be finite and non-negative");
    }
  }
}

void declareAndRead(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & parameter_name,
  const std::vector<int64_t> & default_value,
  std::vector<int64_t> & output)
{
  output = node->declare_parameter<std::vector<int64_t>>(parameter_name, default_value);
  if (output.size() != kProfileCount) {
    throw std::runtime_error(parameter_name + " must contain exactly three entries");
  }
  for (const int64_t value : output) {
    if (value != 0 && value != 1) {
      throw std::runtime_error(parameter_name + " values must be zero or one");
    }
  }
}

std::vector<double> buildCostAwareGeodesicField(
  const nav2_costmap_2d::Costmap2D & costmap, unsigned int goal_x, unsigned int goal_y,
  const ClearanceMap & clearance_map, const RiskMap & risk_map, double inscribed_radius,
  double boundary_step, double obstacle_cell_radius, double preferred_clearance,
  double clearance_weight, double risk_weight, double safety_margin)
{
  const unsigned int width = costmap.getSizeInCellsX();
  const unsigned int height = costmap.getSizeInCellsY();
  const std::size_t cell_count = static_cast<std::size_t>(width) * height;
  std::vector<double> distances(cell_count, std::numeric_limits<double>::infinity());
  if (goal_x >= width || goal_y >= height || costmap.getCost(goal_x, goal_y) >=
    nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
  {
    return distances;
  }

  using QueueEntry = std::pair<double, std::size_t>;
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> pending;
  const std::size_t goal = static_cast<std::size_t>(goal_y) * width + goal_x;
  constexpr int kNeighborOffsets[8][2]{
    {-1, -1}, {0, -1}, {1, -1}, {-1, 0}, {1, 0}, {-1, 1}, {0, 1}, {1, 1}};
  const double resolution = costmap.getResolution();
  const double diagonal_step = resolution * std::sqrt(2.0);
  const double blocked = std::numeric_limits<double>::infinity();
  std::vector<double> densities(cell_count, blocked);
  const auto * costs = costmap.getCharMap();
  for (std::size_t cell = 0; cell < cell_count; ++cell) {
    const double upper = clearanceUpperBoundAtCell(
      clearance_map.obstacle_distance[cell], inscribed_radius, boundary_step,
      resolution, obstacle_cell_radius);
    const double effective_upper = effectiveClearance(upper, safety_margin);
    if (costs[cell] < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE && effective_upper > 0.0) {
      densities[cell] = cellLowerBoundCostDensity(
        effective_upper, risk_map.values[cell], preferred_clearance, clearance_weight, risk_weight);
    }
  }
  if (!std::isfinite(densities[goal])) {
    return distances;
  }
  distances[goal] = 0.0;
  pending.emplace(0.0, goal);

  while (!pending.empty()) {
    const auto [distance, current] = pending.top();
    pending.pop();
    if (distance > distances[current] + 1e-12) {
      continue;
    }
    const auto x = static_cast<int>(current % width);
    const auto y = static_cast<int>(current / width);
    for (const auto & offset : kNeighborOffsets) {
      const int next_x = x + offset[0];
      const int next_y = y + offset[1];
      if (next_x < 0 || next_y < 0 || next_x >= static_cast<int>(width) ||
        next_y >= static_cast<int>(height))
      {
        continue;
      }
      const auto next = static_cast<std::size_t>(next_y) * width +
        static_cast<std::size_t>(next_x);
      const double step = (offset[0] != 0 && offset[1] != 0) ?
        diagonal_step : resolution;
      const double next_distance = distance + step * 0.5 * (densities[current] + densities[next]);
      if (next_distance + 1e-12 < distances[next]) {
        distances[next] = next_distance;
        pending.emplace(next_distance, next);
      }
    }
  }
  return distances;
}

double pointSegmentDistance(
  double x, double y, double x1, double y1, double x2, double y2)
{
  const double dx = x2 - x1;
  const double dy = y2 - y1;
  const double length_squared = dx * dx + dy * dy;
  if (length_squared < 1e-12) {
    return std::hypot(x - x1, y - y1);
  }
  const double projection = std::clamp(
    ((x - x1) * dx + (y - y1) * dy) / length_squared, 0.0, 1.0);
  return std::hypot(x - (x1 + projection * dx), y - (y1 + projection * dy));
}

RiskMap buildRiskMap(
  const RouteGraph * graph, nav2_costmap_2d::Costmap2D & costmap)
{
  RiskMap result;
  result.width = costmap.getSizeInCellsX();
  result.height = costmap.getSizeInCellsY();
  result.values.assign(static_cast<std::size_t>(result.width) * result.height, 0.0F);
  if (!graph) {
    return result;
  }

  const double resolution = costmap.getResolution();
  for (const auto & edge : graph->edges()) {
    if (edge.risk <= 0.0) {
      continue;
    }
    for (std::size_t point = 3; point < edge.path_xyyaw.size(); point += 3) {
      const double x1 = edge.path_xyyaw[point - 3];
      const double y1 = edge.path_xyyaw[point - 2];
      const double x2 = edge.path_xyyaw[point];
      const double y2 = edge.path_xyyaw[point + 1];
      const double band_radius = edge.width * 0.5;
      const double search_radius = band_radius + resolution * 0.5 * std::sqrt(2.0);
      const double min_world_x = std::min(x1, x2) - search_radius;
      const double max_world_x = std::max(x1, x2) + search_radius;
      const double min_world_y = std::min(y1, y2) - search_radius;
      const double max_world_y = std::max(y1, y2) + search_radius;
      int min_x, min_y, max_x, max_y;
      costmap.worldToMapEnforceBounds(min_world_x, min_world_y, min_x, min_y);
      costmap.worldToMapEnforceBounds(max_world_x, max_world_y, max_x, max_y);
      for (int map_y = min_y; map_y <= max_y; ++map_y) {
        for (int map_x = min_x; map_x <= max_x; ++map_x) {
          double world_x, world_y;
          costmap.mapToWorld(map_x, map_y, world_x, world_y);
          if (pointSegmentDistance(world_x, world_y, x1, y1, x2, y2) <= search_radius) {
            const auto index = gridIndex(
              static_cast<unsigned int>(map_x), static_cast<unsigned int>(map_y), result.width);
            result.values[index] = std::max(result.values[index], static_cast<float>(edge.risk));
          }
        }
      }
    }
  }
  return result;
}

double wrapAngle(double angle)
{
  return std::remainder(angle, kTwoPi);
}

std::uint64_t stateIndex(
  unsigned int x, unsigned int y, unsigned int heading,
  unsigned int size_x, unsigned int heading_count)
{
  return (static_cast<std::uint64_t>(y) * size_x + x) * heading_count + heading;
}

void decodeState(
  std::uint64_t index, unsigned int size_x, unsigned int heading_count,
  unsigned int & x, unsigned int & y, unsigned int & heading)
{
  heading = static_cast<unsigned int>(index % heading_count);
  const auto cell = index / heading_count;
  x = static_cast<unsigned int>(cell % size_x);
  y = static_cast<unsigned int>(cell / size_x);
}

void appendDistinct(std::vector<PoseSample> & output, const PoseSample & pose)
{
  if (!output.empty()) {
    const auto & previous = output.back();
    if (std::hypot(previous.x - pose.x, previous.y - pose.y) < 1e-6 &&
      std::abs(wrapAngle(previous.yaw - pose.yaw)) < 1e-5)
    {
      return;
    }
  }
  output.push_back(pose);
}

}  // namespace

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

  const auto default_mode = node->declare_parameter<int>(name_ + ".default_mode", 1);
  if (default_mode < 0 || default_mode >= static_cast<int>(kProfileCount)) {
    throw std::runtime_error(name_ + ".default_mode must be in [0, 2]");
  }
  {
    std::lock_guard<std::mutex> lock(profile_mutex_);
    mode_ = default_mode;
  }
  declareAndRead(node, name_ + ".preferred_clearance", {0.35, 0.25, 0.15}, preferred_clearance_);
  declareAndRead(node, name_ + ".clearance_weight", {3.0, 1.0, 0.5}, clearance_weight_);
  declareAndRead(node, name_ + ".risk_weight", {4.0, 1.5, 0.5}, risk_weight_);
  declareAndRead(node, name_ + ".tracking_error_margin", {0.06, 0.03, 0.01}, tracking_error_margin_);
  declareAndRead(node, name_ + ".heading_change_weight", {0.25, 0.15, 0.08}, heading_change_weight_);
  declareAndRead(node, name_ + ".reverse_cost_penalty", {0.5, 0.5, 0.3}, reverse_cost_penalty_);
  declareAndRead(node, name_ + ".allow_reverse", {0, 0, 1}, allow_reverse_);
  localization_uncertainty_ = node->declare_parameter<double>(
    name_ + ".localization_uncertainty", 0.005);
  localization_sigma_multiplier_ = node->declare_parameter<double>(
    name_ + ".localization_sigma_multiplier", 2.0);
  if (!std::isfinite(localization_uncertainty_) || localization_uncertainty_ < 0.0 ||
    !std::isfinite(localization_sigma_multiplier_) || localization_sigma_multiplier_ < 0.0 ||
    std::any_of(tracking_error_margin_.begin(), tracking_error_margin_.end(), [&](double tracking) {
      return !std::isfinite(safetyMargin(
        tracking, localization_uncertainty_, localization_sigma_multiplier_));
    }))
  {
    throw std::runtime_error(
            name_ + ".localization_uncertainty and .localization_sigma_multiplier must be "
            "finite and non-negative and yield a finite safety margin");
  }
  admissible_heuristic_ = node->declare_parameter<bool>(name_ + ".admissible_heuristic", false);
  heuristic_weight_ = node->declare_parameter<double>(name_ + ".heuristic_weight", 1.25);
  if (!std::isfinite(heuristic_weight_) || heuristic_weight_ < 1.0) {
    throw std::runtime_error(name_ + ".heuristic_weight must be finite and at least 1.0");
  }
  portal_capture_radius_ = node->declare_parameter<double>(
    name_ + ".portal_capture_radius", 0.35);
  goal_capture_radius_ = node->declare_parameter<double>(
    name_ + ".goal_capture_radius", 0.60);
  prune_open_space_turns_ = node->declare_parameter<bool>(
    name_ + ".prune_open_space_turns", true);
  if (!std::isfinite(portal_capture_radius_) || portal_capture_radius_ < 0.0 ||
    !std::isfinite(goal_capture_radius_) || goal_capture_radius_ < 0.0)
  {
    throw std::runtime_error(
            name_ + ".portal_capture_radius and .goal_capture_radius must be finite and non-negative");
  }
  for (const double preferred : preferred_clearance_) {
    if (!std::isfinite(preferred) || preferred <= 0.0) {
      throw std::runtime_error(name_ + ".preferred_clearance values must be finite and positive");
    }
  }

  lattice_configurator_ = std::make_unique<nav2_smac_planner::SmacPlannerLattice>();
  lattice_configurator_->configure(parent, name_ + ".Smac", std::move(tf), costmap_ros_);
  node->get_parameter(name_ + ".Smac.max_iterations", max_iterations_);
  node->get_parameter(name_ + ".Smac.max_planning_time", max_planning_time_);
  node->get_parameter(name_ + ".Smac.allow_reverse_expansion", allow_reverse_expansion_);
  if (max_iterations_ <= 0 || !std::isfinite(max_planning_time_) || max_planning_time_ <= 0.0) {
    throw std::runtime_error("Smac max_iterations and max_planning_time must be positive");
  }
  if (!allow_reverse_expansion_ &&
    std::any_of(allow_reverse_.begin(), allow_reverse_.end(), [](int64_t value) {return value != 0;}))
  {
    RCLCPP_WARN(
      node->get_logger(),
      "%s.allow_reverse enables reverse profiles, but %s.Smac.allow_reverse_expansion is false. "
      "Reverse ordinary motion primitives are disabled. Profile-enabled reverse_required "
      "topological macro edges remain available.", name_.c_str(), name_.c_str());
  }

  const auto profile_topic = node->declare_parameter<std::string>(
    name_ + ".profile_topic", "/drive_profile");
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
  qos.reliable().transient_local();
  profile_subscription_ = node->create_subscription<std_msgs::msg::Int32MultiArray>(
    profile_topic, qos,
    std::bind(&ModeAwareTopologicalPlanner::profileCallback, this, std::placeholders::_1));

  auto & motion_table = nav2_smac_planner::NodeLattice::motion_table;
  nav2_smac_planner::SearchInfo motion_info{};
  motion_info.lattice_filepath = node->get_parameter(name_ + ".Smac.lattice_filepath").as_string();
  motion_info.change_penalty = 0.05F;
  motion_info.non_straight_penalty = 1.05F;
  motion_info.cost_penalty = 2.0F;
  motion_info.reverse_penalty = 2.0F;
  motion_info.retrospective_penalty = 0.015F;
  motion_info.rotation_penalty = 5.0F;
  motion_info.allow_reverse_expansion = allow_reverse_expansion_;
  unsigned int lattice_size_x = costmap_->getSizeInCellsX();
  unsigned int lattice_size_y = costmap_->getSizeInCellsY();
  unsigned int lattice_heading_count = 0;
  nav2_smac_planner::NodeLattice::initMotionModel(
    nav2_smac_planner::MotionModel::STATE_LATTICE,
    lattice_size_x, lattice_size_y, lattice_heading_count, motion_info);
  if (motion_table.num_angle_quantization == 0 || motion_table.motion_primitives.empty() ||
    motion_table.lattice_metadata.grid_resolution <= 0.0F)
  {
    throw std::runtime_error("Smac did not initialize a valid State Lattice motion table");
  }
  const auto heading_count = motion_table.num_angle_quantization;
  for (const auto & primitives : motion_table.motion_primitives) {
    for (const auto & primitive : primitives) {
      if (!std::isfinite(primitive.end_angle) || primitive.end_angle < 0.0F ||
        primitive.end_angle >= heading_count || std::trunc(primitive.end_angle) != primitive.end_angle)
      {
        throw std::runtime_error("State Lattice primitive has an invalid end_angle_index");
      }
    }
  }

  if (graph_) {
    RCLCPP_INFO(node->get_logger(), "Loaded %zu regions, %zu topological nodes and %zu directed edges",
      graph_->regions().size(), graph_->nodes().size(), graph_->edges().size());
  } else {
    RCLCPP_INFO(node->get_logger(), "No annotated route graph configured, using unified State Lattice A*");
  }
}

void ModeAwareTopologicalPlanner::cleanup()
{
  profile_subscription_.reset();
  graph_.reset();
  if (lattice_configurator_) {
    lattice_configurator_->cleanup();
    lattice_configurator_.reset();
  }
  costmap_ = nullptr;
  costmap_ros_.reset();
}

void ModeAwareTopologicalPlanner::activate()
{
  if (lattice_configurator_) {
    lattice_configurator_->activate();
  }
}

void ModeAwareTopologicalPlanner::deactivate()
{
  if (lattice_configurator_) {
    lattice_configurator_->deactivate();
  }
}

void ModeAwareTopologicalPlanner::profileCallback(
  const std_msgs::msg::Int32MultiArray::SharedPtr message)
{
  if (message->data.empty() || message->data[0] < 0 ||
    message->data[0] >= static_cast<int>(kProfileCount))
  {
    auto node = parent_.lock();
    if (node) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
        "Ignoring invalid /drive_profile message. Expected mode in [0, 2]");
    }
    return;
  }
  std::lock_guard<std::mutex> lock(profile_mutex_);
  mode_ = message->data[0];
}

nav_msgs::msg::Path ModeAwareTopologicalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  std::lock_guard<std::mutex> planning_lock(planning_mutex_);
  if (!costmap_ || !lattice_configurator_) {
    throw nav2_core::PlannerException("State Lattice planner is not configured");
  }

  const auto planning_started = std::chrono::steady_clock::now();

  int selected_mode;
  {
    std::lock_guard<std::mutex> profile_lock(profile_mutex_);
    selected_mode = mode_;
  }
  const auto mode_index = static_cast<std::size_t>(selected_mode);
  const double preferred_clearance = preferred_clearance_.at(mode_index);
  const double clearance_weight = clearance_weight_.at(mode_index);
  const double risk_weight = risk_weight_.at(mode_index);
  const double safety_margin = safetyMargin(
    tracking_error_margin_.at(mode_index), localization_uncertainty_, localization_sigma_multiplier_);
  const double heading_weight = heading_change_weight_.at(mode_index);
  const double reverse_penalty = reverse_cost_penalty_.at(mode_index);
  const bool mode_allows_reverse = allow_reverse_.at(mode_index) != 0;
  const bool enable_primitive_reverse = primitiveReverseEnabled(
    allow_reverse_expansion_, allow_reverse_.at(mode_index));
  int iteration_limit = max_iterations_;
  double planning_time_limit = max_planning_time_;
  if (auto node = parent_.lock()) {
    node->get_parameter(name_ + ".Smac.max_iterations", iteration_limit);
    node->get_parameter(name_ + ".Smac.max_planning_time", planning_time_limit);
  }
  if (iteration_limit <= 0 || !std::isfinite(planning_time_limit) || planning_time_limit <= 0.0) {
    throw nav2_core::PlannerException("Smac max_iterations and max_planning_time must be positive");
  }
  const auto deadline = planning_started +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(planning_time_limit));

  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*costmap_->getMutex());
  const unsigned int costmap_size_x = costmap_->getSizeInCellsX();
  const unsigned int costmap_size_y = costmap_->getSizeInCellsY();
  const double costmap_resolution = costmap_->getResolution();
  if (costmap_size_x == 0 || costmap_size_y == 0 || costmap_resolution <= 0.0) {
    throw nav2_core::PlannerException("Global costmap is empty or has invalid resolution");
  }

  auto & motion_table = nav2_smac_planner::NodeLattice::motion_table;
  const unsigned int heading_count = motion_table.num_angle_quantization;
  const unsigned int primitive_heading_count = static_cast<unsigned int>(
    motion_table.motion_primitives.size());
  if (heading_count == 0 || primitive_heading_count != heading_count) {
    throw nav2_core::PlannerException("State Lattice primitive headings do not match the motion table");
  }

  const double lattice_resolution = motion_table.lattice_metadata.grid_resolution;
  const double map_width = costmap_size_x * costmap_resolution;
  const double map_height = costmap_size_y * costmap_resolution;
  const unsigned int size_x = static_cast<unsigned int>(std::ceil(
    map_width / lattice_resolution));
  const unsigned int size_y = static_cast<unsigned int>(std::ceil(
    map_height / lattice_resolution));
  if (size_x == 0 || size_y == 0 || !std::isfinite(lattice_resolution) ||
    lattice_resolution <= 0.0)
  {
    throw nav2_core::PlannerException("State Lattice grid resolution is invalid");
  }

  unsigned int start_map_x, start_map_y, goal_map_x, goal_map_y;
  if (!costmap_->worldToMap(
      start.pose.position.x, start.pose.position.y, start_map_x, start_map_y) ||
    !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_map_x, goal_map_y))
  {
    throw nav2_core::PlannerException("Start or goal lies outside the global costmap");
  }
  const auto worldToLattice = [&](double world_x, double world_y, unsigned int & x, unsigned int & y) {
      const double local_x = world_x - costmap_->getOriginX();
      const double local_y = world_y - costmap_->getOriginY();
      if (local_x < 0.0 || local_y < 0.0 || local_x >= map_width || local_y >= map_height) {
        return false;
      }
      x = std::min(size_x - 1U, static_cast<unsigned int>(local_x / lattice_resolution));
      y = std::min(size_y - 1U, static_cast<unsigned int>(local_y / lattice_resolution));
      return true;
    };
  const auto latticeToWorld = [&](unsigned int x, unsigned int y, double & world_x, double & world_y) {
      world_x = costmap_->getOriginX() + (static_cast<double>(x) + 0.5) * lattice_resolution;
      world_y = costmap_->getOriginY() + (static_cast<double>(y) + 0.5) * lattice_resolution;
    };
  unsigned int start_x, start_y, goal_x, goal_y;
  if (!worldToLattice(start.pose.position.x, start.pose.position.y, start_x, start_y) ||
    !worldToLattice(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y))
  {
    throw nav2_core::PlannerException("Start or goal lies outside the State Lattice grid");
  }
  double start_world_x, start_world_y, goal_world_x, goal_world_y;
  latticeToWorld(start_x, start_y, start_world_x, start_world_y);
  latticeToWorld(goal_x, goal_y, goal_world_x, goal_world_y);
  const auto start_heading = motion_table.getClosestAngularBin(tf2::getYaw(start.pose.orientation));
  const auto goal_heading = motion_table.getClosestAngularBin(tf2::getYaw(goal.pose.orientation));
  const std::size_t state_count = static_cast<std::size_t>(size_x) * size_y * heading_count;
  const std::uint64_t exact_goal_state = state_count;

  const auto footprint = costmap_ros_->getRobotFootprint();
  if (footprint.size() < 3) {
    throw nav2_core::PlannerException("Global costmap footprint must contain at least three points");
  }
  double footprint_radius = 0.0;
  for (const auto & point : footprint) {
    footprint_radius = std::max(footprint_radius, std::hypot(point.x, point.y));
  }

  const auto clearance_map = buildClearanceMap(*costmap_);
  const auto blocked_integral = buildBlockedIntegral(*costmap_);
  const auto footprint_masks = buildFootprintMasks(footprint, costmap_resolution);
  const auto risk_map = buildRiskMap(graph_.get(), *costmap_);
  const double obstacle_cell_radius = costmap_resolution * std::sqrt(2.0) +
    footprint_radius * std::sin(kPi / kFootprintHeadingBins);
  const auto geodesic_field = buildCostAwareGeodesicField(
    *costmap_, goal_map_x, goal_map_y, clearance_map, risk_map,
    footprintInscribedRadius(footprint), footprintBoundaryStep(costmap_resolution),
    obstacle_cell_radius, preferred_clearance, clearance_weight, risk_weight, safety_margin);
  const auto footprint_clearance_offsets = buildFootprintClearanceOffsets(
    footprint, costmap_resolution);

  const std::size_t pose_cache_size = static_cast<std::size_t>(costmap_size_x) * costmap_size_y *
    kFootprintHeadingBins;
  const bool use_dense_pose_cache = pose_cache_size <= 20U * 1024U * 1024U;
  std::vector<PoseEvaluation> dense_pose_cache;
  std::unordered_map<std::uint64_t, PoseEvaluation> sparse_pose_cache;
  if (use_dense_pose_cache) {
    dense_pose_cache.resize(pose_cache_size);
  } else {
    sparse_pose_cache.reserve(static_cast<std::size_t>(costmap_size_x) * costmap_size_y / 2U);
  }
  const auto evaluatePose = [&](const PoseSample & pose) -> std::optional<PoseEvaluation> {
      unsigned int map_x, map_y;
      if (!costmap_->worldToMap(pose.x, pose.y, map_x, map_y)) {
        return std::nullopt;
      }
      double normalized_yaw = std::fmod(pose.yaw, kTwoPi);
      if (normalized_yaw < 0.0) {
        normalized_yaw += kTwoPi;
      }
      const auto heading = static_cast<unsigned int>(std::round(
        normalized_yaw * kFootprintHeadingBins / kTwoPi)) % kFootprintHeadingBins;
      const auto key = stateIndex(
        map_x, map_y, heading, costmap_size_x, kFootprintHeadingBins);
      PoseEvaluation * cached = nullptr;
      if (use_dense_pose_cache) {
        cached = &dense_pose_cache[static_cast<std::size_t>(key)];
      } else {
        const auto entry = sparse_pose_cache.find(key);
        if (entry != sparse_pose_cache.end()) {
          cached = &entry->second;
        }
      }
      if (cached && cached->status != 0U) {
        return cached->status == 1U ?
          std::optional<PoseEvaluation>(*cached) : std::nullopt;
      }

      const auto store_evaluation = [&](const PoseEvaluation & evaluation) {
          if (use_dense_pose_cache) {
            dense_pose_cache[static_cast<std::size_t>(key)] = evaluation;
          } else {
            sparse_pose_cache.insert_or_assign(key, evaluation);
          }
        };
      auto evaluation = evaluateCostmapPose(
        *costmap_, clearance_map, blocked_integral, risk_map, footprint_masks,
        footprint_clearance_offsets, footprint_radius, obstacle_cell_radius,
        pose.x, pose.y, pose.yaw);
      if (!evaluation || effectiveClearance(evaluation->clearance, safety_margin) <= 0.0) {
        store_evaluation({2U, 0.0F, 0.0F});
        return std::nullopt;
      }
      evaluation->risk = static_cast<float>(fusedRisk(controllabilityRisk(
        effectiveClearance(evaluation->clearance, safety_margin), preferred_clearance),
        evaluation->risk));
      store_evaluation(*evaluation);
      return evaluation;
    };

  const auto scoreTrajectory = [
    &](const std::vector<PoseSample> & trajectory, bool collect_metrics = false,
    const PoseEvaluation * cached_first = nullptr, const PoseEvaluation * cached_last = nullptr)
    -> std::optional<PathMetrics>
    {
      if (trajectory.empty()) {
        return std::nullopt;
      }
      PathMetrics metrics;
      const auto first_evaluation = cached_first ?
        std::optional<PoseEvaluation>(*cached_first) : evaluatePose(trajectory.front());
      if (!first_evaluation) {
        return std::nullopt;
      }
      double previous_clearance = effectiveClearance(first_evaluation->clearance, safety_margin);
      double previous_risk = first_evaluation->risk;
      if (collect_metrics) {
        metrics.minimum_geometric_clearance = first_evaluation->clearance;
        metrics.minimum_effective_clearance = previous_clearance;
      }
      const double maximum_sample_travel = costmap_resolution * 1.5;
      for (std::size_t segment = 1; segment < trajectory.size(); ++segment) {
        const auto & first = trajectory[segment - 1];
        const auto & second = trajectory[segment];
        const double dx = second.x - first.x;
        const double dy = second.y - first.y;
        const double distance = std::hypot(dx, dy);
        const double yaw_delta = wrapAngle(second.yaw - first.yaw);
        metrics.cost += heading_weight * std::abs(yaw_delta);
        if (collect_metrics) {
          metrics.total_heading_change += std::abs(yaw_delta);
        }
        const int samples = std::max(1, static_cast<int>(std::ceil(
          (distance + footprint_radius * std::abs(yaw_delta)) / maximum_sample_travel)));
        for (int sample = 1; sample <= samples; ++sample) {
          const double fraction = static_cast<double>(sample) / samples;
          const PoseSample pose = sample == samples ? second : PoseSample{
            first.x + fraction * dx,
            first.y + fraction * dy,
            first.yaw + fraction * yaw_delta};
          const auto evaluation = cached_last && sample == samples &&
            segment + 1 == trajectory.size() ?
            std::optional<PoseEvaluation>(*cached_last) : evaluatePose(pose);
          if (!evaluation) {
            return std::nullopt;
          }
          const double current_clearance = effectiveClearance(evaluation->clearance, safety_margin);
          const double current_risk = evaluation->risk;
          const double segment_distance = distance / samples;
          metrics.cost += integratedSegmentCost(
            segment_distance, previous_clearance, current_clearance,
            previous_risk, current_risk, preferred_clearance,
            clearance_weight, risk_weight, 0.0, 0.0, second.arrives_in_reverse, reverse_penalty);
          if (collect_metrics) {
            metrics.length += segment_distance;
            metrics.risk_integral += segment_distance * 0.5 * (previous_risk + current_risk);
            metrics.minimum_geometric_clearance = std::min(
              metrics.minimum_geometric_clearance, static_cast<double>(evaluation->clearance));
            metrics.minimum_effective_clearance = std::min(
              metrics.minimum_effective_clearance, current_clearance);
          }
          previous_clearance = current_clearance;
          previous_risk = current_risk;
        }
      }
      return metrics;
    };

  const double start_lattice_yaw = motion_table.getAngleFromBin(start_heading);
  const double goal_lattice_yaw = motion_table.getAngleFromBin(goal_heading);
  std::vector<PoseSample> initial_connector{
    {start.pose.position.x, start.pose.position.y, tf2::getYaw(start.pose.orientation)},
    {start_world_x, start_world_y, start_lattice_yaw}};
  const auto initial_metrics = scoreTrajectory(initial_connector);
  if (!initial_metrics) {
    throw nav2_core::PlannerException("Start pose cannot connect safely to a State Lattice state");
  }
  std::vector<PoseSample> goal_connector{
    {goal_world_x, goal_world_y, goal_lattice_yaw},
    {goal.pose.position.x, goal.pose.position.y, tf2::getYaw(goal.pose.orientation)}};
  const auto goal_metrics = scoreTrajectory(goal_connector);
  if (!goal_metrics) {
    throw nav2_core::PlannerException("Goal pose cannot connect safely from a State Lattice state");
  }

  std::vector<MacroEdgeData> macro_edges;
  std::vector<std::vector<std::size_t>> macros_by_cell(
    static_cast<std::size_t>(size_x) * size_y);
  if (graph_) {
    for (const auto & edge : graph_->edges()) {
      if (!edgeAllowedInMode(edge, mode_allows_reverse)) {
        continue;
      }
      const auto from_index = graph_->nodeIndex(edge.from);
      const auto to_index = graph_->nodeIndex(edge.to);
      const auto & from = graph_->node(from_index);
      const auto & to = graph_->node(to_index);
      unsigned int from_x, from_y, to_x, to_y;
      if (!worldToLattice(from.x, from.y, from_x, from_y) ||
        !worldToLattice(to.x, to.y, to_x, to_y))
      {
        continue;
      }

      const double reverse_yaw_offset = edge.reverse_required && !edge.straight_from_endpoints ?
        kPi : 0.0;
      std::vector<PoseSample> points;
      for (std::size_t i = 0; i < edge.path_xyyaw.size(); i += 3) {
        points.push_back({
          edge.path_xyyaw[i], edge.path_xyyaw[i + 1],
          wrapAngle(edge.path_xyyaw[i + 2] + reverse_yaw_offset)});
      }
      if (points.size() < 2) {
        continue;
      }
      const double source_dx = points[1].x - points[0].x;
      const double source_dy = points[1].y - points[0].y;
      const double target_dx = points.back().x - points[points.size() - 2].x;
      const double target_dy = points.back().y - points[points.size() - 2].y;
      const double source_length = std::hypot(source_dx, source_dy);
      const double target_length = std::hypot(target_dx, target_dy);
      if (source_length < 1e-6 || target_length < 1e-6) {
        continue;
      }
      double exit_world_x, exit_world_y;
      latticeToWorld(to_x, to_y, exit_world_x, exit_world_y);
      // Use the next lattice cell when snapping would double back into the doorway.
      const double exit_dx = target_dx / target_length;
      const double exit_dy = target_dy / target_length;
      if ((exit_world_x - points.back().x) * exit_dx +
        (exit_world_y - points.back().y) * exit_dy < 0.0)
      {
        unsigned int forward_x, forward_y;
        if (worldToLattice(
            exit_world_x + lattice_resolution * exit_dx,
            exit_world_y + lattice_resolution * exit_dy, forward_x, forward_y))
        {
          double forward_world_x, forward_world_y;
          latticeToWorld(forward_x, forward_y, forward_world_x, forward_world_y);
          if (scoreTrajectory({points.back(), {forward_world_x, forward_world_y, points.back().yaw}})) {
            to_x = forward_x;
            to_y = forward_y;
          }
        }
      }
      const unsigned int source_heading = motion_table.getClosestAngularBin(points.front().yaw);
      const unsigned int target_heading = motion_table.getClosestAngularBin(points.back().yaw);

      std::vector<PoseSample> trajectory;
      for (std::size_t i = 1; i < points.size(); ++i) {
        const double dx = points[i].x - points[i - 1].x;
        const double dy = points[i].y - points[i - 1].y;
        const double segment_length = std::hypot(dx, dy);
        if (segment_length < 1e-9) {
          continue;
        }
        const int samples = std::max(1, static_cast<int>(std::ceil(
          segment_length / (costmap_resolution * 0.5))));
        for (int sample = 0; sample < samples; ++sample) {
          const double fraction = static_cast<double>(sample) / samples;
          const double yaw_delta = wrapAngle(points[i].yaw - points[i - 1].yaw);
          appendDistinct(trajectory, {
            points[i - 1].x + fraction * dx,
            points[i - 1].y + fraction * dy,
            wrapAngle(points[i - 1].yaw + fraction * yaw_delta), edge.reverse_required});
        }
      }
      auto end = points.back();
      end.arrives_in_reverse = edge.reverse_required;
      appendDistinct(trajectory, end);
      if (trajectory.empty()) {
        continue;
      }
      const auto entry_eval = evaluatePose(trajectory.front());
      const auto exit_eval = evaluatePose(trajectory.back());
      if (!entry_eval || !exit_eval) {
        continue;
      }
      const auto metrics = scoreTrajectory(trajectory, false, &*entry_eval, &*exit_eval);
      if (!metrics) {
        continue;
      }
      MacroEdgeData macro{
        std::move(trajectory),
        points.front(),
        points.back(),
        metrics->cost,
        *entry_eval,
        *exit_eval,
        source_heading,
        target_heading,
        source_dx / source_length,
        source_dy / source_length,
        to_x,
        to_y,
        edge.reverse_required};
      const std::size_t macro_index = macro_edges.size();
      macro_edges.push_back(std::move(macro));
      for (unsigned int capture_y = 0; capture_y < size_y; ++capture_y) {
        for (unsigned int capture_x = 0; capture_x < size_x; ++capture_x) {
          double cell_world_x, cell_world_y;
          latticeToWorld(capture_x, capture_y, cell_world_x, cell_world_y);
          if (insidePortalCaptureFunnel(
              cell_world_x, cell_world_y, points.front().x, points.front().y,
              source_dx / source_length, source_dy / source_length,
              portal_capture_radius_, lattice_resolution))
          {
            macros_by_cell[static_cast<std::size_t>(capture_y) * size_x + capture_x].push_back(
              macro_index);
          }
        }
      }
    }
  }

  const auto stateWorldPosition = [&](std::uint64_t state) {
      unsigned int x, y, heading;
      decodeState(state, size_x, heading_count, x, y, heading);
      double world_x, world_y;
      latticeToWorld(x, y, world_x, world_y);
      return PoseSample{world_x, world_y, motion_table.getAngleFromBin(heading)};
    };
  const auto heuristic = [&](std::uint64_t state) {
      if (state == exact_goal_state) {
        return 0.0;
      }
      const auto pose = stateWorldPosition(state);
      const double exact_distance = std::hypot(
        goal.pose.position.x - pose.x, goal.pose.position.y - pose.y);
      unsigned int map_x, map_y;
      const double geodesic_cost = costmap_->worldToMap(pose.x, pose.y, map_x, map_y) ?
        geodesic_field[gridIndex(map_x, map_y, costmap_size_x)] :
        std::numeric_limits<double>::infinity();
      return obstacleAwareHeuristic(
        exact_distance, geodesic_cost, costmap_resolution,
        admissible_heuristic_, 1.0 + clearance_weight + risk_weight);
    };
  const auto tieBreak = [&](std::uint64_t state) {
      if (state == exact_goal_state) {
        return 0.0;
      }
      const auto pose = stateWorldPosition(state);
      const double goal_distance = std::hypot(goal_world_x - pose.x, goal_world_y - pose.y);
      const double desired_heading = goal_distance < lattice_resolution ? goal_lattice_yaw :
        std::atan2(goal_world_y - pose.y, goal_world_x - pose.x);
      return goal_distance + 0.05 * std::abs(wrapAngle(pose.yaw - desired_heading));
    };
  std::size_t macro_expansions = 0;
  using Action = SearchAction;
  using Transition = SearchTransition<std::uint64_t, Action>;
  std::vector<Transition> transition_buffer;
  transition_buffer.reserve(heading_count * 8U * (enable_primitive_reverse ? 2U : 1U) + 4U);
  std::unordered_map<std::uint64_t, std::size_t> transition_by_target;
  transition_by_target.reserve(heading_count * 8U * (enable_primitive_reverse ? 2U : 1U) + 4U);
  std::vector<PoseSample> action_trajectory;
  std::vector<PoseSample> motion_trajectory;
  const double primitive_grid_resolution = motion_table.lattice_metadata.grid_resolution;
  std::vector<std::vector<std::size_t>> open_space_primitive_indices(heading_count);
  for (unsigned int heading = 0; heading < heading_count; ++heading) {
    const auto & primitives = motion_table.motion_primitives[heading];
    std::vector<std::pair<int, int>> displacements;
    std::vector<unsigned int> end_headings;
    displacements.reserve(primitives.size());
    end_headings.reserve(primitives.size());
    for (const auto & primitive : primitives) {
      if (primitive.poses.empty()) {
        displacements.emplace_back(0, 0);
      } else {
        const auto & end_pose = primitive.poses.back();
        displacements.emplace_back(
          static_cast<int>(std::lround(end_pose._x / primitive_grid_resolution)),
          static_cast<int>(std::lround(end_pose._y / primitive_grid_resolution)));
      }
      // Nav2 stores the JSON end_angle_index in the end_angle field.
      end_headings.push_back(static_cast<unsigned int>(primitive.end_angle));
    }
    open_space_primitive_indices[heading] = chair_topological_planner::openSpacePrimitiveIndices(
      displacements, end_headings, heading);
  }
  const auto buildPrimitiveTrajectory = [
    &](std::uint64_t state, unsigned int source_heading, unsigned int primitive_heading,
    std::size_t primitive_index,
    bool backwards, std::vector<PoseSample> & trajectory, std::uint64_t & target_state)
    {
      unsigned int x, y, heading;
      decodeState(state, size_x, heading_count, x, y, heading);
      if (primitive_heading >= motion_table.motion_primitives.size() ||
        primitive_grid_resolution <= 0.0 ||
        primitive_index >= motion_table.motion_primitives[primitive_heading].size())
      {
        return false;
      }
      const auto & primitive = motion_table.motion_primitives[primitive_heading][primitive_index];
      if (primitive.poses.empty()) {
        return false;
      }
      trajectory.clear();
      auto anchor = stateWorldPosition(state);
      anchor.yaw = motion_table.getAngleFromBin(source_heading);
      appendDistinct(trajectory, anchor);
      for (const auto & pose : primitive.poses) {
        appendDistinct(trajectory, {
          anchor.x + pose._x / primitive_grid_resolution * lattice_resolution,
          anchor.y + pose._y / primitive_grid_resolution * lattice_resolution,
          backwards ? wrapAngle(pose._theta + kPi) : pose._theta, backwards});
      }
      const auto & end_pose = primitive.poses.back();
      const long target_cell_x = x + std::lround(end_pose._x / primitive_grid_resolution);
      const long target_cell_y = y + std::lround(end_pose._y / primitive_grid_resolution);
      if (target_cell_x < 0.0 || target_cell_y < 0.0 ||
        target_cell_x >= static_cast<long>(size_x) || target_cell_y >= static_cast<long>(size_y))
      {
        return false;
      }
      const unsigned int target_x = static_cast<unsigned int>(target_cell_x);
      const unsigned int target_y = static_cast<unsigned int>(target_cell_y);
      unsigned int target_heading = static_cast<unsigned int>(primitive.end_angle);
      if (backwards) {
        target_heading = (target_heading + heading_count - heading_count / 2) % heading_count;
      }
      double snapped_x, snapped_y;
      latticeToWorld(target_x, target_y, snapped_x, snapped_y);
      appendDistinct(trajectory, {
        snapped_x, snapped_y, motion_table.getAngleFromBin(target_heading), backwards});
      target_state = stateIndex(target_x, target_y, target_heading, size_x, heading_count);
      return true;
    };
  std::vector<std::vector<std::vector<RotationStep>>> rotation_paths(
    heading_count, std::vector<std::vector<RotationStep>>(heading_count));
  std::vector<std::vector<std::uint8_t>> rotation_reachable(
    heading_count, std::vector<std::uint8_t>(heading_count, 0U));
  for (unsigned int source_heading = 0; source_heading < heading_count; ++source_heading) {
    std::vector<int> previous_heading(heading_count, -1);
    std::vector<int> previous_primitive(heading_count, -1);
    std::queue<unsigned int> pending;
    previous_heading[source_heading] = static_cast<int>(source_heading);
    pending.push(source_heading);
    while (!pending.empty()) {
      const unsigned int current_heading = pending.front();
      pending.pop();
      const auto & primitives = motion_table.motion_primitives[current_heading];
      for (std::size_t index = 0; index < primitives.size(); ++index) {
        const auto & primitive = primitives[index];
        if (primitive.poses.empty()) {
          continue;
        }
        const auto & end_pose = primitive.poses.back();
        if (std::lround(end_pose._x / primitive_grid_resolution) != 0 ||
          std::lround(end_pose._y / primitive_grid_resolution) != 0)
        {
          continue;
        }
        const unsigned int target_heading = static_cast<unsigned int>(primitive.end_angle);
        if (target_heading == current_heading || previous_heading[target_heading] >= 0) {
          continue;
        }
        previous_heading[target_heading] = static_cast<int>(current_heading);
        previous_primitive[target_heading] = static_cast<int>(index);
        pending.push(target_heading);
      }
    }
    for (unsigned int target_heading = 0; target_heading < heading_count; ++target_heading) {
      if (previous_heading[target_heading] < 0) {
        continue;
      }
      rotation_reachable[source_heading][target_heading] = 1U;
      for (unsigned int current_heading = target_heading; current_heading != source_heading;
        current_heading = static_cast<unsigned int>(previous_heading[current_heading]))
      {
        const unsigned int previous = static_cast<unsigned int>(previous_heading[current_heading]);
        rotation_paths[source_heading][target_heading].push_back({
          previous, current_heading,
          static_cast<std::size_t>(previous_primitive[current_heading])});
      }
      std::reverse(
        rotation_paths[source_heading][target_heading].begin(),
        rotation_paths[source_heading][target_heading].end());
    }
  }
  bool rotation_model_connected = true;
  for (unsigned int heading = 0; heading < heading_count; ++heading) {
    rotation_model_connected = rotation_model_connected &&
      rotation_reachable[0][heading] != 0U && rotation_reachable[heading][0] != 0U;
  }
  std::vector<std::uint8_t> free_rotation_cells(static_cast<std::size_t>(size_x) * size_y, 0U);
  const double map_origin_x = costmap_->getOriginX();
  const double map_origin_y = costmap_->getOriginY();
  for (unsigned int y = 0; y < size_y; ++y) {
    for (unsigned int x = 0; x < size_x; ++x) {
      double world_x, world_y;
      latticeToWorld(x, y, world_x, world_y);
      unsigned int map_x, map_y;
      const bool in_costmap = costmap_->worldToMap(world_x, world_y, map_x, map_y);
      const double map_edge_clearance = std::min({
        world_x - map_origin_x, world_y - map_origin_y,
        map_origin_x + map_width - world_x,
        map_origin_y + map_height - world_y});
      const auto cell = static_cast<std::size_t>(y) * size_x + x;
      const double obstacle_clearance = in_costmap ?
        clearance_map.obstacle_distance[gridIndex(map_x, map_y, clearance_map.width)] -
        obstacle_cell_radius : 0.0;
      // Boundary samples are rounded independently onto the obstacle distance grid.
      const double offset_rounding = costmap_resolution / std::sqrt(2.0);
      free_rotation_cells[cell] =
        obstacle_clearance > footprint_radius + offset_rounding + safety_margin &&
        map_edge_clearance > footprint_radius + safety_margin ? 1U : 0U;
    }
  }
  const auto canonicalHeading = [&](unsigned int x, unsigned int y, unsigned int heading) {
      const auto cell = static_cast<std::size_t>(y) * size_x + x;
      return rotation_model_connected && free_rotation_cells[cell] != 0U ? 0U : heading;
    };
  std::vector<PoseSample> rotation_step_trajectory;
  const auto appendRotationPath = [
    &](std::uint64_t state, unsigned int source_heading, unsigned int target_heading,
    std::vector<PoseSample> & trajectory)
    {
      if (source_heading >= heading_count || target_heading >= heading_count ||
        rotation_reachable[source_heading][target_heading] == 0U)
      {
        return false;
      }
      for (const auto & step : rotation_paths[source_heading][target_heading]) {
        std::uint64_t target_state;
        if (!buildPrimitiveTrajectory(
            state, step.source_heading, step.source_heading, step.primitive_index,
            false, rotation_step_trajectory, target_state) ||
          static_cast<unsigned int>(target_state % heading_count) != step.target_heading)
        {
          return false;
        }
        for (const auto & pose : rotation_step_trajectory) {
          appendDistinct(trajectory, pose);
        }
      }
      return true;
    };
  const auto appendHeadingChange = [
    &](std::uint64_t state, unsigned int source_heading, unsigned int target_heading,
    bool can_rotate_freely, std::vector<PoseSample> & trajectory)
    {
      // Free-rotation cells have no physical heading in the search state.
      if (can_rotate_freely || source_heading == target_heading) {
        return true;
      }
      return appendRotationPath(state, source_heading, target_heading, trajectory);
    };
  std::vector<PoseSample> macro_exit_trajectory;
  const auto buildMacroTransitionTrajectory = [
    &](std::uint64_t state, unsigned int source_heading, bool can_rotate_freely,
    const MacroEdgeData & macro, std::vector<PoseSample> & trajectory,
    std::uint64_t & target_state, double & transition_cost, bool reconstruct = false)
    {
      trajectory.clear();
      const auto anchor = stateWorldPosition(state);
      if (!can_rotate_freely) {
        appendDistinct(trajectory, anchor);
      }
      const double entry_dx = macro.entry.x - anchor.x;
      const double entry_dy = macro.entry.y - anchor.y;
      const double approach_yaw = portalApproachYaw(
        macro.backwards ? -entry_dx : entry_dx, macro.backwards ? -entry_dy : entry_dy,
        macro.entry.yaw, lattice_resolution);
      const unsigned int approach_heading = motion_table.getClosestAngularBin(approach_yaw);
      const bool short_alignment = std::hypot(entry_dx, entry_dy) <= 1.5 * lattice_resolution &&
        std::abs(wrapAngle(approach_yaw - anchor.yaw)) <= kPi / 6.0;
      if (!short_alignment && !appendHeadingChange(
          state, source_heading, approach_heading, can_rotate_freely, trajectory))
      {
        return false;
      }
      appendDistinct(trajectory, {anchor.x, anchor.y, approach_yaw});
      appendDistinct(trajectory, {macro.entry.x, macro.entry.y, approach_yaw, macro.backwards});
      const double entry_heading_delta = std::abs(wrapAngle(macro.entry.yaw - approach_yaw));
      if (!can_rotate_freely && entry_heading_delta > kPi / 6.0 &&
        rotation_reachable[approach_heading][macro.source_heading] == 0U)
      {
        return false;
      }
      appendDistinct(trajectory, macro.entry);
      const auto entry_metrics = scoreTrajectory(trajectory, false, nullptr, &macro.entry_eval);
      if (!entry_metrics) {
        return false;
      }

      macro_exit_trajectory.clear();
      appendDistinct(macro_exit_trajectory, macro.exit);
      double target_world_x, target_world_y;
      latticeToWorld(macro.target_x, macro.target_y, target_world_x, target_world_y);
      appendDistinct(macro_exit_trajectory, {
        target_world_x, target_world_y, macro.exit.yaw, macro.backwards});
      const auto raw_target_state = stateIndex(
        macro.target_x, macro.target_y, macro.target_heading, size_x, heading_count);
      appendDistinct(macro_exit_trajectory, stateWorldPosition(raw_target_state));
      const unsigned int normalized_target_heading = canonicalHeading(
        macro.target_x, macro.target_y, macro.target_heading);
      target_state = stateIndex(
        macro.target_x, macro.target_y, normalized_target_heading, size_x, heading_count);
      const auto exit_metrics = scoreTrajectory(macro_exit_trajectory, false, &macro.exit_eval);
      if (!exit_metrics) {
        return false;
      }
      transition_cost = entry_metrics->cost + macro.core_cost + exit_metrics->cost;
      if (reconstruct) {
        for (const auto & pose : macro.core_trajectory) {
          appendDistinct(trajectory, pose);
        }
        for (const auto & pose : macro_exit_trajectory) {
          appendDistinct(trajectory, pose);
        }
      }
      return true;
    };
  const auto buildGoalCaptureTrajectory = [
    &](std::uint64_t state, unsigned int source_heading, bool can_rotate_freely,
    bool backwards, std::vector<PoseSample> & trajectory, double & transition_cost)
    {
      trajectory.clear();
      const auto anchor = stateWorldPosition(state);
      if (!can_rotate_freely) {
        appendDistinct(trajectory, anchor);
      }
      const double goal_dx = goal.pose.position.x - anchor.x;
      const double goal_dy = goal.pose.position.y - anchor.y;
      const double goal_distance = std::hypot(goal_dx, goal_dy);
      const double requested_yaw = tf2::getYaw(goal.pose.orientation);
      const double approach_yaw = goal_distance > 1e-9 ?
        wrapAngle(std::atan2(goal_dy, goal_dx) + (backwards ? kPi : 0.0)) : requested_yaw;
      const unsigned int approach_heading = motion_table.getClosestAngularBin(approach_yaw);
      if (!appendHeadingChange(
          state, source_heading, approach_heading, can_rotate_freely, trajectory))
      {
        return false;
      }
      appendDistinct(trajectory, {anchor.x, anchor.y, approach_yaw});
      appendDistinct(trajectory, {
        goal.pose.position.x, goal.pose.position.y, approach_yaw, backwards});
      const double goal_heading_delta = std::abs(wrapAngle(requested_yaw - approach_yaw));
      if (!can_rotate_freely && goal_heading_delta > kPi / 6.0 &&
        rotation_reachable[approach_heading][goal_heading] == 0U)
      {
        return false;
      }
      appendDistinct(trajectory, {
        goal.pose.position.x, goal.pose.position.y, requested_yaw});
      const auto metrics = scoreTrajectory(trajectory);
      if (!metrics) {
        return false;
      }
      transition_cost = metrics->cost;
      return true;
    };
  const unsigned int normalized_start_heading = canonicalHeading(start_x, start_y, start_heading);
  const auto start_state = stateIndex(start_x, start_y, normalized_start_heading, size_x, heading_count);
  const unsigned int normalized_goal_heading = canonicalHeading(goal_x, goal_y, goal_heading);
  const auto goal_state = stateIndex(goal_x, goal_y, normalized_goal_heading, size_x, heading_count);
  const auto isGoal = [&](std::uint64_t state) {return state == exact_goal_state;};

  const auto successors = [&](std::uint64_t state) -> const std::vector<Transition> & {
      transition_buffer.clear();
      transition_by_target.clear();
      unsigned int x, y, current_heading;
      decodeState(state, size_x, heading_count, x, y, current_heading);
      const auto cell = static_cast<std::size_t>(y) * size_x + x;
      const bool can_rotate_freely = rotation_model_connected && free_rotation_cells[cell] != 0U;
      const auto add_primitives = [&](
        unsigned int source_heading, unsigned int primitive_heading, bool backwards)
        {
          const auto & primitives = motion_table.motion_primitives[primitive_heading];
          const auto add_primitive = [&](std::size_t index) {
            if (primitives[index].poses.empty()) {
              return;
            }
            const auto & end_pose = primitives[index].poses.back();
            if (can_rotate_freely &&
              std::lround(end_pose._x / primitive_grid_resolution) == 0 &&
              std::lround(end_pose._y / primitive_grid_resolution) == 0)
            {
              return;
            }
            const long target_cell_x = x + std::lround(end_pose._x / primitive_grid_resolution);
            const long target_cell_y = y + std::lround(end_pose._y / primitive_grid_resolution);
            if (target_cell_x < 0 || target_cell_y < 0 ||
              target_cell_x >= static_cast<long>(size_x) ||
              target_cell_y >= static_cast<long>(size_y))
            {
              return;
            }
            const auto candidate_x = static_cast<unsigned int>(target_cell_x);
            const auto candidate_y = static_cast<unsigned int>(target_cell_y);
            auto candidate_heading = static_cast<unsigned int>(
              primitives[index].end_angle);
            if (backwards) {
              candidate_heading = (candidate_heading + heading_count - heading_count / 2) %
                heading_count;
            }
            const unsigned int candidate_canonical_heading =
              canonicalHeading(candidate_x, candidate_y, candidate_heading);
            const auto candidate_state = stateIndex(
              candidate_x, candidate_y, candidate_canonical_heading, size_x, heading_count);
            const auto existing_transition = transition_by_target.find(candidate_state);
            if (existing_transition != transition_by_target.end()) {
              const double endpoint_distance = std::hypot(
                static_cast<double>(candidate_x) - x,
                static_cast<double>(candidate_y) - y) * lattice_resolution;
              if (transition_buffer[existing_transition->second].cost <= endpoint_distance + 1e-9) {
                return;
              }
            }
            action_trajectory.clear();
            if (!can_rotate_freely) {
              appendDistinct(action_trajectory, stateWorldPosition(state));
            }
            if (!appendHeadingChange(
                state, current_heading, source_heading, can_rotate_freely, action_trajectory)) {
              return;
            }
            std::uint64_t actual_target_state;
            if (!buildPrimitiveTrajectory(
                state, source_heading, primitive_heading, index, backwards,
                motion_trajectory, actual_target_state))
            {
              return;
            }
            for (const auto & pose : motion_trajectory) {
              appendDistinct(action_trajectory, pose);
            }
            unsigned int target_x, target_y, target_heading;
            decodeState(actual_target_state, size_x, heading_count, target_x, target_y, target_heading);
            const unsigned int normalized_target_heading =
              canonicalHeading(target_x, target_y, target_heading);
            const auto metrics = scoreTrajectory(action_trajectory);
            if (!metrics) {
              return;
            }
            const auto target_state = stateIndex(
              target_x, target_y, normalized_target_heading, size_x, heading_count);
            const auto transition = Transition{
              target_state, metrics->cost,
              Action{state, index, source_heading, primitive_heading, backwards,
                SearchActionKind::MotionPrimitive}};
            const auto existing = transition_by_target.find(target_state);
            if (existing == transition_by_target.end()) {
              transition_by_target.emplace(target_state, transition_buffer.size());
              transition_buffer.push_back(transition);
            } else if (metrics->cost < transition_buffer[existing->second].cost) {
              transition_buffer[existing->second] = transition;
            }
          };
          if (can_rotate_freely && prune_open_space_turns_) {
            for (const auto index : open_space_primitive_indices[primitive_heading]) {
              add_primitive(index);
            }
          } else {
            for (std::size_t index = 0; index < primitives.size(); ++index) {
              add_primitive(index);
            }
          }
        };
      if (can_rotate_freely) {
        for (unsigned int source_heading = 0; source_heading < heading_count; ++source_heading) {
          add_primitives(source_heading, source_heading, false);
          if (enable_primitive_reverse) {
            const unsigned int reverse_heading =
              (source_heading + heading_count - heading_count / 2) % heading_count;
            add_primitives(source_heading, reverse_heading, true);
          }
        }
      } else {
        add_primitives(current_heading, current_heading, false);
        if (enable_primitive_reverse) {
          const unsigned int reverse_heading =
            (current_heading + heading_count - heading_count / 2) % heading_count;
          add_primitives(current_heading, reverse_heading, true);
        }
      }

      if (state == goal_state) {
        transition_buffer.push_back({
          exact_goal_state, goal_metrics->cost,
          Action{state, 0U, current_heading, 0U, false, SearchActionKind::GoalConnector}});
      } else {
        const auto current_pose = stateWorldPosition(state);
        if (std::hypot(goal.pose.position.x - current_pose.x,
            goal.pose.position.y - current_pose.y) <= goal_capture_radius_ + 1e-12)
        {
          const auto add_capture = [&](bool backwards) {
              double capture_cost = 0.0;
              if (buildGoalCaptureTrajectory(
                  state, current_heading, can_rotate_freely, backwards,
                  action_trajectory, capture_cost))
              {
                transition_buffer.push_back({
                  exact_goal_state, capture_cost,
                  Action{state, 0U, current_heading, 0U, backwards, SearchActionKind::GoalCapture}});
              }
            };
          add_capture(false);
          if (enable_primitive_reverse) {
            add_capture(true);
          }
        }
      }

      const auto & macro_transitions = macros_by_cell[cell];
      for (const auto macro_index : macro_transitions) {
        const auto & macro = macro_edges[macro_index];
        if (!can_rotate_freely && macro.source_heading != current_heading) {
          const auto anchor = stateWorldPosition(state);
          if (std::hypot(macro.entry.x - anchor.x, macro.entry.y - anchor.y) >
            1.5 * lattice_resolution || std::abs(wrapAngle(macro.entry.yaw - anchor.yaw)) > kPi / 6.0)
          {
            continue;
          }
        }
        std::uint64_t macro_target_state;
        double macro_cost = 0.0;
        if (!buildMacroTransitionTrajectory(
            state, current_heading, can_rotate_freely, macro,
            action_trajectory, macro_target_state, macro_cost))
        {
          continue;
        }
        const auto candidate = Transition{
          macro_target_state, macro_cost,
          Action{state, macro_index, current_heading, 0U, false,
            SearchActionKind::TopologicalMacro}};
        const auto existing = transition_by_target.find(macro_target_state);
        if (existing == transition_by_target.end()) {
          transition_by_target.emplace(macro_target_state, transition_buffer.size());
          transition_buffer.push_back(candidate);
        } else if (macro_cost < transition_buffer[existing->second].cost) {
          transition_buffer[existing->second] = candidate;
        }
        ++macro_expansions;
      }
      return transition_buffer;
    };

  std::size_t expanded_states = 0;
  std::optional<SearchResult<std::uint64_t, Action>> search;
  if (state_count <= 4U * 1024U * 1024U) {
    search = aStarSearchDense<std::uint64_t, Action>(
      start_state, isGoal, successors, heuristic, tieBreak,
      static_cast<std::size_t>(iteration_limit), deadline, state_count + 1U,
      [](std::uint64_t state) {return static_cast<std::size_t>(state);}, &expanded_states,
      heuristic_weight_);
  } else {
    search = aStarSearch<std::uint64_t, Action, std::hash<std::uint64_t>>(
      start_state, isGoal, successors, heuristic, tieBreak,
      static_cast<std::size_t>(iteration_limit), deadline, &expanded_states, heuristic_weight_);
  }
  std::vector<PoseSample> final_trajectory;
  std::vector<PoseSample> reconstructed_action;
  std::vector<PoseSample> reconstructed_primitive;
  std::size_t selected_macro_actions = 0;
  bool goal_capture_selected = false;
  if (!search) {
    const auto elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - planning_started).count();
    throw nav2_core::PlannerException(
            "Unified State Lattice A* found no path within the configured search limit " +
            std::to_string(elapsed) + " s after expanding " +
            std::to_string(expanded_states) + " states and " +
            std::to_string(macro_expansions) + " topological transitions");
  }
  for (const auto & pose : initial_connector) {
    appendDistinct(final_trajectory, pose);
  }
  const auto appendAction = [&](const std::vector<PoseSample> & trajectory, bool free_join) {
      if (free_join && !trajectory.empty()) {
        const auto previous = final_trajectory.back();
        const auto & next = trajectory.front();
        const double delta = wrapAngle(next.yaw - previous.yaw);
        const int steps = std::max(1, static_cast<int>(std::ceil(
          std::abs(delta) / (kTwoPi / kFootprintHeadingBins))));
        for (int step = 1; step < steps; ++step) {
          appendDistinct(final_trajectory, {
            previous.x, previous.y, wrapAngle(previous.yaw + delta * step / steps)});
        }
      }
      for (const auto & pose : trajectory) {
        appendDistinct(final_trajectory, pose);
      }
    };
  for (const auto & action : search->actions) {
    if (action.kind == SearchActionKind::GoalConnector) {
      break;
    }
    const unsigned int source_canonical =
      static_cast<unsigned int>(action.source_state % heading_count);
    const auto source_cell = action.source_state / heading_count;
    const bool can_rotate_freely = rotation_model_connected &&
      free_rotation_cells[source_cell] != 0U;
    std::uint64_t actual_target_state;
    if (action.kind == SearchActionKind::TopologicalMacro) {
      double macro_cost = 0.0;
      if (action.transition_index >= macro_edges.size() || action.source_heading != source_canonical ||
        !buildMacroTransitionTrajectory(
          action.source_state, source_canonical, can_rotate_freely,
          macro_edges[action.transition_index], reconstructed_action,
          actual_target_state, macro_cost, true))
      {
        throw nav2_core::PlannerException("Failed to reconstruct a selected topological macro edge");
      }
      ++selected_macro_actions;
    } else if (action.kind == SearchActionKind::GoalCapture) {
      double capture_cost = 0.0;
      if (!buildGoalCaptureTrajectory(
          action.source_state, source_canonical, can_rotate_freely, action.backwards,
          reconstructed_action, capture_cost))
      {
        throw nav2_core::PlannerException("Failed to reconstruct the selected goal capture");
      }
      goal_capture_selected = true;
    } else {
      reconstructed_action.clear();
      if (!can_rotate_freely) {
        appendDistinct(reconstructed_action, stateWorldPosition(action.source_state));
      }
      if (!appendHeadingChange(
          action.source_state, source_canonical, action.source_heading, can_rotate_freely,
          reconstructed_action) ||
        !buildPrimitiveTrajectory(
          action.source_state, action.source_heading, action.primitive_heading,
          action.transition_index, action.backwards, reconstructed_primitive, actual_target_state))
      {
        throw nav2_core::PlannerException(
                "Failed to reconstruct a selected State Lattice primitive");
      }
      for (const auto & pose : reconstructed_primitive) {
        appendDistinct(reconstructed_action, pose);
      }
    }
    appendAction(reconstructed_action, can_rotate_freely);
  }
  if (!goal_capture_selected) {
    appendAction(goal_connector,
      rotation_model_connected && free_rotation_cells[goal_state / heading_count] != 0U);
  }
  // Pose deduplication can retain the grid centre in place of a nearly equal goal.
  auto exact_goal = goal_connector.back();
  if (final_trajectory.size() == 1U) {
    final_trajectory.push_back(exact_goal);
  } else {
    exact_goal.arrives_in_reverse = final_trajectory.back().arrives_in_reverse;
    final_trajectory.back() = exact_goal;
  }
  const auto final_metrics = scoreTrajectory(final_trajectory, true);
  if (!final_metrics) {
    throw nav2_core::PlannerException("Reconstructed unified path failed final safety validation");
  }

  nav_msgs::msg::Path result;
  result.header.frame_id = global_frame_;
  if (auto node = parent_.lock()) {
    result.header.stamp = node->now();
  }
  result.poses.reserve(final_trajectory.size());
  for (const auto & sample : final_trajectory) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = result.header;
    pose.pose.position.x = sample.x;
    pose.pose.position.y = sample.y;
    tf2::Quaternion quaternion;
    quaternion.setRPY(0.0, 0.0, sample.yaw);
    pose.pose.orientation = tf2::toMsg(quaternion);
    result.poses.push_back(std::move(pose));
  }

  const std::string start_region = graph_ ? graph_->regionAt(
    start.pose.position.x, start.pose.position.y) : std::string();
  const std::string goal_region = graph_ ? graph_->regionAt(
    goal.pose.position.x, goal.pose.position.y) : std::string();
  if (auto node = parent_.lock()) {
    RCLCPP_INFO(node->get_logger(),
      "Unified State Lattice A*: mode %d, regions '%s' -> '%s', cost %.3f m, length %.3f m, "
      "min geom clearance %.3f m, min eff clearance %.3f m, risk integral %.3f m, "
      "total turn %.3f rad, macros %zu, expanded %zu states in %.3f s",
      selected_mode, start_region.c_str(), goal_region.c_str(), final_metrics->cost,
      final_metrics->length, final_metrics->minimum_geometric_clearance,
      final_metrics->minimum_effective_clearance, final_metrics->risk_integral,
      final_metrics->total_heading_change, selected_macro_actions, search->expanded_states,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - planning_started).count());
  }
  return result;
}

}  // namespace chair_topological_planner

PLUGINLIB_EXPORT_CLASS(
  chair_topological_planner::ModeAwareTopologicalPlanner, nav2_core::GlobalPlanner)
