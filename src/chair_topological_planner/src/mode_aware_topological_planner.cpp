#include "chair_topological_planner/mode_aware_topological_planner.hpp"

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
};

struct PathMetrics
{
  double cost{0.0};
  double length{0.0};
  double minimum_clearance{std::numeric_limits<double>::infinity()};
  double risk_integral{0.0};
};

struct RiskMap
{
  unsigned int width{0};
  unsigned int height{0};
  std::vector<float> values;
};

struct ClearanceMap
{
  unsigned int width{0};
  unsigned int height{0};
  double resolution{0.0};
  std::vector<float> obstacle_distance;
};

struct BlockedIntegral
{
  unsigned int width{0};
  unsigned int height{0};
  std::vector<std::uint32_t> sums;
};

struct FootprintRow
{
  int y;
  int min_x;
  int max_x;
};

struct PoseEvaluation
{
  std::uint8_t status{0};
  float clearance{0.0F};
  float risk{0.0F};
};

struct MacroTransition
{
  std::uint64_t target;
  unsigned int source_heading;
  unsigned int target_heading;
  double cost;
  std::shared_ptr<const std::vector<PoseSample>> trajectory;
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
  TopologicalMacro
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

void distanceTransform1D(const std::vector<double> & input, std::vector<double> & output)
{
  const int size = static_cast<int>(input.size());
  output.assign(input.size(), std::numeric_limits<double>::infinity());
  std::vector<int> locations(input.size());
  std::vector<double> boundaries(input.size() + 1);
  int last = -1;
  for (int q = 0; q < size; ++q) {
    if (!std::isfinite(input[q])) {
      continue;
    }
    double intersection = -std::numeric_limits<double>::infinity();
    while (last >= 0) {
      const int previous = locations[last];
      intersection = ((input[q] + q * q) - (input[previous] + previous * previous)) /
        (2.0 * (q - previous));
      if (intersection > boundaries[last]) {
        break;
      }
      --last;
    }
    ++last;
    locations[last] = q;
    boundaries[last] = last == 0 ? -std::numeric_limits<double>::infinity() : intersection;
    boundaries[last + 1] = std::numeric_limits<double>::infinity();
  }
  if (last < 0) {
    return;
  }

  int envelope = 0;
  for (int q = 0; q < size; ++q) {
    while (envelope < last && boundaries[envelope + 1] < q) {
      ++envelope;
    }
    const double difference = q - locations[envelope];
    output[q] = difference * difference + input[locations[envelope]];
  }
}

ClearanceMap buildClearanceMap(nav2_costmap_2d::Costmap2D & costmap)
{
  ClearanceMap result;
  result.width = costmap.getSizeInCellsX();
  result.height = costmap.getSizeInCellsY();
  result.resolution = costmap.getResolution();
  const std::size_t cell_count = static_cast<std::size_t>(result.width) * result.height;
  std::vector<double> distances(cell_count, std::numeric_limits<double>::infinity());
  for (unsigned int y = 0; y < result.height; ++y) {
    for (unsigned int x = 0; x < result.width; ++x) {
      if (hardBlockedCost(
          costmap.getCost(x, y), nav2_costmap_2d::LETHAL_OBSTACLE,
          nav2_costmap_2d::NO_INFORMATION))
      {
        distances[static_cast<std::size_t>(y) * result.width + x] = 0.0;
      }
    }
  }

  std::vector<double> input;
  std::vector<double> output;
  for (unsigned int y = 0; y < result.height; ++y) {
    input.assign(result.width, std::numeric_limits<double>::infinity());
    for (unsigned int x = 0; x < result.width; ++x) {
      input[x] = distances[static_cast<std::size_t>(y) * result.width + x];
    }
    distanceTransform1D(input, output);
    for (unsigned int x = 0; x < result.width; ++x) {
      distances[static_cast<std::size_t>(y) * result.width + x] = output[x];
    }
  }
  for (unsigned int x = 0; x < result.width; ++x) {
    input.assign(result.height, std::numeric_limits<double>::infinity());
    for (unsigned int y = 0; y < result.height; ++y) {
      input[y] = distances[static_cast<std::size_t>(y) * result.width + x];
    }
    distanceTransform1D(input, output);
    for (unsigned int y = 0; y < result.height; ++y) {
      distances[static_cast<std::size_t>(y) * result.width + x] = output[y];
    }
  }

  result.obstacle_distance.resize(cell_count);
  const double no_obstacle_distance = std::hypot(result.width, result.height) * result.resolution;
  for (std::size_t index = 0; index < cell_count; ++index) {
    result.obstacle_distance[index] = std::isfinite(distances[index]) ?
      static_cast<float>(std::sqrt(distances[index]) * result.resolution) :
      static_cast<float>(no_obstacle_distance);
  }
  return result;
}

BlockedIntegral buildBlockedIntegral(nav2_costmap_2d::Costmap2D & costmap)
{
  BlockedIntegral result;
  result.width = costmap.getSizeInCellsX();
  result.height = costmap.getSizeInCellsY();
  const std::size_t stride = static_cast<std::size_t>(result.width) + 1;
  result.sums.assign(stride * result.height, 0U);
  for (unsigned int y = 0; y < result.height; ++y) {
    std::uint32_t row_sum = 0;
    for (unsigned int x = 0; x < result.width; ++x) {
      row_sum += hardBlockedCost(
        costmap.getCost(x, y), nav2_costmap_2d::LETHAL_OBSTACLE,
        nav2_costmap_2d::NO_INFORMATION) ? 1U : 0U;
      result.sums[static_cast<std::size_t>(y) * stride + x + 1] = row_sum;
    }
  }
  return result;
}

std::vector<double> buildObstacleDistanceField(
  nav2_costmap_2d::Costmap2D & costmap, unsigned int goal_x, unsigned int goal_y)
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
  distances[goal] = 0.0;
  pending.emplace(0.0, goal);
  constexpr int kNeighborOffsets[8][2]{
    {-1, -1}, {0, -1}, {1, -1}, {-1, 0}, {1, 0}, {-1, 1}, {0, 1}, {1, 1}};
  const double resolution = costmap.getResolution();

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
      if (costmap.getCost(
          static_cast<unsigned int>(next_x), static_cast<unsigned int>(next_y)) >=
        nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        continue;
      }
      const double step = (offset[0] != 0 && offset[1] != 0) ?
        resolution * std::sqrt(2.0) : resolution;
      const double next_distance = distance + step;
      if (next_distance + 1e-12 < distances[next]) {
        distances[next] = next_distance;
        pending.emplace(next_distance, next);
      }
    }
  }
  return distances;
}

std::vector<std::vector<FootprintRow>> buildFootprintMasks(
  const nav2_costmap_2d::Footprint & footprint,
  double resolution)
{
  std::vector<std::vector<FootprintRow>> masks(kFootprintHeadingBins);
  double radius = 0.0;
  for (const auto & point : footprint) {
    radius = std::max(radius, std::hypot(point.x, point.y));
  }
  const double angular_margin = radius * std::sin(kPi / kFootprintHeadingBins);

  for (unsigned int heading = 0; heading < kFootprintHeadingBins; ++heading) {
    const double yaw = kTwoPi * heading / kFootprintHeadingBins;
    std::vector<std::pair<double, double>> polygon;
    polygon.reserve(footprint.size());
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto & point : footprint) {
      const double x = point.x * std::cos(yaw) - point.y * std::sin(yaw);
      const double y = point.x * std::sin(yaw) + point.y * std::cos(yaw);
      polygon.emplace_back(x, y);
      min_y = std::min(min_y, y);
      max_y = std::max(max_y, y);
    }
    const int min_row = static_cast<int>(std::ceil(
      (min_y - angular_margin - resolution * 0.5) / resolution));
    const int max_row = static_cast<int>(std::floor(
      (max_y + angular_margin + resolution * 0.5) / resolution));
    auto & rows = masks[heading];
    rows.reserve(static_cast<std::size_t>(max_row - min_row + 1));
    for (int row = min_row; row <= max_row; ++row) {
      const double lower_y = (row - 0.5) * resolution - angular_margin;
      const double upper_y = (row + 0.5) * resolution + angular_margin;
      double low_x = std::numeric_limits<double>::infinity();
      double high_x = -std::numeric_limits<double>::infinity();
      const auto include_x = [&](double value) {
          low_x = std::min(low_x, value);
          high_x = std::max(high_x, value);
        };
      for (std::size_t index = 0; index < polygon.size(); ++index) {
        const auto & first = polygon[index];
        const auto & second = polygon[(index + 1) % polygon.size()];
        if (first.second >= lower_y && first.second <= upper_y) {
          include_x(first.first);
        }
        if (second.second >= lower_y && second.second <= upper_y) {
          include_x(second.first);
        }
        const double dy = second.second - first.second;
        if (std::abs(dy) < 1e-12) {
          continue;
        }
        for (const double boundary : {lower_y, upper_y}) {
          if ((first.second < boundary && second.second > boundary) ||
            (second.second < boundary && first.second > boundary))
          {
            include_x(first.first + (boundary - first.second) *
              (second.first - first.first) / dy);
          }
        }
      }
      if (!std::isfinite(low_x) || !std::isfinite(high_x)) {
        continue;
      }
      low_x -= angular_margin;
      high_x += angular_margin;
      const int min_column = static_cast<int>(std::ceil(low_x / resolution - 0.5));
      const int max_column = static_cast<int>(std::floor(high_x / resolution + 0.5));
      rows.push_back({row, min_column, max_column});
    }
  }
  return masks;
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
            const auto index = static_cast<std::size_t>(map_y) * result.width + map_x;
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

  declareAndRead(
    node, name_ + ".preferred_clearance", std::vector<double>(kProfileCount, 0.30),
    preferred_clearance_);
  declareAndRead(
    node, name_ + ".clearance_weight", std::vector<double>(kProfileCount, 1.0),
    clearance_weight_);
  declareAndRead(
    node, name_ + ".risk_weight", std::vector<double>(kProfileCount, 1.0), risk_weight_);
  declareAndRead(node, name_ + ".allow_reverse", std::vector<int64_t>(kProfileCount, 0), allow_reverse_);
  for (const double preferred : preferred_clearance_) {
    if (preferred <= 0.0) {
      throw std::runtime_error(name_ + ".preferred_clearance values must be greater than zero");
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
  if (motion_table.lattice_metadata.grid_resolution <= 0.0F) {
    throw std::runtime_error("State Lattice primitive resolution must be positive");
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
  if (message->data.empty() || message->data[0] < 0 || message->data[0] >= 3) {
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
  std::uint64_t start_state = stateIndex(start_x, start_y, start_heading, size_x, heading_count);
  std::uint64_t goal_state = stateIndex(goal_x, goal_y, goal_heading, size_x, heading_count);

  const auto footprint = costmap_ros_->getRobotFootprint();
  if (footprint.size() < 3) {
    throw nav2_core::PlannerException("Global costmap footprint must contain at least three points");
  }
  double footprint_radius = 0.0;
  std::vector<std::pair<double, double>> footprint_boundary;
  const double boundary_step = std::max(0.12, costmap_resolution);
  for (std::size_t i = 0; i < footprint.size(); ++i) {
    const auto & first = footprint[i];
    const auto & second = footprint[(i + 1) % footprint.size()];
    const double dx = second.x - first.x;
    const double dy = second.y - first.y;
    footprint_radius = std::max(footprint_radius, std::hypot(first.x, first.y));
    const int samples = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / boundary_step)));
    for (int sample = 0; sample < samples; ++sample) {
      const double fraction = static_cast<double>(sample) / samples;
      footprint_boundary.emplace_back(first.x + fraction * dx, first.y + fraction * dy);
    }
  }

  const auto clearance_map = buildClearanceMap(*costmap_);
  const auto blocked_integral = buildBlockedIntegral(*costmap_);
  const auto obstacle_distance_field = buildObstacleDistanceField(
    *costmap_, goal_map_x, goal_map_y);
  const auto footprint_masks = buildFootprintMasks(footprint, costmap_resolution);
  const auto risk_map = buildRiskMap(graph_.get(), *costmap_);
  const double obstacle_cell_radius = costmap_resolution * std::sqrt(2.0) +
    footprint_radius * std::sin(kPi / kFootprintHeadingBins);
  std::vector<std::vector<std::pair<int, int>>> footprint_clearance_offsets(
    kFootprintHeadingBins);
  for (unsigned int heading = 0; heading < kFootprintHeadingBins; ++heading) {
    const double yaw = kTwoPi * heading / kFootprintHeadingBins;
    const double cosine = std::cos(yaw);
    const double sine = std::sin(yaw);
    auto & offsets = footprint_clearance_offsets[heading];
    offsets.reserve(footprint_boundary.size());
    for (const auto & point : footprint_boundary) {
      const double x = point.first * cosine - point.second * sine;
      const double y = point.first * sine + point.second * cosine;
      offsets.emplace_back(
        static_cast<int>(std::floor(x / costmap_resolution + 0.5)),
        static_cast<int>(std::floor(y / costmap_resolution + 0.5)));
    }
  }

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
      if (costmap_->getCost(map_x, map_y) >=
        nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
      {
        store_evaluation({2U, 0.0F, 0.0F});
        return std::nullopt;
      }
      const std::size_t cell_index = static_cast<std::size_t>(map_y) * size_x + map_x;
      const double center_obstacle_distance = clearance_map.obstacle_distance[cell_index];
      const bool needs_exact_footprint_check = center_obstacle_distance <=
        footprint_radius + obstacle_cell_radius;
      if (needs_exact_footprint_check) {
        const std::size_t stride = static_cast<std::size_t>(blocked_integral.width) + 1;
        for (const auto & row : footprint_masks.at(heading)) {
          const int obstacle_y = static_cast<int>(map_y) + row.y;
          const int min_x = static_cast<int>(map_x) + row.min_x;
          const int max_x = static_cast<int>(map_x) + row.max_x;
          if (obstacle_y < 0 || obstacle_y >= static_cast<int>(blocked_integral.height) ||
            min_x < 0 || max_x >= static_cast<int>(blocked_integral.width))
          {
            store_evaluation({2U, 0.0F, 0.0F});
            return std::nullopt;
          }
          const std::size_t row_offset = static_cast<std::size_t>(obstacle_y) * stride;
          const std::size_t x0 = static_cast<std::size_t>(min_x);
          const std::size_t x1 = static_cast<std::size_t>(max_x) + 1;
          const std::uint32_t occupied = blocked_integral.sums[row_offset + x1] -
            blocked_integral.sums[row_offset + x0];
          if (occupied != 0U) {
            store_evaluation({2U, 0.0F, 0.0F});
            return std::nullopt;
          }
        }
      }
      double clearance = std::numeric_limits<double>::infinity();
      for (const auto & offset : footprint_clearance_offsets[heading]) {
        const int boundary_x = static_cast<int>(map_x) + offset.first;
        const int boundary_y = static_cast<int>(map_y) + offset.second;
        if (boundary_x < 0 || boundary_y < 0 ||
          boundary_x >= static_cast<int>(clearance_map.width) ||
          boundary_y >= static_cast<int>(clearance_map.height))
        {
          clearance = 0.0;
          break;
        }
        const auto index = static_cast<std::size_t>(boundary_y) * clearance_map.width +
          static_cast<unsigned int>(boundary_x);
        clearance = std::min(
          clearance, static_cast<double>(clearance_map.obstacle_distance[index]) - obstacle_cell_radius);
      }
      const double risk = risk_map.values[static_cast<std::size_t>(map_y) * risk_map.width + map_x];
      PoseEvaluation evaluation{
        1U, static_cast<float>(std::max(0.0, clearance)), static_cast<float>(risk)};
      store_evaluation(evaluation);
      return evaluation;
    };

  const auto scoreTrajectory = [
    &](const std::vector<PoseSample> & trajectory, bool collect_metrics = false)
    -> std::optional<PathMetrics>
    {
      if (trajectory.empty()) {
        return std::nullopt;
      }
      PathMetrics metrics;
      const auto first_evaluation = evaluatePose(trajectory.front());
      if (!first_evaluation) {
        return std::nullopt;
      }
      double previous_clearance = first_evaluation->clearance;
      double previous_risk = first_evaluation->risk;
      if (collect_metrics) {
        metrics.minimum_clearance = previous_clearance;
      }
      const double maximum_sample_travel = costmap_resolution * 1.5;
      for (std::size_t segment = 1; segment < trajectory.size(); ++segment) {
        const auto & first = trajectory[segment - 1];
        const auto & second = trajectory[segment];
        const double dx = second.x - first.x;
        const double dy = second.y - first.y;
        const double distance = std::hypot(dx, dy);
        const double yaw_delta = wrapAngle(second.yaw - first.yaw);
        const int samples = std::max(1, static_cast<int>(std::ceil(
          (distance + footprint_radius * std::abs(yaw_delta)) / maximum_sample_travel)));
        for (int sample = 1; sample <= samples; ++sample) {
          const double fraction = static_cast<double>(sample) / samples;
          const PoseSample pose{
            first.x + fraction * dx,
            first.y + fraction * dy,
            first.yaw + fraction * yaw_delta};
          const auto evaluation = evaluatePose(pose);
          if (!evaluation) {
            return std::nullopt;
          }
          const double current_clearance = evaluation->clearance;
          const double current_risk = evaluation->risk;
          const double segment_distance = distance / samples;
          metrics.cost += integratedSegmentCost(
            segment_distance, previous_clearance, current_clearance,
            previous_risk, current_risk, preferred_clearance,
            clearance_weight, risk_weight);
          if (collect_metrics) {
            metrics.length += segment_distance;
            metrics.risk_integral += segment_distance * 0.5 * (previous_risk + current_risk);
            metrics.minimum_clearance = std::min(metrics.minimum_clearance, current_clearance);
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

  std::vector<std::vector<MacroTransition>> macros_by_cell(
    static_cast<std::size_t>(size_x) * size_y);
  if (graph_) {
    for (const auto & edge : graph_->edges()) {
      if (edge.reverse_required && allow_reverse_.at(mode_index) == 0) {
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

      std::vector<std::pair<double, double>> points;
      for (std::size_t i = 0; i < edge.path_xyyaw.size(); i += 3) {
        points.emplace_back(edge.path_xyyaw[i], edge.path_xyyaw[i + 1]);
      }
      if (points.size() < 2) {
        continue;
      }
      const double source_dx = points[1].first - points[0].first;
      const double source_dy = points[1].second - points[0].second;
      const double target_dx = points.back().first - points[points.size() - 2].first;
      const double target_dy = points.back().second - points[points.size() - 2].second;
      if (std::hypot(source_dx, source_dy) < 1e-6 || std::hypot(target_dx, target_dy) < 1e-6) {
        continue;
      }
      const double reverse_yaw_offset = edge.reverse_required ? kPi : 0.0;
      const double source_yaw = std::atan2(source_dy, source_dx) + reverse_yaw_offset;
      const double target_yaw = std::atan2(target_dy, target_dx) + reverse_yaw_offset;
      const unsigned int source_heading = motion_table.getClosestAngularBin(source_yaw);
      const unsigned int target_heading = motion_table.getClosestAngularBin(target_yaw);
      double snapped_from_x, snapped_from_y, snapped_to_x, snapped_to_y;
      latticeToWorld(from_x, from_y, snapped_from_x, snapped_from_y);
      latticeToWorld(to_x, to_y, snapped_to_x, snapped_to_y);
      const double source_shift_x = snapped_from_x - points.front().first;
      const double source_shift_y = snapped_from_y - points.front().second;
      const double target_shift_x = snapped_to_x - points.back().first;
      const double target_shift_y = snapped_to_y - points.back().second;

      std::vector<double> cumulative(points.size(), 0.0);
      for (std::size_t i = 1; i < points.size(); ++i) {
        cumulative[i] = cumulative[i - 1] + std::hypot(
          points[i].first - points[i - 1].first,
          points[i].second - points[i - 1].second);
      }
      if (cumulative.back() < 1e-6) {
        continue;
      }
      std::vector<std::pair<double, double>> snapped_points;
      snapped_points.reserve(points.size());
      for (std::size_t i = 0; i < points.size(); ++i) {
        const double fraction = cumulative[i] / cumulative.back();
        snapped_points.emplace_back(
          points[i].first + source_shift_x * (1.0 - fraction) + target_shift_x * fraction,
          points[i].second + source_shift_y * (1.0 - fraction) + target_shift_y * fraction);
      }

      std::vector<PoseSample> trajectory;
      for (std::size_t i = 1; i < snapped_points.size(); ++i) {
        const double dx = snapped_points[i].first - snapped_points[i - 1].first;
        const double dy = snapped_points[i].second - snapped_points[i - 1].second;
        const double segment_length = std::hypot(dx, dy);
        if (segment_length < 1e-9) {
          continue;
        }
        const double yaw = std::atan2(dy, dx) + reverse_yaw_offset;
        const int samples = std::max(1, static_cast<int>(std::ceil(
          segment_length / (costmap_resolution * 0.5))));
        for (int sample = 0; sample < samples; ++sample) {
          const double fraction = static_cast<double>(sample) / samples;
          appendDistinct(trajectory, {
            snapped_points[i - 1].first + fraction * dx,
            snapped_points[i - 1].second + fraction * dy,
            yaw});
        }
      }
      const auto & last_point = snapped_points.back();
      const double final_yaw = std::atan2(
        snapped_points.back().second - snapped_points[snapped_points.size() - 2].second,
        snapped_points.back().first - snapped_points[snapped_points.size() - 2].first) + reverse_yaw_offset;
      appendDistinct(trajectory, {last_point.first, last_point.second, final_yaw});
      if (trajectory.empty()) {
        continue;
      }
      trajectory.front().yaw = motion_table.getAngleFromBin(source_heading);
      trajectory.back().yaw = motion_table.getAngleFromBin(target_heading);
      const auto metrics = scoreTrajectory(trajectory);
      if (!metrics) {
        continue;
      }
      const auto target_state = stateIndex(to_x, to_y, target_heading, size_x, heading_count);
      const auto cell_index = static_cast<std::size_t>(from_y) * size_x + from_x;
      macros_by_cell[cell_index].push_back({
        target_state, source_heading, target_heading, metrics->cost,
        std::make_shared<const std::vector<PoseSample>>(std::move(trajectory))});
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
      unsigned int x, y, heading;
      decodeState(state, size_x, heading_count, x, y, heading);
      const auto pose = stateWorldPosition(state);
      const double euclidean = std::hypot(goal_world_x - pose.x, goal_world_y - pose.y);
      unsigned int map_x, map_y;
      const double obstacle_distance = worldToLattice(pose.x, pose.y, map_x, map_y) &&
        costmap_->worldToMap(pose.x, pose.y, map_x, map_y) ?
        obstacle_distance_field[static_cast<std::size_t>(map_y) * costmap_size_x + map_x] :
        std::numeric_limits<double>::infinity();
      return std::max(euclidean, std::isfinite(obstacle_distance) ? obstacle_distance : 0.0);
    };
  const auto tieBreak = [&](std::uint64_t state) {
      const auto pose = stateWorldPosition(state);
      const double goal_distance = std::hypot(goal_world_x - pose.x, goal_world_y - pose.y);
      const double desired_heading = goal_distance < lattice_resolution ? goal_lattice_yaw :
        std::atan2(goal_world_y - pose.y, goal_world_x - pose.x);
      return std::abs(wrapAngle(pose.yaw - desired_heading));
    };
  std::size_t macro_expansions = 0;
  using Action = SearchAction;
  using Transition = SearchTransition<std::uint64_t, Action>;
  std::vector<Transition> transition_buffer;
  transition_buffer.reserve(heading_count * 8U * (allow_reverse_expansion_ ? 2U : 1U) + 4U);
  std::unordered_map<std::uint64_t, std::size_t> transition_by_target;
  transition_by_target.reserve(heading_count * 8U * (allow_reverse_expansion_ ? 2U : 1U) + 4U);
  std::vector<PoseSample> action_trajectory;
  std::vector<PoseSample> motion_trajectory;
  const double primitive_grid_resolution = motion_table.lattice_metadata.grid_resolution;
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
      const auto primitive_anchor = trajectory.front();
      for (const auto & pose : primitive.poses) {
        appendDistinct(trajectory, {
          primitive_anchor.x + pose._x / primitive_grid_resolution * lattice_resolution,
          primitive_anchor.y + pose._y / primitive_grid_resolution * lattice_resolution,
          backwards ? wrapAngle(pose._theta + kPi) : pose._theta});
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
      unsigned int target_heading = motion_table.getClosestAngularBin(primitive.end_angle);
      if (backwards) {
        target_heading = (target_heading + heading_count - heading_count / 2) % heading_count;
      }
      double snapped_x, snapped_y;
      latticeToWorld(target_x, target_y, snapped_x, snapped_y);
      appendDistinct(trajectory, {
        snapped_x, snapped_y, motion_table.getAngleFromBin(target_heading)});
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
        const unsigned int target_heading = motion_table.getClosestAngularBin(primitive.end_angle);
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
        clearance_map.obstacle_distance[static_cast<std::size_t>(map_y) * costmap_size_x + map_x] -
        obstacle_cell_radius : 0.0;
      free_rotation_cells[cell] = obstacle_clearance >= footprint_radius &&
        map_edge_clearance >= footprint_radius ? 1U : 0U;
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
      if (source_heading == target_heading) {
        return true;
      }
      if (can_rotate_freely) {
        const auto anchor = stateWorldPosition(state);
        appendDistinct(trajectory, {
          anchor.x, anchor.y, motion_table.getAngleFromBin(target_heading)});
        return true;
      }
      return appendRotationPath(state, source_heading, target_heading, trajectory);
    };
  const unsigned int normalized_start_heading = canonicalHeading(start_x, start_y, start_heading);
  if (normalized_start_heading != start_heading) {
    if (!appendHeadingChange(
        start_state, start_heading, normalized_start_heading, true, initial_connector) ||
      !scoreTrajectory(initial_connector))
    {
      throw nav2_core::PlannerException("Start state cannot safely normalize its heading");
    }
    start_state = stateIndex(start_x, start_y, normalized_start_heading, size_x, heading_count);
  }
  const unsigned int normalized_goal_heading = canonicalHeading(goal_x, goal_y, goal_heading);
  goal_state = stateIndex(goal_x, goal_y, normalized_goal_heading, size_x, heading_count);
  std::vector<PoseSample> goal_rotation;
  if (normalized_goal_heading != goal_heading &&
    !appendHeadingChange(
      goal_state, normalized_goal_heading, goal_heading,
      rotation_model_connected && free_rotation_cells[
        static_cast<std::size_t>(goal_y) * size_x + goal_x] != 0U, goal_rotation))
  {
    throw nav2_core::PlannerException("Goal state cannot safely reach its requested heading");
  }
  const auto isGoal = [&](std::uint64_t state) {return state == goal_state;};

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
          for (std::size_t index = 0; index < primitives.size(); ++index) {
            if (primitives[index].poses.empty()) {
              continue;
            }
            const auto & end_pose = primitives[index].poses.back();
            if (can_rotate_freely &&
              std::lround(end_pose._x / primitive_grid_resolution) == 0 &&
              std::lround(end_pose._y / primitive_grid_resolution) == 0)
            {
              continue;
            }
            const long target_cell_x = x + std::lround(end_pose._x / primitive_grid_resolution);
            const long target_cell_y = y + std::lround(end_pose._y / primitive_grid_resolution);
            if (target_cell_x < 0 || target_cell_y < 0 ||
              target_cell_x >= static_cast<long>(size_x) ||
              target_cell_y >= static_cast<long>(size_y))
            {
              continue;
            }
            const auto candidate_x = static_cast<unsigned int>(target_cell_x);
            const auto candidate_y = static_cast<unsigned int>(target_cell_y);
            unsigned int candidate_heading = motion_table.getClosestAngularBin(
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
                continue;
              }
            }
            action_trajectory.clear();
            appendDistinct(action_trajectory, stateWorldPosition(state));
            if (!appendHeadingChange(
                state, current_heading, source_heading, can_rotate_freely, action_trajectory)) {
              continue;
            }
            std::uint64_t actual_target_state;
            if (!buildPrimitiveTrajectory(
                state, source_heading, primitive_heading, index, backwards,
                motion_trajectory, actual_target_state))
            {
              continue;
            }
            for (const auto & pose : motion_trajectory) {
              appendDistinct(action_trajectory, pose);
            }
            unsigned int target_x, target_y, target_heading;
            decodeState(actual_target_state, size_x, heading_count, target_x, target_y, target_heading);
            const unsigned int normalized_target_heading =
              canonicalHeading(target_x, target_y, target_heading);
            if (normalized_target_heading != target_heading &&
              !appendHeadingChange(
                actual_target_state, target_heading, normalized_target_heading,
                rotation_model_connected &&
                free_rotation_cells[static_cast<std::size_t>(target_y) * size_x + target_x] != 0U,
                action_trajectory))
            {
              continue;
            }
            const auto metrics = scoreTrajectory(action_trajectory);
            if (!metrics) {
              continue;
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
          }
        };
      if (can_rotate_freely) {
        for (unsigned int source_heading = 0; source_heading < heading_count; ++source_heading) {
          add_primitives(source_heading, source_heading, false);
          if (allow_reverse_expansion_) {
            const unsigned int reverse_heading =
              (source_heading + heading_count - heading_count / 2) % heading_count;
            add_primitives(source_heading, reverse_heading, true);
          }
        }
      } else {
        add_primitives(current_heading, current_heading, false);
        if (allow_reverse_expansion_) {
          const unsigned int reverse_heading =
            (current_heading + heading_count - heading_count / 2) % heading_count;
          add_primitives(current_heading, reverse_heading, true);
        }
      }

      const auto & macro_transitions = macros_by_cell[cell];
      for (std::size_t index = 0; index < macro_transitions.size(); ++index) {
        const auto & transition = macro_transitions[index];
        if (!can_rotate_freely && transition.source_heading != current_heading) {
          continue;
        }
        unsigned int macro_target_x, macro_target_y, macro_target_heading;
        decodeState(
          transition.target, size_x, heading_count,
          macro_target_x, macro_target_y, macro_target_heading);
        const unsigned int macro_canonical_heading =
          canonicalHeading(macro_target_x, macro_target_y, macro_target_heading);
        const auto macro_target_state = stateIndex(
          macro_target_x, macro_target_y, macro_canonical_heading, size_x, heading_count);
        const auto existing_transition = transition_by_target.find(macro_target_state);
        if (existing_transition != transition_by_target.end()) {
          const double endpoint_distance = std::hypot(
            static_cast<double>(macro_target_x) - x,
            static_cast<double>(macro_target_y) - y) * lattice_resolution;
          if (transition_buffer[existing_transition->second].cost <= endpoint_distance + 1e-9) {
            continue;
          }
        }
        action_trajectory.clear();
        appendDistinct(action_trajectory, stateWorldPosition(state));
        if (!appendHeadingChange(
            state, current_heading, transition.source_heading, can_rotate_freely,
            action_trajectory)) {
          continue;
        }
        for (const auto & pose : *transition.trajectory) {
          appendDistinct(action_trajectory, pose);
        }
        const unsigned int normalized_target_heading = macro_canonical_heading;
        if (normalized_target_heading != macro_target_heading &&
            !appendHeadingChange(
            transition.target, macro_target_heading, normalized_target_heading,
            rotation_model_connected &&
            free_rotation_cells[
              static_cast<std::size_t>(macro_target_y) * size_x + macro_target_x] != 0U,
            action_trajectory))
        {
          continue;
        }
        const auto metrics = scoreTrajectory(action_trajectory);
        if (!metrics) {
          continue;
        }
        const auto target_state = macro_target_state;
        const auto candidate = Transition{
          target_state, metrics->cost,
          Action{state, index, transition.source_heading, 0U, false,
            SearchActionKind::TopologicalMacro}};
        const auto existing = transition_by_target.find(target_state);
        if (existing == transition_by_target.end()) {
          transition_by_target.emplace(target_state, transition_buffer.size());
          transition_buffer.push_back(candidate);
        } else if (metrics->cost < transition_buffer[existing->second].cost) {
          transition_buffer[existing->second] = candidate;
        }
        ++macro_expansions;
      }
      return transition_buffer;
    };

  std::size_t expanded_states = 0;
  const std::size_t state_count = static_cast<std::size_t>(size_x) * size_y * heading_count;
  std::optional<SearchResult<std::uint64_t, Action>> search;
  if (state_count <= 4U * 1024U * 1024U) {
    search = aStarSearchDense<std::uint64_t, Action>(
      start_state, isGoal, successors, heuristic, tieBreak,
      static_cast<std::size_t>(iteration_limit), deadline, state_count,
      [](std::uint64_t state) {return static_cast<std::size_t>(state);}, &expanded_states);
  } else {
    search = aStarSearch<std::uint64_t, Action, std::hash<std::uint64_t>>(
      start_state, isGoal, successors, heuristic, tieBreak,
      static_cast<std::size_t>(iteration_limit), deadline, &expanded_states);
  }
  std::vector<PoseSample> final_trajectory;
  std::vector<PoseSample> reconstructed_action;
  std::vector<PoseSample> reconstructed_primitive;
  std::size_t selected_macro_actions = 0;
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
  for (const auto & action : search->actions) {
      reconstructed_action.clear();
      appendDistinct(reconstructed_action, stateWorldPosition(action.source_state));
      const unsigned int source_canonical =
        static_cast<unsigned int>(action.source_state % heading_count);
      unsigned int source_x, source_y, ignored_heading;
      decodeState(action.source_state, size_x, heading_count, source_x, source_y, ignored_heading);
      if (!appendHeadingChange(
          action.source_state, source_canonical, action.source_heading,
          rotation_model_connected && free_rotation_cells[
            static_cast<std::size_t>(source_y) * size_x + source_x] != 0U,
          reconstructed_action))
      {
        throw nav2_core::PlannerException("Failed to reconstruct a safe source heading transition");
      }
      std::uint64_t actual_target_state;
      if (action.kind == SearchActionKind::MotionPrimitive) {
        if (!buildPrimitiveTrajectory(
            action.source_state, action.source_heading, action.primitive_heading,
            action.transition_index, action.backwards, reconstructed_primitive,
            actual_target_state))
        {
          throw nav2_core::PlannerException(
                  "Failed to reconstruct a selected State Lattice primitive");
        }
        for (const auto & pose : reconstructed_primitive) {
          appendDistinct(reconstructed_action, pose);
        }
      } else {
        ++selected_macro_actions;
        const std::size_t cell = static_cast<std::size_t>(source_y) * size_x + source_x;
        const auto & macros = macros_by_cell[cell];
        if (action.transition_index >= macros.size() ||
          macros[action.transition_index].source_heading != action.source_heading)
        {
          throw nav2_core::PlannerException(
                  "Failed to reconstruct a selected topological macro edge");
        }
        const auto & macro = macros[action.transition_index];
        actual_target_state = macro.target;
        for (const auto & pose : *macro.trajectory) {
          appendDistinct(reconstructed_action, pose);
        }
      }
      unsigned int target_x, target_y, target_heading;
      decodeState(actual_target_state, size_x, heading_count, target_x, target_y, target_heading);
      const unsigned int normalized_target_heading =
        canonicalHeading(target_x, target_y, target_heading);
      if (normalized_target_heading != target_heading &&
        !appendHeadingChange(
          actual_target_state, target_heading, normalized_target_heading,
          rotation_model_connected && free_rotation_cells[
            static_cast<std::size_t>(target_y) * size_x + target_x] != 0U,
          reconstructed_action))
      {
        throw nav2_core::PlannerException("Failed to reconstruct a safe target heading transition");
      }
      for (const auto & pose : reconstructed_action) {
        appendDistinct(final_trajectory, pose);
      }
    }
  for (const auto & pose : goal_rotation) {
    appendDistinct(final_trajectory, pose);
  }
  for (const auto & pose : goal_connector) {
    appendDistinct(final_trajectory, pose);
  }
  const auto final_metrics = scoreTrajectory(final_trajectory, true);
  if (!final_metrics) {
    throw nav2_core::PlannerException("Reconstructed unified path failed final collision validation");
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
      "Unified State Lattice A*: regions '%s' -> '%s', cost %.3f m, length %.3f m, "
      "minimum clearance %.3f m, risk integral %.3f m, macros %zu, expanded %zu states in %.3f s",
      start_region.c_str(), goal_region.c_str(), final_metrics->cost,
      final_metrics->length, final_metrics->minimum_clearance,
      final_metrics->risk_integral, selected_macro_actions, search->expanded_states,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - planning_started).count());
  }
  return result;
}

}  // namespace chair_topological_planner

PLUGINLIB_EXPORT_CLASS(
  chair_topological_planner::ModeAwareTopologicalPlanner, nav2_core::GlobalPlanner)
