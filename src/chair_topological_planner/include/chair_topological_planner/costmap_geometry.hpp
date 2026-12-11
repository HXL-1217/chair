#ifndef CHAIR_TOPOLOGICAL_PLANNER__COSTMAP_GEOMETRY_HPP_
#define CHAIR_TOPOLOGICAL_PLANNER__COSTMAP_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/footprint.hpp"

#include "chair_topological_planner/unified_search.hpp"

namespace chair_topological_planner
{

constexpr unsigned int kGeometryFootprintHeadingBins = 64U;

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

struct RiskMap
{
  unsigned int width{0};
  unsigned int height{0};
  std::vector<float> values;
};

inline double footprintBoundaryStep(double resolution)
{
  return std::max(0.12, resolution);
}

inline double footprintInscribedRadius(const std::vector<geometry_msgs::msg::Point> & footprint)
{
  double radius = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < footprint.size(); ++index) {
    const auto & first = footprint[index];
    const auto & second = footprint[(index + 1) % footprint.size()];
    const double dx = second.x - first.x;
    const double dy = second.y - first.y;
    const double squared_length = dx * dx + dy * dy;
    const double projection = squared_length > 0.0 ?
      std::clamp(-(first.x * dx + first.y * dy) / squared_length, 0.0, 1.0) : 0.0;
    radius = std::min(radius, std::hypot(first.x + projection * dx, first.y + projection * dy));
  }
  return footprint.empty() ? 0.0 : radius;
}

inline double clearanceUpperBoundAtCell(
  double center_obstacle_distance, double inscribed_radius, double boundary_step,
  double costmap_resolution, double obstacle_cell_radius)
{
  const double margin = std::max(
    0.0, 0.5 * (boundary_step + std::sqrt(2.0) * costmap_resolution) - obstacle_cell_radius);
  return std::max(0.0, center_obstacle_distance - inscribed_radius + margin);
}

inline double cellLowerBoundCostDensity(
  double effective_clearance_upper, double semantic_risk, double preferred_clearance,
  double clearance_weight, double risk_weight)
{
  const double clearance = std::max(0.0, effective_clearance_upper);
  return 1.0 + clearance_weight * clearancePenalty(clearance, preferred_clearance) +
         risk_weight * fusedRisk(controllabilityRisk(clearance, preferred_clearance), semantic_risk);
}

inline std::size_t gridIndex(unsigned int x, unsigned int y, unsigned int width)
{
  return static_cast<std::size_t>(y) * width + x;
}

inline bool hasGridCell(unsigned int x, unsigned int y, unsigned int width, unsigned int height)
{
  return x < width && y < height;
}

inline double obstacleDistanceAt(
  const ClearanceMap & clearance_map, unsigned int map_x, unsigned int map_y)
{
  if (!hasGridCell(map_x, map_y, clearance_map.width, clearance_map.height)) {
    return 0.0;
  }
  const auto index = gridIndex(map_x, map_y, clearance_map.width);
  if (index >= clearance_map.obstacle_distance.size()) {
    return 0.0;
  }
  return clearance_map.obstacle_distance[index];
}

inline bool needsExactFootprintCheck(
  const ClearanceMap & clearance_map, unsigned int map_x, unsigned int map_y,
  double footprint_radius, double obstacle_cell_radius)
{
  return obstacleDistanceAt(clearance_map, map_x, map_y) <=
    footprint_radius + obstacle_cell_radius;
}

inline std::uint32_t blockedCellsInRow(
  const BlockedIntegral & blocked_integral, int map_y, int min_x, int max_x)
{
  if (map_y < 0 || map_y >= static_cast<int>(blocked_integral.height) ||
    min_x < 0 || max_x < min_x || max_x >= static_cast<int>(blocked_integral.width))
  {
    return 1U;
  }
  const std::size_t stride = static_cast<std::size_t>(blocked_integral.width) + 1U;
  const std::size_t row_offset = static_cast<std::size_t>(map_y) * stride;
  const std::size_t x0 = static_cast<std::size_t>(min_x);
  const std::size_t x1 = static_cast<std::size_t>(max_x) + 1U;
  if (row_offset + x1 >= blocked_integral.sums.size()) {
    return 1U;
  }
  return blocked_integral.sums[row_offset + x1] - blocked_integral.sums[row_offset + x0];
}

inline bool footprintCollides(
  const BlockedIntegral & blocked_integral,
  const std::vector<FootprintRow> & footprint_rows,
  unsigned int map_x, unsigned int map_y)
{
  for (const auto & row : footprint_rows) {
    const int obstacle_y = static_cast<int>(map_y) + row.y;
    const int min_x = static_cast<int>(map_x) + row.min_x;
    const int max_x = static_cast<int>(map_x) + row.max_x;
    if (blockedCellsInRow(blocked_integral, obstacle_y, min_x, max_x) != 0U) {
      return true;
    }
  }
  return false;
}

inline double minimumBoundaryClearance(
  const ClearanceMap & clearance_map,
  const std::vector<std::pair<int, int>> & boundary_offsets,
  unsigned int map_x, unsigned int map_y, double obstacle_cell_radius)
{
  double clearance = std::numeric_limits<double>::infinity();
  for (const auto & offset : boundary_offsets) {
    const int boundary_x = static_cast<int>(map_x) + offset.first;
    const int boundary_y = static_cast<int>(map_y) + offset.second;
    if (boundary_x < 0 || boundary_y < 0 ||
      boundary_x >= static_cast<int>(clearance_map.width) ||
      boundary_y >= static_cast<int>(clearance_map.height))
    {
      return 0.0;
    }
    clearance = std::min(
      clearance,
      obstacleDistanceAt(
        clearance_map, static_cast<unsigned int>(boundary_x),
        static_cast<unsigned int>(boundary_y)) - obstacle_cell_radius);
  }
  return std::max(0.0, clearance);
}

inline void distanceTransform1D(
  const std::vector<double> & input, std::vector<double> & output)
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

inline ClearanceMap buildClearanceMap(const nav2_costmap_2d::Costmap2D & costmap)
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
        distances[gridIndex(x, y, result.width)] = 0.0;
      }
    }
  }

  std::vector<double> input;
  std::vector<double> output;
  for (unsigned int y = 0; y < result.height; ++y) {
    input.assign(result.width, std::numeric_limits<double>::infinity());
    for (unsigned int x = 0; x < result.width; ++x) {
      input[x] = distances[gridIndex(x, y, result.width)];
    }
    distanceTransform1D(input, output);
    for (unsigned int x = 0; x < result.width; ++x) {
      distances[gridIndex(x, y, result.width)] = output[x];
    }
  }
  for (unsigned int x = 0; x < result.width; ++x) {
    input.assign(result.height, std::numeric_limits<double>::infinity());
    for (unsigned int y = 0; y < result.height; ++y) {
      input[y] = distances[gridIndex(x, y, result.width)];
    }
    distanceTransform1D(input, output);
    for (unsigned int y = 0; y < result.height; ++y) {
      distances[gridIndex(x, y, result.width)] = output[y];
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

inline BlockedIntegral buildBlockedIntegral(const nav2_costmap_2d::Costmap2D & costmap)
{
  BlockedIntegral result;
  result.width = costmap.getSizeInCellsX();
  result.height = costmap.getSizeInCellsY();
  const std::size_t stride = static_cast<std::size_t>(result.width) + 1U;
  result.sums.assign(stride * result.height, 0U);
  for (unsigned int y = 0; y < result.height; ++y) {
    std::uint32_t row_sum = 0;
    for (unsigned int x = 0; x < result.width; ++x) {
      row_sum += hardBlockedCost(
        costmap.getCost(x, y), nav2_costmap_2d::LETHAL_OBSTACLE,
        nav2_costmap_2d::NO_INFORMATION) ? 1U : 0U;
      result.sums[static_cast<std::size_t>(y) * stride + x + 1U] = row_sum;
    }
  }
  return result;
}

inline std::vector<std::vector<FootprintRow>> buildFootprintMasks(
  const std::vector<geometry_msgs::msg::Point> & footprint, double resolution)
{
  std::vector<std::vector<FootprintRow>> masks(kGeometryFootprintHeadingBins);
  double radius = 0.0;
  for (const auto & point : footprint) {
    radius = std::max(radius, std::hypot(point.x, point.y));
  }
  const double pi = 3.14159265358979323846;
  const double angular_margin = radius * std::sin(pi / kGeometryFootprintHeadingBins);

  for (unsigned int heading = 0; heading < kGeometryFootprintHeadingBins; ++heading) {
    const double yaw = 2.0 * pi * heading / kGeometryFootprintHeadingBins;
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

inline std::vector<std::vector<std::pair<int, int>>> buildFootprintClearanceOffsets(
  const std::vector<geometry_msgs::msg::Point> & footprint, double resolution)
{
  std::vector<std::vector<std::pair<int, int>>> offsets(
    kGeometryFootprintHeadingBins);
  std::vector<std::pair<double, double>> boundary;
  const double boundary_step = footprintBoundaryStep(resolution);
  for (std::size_t index = 0; index < footprint.size(); ++index) {
    const auto & first = footprint[index];
    const auto & second = footprint[(index + 1) % footprint.size()];
    const double dx = second.x - first.x;
    const double dy = second.y - first.y;
    const int samples = std::max(1, static_cast<int>(std::ceil(
      std::hypot(dx, dy) / boundary_step)));
    for (int sample = 0; sample < samples; ++sample) {
      const double fraction = static_cast<double>(sample) / samples;
      boundary.emplace_back(first.x + fraction * dx, first.y + fraction * dy);
    }
  }

  for (unsigned int heading = 0; heading < kGeometryFootprintHeadingBins; ++heading) {
    const double yaw = 2.0 * 3.14159265358979323846 * heading /
      kGeometryFootprintHeadingBins;
    const double cosine = std::cos(yaw);
    const double sine = std::sin(yaw);
    auto & heading_offsets = offsets[heading];
    heading_offsets.reserve(boundary.size());
    for (const auto & point : boundary) {
      const double x = point.first * cosine - point.second * sine;
      const double y = point.first * sine + point.second * cosine;
      heading_offsets.emplace_back(
        static_cast<int>(std::floor(x / resolution + 0.5)),
        static_cast<int>(std::floor(y / resolution + 0.5)));
    }
  }
  return offsets;
}

inline std::optional<PoseEvaluation> evaluateCostmapPose(
  const nav2_costmap_2d::Costmap2D & costmap,
  const ClearanceMap & clearance_map,
  const BlockedIntegral & blocked_integral,
  const RiskMap & risk_map,
  const std::vector<std::vector<FootprintRow>> & footprint_masks,
  const std::vector<std::vector<std::pair<int, int>>> & footprint_clearance_offsets,
  double footprint_radius, double obstacle_cell_radius,
  double world_x, double world_y, double yaw)
{
  unsigned int map_x, map_y;
  if (!costmap.worldToMap(world_x, world_y, map_x, map_y) ||
    !hasGridCell(map_x, map_y, clearance_map.width, clearance_map.height) ||
    !hasGridCell(map_x, map_y, risk_map.width, risk_map.height))
  {
    return std::nullopt;
  }
  if (costmap.getCost(map_x, map_y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
    return std::nullopt;
  }

  double normalized_yaw = std::fmod(yaw, 2.0 * 3.14159265358979323846);
  if (normalized_yaw < 0.0) {
    normalized_yaw += 2.0 * 3.14159265358979323846;
  }
  const auto heading = static_cast<unsigned int>(std::round(
    normalized_yaw * kGeometryFootprintHeadingBins /
    (2.0 * 3.14159265358979323846))) % kGeometryFootprintHeadingBins;
  if (heading >= footprint_masks.size() || heading >= footprint_clearance_offsets.size()) {
    return std::nullopt;
  }

  if (needsExactFootprintCheck(
      clearance_map, map_x, map_y, footprint_radius, obstacle_cell_radius) &&
    footprintCollides(blocked_integral, footprint_masks[heading], map_x, map_y))
  {
    return std::nullopt;
  }
  const auto risk_index = gridIndex(map_x, map_y, risk_map.width);
  if (risk_index >= risk_map.values.size()) {
    return std::nullopt;
  }
  const double clearance = minimumBoundaryClearance(
    clearance_map, footprint_clearance_offsets[heading], map_x, map_y, obstacle_cell_radius);
  return PoseEvaluation{
    1U, static_cast<float>(std::max(0.0, clearance)), risk_map.values[risk_index]};
}

}  // namespace chair_topological_planner

#endif  // CHAIR_TOPOLOGICAL_PLANNER__COSTMAP_GEOMETRY_HPP_
