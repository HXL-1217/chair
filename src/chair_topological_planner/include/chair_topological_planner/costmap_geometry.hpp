#ifndef CHAIR_TOPOLOGICAL_PLANNER__COSTMAP_GEOMETRY_HPP_
#define CHAIR_TOPOLOGICAL_PLANNER__COSTMAP_GEOMETRY_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace chair_topological_planner
{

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

inline std::size_t gridIndex(unsigned int x, unsigned int y, unsigned int width)
{
  return static_cast<std::size_t>(y) * width + x;
}

inline double obstacleDistanceAt(
  const ClearanceMap & clearance_map, unsigned int map_x, unsigned int map_y)
{
  if (map_x >= clearance_map.width || map_y >= clearance_map.height) {
    return 0.0;
  }
  return clearance_map.obstacle_distance[gridIndex(map_x, map_y, clearance_map.width)];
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
      static_cast<double>(obstacleDistanceAt(
        clearance_map, static_cast<unsigned int>(boundary_x),
        static_cast<unsigned int>(boundary_y))) - obstacle_cell_radius);
  }
  return std::max(0.0, clearance);
}

}  // namespace chair_topological_planner

#endif  // CHAIR_TOPOLOGICAL_PLANNER__COSTMAP_GEOMETRY_HPP_
