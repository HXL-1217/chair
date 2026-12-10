#include "chair_topological_planner/costmap_geometry.hpp"
#include "chair_topological_planner/route_graph.hpp"
#include "chair_topological_planner/unified_search.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace chair_topological_planner
{

TEST(UnifiedSearch, ClearancePenaltyMatchesClampedSquaredDeficit)
{
  EXPECT_DOUBLE_EQ(clearancePenalty(0.30, 0.30), 0.0);
  EXPECT_NEAR(clearancePenalty(0.15, 0.30), 0.25, 1e-12);
  EXPECT_DOUBLE_EQ(clearancePenalty(-0.20, 0.30), 1.0);
  EXPECT_DOUBLE_EQ(clearancePenalty(0.50, 0.30), 0.0);
}

TEST(UnifiedSearch, UnknownAndOccupiedCostsAreHardConstraints)
{
  EXPECT_TRUE(hardBlockedCost(254, 254, 255));
  EXPECT_TRUE(hardBlockedCost(255, 254, 255));
  EXPECT_FALSE(hardBlockedCost(252, 254, 255));
}

TEST(UnifiedSearch, OrdinaryAndMacroSegmentsUseTheSameIntegral)
{
  const double ordinary = integratedSegmentCost(2.0, 0.20, 0.40, 0.0, 0.0, 0.30, 1.0, 1.0);
  const double macro = integratedSegmentCost(2.0, 0.20, 0.40, 0.0, 0.0, 0.30, 1.0, 1.0);
  EXPECT_DOUBLE_EQ(ordinary, macro);
  EXPECT_NEAR(ordinary, 2.111111111111111, 1e-12);
}

TEST(UnifiedSearch, AStarMatchesDijkstraAcrossTwoMacrosAndAnUnmarkedRoute)
{
  struct Edge
  {
    unsigned int target;
    double length;
    double clearance;
    double risk;
    char action;
  };
  const std::vector<std::vector<Edge>> graph{
    {{1, 1.0, 0.40, 0.0, 'a'}, {8, 9.0, 0.40, 0.0, 'w'}},
    {{2, 1.0, 0.10, 0.25, '1'}},
    {{3, 0.5, 0.40, 0.0, 'p'}},
    {{4, 1.0, 0.10, 0.50, '2'}},
    {{5, 1.0, 0.40, 0.0, 'b'}},
    {{8, 1.0, 0.40, 0.0, 'c'}},
    {}, {}, {}};
  const auto edgeCost = [](const Edge & edge) {
      return integratedSegmentCost(
        edge.length, edge.clearance, edge.clearance, edge.risk, edge.risk,
        0.30, 1.0, 1.0);
    };
  const auto successors = [&](unsigned int state) {
      std::vector<SearchTransition<unsigned int, char>> result;
      for (const auto & edge : graph.at(state)) {
        result.push_back({edge.target, edgeCost(edge), edge.action});
      }
      return result;
    };
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  const auto result = aStarSearch<unsigned int, char, std::hash<unsigned int>>(
    0U, [](unsigned int state) {return state == 8U;}, successors,
    [](unsigned int state) {return std::abs(8.0 - state) * 0.01;},
    [](unsigned int state) {return static_cast<double>(8U - state);},
    1000U, deadline);
  ASSERT_TRUE(result.has_value());
  const auto dense_result = aStarSearchDense<unsigned int, char>(
    0U, [](unsigned int state) {return state == 8U;}, successors,
    [](unsigned int state) {return std::abs(8.0 - state) * 0.01;},
    [](unsigned int state) {return static_cast<double>(8U - state);},
    1000U, deadline, graph.size(),
    [](unsigned int state) {return static_cast<std::size_t>(state);});
  ASSERT_TRUE(dense_result.has_value());

  std::vector<double> distances(graph.size(), std::numeric_limits<double>::infinity());
  using QueueEntry = std::pair<double, unsigned int>;
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> queue;
  distances[0] = 0.0;
  queue.emplace(0.0, 0U);
  while (!queue.empty()) {
    const auto [cost, state] = queue.top();
    queue.pop();
    if (cost != distances[state]) {
      continue;
    }
    for (const auto & edge : graph[state]) {
      const double next_cost = cost + edgeCost(edge);
      if (next_cost < distances[edge.target]) {
        distances[edge.target] = next_cost;
        queue.emplace(next_cost, edge.target);
      }
    }
  }

  EXPECT_NEAR(result->cost, distances[8], 1e-12);
  EXPECT_EQ(result->actions, (std::vector<char>{'a', '1', 'p', '2', 'b', 'c'}));
  EXPECT_NEAR(dense_result->cost, distances[8], 1e-12);
  EXPECT_EQ(dense_result->actions, result->actions);
}

TEST(UnifiedSearch, RegionsAssociateNodesAndAllowTwoDirectedMacroEdges)
{
  const auto graph = RouteGraph::load(THREE_REGION_GRAPH_FILE);
  ASSERT_EQ(graph.regions().size(), 3U);
  ASSERT_EQ(graph.nodes().size(), 4U);
  ASSERT_EQ(graph.edges().size(), 2U);
  EXPECT_EQ(graph.regionAt(1.8, 1.0), "west_room");
  EXPECT_EQ(graph.regionAt(3.2, 1.0), "center_room");
  EXPECT_EQ(graph.regionAt(6.2, 1.0), "east_room");
  EXPECT_EQ(graph.node(graph.nodeIndex("west_exit")).region, "west_room");
  EXPECT_EQ(graph.edge(0).to, "center_entry");
  EXPECT_EQ(graph.edge(1).from, "center_exit");
  EXPECT_DOUBLE_EQ(graph.edge(0).risk, 0.25);
  EXPECT_DOUBLE_EQ(graph.edge(1).risk, 0.50);
}

TEST(CostmapGeometry, UsesCostmapWidthForClearanceAndExactFootprintChecks)
{
  constexpr unsigned int costmap_width = 600;
  constexpr unsigned int costmap_height = 400;
  constexpr unsigned int map_x = 500;
  constexpr unsigned int map_y = 300;
  ClearanceMap clearance_map{
    costmap_width, costmap_height, 0.02,
    std::vector<float>(static_cast<std::size_t>(costmap_width) * costmap_height, 10.0F)};

  const auto correct_index = gridIndex(map_x, map_y, clearance_map.width);
  const auto wrong_lattice_stride_index =
    static_cast<std::size_t>(map_y) * 240U + map_x;
  ASSERT_NE(correct_index, wrong_lattice_stride_index);
  clearance_map.obstacle_distance[correct_index] = 0.05F;
  EXPECT_TRUE(needsExactFootprintCheck(clearance_map, map_x, map_y, 0.20, 0.02));
  EXPECT_FLOAT_EQ(clearance_map.obstacle_distance[wrong_lattice_stride_index], 10.0F);

  BlockedIntegral blocked_integral{
    costmap_width, costmap_height,
    std::vector<std::uint32_t>(
      static_cast<std::size_t>(costmap_width + 1U) * costmap_height, 0U)};
  const unsigned int obstacle_x = map_x + 1U;
  const auto stride = static_cast<std::size_t>(costmap_width) + 1U;
  for (unsigned int y = 0; y < costmap_height; ++y) {
    for (unsigned int x = 0; x < costmap_width; ++x) {
      const auto row_offset = static_cast<std::size_t>(y) * stride;
      blocked_integral.sums[row_offset + x + 1U] =
        blocked_integral.sums[row_offset + x] + (x == obstacle_x && y == map_y ? 1U : 0U);
    }
  }
  const std::vector<FootprintRow> footprint_rows{{0, 1, 1}};
  EXPECT_TRUE(footprintCollides(blocked_integral, footprint_rows, map_x, map_y));
}

TEST(CostmapGeometry, BoundaryClearanceUsesTheCorrectRowStride)
{
  constexpr unsigned int width = 600;
  constexpr unsigned int height = 400;
  constexpr unsigned int map_x = 500;
  constexpr unsigned int map_y = 300;
  ClearanceMap clearance_map{
    width, height, 0.02,
    std::vector<float>(static_cast<std::size_t>(width) * height, 1.0F)};
  clearance_map.obstacle_distance[gridIndex(map_x, map_y, width)] = 0.42F;
  clearance_map.obstacle_distance[gridIndex(map_x + 1U, map_y, width)] = 0.30F;

  EXPECT_NEAR(
    minimumBoundaryClearance(
      clearance_map, {{0, 0}, {1, 0}}, map_x, map_y, 0.02),
    0.28, 1e-6);
}

TEST(UnifiedSearch, ReverseExpansionRequiresGlobalAndModePermission)
{
  EXPECT_FALSE(reverseExpansionAllowed(false, false));
  EXPECT_FALSE(reverseExpansionAllowed(false, true));
  EXPECT_FALSE(reverseExpansionAllowed(true, false));
  EXPECT_TRUE(reverseExpansionAllowed(true, true));
}

TEST(UnifiedSearch, AdmissibleObstacleHeuristicIsAValidLowerBound)
{
  const double reference_distance = 4.0;
  const double euclidean_distance = 2.0;
  const double strict_distance = obstacleDistanceLowerBound(reference_distance, 0.02, true);
  const double loose_distance = obstacleDistanceLowerBound(reference_distance, 0.02, false);

  EXPECT_LE(strict_distance, reference_distance);
  EXPECT_GT(strict_distance, euclidean_distance);
  EXPECT_DOUBLE_EQ(loose_distance, reference_distance);
  EXPECT_LT(strict_distance, loose_distance);
  EXPECT_DOUBLE_EQ(obstacleDistanceLowerBound(std::numeric_limits<double>::infinity(), 0.02, true), 0.0);
}

}  // namespace chair_topological_planner
