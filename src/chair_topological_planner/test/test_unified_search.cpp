#include "chair_topological_planner/costmap_geometry.hpp"
#include "chair_topological_planner/route_graph.hpp"
#include "chair_topological_planner/unified_search.hpp"

#include <gtest/gtest.h>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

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

TEST(UnifiedSearch, ControllabilityRiskDecaysAndFusesWithSemanticRisk)
{
  constexpr double preferred = 0.25;
  EXPECT_DOUBLE_EQ(controllabilityRisk(0.0, preferred), 1.0);
  EXPECT_DOUBLE_EQ(controllabilityRisk(-0.1, preferred), 1.0);
  EXPECT_DOUBLE_EQ(controllabilityRisk(preferred, preferred), 0.0);
  EXPECT_DOUBLE_EQ(controllabilityRisk(2.0 * preferred, preferred), 0.0);
  for (int index = 1; index <= 20; ++index) {
    EXPECT_GT(controllabilityRisk(preferred * (index - 1) / 20, preferred),
      controllabilityRisk(preferred * index / 20, preferred));
  }
  EXPECT_DOUBLE_EQ(fusedRisk(1.0, 0.3), 1.0);
  EXPECT_DOUBLE_EQ(fusedRisk(0.3, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(fusedRisk(-0.1, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(fusedRisk(0.0, 1.1), 1.0);
  EXPECT_NEAR(fusedRisk(0.3, 0.4), 0.58, 1e-12);
  EXPECT_GT(fusedRisk(0.3, 0.4), 0.4);
}

TEST(UnifiedSearch, TurnAndReversePenaltiesPriceTheirOwnMotion)
{
  const auto cost = [](double distance, double heading_delta, bool backwards) {
      return integratedSegmentCost(distance, 0.4, 0.4, 0.0, 0.0, 0.25, 1.0, 1.5,
        heading_delta, 0.15, backwards, 0.3);
    };
  EXPECT_NEAR(cost(2.0, 0.0, false), 2.0, 1e-12);
  EXPECT_NEAR(cost(2.0, -1.0, false), 2.15, 1e-12);
  EXPECT_NEAR(cost(2.0, 2.0, false), 2.30, 1e-12);
  EXPECT_NEAR(cost(2.0, 2.0, true), 2.90, 1e-12);
  EXPECT_NEAR(cost(0.0, 2.0, true), 0.30, 1e-12);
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

TEST(CostmapGeometry, CrossResolutionCostmapChecksExactFootprintCollision)
{
  constexpr unsigned int width = 600;
  constexpr unsigned int height = 400;
  constexpr double resolution = 0.02;
  constexpr unsigned int center_x = 500;
  constexpr unsigned int center_y = 300;
  nav2_costmap_2d::Costmap2D costmap(
    width, height, resolution, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(center_x + 20U, center_y + 14U, nav2_costmap_2d::LETHAL_OBSTACLE);

  const auto point = [](double x, double y) {
      geometry_msgs::msg::Point result;
      result.x = x;
      result.y = y;
      return result;
    };
  const std::vector<geometry_msgs::msg::Point> footprint{
    point(0.41, 0.29), point(0.41, -0.29),
    point(-0.32, -0.29), point(-0.32, 0.29)};
  const auto clearance_map = buildClearanceMap(costmap);
  const auto blocked_integral = buildBlockedIntegral(costmap);
  const RiskMap risk_map{width, height, std::vector<float>(
      static_cast<std::size_t>(width) * height, 0.0F)};
  const auto footprint_masks = buildFootprintMasks(footprint, resolution);
  const auto footprint_offsets = buildFootprintClearanceOffsets(footprint, resolution);
  double world_x, world_y;
  costmap.mapToWorld(center_x, center_y, world_x, world_y);
  double footprint_radius = 0.0;
  for (const auto & point : footprint) {
    footprint_radius = std::max(footprint_radius, std::hypot(point.x, point.y));
  }
  const double obstacle_cell_radius = resolution * std::sqrt(2.0) +
    footprint_radius * std::sin(3.14159265358979323846 / kGeometryFootprintHeadingBins);

  const auto evaluation = evaluateCostmapPose(
    costmap, clearance_map, blocked_integral, risk_map, footprint_masks,
    footprint_offsets, footprint_radius, obstacle_cell_radius, world_x, world_y, 0.0);
  EXPECT_FALSE(evaluation.has_value());
  EXPECT_EQ(costmap.getCost(center_x, center_y), nav2_costmap_2d::FREE_SPACE);

  const auto wrong_lattice_stride_index =
    static_cast<std::size_t>(center_y) * 240U + center_x;
  ASSERT_LT(wrong_lattice_stride_index, clearance_map.obstacle_distance.size());
  EXPECT_GT(clearance_map.obstacle_distance[wrong_lattice_stride_index], 0.0F);
}

TEST(CostmapGeometry, CrossResolutionClearanceAndBoundsUseCostmapGeometry)
{
  constexpr unsigned int width = 600;
  constexpr unsigned int height = 400;
  constexpr double resolution = 0.02;
  nav2_costmap_2d::Costmap2D costmap(
    width, height, resolution, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  constexpr unsigned int obstacle_x = 520;
  constexpr unsigned int obstacle_y = 220;
  costmap.setCost(obstacle_x, obstacle_y, nav2_costmap_2d::LETHAL_OBSTACLE);

  const auto point = [](double x, double y) {
      geometry_msgs::msg::Point result;
      result.x = x;
      result.y = y;
      return result;
    };
  const std::vector<geometry_msgs::msg::Point> footprint{
    point(0.20, 0.20), point(0.20, -0.20),
    point(-0.20, -0.20), point(-0.20, 0.20)};
  const auto clearance_map = buildClearanceMap(costmap);
  const auto blocked_integral = buildBlockedIntegral(costmap);
  const RiskMap risk_map{width, height, std::vector<float>(
      static_cast<std::size_t>(width) * height, 0.0F)};
  const auto footprint_masks = buildFootprintMasks(footprint, resolution);
  const auto footprint_offsets = buildFootprintClearanceOffsets(footprint, resolution);
  constexpr unsigned int pose_x = 400;
  constexpr unsigned int pose_y = 200;
  double world_x, world_y;
  costmap.mapToWorld(pose_x, pose_y, world_x, world_y);
  const double footprint_radius = std::hypot(0.20, 0.20);
  const double obstacle_cell_radius = resolution * std::sqrt(2.0) +
    footprint_radius * std::sin(3.14159265358979323846 / kGeometryFootprintHeadingBins);

  const auto evaluation = evaluateCostmapPose(
    costmap, clearance_map, blocked_integral, risk_map, footprint_masks,
    footprint_offsets, footprint_radius, obstacle_cell_radius, world_x, world_y, 0.0);
  ASSERT_TRUE(evaluation.has_value());
  const auto expected_clearance = minimumBoundaryClearance(
    clearance_map, footprint_offsets[0], pose_x, pose_y, obstacle_cell_radius);
  EXPECT_NEAR(evaluation->clearance, expected_clearance, 1e-6);

  const auto out_of_bounds = evaluateCostmapPose(
    costmap, clearance_map, blocked_integral, risk_map, footprint_masks,
    footprint_offsets, footprint_radius, obstacle_cell_radius, -0.01, world_y, 0.0);
  EXPECT_FALSE(out_of_bounds.has_value());
}

TEST(UnifiedSearch, ReverseExpansionRequiresGlobalAndModePermission)
{
  EXPECT_FALSE(primitiveReverseEnabled(false, 0));
  EXPECT_FALSE(primitiveReverseEnabled(false, 1));
  EXPECT_FALSE(primitiveReverseEnabled(true, 0));
  EXPECT_TRUE(primitiveReverseEnabled(true, 1));
}

TEST(UnifiedSearch, ReverseRequiredMacroIsAvailableOnlyInPrecisionMode)
{
  const auto graph = RouteGraph::load(THREE_REGION_GRAPH_FILE);
  auto reverse_edge = graph.edge(0);
  reverse_edge.reverse_required = true;
  const std::vector<bool> allows_reverse{false, false, true};
  for (std::size_t mode = 0; mode < allows_reverse.size(); ++mode) {
    SCOPED_TRACE(mode);
    EXPECT_TRUE(edgeAllowedInMode(graph.edge(0), allows_reverse[mode]));
    EXPECT_EQ(edgeAllowedInMode(reverse_edge, allows_reverse[mode]), mode == 2U);
  }
}

TEST(UnifiedSearch, AdmissibleObstacleHeuristicIsAValidLowerBound)
{
  const double euclidean_distance = std::hypot(4.0, 2.0);
  const double diagonal_grid_distance = 2.0 * std::sqrt(2.0) + 2.0;
  const double strict_free_space = obstacleAwareHeuristic(
    euclidean_distance, diagonal_grid_distance, 0.02, true);
  const double loose_free_space = obstacleAwareHeuristic(
    euclidean_distance, diagonal_grid_distance, 0.02, false);
  EXPECT_DOUBLE_EQ(strict_free_space, euclidean_distance);
  EXPECT_GT(loose_free_space, euclidean_distance);

  const double euclidean_detour = 4.0;
  const double obstacle_grid_distance = 10.0;
  const double strict_detour = obstacleAwareHeuristic(
    euclidean_detour, obstacle_grid_distance, 0.02, true);
  EXPECT_GT(strict_detour, euclidean_detour);
  EXPECT_LE(strict_detour, obstacle_grid_distance * 0.9238795325112867);
  EXPECT_DOUBLE_EQ(
    obstacleAwareHeuristic(
      euclidean_detour, std::numeric_limits<double>::infinity(), 0.02, true),
    euclidean_detour);
}

TEST(UnifiedSearch, WeightedSearchRespectsTheBoundAcrossAHighCostBottleneck)
{
  using Transition = SearchTransition<unsigned int, char>;
  const std::vector<std::vector<Transition>> graph{
    {{1, 1.0, 'a'}, {2, 1.0, 'b'}}, {{3, 9.0, 'c'}}, {{3, 9.3, 'd'}}, {}};
  const std::vector<double> estimates{9.0, 9.0, 8.95, 0.0};
  const auto goal = [](unsigned int state) {return state == 3U;};
  const auto successors = [&](unsigned int state) -> const auto & {return graph.at(state);};
  const auto zero = [](unsigned int) {return 0.0;};
  const auto heuristic = [&](unsigned int state) {return estimates.at(state);};
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  const auto sparse_search = [&](auto estimate, double weight) {
      return aStarSearch<unsigned int, char, std::hash<unsigned int>>(
        0U, goal, successors, estimate, zero, 100, deadline, nullptr, weight);
    };
  const auto dense_search = [&](auto estimate, double weight) {
      return aStarSearchDense<unsigned int, char>(
        0U, goal, successors, estimate, zero, 100, deadline, graph.size(),
        [](unsigned int state) {return static_cast<std::size_t>(state);}, nullptr, weight);
    };
  const auto check = [&](const auto & search) {
      const auto dijkstra = search(zero, 1.0);
      const auto astar = search(heuristic, 1.0);
      const auto weighted = search(heuristic, 1.15);
      ASSERT_TRUE(dijkstra);
      ASSERT_TRUE(astar);
      ASSERT_TRUE(weighted);
      EXPECT_DOUBLE_EQ(dijkstra->cost, 10.0);
      EXPECT_DOUBLE_EQ(astar->cost, dijkstra->cost);
      EXPECT_DOUBLE_EQ(weighted->cost, 10.3);
      EXPECT_LE(weighted->cost, 1.15 * dijkstra->cost);
      EXPECT_LT(weighted->expanded_states, astar->expanded_states);
    };
  check(sparse_search);
  check(dense_search);
}

TEST(UnifiedSearch, WeightedClosedSetPreventsReexpansionInBothImplementations)
{
  using Transition = SearchTransition<unsigned int, char>;
  const std::vector<std::vector<Transition>> graph{
    {{1U, 5.0, 'a'}, {2U, 1.0, 'b'}}, {{3U, 10.0, 'c'}}, {{1U, 1.0, 'd'}}, {}};
  const std::vector<double> estimate{0.0, 0.0, 6.0, 0.0};
  const auto goal = [](unsigned int state) {return state == 3U;};
  const auto heuristic = [&](unsigned int state) {return estimate.at(state);};
  const auto zero = [](unsigned int) {return 0.0;};
  const auto index = [](unsigned int state) {return static_cast<std::size_t>(state);};
  for (const bool dense : {false, true}) {
    for (const double weight : {1.0, 1.25}) {
      std::vector<int> expansions(graph.size(), 0);
      const auto successors = [&](unsigned int state) -> const auto & {
          ++expansions.at(state);
          return graph.at(state);
        };
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      const auto result = dense ? aStarSearchDense<unsigned int, char>(
        0U, goal, successors, heuristic, zero, 10U, deadline, graph.size(), index, nullptr, weight) :
        aStarSearch<unsigned int, char, std::hash<unsigned int>>(
        0U, goal, successors, heuristic, zero, 10U, deadline, nullptr, weight);
      ASSERT_TRUE(result);
      if (weight > 1.0) {
        EXPECT_EQ(expansions, (std::vector<int>{1, 1, 1, 0}));
        EXPECT_EQ(result->actions, (std::vector<char>{'a', 'c'}));
        EXPECT_DOUBLE_EQ(result->cost, 15.0);
      } else {
        EXPECT_EQ(expansions, (std::vector<int>{1, 2, 1, 0}));
        EXPECT_EQ(result->actions, (std::vector<char>{'b', 'd', 'c'}));
        EXPECT_DOUBLE_EQ(result->cost, 12.0);
      }
    }
  }
}

TEST(UnifiedSearch, GeodesicAlignmentCorrectionScalesWithCostDensity)
{
  constexpr double resolution = 0.02;
  constexpr double geodesic = 10.0;
  constexpr double euclidean = 7.0;
  constexpr double max_density = 12.0;
  EXPECT_NEAR(
    obstacleAwareHeuristic(euclidean, geodesic, resolution, true, max_density),
    geodesic * std::cos(std::acos(-1.0) / 8.0) - std::sqrt(2.0) * resolution * max_density,
    1e-12);
  EXPECT_DOUBLE_EQ(
    obstacleAwareHeuristic(euclidean, geodesic, resolution, false, max_density), geodesic);
}

TEST(UnifiedSearch, PortalCaptureFunnelKeepsOnlyTheApproachSide)
{
  EXPECT_TRUE(insidePortalCaptureFunnel(4.80, 5.00, 5.00, 5.00, 1.0, 0.0, 0.35, 0.05));
  EXPECT_TRUE(insidePortalCaptureFunnel(5.04, 5.10, 5.00, 5.00, 1.0, 0.0, 0.35, 0.05));
  EXPECT_FALSE(insidePortalCaptureFunnel(5.20, 5.00, 5.00, 5.00, 1.0, 0.0, 0.35, 0.05));
  EXPECT_FALSE(insidePortalCaptureFunnel(4.80, 5.40, 5.00, 5.00, 1.0, 0.0, 0.35, 0.05));
}

TEST(UnifiedSearch, OpenSpacePrimitiveFilteringPreservesStraightMotion)
{
  const std::vector<std::pair<int, int>> displacements{{1, 0}, {0, 0}, {2, 0}, {1, 1}};
  const std::vector<unsigned int> end_headings{2, 0, 1, 2};
  EXPECT_EQ(
    openSpacePrimitiveIndices(displacements, end_headings, 2U),
    (std::vector<std::size_t>{0U, 3U}));
}

TEST(UnifiedSearch, OpenSpacePrimitiveFilteringFallsBackToAllMotion)
{
  const std::vector<std::pair<int, int>> displacements{{1, 0}, {0, 0}, {2, 0}};
  const std::vector<unsigned int> end_headings{1, 1, 1};
  EXPECT_EQ(
    openSpacePrimitiveIndices(displacements, end_headings, 2U),
    (std::vector<std::size_t>{0U, 2U}));
}

TEST(CostmapGeometry, NarrowDoorDensityBoundsAllFootprintHeadings)
{
  constexpr unsigned int width = 100U;
  constexpr unsigned int height = 100U;
  constexpr double resolution = 0.02;
  constexpr double pi = 3.14159265358979323846;
  constexpr double preferred_clearance = 0.30;
  constexpr double clearance_weight = 1.7;
  constexpr double risk_weight = 2.0;
  constexpr double safety_margin = 0.04;
  constexpr float risk = 0.4F;
  nav2_costmap_2d::Costmap2D costmap(
    width, height, resolution, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < height; ++y) {
    if (y <= 28U || y >= 71U) {
      costmap.setCost(50U, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  const auto point = [](double x, double y) {
      geometry_msgs::msg::Point result;
      result.x = x;
      result.y = y;
      return result;
    };
  const std::vector<geometry_msgs::msg::Point> footprint{
    point(0.24, 0.28), point(0.24, -0.28), point(-0.20, -0.28), point(-0.20, 0.28)};
  const auto clearance_map = buildClearanceMap(costmap);
  const auto blocked_integral = buildBlockedIntegral(costmap);
  const RiskMap risk_map{width, height, std::vector<float>(width * height, risk)};
  const auto masks = buildFootprintMasks(footprint, resolution);
  const auto offsets = buildFootprintClearanceOffsets(footprint, resolution);
  const double radius = std::hypot(0.24, 0.28);
  const double cell_radius = resolution * std::sqrt(2.0) +
    radius * std::sin(pi / kGeometryFootprintHeadingBins);
  const double inscribed = footprintInscribedRadius(footprint);
  EXPECT_DOUBLE_EQ(inscribed, 0.20);

  for (const unsigned int map_x : {40U, 50U, 60U}) {
    constexpr unsigned int map_y = 50U;
    double center_x, center_y;
    costmap.mapToWorld(map_x, map_y, center_x, center_y);
    const double upper = clearanceUpperBoundAtCell(
      obstacleDistanceAt(clearance_map, map_x, map_y), inscribed,
      footprintBoundaryStep(resolution), resolution, cell_radius);
    const double bound = cellLowerBoundCostDensity(
      effectiveClearance(upper, safety_margin), risk, preferred_clearance,
      clearance_weight, risk_weight);
    EXPECT_GT(bound, 1.0 + risk_weight * risk);
    for (unsigned int heading = 0; heading < kGeometryFootprintHeadingBins; ++heading) {
      SCOPED_TRACE(heading);
      const auto eval = evaluateCostmapPose(
        costmap, clearance_map, blocked_integral, risk_map, masks, offsets, radius, cell_radius,
        center_x, center_y, 2.0 * pi * heading / kGeometryFootprintHeadingBins);
      ASSERT_TRUE(eval);
      const double effective = effectiveClearance(eval->clearance, safety_margin);
      EXPECT_LE(eval->clearance, upper + 1e-9);
      const double density = 1.0 + clearance_weight *
        clearancePenalty(effective, preferred_clearance) + risk_weight *
        fusedRisk(controllabilityRisk(effective, preferred_clearance), eval->risk);
      EXPECT_LE(bound, density + 1e-9);
    }
  }
}

TEST(CostmapGeometry, SafetyMarginSeparatesModesAtTheCenterOfAn84CentimeterDoor)
{
  constexpr unsigned int width = 160U;
  constexpr unsigned int height = 140U;
  constexpr double resolution = 0.02;
  nav2_costmap_2d::Costmap2D costmap(
    width, height, resolution, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int x = 77U; x < 83U; ++x) {
    for (unsigned int y = 0; y < height; ++y) {
      if (y < 49U || y >= 91U) {
        costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  const auto point = [](double x, double y) {
      geometry_msgs::msg::Point result;
      result.x = x;
      result.y = y;
      return result;
    };
  std::vector<geometry_msgs::msg::Point> footprint{
    point(0.41, 0.29), point(0.41, -0.29), point(-0.32, -0.29), point(-0.32, 0.29)};
  nav2_costmap_2d::padFootprint(footprint, 0.02);
  const double radius = std::hypot(0.43, 0.31);
  const double obstacle_cell_radius = std::sqrt(2.0) * resolution +
    radius * std::sin(3.14159265358979323846 / kGeometryFootprintHeadingBins);
  const auto evaluation = evaluateCostmapPose(
    costmap, buildClearanceMap(costmap), buildBlockedIntegral(costmap),
    RiskMap{width, height, std::vector<float>(width * height, 0.0F)},
    buildFootprintMasks(footprint, resolution), buildFootprintClearanceOffsets(footprint, resolution),
    radius, obstacle_cell_radius, 1.60, 1.40, 0.0);
  ASSERT_TRUE(evaluation);
  const double comfort = effectiveClearance(evaluation->clearance, safetyMargin(0.06, 0.005, 2.0));
  const double balanced = effectiveClearance(evaluation->clearance, safetyMargin(0.03, 0.005, 2.0));
  const double precision = effectiveClearance(evaluation->clearance, safetyMargin(0.01, 0.005, 2.0));
  EXPECT_LE(comfort, 0.0);
  EXPECT_GT(balanced, 0.0);
  EXPECT_GT(precision, balanced);
}

TEST(CostmapGeometry, ExactCenterlineHasBetterClearanceThanSubGridShift)
{
  constexpr unsigned int width = 300;
  constexpr unsigned int height = 250;
  constexpr double resolution = 0.02;
  nav2_costmap_2d::Costmap2D costmap(
    width, height, resolution, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  const unsigned int lower_wall_y = 79U;
  const unsigned int upper_wall_y = 121U;
  for (unsigned int x = 0; x < width; ++x) {
    costmap.setCost(x, lower_wall_y, nav2_costmap_2d::LETHAL_OBSTACLE);
    costmap.setCost(x, upper_wall_y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  const auto point = [](double x, double y) {
      geometry_msgs::msg::Point result;
      result.x = x;
      result.y = y;
      return result;
    };
  const std::vector<geometry_msgs::msg::Point> footprint{
    point(0.15, 0.35), point(0.15, -0.35),
    point(-0.15, -0.35), point(-0.15, 0.35)};
  const auto clearance_map = buildClearanceMap(costmap);
  const auto blocked_integral = buildBlockedIntegral(costmap);
  const RiskMap risk_map{width, height, std::vector<float>(
      static_cast<std::size_t>(width) * height, 0.0F)};
  const auto masks = buildFootprintMasks(footprint, resolution);
  const auto offsets = buildFootprintClearanceOffsets(footprint, resolution);
  const double footprint_radius = std::hypot(0.15, 0.35);
  const double obstacle_cell_radius = resolution * std::sqrt(2.0) +
    footprint_radius * std::sin(3.14159265358979323846 / kGeometryFootprintHeadingBins);
  const auto evaluate = [&](double y) {
      return evaluateCostmapPose(
        costmap, clearance_map, blocked_integral, risk_map, masks, offsets,
        footprint_radius, obstacle_cell_radius, 2.0, y, 0.0);
    };
  const auto exact = evaluate(2.0);
  const auto shifted = evaluate(2.025);
  ASSERT_TRUE(exact.has_value());
  ASSERT_TRUE(shifted.has_value());
  EXPECT_GT(exact->clearance, shifted->clearance);
  EXPECT_LT(
    integratedSegmentCost(1.0, exact->clearance, exact->clearance, 0.0, 0.0,
      0.30, 1.0, 1.0),
    integratedSegmentCost(1.0, shifted->clearance, shifted->clearance, 0.0, 0.0,
      0.30, 1.0, 1.0));
}

TEST(CostmapGeometry, ShortPortalApproachKeepsTheDoorHeadingAndClearsTheFootprint)
{
  constexpr unsigned int width = 150U;
  constexpr unsigned int height = 100U;
  constexpr double resolution = 0.02;
  constexpr double lattice_resolution = 0.05;
  constexpr double pi = 3.14159265358979323846;
  nav2_costmap_2d::Costmap2D costmap(
    width, height, resolution, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < height; ++y) {
    if (y < 29U || y >= 71U) {
      costmap.setCost(75U, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  const auto point = [](double x, double y) {
      geometry_msgs::msg::Point result;
      result.x = x;
      result.y = y;
      return result;
    };
  const std::vector<geometry_msgs::msg::Point> footprint{
    point(0.44, 0.345), point(0.44, -0.345), point(-0.44, -0.345), point(-0.44, 0.345)};
  const auto clearance = buildClearanceMap(costmap);
  const auto blocked = buildBlockedIntegral(costmap);
  const RiskMap risk{width, height, std::vector<float>(width * height, 0.0F)};
  const auto masks = buildFootprintMasks(footprint, resolution);
  const auto offsets = buildFootprintClearanceOffsets(footprint, resolution);
  const double radius = std::hypot(0.44, 0.345);
  const double cell_radius = resolution * std::sqrt(2.0) +
    radius * std::sin(pi / kGeometryFootprintHeadingBins);
  const double yaw = portalApproachYaw(0.0, -0.025, 0.0, lattice_resolution);
  EXPECT_DOUBLE_EQ(yaw, 0.0);
  EXPECT_DOUBLE_EQ(portalApproachYaw(0.0, -0.10, 0.0, lattice_resolution), -pi / 2.0);
  for (unsigned int i = 0; i <= 5U; ++i) {
    EXPECT_TRUE(evaluateCostmapPose(
        costmap, clearance, blocked, risk, masks, offsets, radius, cell_radius,
        1.50, 1.025 - 0.005 * i, yaw));
  }
  EXPECT_FALSE(evaluateCostmapPose(
      costmap, clearance, blocked, risk, masks, offsets, radius, cell_radius, 1.50, 1.025, -pi / 4.0));
}

TEST(CostmapGeometry, GoalConnectorCollisionIsDetected)
{
  constexpr unsigned int width = 200;
  constexpr unsigned int height = 100;
  constexpr double resolution = 0.05;
  nav2_costmap_2d::Costmap2D costmap(
    width, height, resolution, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  const auto point = [](double x, double y) {
      geometry_msgs::msg::Point result;
      result.x = x;
      result.y = y;
      return result;
    };
  const std::vector<geometry_msgs::msg::Point> footprint{
    point(0.20, 0.15), point(0.20, -0.15),
    point(-0.20, -0.15), point(-0.20, 0.15)};
  const auto masks = buildFootprintMasks(footprint, resolution);
  const auto offsets = buildFootprintClearanceOffsets(footprint, resolution);
  const double footprint_radius = std::hypot(0.20, 0.15);
  const double obstacle_cell_radius = resolution * std::sqrt(2.0) +
    footprint_radius * std::sin(3.14159265358979323846 / kGeometryFootprintHeadingBins);
  const auto connector_is_free = [&]() {
      const auto clearance_map = buildClearanceMap(costmap);
      const auto blocked_integral = buildBlockedIntegral(costmap);
      const RiskMap risk_map{width, height, std::vector<float>(
          static_cast<std::size_t>(width) * height, 0.0F)};
      for (int sample = 0; sample <= 20; ++sample) {
        const double fraction = static_cast<double>(sample) / 20.0;
        const auto evaluation = evaluateCostmapPose(
          costmap, clearance_map, blocked_integral, risk_map, masks, offsets,
          footprint_radius, obstacle_cell_radius, 1.0 + 3.0 * fraction, 2.0, 0.0);
        if (!evaluation) {
          return false;
        }
      }
      return true;
    };
  EXPECT_TRUE(connector_is_free());
  costmap.setCost(40U, 40U, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(connector_is_free());
}

}  // namespace chair_topological_planner
