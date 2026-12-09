#include "chair_topological_planner/route_graph.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace chair_topological_planner
{

TEST(RouteGraph, ProfilesSelectDifferentFeasibleRoutes)
{
  const auto graph = RouteGraph::load(DEMO_GRAPH_FILE);
  EXPECT_EQ(graph.regionAt(0.0, 0.0), "start_room");
  EXPECT_EQ(graph.regionAt(10.0, 0.0), "goal_room");

  const auto start = graph.nodesInRegion("start_room").front();
  const auto goal = graph.nodesInRegion("goal_room").front();
  const ProfileCost narrow_preference{0.60, 0.70, 0.1, 1.0, 0.0, 5.0, 6.3, 1.0, false};
  const ProfileCost wide_preference{0.60, 1.50, 30.0, 1.0, 0.0, 5.0, 6.3, 1.0, false};
  const ProfileCost narrow_infeasible{1.0, 1.50, 30.0, 1.0, 0.0, 5.0, 6.3, 1.0, false};

  const auto short_route = graph.shortestRoute(start, goal, narrow_preference);
  const auto safer_route = graph.shortestRoute(start, goal, wide_preference);
  const auto constrained_route = graph.shortestRoute(start, goal, narrow_infeasible);

  ASSERT_EQ(short_route.edge_indices.size(), 1U);
  ASSERT_EQ(safer_route.edge_indices.size(), 1U);
  ASSERT_EQ(constrained_route.edge_indices.size(), 1U);
  EXPECT_DOUBLE_EQ(graph.edge(short_route.edge_indices.front()).width, 0.70);
  EXPECT_DOUBLE_EQ(graph.edge(safer_route.edge_indices.front()).width, 1.50);
  EXPECT_DOUBLE_EQ(graph.edge(constrained_route.edge_indices.front()).width, 1.50);

  const std::vector<bool> narrow_edge_blocked{false, true};
  const auto detour = graph.shortestRoute(start, goal, narrow_preference, narrow_edge_blocked);
  ASSERT_EQ(detour.edge_indices.size(), 1U);
  EXPECT_DOUBLE_EQ(graph.edge(detour.edge_indices.front()).width, 1.50);
}

TEST(RouteGraph, ReturnsNoRouteWhenAllEdgesViolateProfileConstraints)
{
  const auto graph = RouteGraph::load(DEMO_GRAPH_FILE);
  const auto start = graph.nodesInRegion("start_room").front();
  const auto goal = graph.nodesInRegion("goal_room").front();
  const ProfileCost blocked{2.0, 2.0, 1.0, 1.0, 0.0, 5.0, 6.3, 1.0, false};
  const auto result = graph.shortestRoute(start, goal, blocked);
  EXPECT_TRUE(result.edge_indices.empty());
  EXPECT_TRUE(std::isinf(result.cost));
}

}  // namespace chair_topological_planner
