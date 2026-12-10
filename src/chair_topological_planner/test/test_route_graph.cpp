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
  const auto & straight_edge = graph.edge(short_route.edge_indices.front());
  EXPECT_DOUBLE_EQ(straight_edge.width, 0.70);
  EXPECT_TRUE(straight_edge.straight_from_endpoints);
  EXPECT_EQ(straight_edge.path_xyyaw, (std::vector<double>{0.0, 0.0, 0.0, 10.0, 0.0, 0.0}));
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

TEST(RouteGraph, NarrowPassagePenaltyCanOutweighItsDistanceAdvantage)
{
  const RouteEdge narrow{"narrow", "wide", 0.84, 0.0, false, {}, false};
  const double narrow_length = 4.09;
  const double wide_length = 10.0;
  const double speed = 0.50;
  const double direct_map_cost = wide_length / speed;
  const double annotated_cost = edgeCost(
    narrow, narrow_length, 0.0,
    ProfileCost{0.0, 1.40, 60.0, 0.0, 0.0, 0.0, 6.28, speed, false});

  EXPECT_LT(direct_map_cost, annotated_cost);
  EXPECT_NEAR(annotated_cost - narrow_length / speed, 18.816, 1e-12);
}

}  // namespace chair_topological_planner
