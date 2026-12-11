#ifndef CHAIR_TOPOLOGICAL_PLANNER__ROUTE_GRAPH_HPP_
#define CHAIR_TOPOLOGICAL_PLANNER__ROUTE_GRAPH_HPP_

#include <string>
#include <vector>

namespace chair_topological_planner
{

struct Point2D {double x; double y;};

struct Region
{
  std::string id;
  std::vector<Point2D> polygon;
};

struct RouteNode
{
  std::string id;
  std::string region;
  double x;
  double y;
  double yaw;
};

struct RouteEdge
{
  std::string from;
  std::string to;
  double width;
  double risk;
  bool reverse_required;
  std::vector<double> path_xyyaw;
  bool straight_from_endpoints{false};
};

inline bool edgeAllowedInMode(const RouteEdge & edge, bool mode_allows_reverse)
{
  return !edge.reverse_required || mode_allows_reverse;
}

struct ProfileCost
{
  double minimum_width;
  double preferred_width;
  double narrow_weight;
  double risk_weight;
  double turn_weight;
  double reverse_penalty;
  double maximum_turn;
  double speed;
  bool allow_reverse;
};

struct RouteResult
{
  std::vector<std::size_t> edge_indices;
  double cost;
};

class RouteGraph
{
public:
  static RouteGraph load(const std::string & path);
  std::string regionAt(double x, double y) const;
  std::vector<std::size_t> nodesInRegion(const std::string & region) const;
  std::size_t nodeIndex(const std::string & id) const;
  const std::vector<Region> & regions() const;
  RouteResult shortestRoute(std::size_t start_node, std::size_t goal_node,
    const ProfileCost & profile, const std::vector<bool> & edge_available = {}) const;
  const RouteNode & node(std::size_t index) const;
  const RouteEdge & edge(std::size_t index) const;
  const std::vector<RouteNode> & nodes() const;
  const std::vector<RouteEdge> & edges() const;

private:
  std::vector<Region> regions_;
  std::vector<RouteNode> nodes_;
  std::vector<RouteEdge> edges_;
};

double routeLength(const RouteEdge & edge);
double edgeCost(const RouteEdge & edge, double length, double turn, const ProfileCost & profile);

}  // namespace chair_topological_planner

#endif  // CHAIR_TOPOLOGICAL_PLANNER__ROUTE_GRAPH_HPP_
