#include "chair_topological_planner/route_graph.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace chair_topological_planner
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

bool pointInPolygon(double x, double y, const std::vector<Point2D> & polygon)
{
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto & first = polygon[i];
    const auto & second = polygon[j];
    const double edge_x = second.x - first.x;
    const double edge_y = second.y - first.y;
    const double point_x = x - first.x;
    const double point_y = y - first.y;
    const double cross = edge_x * point_y - edge_y * point_x;
    const double dot = point_x * edge_x + point_y * edge_y;
    const double edge_length_squared = edge_x * edge_x + edge_y * edge_y;
    if (std::abs(cross) <= 1e-9 && dot >= -1e-9 && dot <= edge_length_squared + 1e-9) {
      return true;
    }
    const bool crosses = ((first.y > y) != (second.y > y)) &&
      (x < (second.x - first.x) * (y - first.y) / (second.y - first.y) + first.x);
    if (crosses) {
      inside = !inside;
    }
  }
  return inside;
}

double routeTurn(const RouteEdge & edge)
{
  double turn = 0.0;
  for (std::size_t i = 5; i < edge.path_xyyaw.size(); i += 3) {
    const double difference = std::remainder(edge.path_xyyaw[i] - edge.path_xyyaw[i - 3], 2.0 * kPi);
    turn += std::abs(difference);
  }
  return turn;
}
}  // namespace

double routeLength(const RouteEdge & edge)
{
  double length = 0.0;
  for (std::size_t i = 3; i < edge.path_xyyaw.size(); i += 3) {
    length += std::hypot(
      edge.path_xyyaw[i] - edge.path_xyyaw[i - 3],
      edge.path_xyyaw[i + 1] - edge.path_xyyaw[i - 2]);
  }
  return length;
}

RouteGraph RouteGraph::load(const std::string & path)
{
  const auto root = YAML::LoadFile(path);
  RouteGraph graph;
  std::unordered_set<std::string> region_ids;
  for (const auto & item : root["regions"]) {
    Region region;
    region.id = item["id"].as<std::string>();
    if (!region_ids.insert(region.id).second) {
      throw std::runtime_error("Topological region IDs must be unique");
    }
    for (const auto & point : item["polygon"]) {
      const double x = point[0].as<double>();
      const double y = point[1].as<double>();
      if (!std::isfinite(x) || !std::isfinite(y)) {
        throw std::runtime_error("Region polygon coordinates must be finite");
      }
      region.polygon.push_back({x, y});
    }
    if (region.polygon.size() < 3) {
      throw std::runtime_error("Each topological region must have at least three polygon points");
    }
    graph.regions_.push_back(std::move(region));
  }

  std::unordered_map<std::string, std::size_t> node_indices;
  for (const auto & item : root["nodes"]) {
    RouteNode node{
      item["id"].as<std::string>(), item["region"].as<std::string>(),
      item["x"].as<double>(), item["y"].as<double>(), item["yaw"].as<double>(0.0)};
    if (!std::isfinite(node.x) || !std::isfinite(node.y) || !std::isfinite(node.yaw)) {
      throw std::runtime_error("Topological node coordinates and heading must be finite");
    }
    if (!region_ids.count(node.region)) {
      throw std::runtime_error("Every topological node must belong to a defined region");
    }
    const auto region = std::find_if(graph.regions_.begin(), graph.regions_.end(), [&](const auto & item) {
        return item.id == node.region;
      });
    if (region == graph.regions_.end() || !pointInPolygon(node.x, node.y, region->polygon)) {
      throw std::runtime_error("Every topological node must lie inside its associated region");
    }
    if (!node_indices.emplace(node.id, graph.nodes_.size()).second) {
      throw std::runtime_error("Topological node IDs must be unique");
    }
    graph.nodes_.push_back(std::move(node));
  }

  for (const auto & item : root["edges"]) {
    RouteEdge edge;
    edge.from = item["from"].as<std::string>();
    edge.to = item["to"].as<std::string>();
    edge.width = item["width"].as<double>();
    edge.risk = item["risk"].as<double>();
    edge.reverse_required = item["reverse_required"].as<bool>();
    const auto path_points = item["path"];
    if (!node_indices.count(edge.from) || !node_indices.count(edge.to)) {
      throw std::runtime_error("Every route edge must reference existing nodes");
    }
    if (!std::isfinite(edge.width) || edge.width <= 0.0 ||
      !std::isfinite(edge.risk) || edge.risk < 0.0 || edge.risk > 1.0)
    {
      throw std::runtime_error("Edge width must be positive and edge risk must be in [0, 1]");
    }
    const auto & from = graph.nodes_[node_indices.at(edge.from)];
    const auto & to = graph.nodes_[node_indices.at(edge.to)];
    if (!path_points) {
      const double dx = to.x - from.x;
      const double dy = to.y - from.y;
      const double length = std::hypot(dx, dy);
      if (!std::isfinite(length) || length < 1e-6) {
        throw std::runtime_error("A straight edge must connect two distinct finite points");
      }
      const double heading = std::atan2(dy, dx);
      const double yaw = edge.reverse_required ? std::remainder(heading + kPi, 2.0 * kPi) : heading;
      edge.path_xyyaw = {from.x, from.y, yaw, to.x, to.y, yaw};
      edge.straight_from_endpoints = true;
      graph.edges_.push_back(std::move(edge));
      continue;
    }
    if (!path_points.IsSequence() || path_points.size() < 2) {
      throw std::runtime_error("Every explicit edge path must contain at least two [x, y, yaw] poses");
    }
    for (const auto & point : path_points) {
      if (!point.IsSequence() || point.size() != 3) {
        throw std::runtime_error("Each explicit edge pose must be [x, y, yaw]");
      }
      edge.path_xyyaw.push_back(point[0].as<double>());
      edge.path_xyyaw.push_back(point[1].as<double>());
      edge.path_xyyaw.push_back(point[2].as<double>());
    }
    for (const double value : edge.path_xyyaw) {
      if (!std::isfinite(value)) {
        throw std::runtime_error("Edge path coordinates and headings must be finite");
      }
    }
    if (std::hypot(edge.path_xyyaw.front() - from.x, edge.path_xyyaw[1] - from.y) > 0.05 ||
      std::hypot(edge.path_xyyaw[edge.path_xyyaw.size() - 3] - to.x,
      edge.path_xyyaw[edge.path_xyyaw.size() - 2] - to.y) > 0.05)
    {
      throw std::runtime_error("Edge path endpoints must match the referenced node coordinates");
    }
    graph.edges_.push_back(std::move(edge));
  }
  return graph;
}

std::string RouteGraph::regionAt(double x, double y) const
{
  for (const auto & region : regions_) {
    if (pointInPolygon(x, y, region.polygon)) {
      return region.id;
    }
  }
  return {};
}

std::vector<std::size_t> RouteGraph::nodesInRegion(const std::string & region) const
{
  std::vector<std::size_t> result;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].region == region) {
      result.push_back(i);
    }
  }
  return result;
}

std::size_t RouteGraph::nodeIndex(const std::string & id) const
{
  const auto found = std::find_if(nodes_.begin(), nodes_.end(), [&](const auto & node) {
      return node.id == id;
    });
  if (found == nodes_.end()) {
    throw std::out_of_range("Topological node ID does not exist: " + id);
  }
  return static_cast<std::size_t>(std::distance(nodes_.begin(), found));
}

const std::vector<Region> & RouteGraph::regions() const {return regions_;}

RouteResult RouteGraph::shortestRoute(
  std::size_t start_node, std::size_t goal_node, const ProfileCost & profile,
  const std::vector<bool> & edge_available) const
{
  if (start_node >= nodes_.size() || goal_node >= nodes_.size()) {
    throw std::out_of_range("Topological node index is out of range");
  }
  if (!edge_available.empty() && edge_available.size() != edges_.size()) {
    throw std::invalid_argument("Edge availability vector must match the route graph");
  }

  struct QueueEntry
  {
    double cost;
    std::size_t node;
    bool operator>(const QueueEntry & other) const {return cost > other.cost;}
  };

  const double infinity = std::numeric_limits<double>::infinity();
  std::vector<double> costs(nodes_.size(), infinity);
  std::vector<std::size_t> previous_node(nodes_.size(), nodes_.size());
  std::vector<std::size_t> previous_edge(nodes_.size(), edges_.size());
  std::unordered_map<std::string, std::size_t> node_indices;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    node_indices.emplace(nodes_[i].id, i);
  }

  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> queue;
  costs[start_node] = 0.0;
  queue.push({0.0, start_node});

  while (!queue.empty()) {
    const auto current = queue.top();
    queue.pop();
    if (current.cost > costs[current.node]) {
      continue;
    }
    if (current.node == goal_node) {
      break;
    }
    for (std::size_t edge_index = 0; edge_index < edges_.size(); ++edge_index) {
      const auto & candidate = edges_[edge_index];
      if ((!edge_available.empty() && !edge_available[edge_index]) ||
        candidate.from != nodes_[current.node].id || candidate.width < profile.minimum_width ||
        (candidate.reverse_required && !profile.allow_reverse))
      {
        continue;
      }
      const double turn = routeTurn(candidate);
      if (turn > profile.maximum_turn) {
        continue;
      }
      const auto target = node_indices.at(candidate.to);
      const double next_cost = current.cost + edgeCost(candidate, routeLength(candidate), turn, profile);
      if (next_cost < costs[target]) {
        costs[target] = next_cost;
        previous_node[target] = current.node;
        previous_edge[target] = edge_index;
        queue.push({next_cost, target});
      }
    }
  }

  if (!std::isfinite(costs[goal_node])) {
    return {{}, infinity};
  }
  std::vector<std::size_t> route;
  for (std::size_t node = goal_node; node != start_node; node = previous_node[node]) {
    if (previous_edge[node] >= edges_.size()) {
      return {{}, infinity};
    }
    route.push_back(previous_edge[node]);
  }
  std::reverse(route.begin(), route.end());
  return {std::move(route), costs[goal_node]};
}

const RouteNode & RouteGraph::node(std::size_t index) const {return nodes_.at(index);}
const RouteEdge & RouteGraph::edge(std::size_t index) const {return edges_.at(index);}
const std::vector<RouteNode> & RouteGraph::nodes() const {return nodes_;}
const std::vector<RouteEdge> & RouteGraph::edges() const {return edges_;}

double edgeCost(const RouteEdge & edge, double length, double turn, const ProfileCost & profile)
{
  const double narrow_distance = std::max(0.0, profile.preferred_width - edge.width);
  const double narrow_cost = profile.narrow_weight * narrow_distance * narrow_distance;
  const double risk_cost = profile.risk_weight * edge.risk;
  const double turn_cost = profile.turn_weight * turn;
  const double reverse_cost = edge.reverse_required ? profile.reverse_penalty : 0.0;
  return length / profile.speed + narrow_cost + risk_cost + turn_cost + reverse_cost;
}

}  // namespace chair_topological_planner
