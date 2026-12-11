#ifndef CHAIR_TOPOLOGICAL_PLANNER__UNIFIED_SEARCH_HPP_
#define CHAIR_TOPOLOGICAL_PLANNER__UNIFIED_SEARCH_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace chair_topological_planner
{

inline double clearancePenalty(double clearance, double preferred_clearance)
{
  const double deficit = std::clamp(
    (preferred_clearance - clearance) / preferred_clearance, 0.0, 1.0);
  return deficit * deficit;
}

inline bool hardBlockedCost(std::uint8_t cost, std::uint8_t lethal_cost, std::uint8_t unknown_cost)
{
  return cost == unknown_cost || cost >= lethal_cost;
}

inline double safetyMargin(double tracking_error, double localization_sigma, double multiplier)
{
  return tracking_error + multiplier * localization_sigma;
}

inline double effectiveClearance(double geometric_clearance, double safety_margin)
{
  return geometric_clearance - safety_margin;
}

inline double controllabilityRisk(double effective_clearance, double preferred_clearance)
{
  if (effective_clearance <= 0.0) {
    return 1.0;
  }
  if (effective_clearance >= preferred_clearance) {
    return 0.0;
  }
  constexpr double cutoff = 0.049787068367863944;  // exp(-3)
  return (std::exp(-3.0 * effective_clearance / preferred_clearance) - cutoff) / (1.0 - cutoff);
}

inline double fusedRisk(double control_risk, double semantic_risk)
{
  return 1.0 - (1.0 - std::clamp(control_risk, 0.0, 1.0)) *
         (1.0 - std::clamp(semantic_risk, 0.0, 1.0));
}

inline double integratedSegmentCost(
  double distance, double clearance_start, double clearance_end,
  double risk_start, double risk_end, double preferred_clearance,
  double clearance_weight, double risk_weight, double heading_delta = 0.0,
  double heading_weight = 0.0, bool backwards = false, double reverse_penalty = 0.0)
{
  const double clearance_cost = 0.5 * (
    clearancePenalty(clearance_start, preferred_clearance) +
    clearancePenalty(clearance_end, preferred_clearance));
  const double mean_risk = 0.5 * (risk_start + risk_end);
  return distance * (1.0 + clearance_weight * clearance_cost + risk_weight * mean_risk +
         (backwards ? reverse_penalty : 0.0)) + heading_weight * std::abs(heading_delta);
}

inline bool primitiveReverseEnabled(
  bool smac_allow_reverse_expansion, std::int64_t profile_allow_reverse)
{
  return smac_allow_reverse_expansion && profile_allow_reverse != 0;
}

inline bool insidePortalCaptureFunnel(
  double cell_x, double cell_y, double entry_x, double entry_y,
  double entry_direction_x, double entry_direction_y,
  double capture_radius, double lattice_resolution)
{
  const double offset_x = cell_x - entry_x;
  const double offset_y = cell_y - entry_y;
  return std::hypot(offset_x, offset_y) <= capture_radius + 1e-12 &&
         offset_x * entry_direction_x + offset_y * entry_direction_y <=
         lattice_resolution + 1e-12;
}

inline double portalApproachYaw(
  double dx, double dy, double entry_yaw, double lattice_resolution)
{
  return std::hypot(dx, dy) <= 1.5 * lattice_resolution ? entry_yaw : std::atan2(dy, dx);
}

inline std::vector<std::size_t> openSpacePrimitiveIndices(
  const std::vector<std::pair<int, int>> & displacements,
  const std::vector<unsigned int> & end_headings, unsigned int heading)
{
  std::vector<std::size_t> result;
  const auto count = std::min(displacements.size(), end_headings.size());
  for (std::size_t index = 0; index < count; ++index) {
    if ((displacements[index].first != 0 || displacements[index].second != 0) &&
      end_headings[index] == heading)
    {
      result.push_back(index);
    }
  }
  if (result.empty()) {
    for (std::size_t index = 0; index < count; ++index) {
      if (displacements[index].first != 0 || displacements[index].second != 0) {
        result.push_back(index);
      }
    }
  }
  return result;
}

inline double obstacleAwareHeuristic(
  double euclidean_distance, double geodesic_cost, double costmap_resolution,
  bool strict_admissible, double max_cost_density = 1.0)
{
  if (!std::isfinite(geodesic_cost)) {
    return euclidean_distance;
  }
  if (!strict_admissible) {
    return std::max(euclidean_distance, geodesic_cost);
  }
  constexpr double kCosPiOver8 = 0.9238795325112867;
  const double corrected_cost = geodesic_cost * kCosPiOver8 -
    std::sqrt(2.0) * costmap_resolution * max_cost_density;
  return std::max(euclidean_distance, corrected_cost);
}

template<typename StateT, typename ActionT>
struct SearchTransition
{
  StateT target;
  double cost;
  ActionT action;
};

template<typename StateT, typename ActionT>
struct SearchResult
{
  std::vector<ActionT> actions;
  double cost;
  std::size_t expanded_states;
};

template<typename StateT, typename ActionT, typename HashT, typename GoalFn,
  typename SuccessorFn, typename HeuristicFn, typename TieBreakFn>
std::optional<SearchResult<StateT, ActionT>> aStarSearch(
  const StateT & start, GoalFn is_goal, SuccessorFn successors, HeuristicFn heuristic,
  TieBreakFn tie_break, std::size_t max_expansions,
  std::chrono::steady_clock::time_point deadline,
  std::size_t * expanded_states = nullptr, double heuristic_weight = 1.0)
{
  struct QueueEntry
  {
    double score;
    double tie_break;
    double cost;
    StateT state;
  };
  struct QueueCompare
  {
    bool operator()(const QueueEntry & first, const QueueEntry & second) const
    {
      if (first.score != second.score) {
        return first.score > second.score;
      }
      if (first.tie_break != second.tie_break) {
        return first.tie_break > second.tie_break;
      }
      return first.cost < second.cost;
    }
  };
  struct Parent
  {
    StateT previous;
    ActionT action;
  };

  std::priority_queue<QueueEntry, std::vector<QueueEntry>, QueueCompare> open;
  std::unordered_map<StateT, double, HashT> best_cost;
  std::unordered_map<StateT, Parent, HashT> parents;
  const bool close_expanded = heuristic_weight > 1.0;
  std::unordered_set<StateT, HashT> closed;
  best_cost.emplace(start, 0.0);
  open.push({heuristic_weight * heuristic(start), tie_break(start), 0.0, start});
  std::size_t expanded = 0;

  while (!open.empty() && expanded < max_expansions &&
    std::chrono::steady_clock::now() < deadline)
  {
    const auto current = open.top();
    open.pop();
    const auto known = best_cost.find(current.state);
    if (known == best_cost.end() || current.cost > known->second + 1e-10 ||
      (close_expanded && closed.count(current.state) != 0U))
    {
      continue;
    }
    if (is_goal(current.state)) {
      std::vector<ActionT> actions;
      auto state = current.state;
      while (!(state == start)) {
        const auto parent = parents.find(state);
        if (parent == parents.end()) {
          return std::nullopt;
        }
        actions.push_back(parent->second.action);
        state = parent->second.previous;
      }
      if (expanded_states) {
        *expanded_states = expanded;
      }
      std::reverse(actions.begin(), actions.end());
      return SearchResult<StateT, ActionT>{std::move(actions), current.cost, expanded};
    }

    if (close_expanded) {
      closed.insert(current.state);
    }
    ++expanded;
    const auto & transitions = successors(current.state);
    for (const auto & transition : transitions) {
      if (!std::isfinite(transition.cost) || transition.cost < 0.0 ||
        (close_expanded && closed.count(transition.target) != 0U))
      {
        continue;
      }
      const double candidate_cost = current.cost + transition.cost;
      const auto existing = best_cost.find(transition.target);
      if (existing != best_cost.end() && candidate_cost >= existing->second - 1e-10) {
        continue;
      }
      best_cost[transition.target] = candidate_cost;
      parents.insert_or_assign(
        transition.target, Parent{current.state, transition.action});
      open.push({candidate_cost + heuristic_weight * heuristic(transition.target),
        tie_break(transition.target),
        candidate_cost, transition.target});
    }
  }
  if (expanded_states) {
    *expanded_states = expanded;
  }
  return std::nullopt;
}

template<typename StateT, typename ActionT, typename GoalFn,
  typename SuccessorFn, typename HeuristicFn, typename TieBreakFn, typename IndexFn>
std::optional<SearchResult<StateT, ActionT>> aStarSearchDense(
  const StateT & start, GoalFn is_goal, SuccessorFn successors, HeuristicFn heuristic,
  TieBreakFn tie_break, std::size_t max_expansions,
  std::chrono::steady_clock::time_point deadline, std::size_t state_count,
  IndexFn state_index, std::size_t * expanded_states = nullptr, double heuristic_weight = 1.0)
{
  struct QueueEntry
  {
    double score;
    double tie_break;
    double cost;
    StateT state;
  };
  struct QueueCompare
  {
    bool operator()(const QueueEntry & first, const QueueEntry & second) const
    {
      if (first.score != second.score) {
        return first.score > second.score;
      }
      if (first.tie_break != second.tie_break) {
        return first.tie_break > second.tie_break;
      }
      return first.cost < second.cost;
    }
  };
  struct Parent
  {
    StateT previous{};
    ActionT action{};
  };

  const auto start_index = state_index(start);
  if (start_index >= state_count) {
    return std::nullopt;
  }
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, QueueCompare> open;
  std::vector<double> best_cost(state_count, std::numeric_limits<double>::infinity());
  std::vector<Parent> parents(state_count);
  std::vector<std::uint8_t> has_parent(state_count, 0U);
  const bool close_expanded = heuristic_weight > 1.0;
  std::vector<std::uint8_t> closed(close_expanded ? state_count : 0U, 0U);
  best_cost[start_index] = 0.0;
  open.push({heuristic_weight * heuristic(start), tie_break(start), 0.0, start});
  std::size_t expanded = 0;

  while (!open.empty() && expanded < max_expansions &&
    std::chrono::steady_clock::now() < deadline)
  {
    const auto current = open.top();
    open.pop();
    const auto current_index = state_index(current.state);
    if (current_index >= state_count || current.cost > best_cost[current_index] + 1e-10 ||
      (close_expanded && closed[current_index] != 0U))
    {
      continue;
    }
    if (is_goal(current.state)) {
      std::vector<ActionT> actions;
      auto state = current.state;
      while (!(state == start)) {
        const auto index = state_index(state);
        if (index >= state_count || has_parent[index] == 0U) {
          return std::nullopt;
        }
        actions.push_back(parents[index].action);
        state = parents[index].previous;
      }
      if (expanded_states) {
        *expanded_states = expanded;
      }
      std::reverse(actions.begin(), actions.end());
      return SearchResult<StateT, ActionT>{std::move(actions), current.cost, expanded};
    }

    if (close_expanded) {
      closed[current_index] = 1U;
    }
    ++expanded;
    const auto & transitions = successors(current.state);
    for (const auto & transition : transitions) {
      if (!std::isfinite(transition.cost) || transition.cost < 0.0) {
        continue;
      }
      const auto target_index = state_index(transition.target);
      if (target_index >= state_count || (close_expanded && closed[target_index] != 0U)) {
        continue;
      }
      const double candidate_cost = current.cost + transition.cost;
      if (candidate_cost >= best_cost[target_index] - 1e-10) {
        continue;
      }
      best_cost[target_index] = candidate_cost;
      parents[target_index] = Parent{current.state, transition.action};
      has_parent[target_index] = 1U;
      open.push({candidate_cost + heuristic_weight * heuristic(transition.target),
        tie_break(transition.target), candidate_cost, transition.target});
    }
  }
  if (expanded_states) {
    *expanded_states = expanded;
  }
  return std::nullopt;
}

}  // namespace chair_topological_planner

#endif  // CHAIR_TOPOLOGICAL_PLANNER__UNIFIED_SEARCH_HPP_
