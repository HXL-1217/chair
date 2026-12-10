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

inline double integratedSegmentCost(
  double distance, double clearance_start, double clearance_end,
  double risk_start, double risk_end, double preferred_clearance,
  double clearance_weight, double risk_weight)
{
  const double clearance_cost = 0.5 * (
    clearancePenalty(clearance_start, preferred_clearance) +
    clearancePenalty(clearance_end, preferred_clearance));
  const double mean_risk = 0.5 * (risk_start + risk_end);
  return distance * (1.0 + clearance_weight * clearance_cost + risk_weight * mean_risk);
}

inline bool reverseExpansionAllowed(bool global_enabled, bool mode_enabled)
{
  return global_enabled && mode_enabled;
}

inline double obstacleDistanceLowerBound(
  double obstacle_distance, double costmap_resolution, bool admissible)
{
  if (!std::isfinite(obstacle_distance) || obstacle_distance <= 0.0) {
    return 0.0;
  }
  if (!admissible) {
    return obstacle_distance;
  }
  constexpr double kPi = 3.14159265358979323846;
  const double costmap_alignment_radius = costmap_resolution * std::sqrt(2.0) * 0.5;
  return std::max(
    0.0, obstacle_distance * std::cos(kPi / 8.0) - costmap_alignment_radius);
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
  std::size_t * expanded_states = nullptr)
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
  best_cost.emplace(start, 0.0);
  open.push({heuristic(start), tie_break(start), 0.0, start});
  std::size_t expanded = 0;

  while (!open.empty() && expanded < max_expansions &&
    std::chrono::steady_clock::now() < deadline)
  {
    const auto current = open.top();
    open.pop();
    const auto known = best_cost.find(current.state);
    if (known == best_cost.end() || current.cost > known->second + 1e-10) {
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

    ++expanded;
    const auto & transitions = successors(current.state);
    for (const auto & transition : transitions) {
      if (!std::isfinite(transition.cost) || transition.cost < 0.0) {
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
      open.push({candidate_cost + heuristic(transition.target), tie_break(transition.target),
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
  IndexFn state_index, std::size_t * expanded_states = nullptr)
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
  best_cost[start_index] = 0.0;
  open.push({heuristic(start), tie_break(start), 0.0, start});
  std::size_t expanded = 0;

  while (!open.empty() && expanded < max_expansions &&
    std::chrono::steady_clock::now() < deadline)
  {
    const auto current = open.top();
    open.pop();
    const auto current_index = state_index(current.state);
    if (current_index >= state_count || current.cost > best_cost[current_index] + 1e-10) {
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

    ++expanded;
    const auto & transitions = successors(current.state);
    for (const auto & transition : transitions) {
      if (!std::isfinite(transition.cost) || transition.cost < 0.0) {
        continue;
      }
      const auto target_index = state_index(transition.target);
      if (target_index >= state_count) {
        continue;
      }
      const double candidate_cost = current.cost + transition.cost;
      if (candidate_cost >= best_cost[target_index] - 1e-10) {
        continue;
      }
      best_cost[target_index] = candidate_cost;
      parents[target_index] = Parent{current.state, transition.action};
      has_parent[target_index] = 1U;
      open.push({candidate_cost + heuristic(transition.target),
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
