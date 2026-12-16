#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "autoplanner/core/grid_map.h"
#include "autoplanner/core/planner_result.h"
#include "autoplanner/core/point.h"

namespace robotnav {

struct CooperativeAStarOptions {
    bool allow_diagonal = true;
    bool allow_wait = true;
    std::size_t max_time_steps = 200;
    // When enabled, use Conflict-Based Search instead of prioritized planning.
    bool use_cbs = false;
    // Treat agents as completed once they reach an identical shared goal.
    bool allow_shared_goals = false;
    // Optional input-agent order for prioritized planning. Empty means
    // natural order [0, 1, ...]. CBS intentionally ignores this setting.
    std::vector<std::size_t> priority_order;
    // Bound high-level CBS expansions to keep stress benchmarks predictable.
    std::size_t max_cbs_nodes = 10000;
    // When enabled, use bounded-suboptimal Enhanced CBS (ECBS) with focal
    // search at both high and low levels.
    bool use_ecbs = false;
    // Suboptimality bound w >= 1.0 enforced by ECBS (cost <= w * lower_bound).
    double suboptimality_bound = 1.5;
};

struct MultiAgentPlanResult {
    bool success = false;
    std::vector<autoplanner::PlannerResult> plans;
    std::size_t planned_agents = 0;
    std::size_t vertex_conflicts = 0;
    std::size_t edge_conflicts = 0;
    std::string message;
    std::size_t expanded_high_level_nodes = 0;
    double lower_bound_cost = 0.0;
    double solution_cost = 0.0;
};

// Prioritized Cooperative A*: agents are planned in input order. Completed
// paths become hard vertex/edge reservations for subsequent agents.
class CooperativeAStarPlanner {
public:
    explicit CooperativeAStarPlanner(CooperativeAStarOptions options = {});

    MultiAgentPlanResult plan(
        const autoplanner::GridMap& map,
        const std::vector<autoplanner::Point2i>& starts,
        const std::vector<autoplanner::Point2i>& goals) const;

private:
    CooperativeAStarOptions options_;
};

}  // namespace robotnav
