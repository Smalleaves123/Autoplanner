#include "robotnav/cooperative_astar.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <queue>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace robotnav {
namespace {

struct State {
    int x = 0;
    int y = 0;
    int t = 0;
    bool operator==(const State& other) const {
        return x == other.x && y == other.y && t == other.t;
    }
};

struct StateHash {
    std::size_t operator()(const State& state) const noexcept {
        std::size_t hash = static_cast<std::size_t>(state.x + 4096);
        hash = hash * 10007u + static_cast<std::size_t>(state.y + 4096);
        return hash * 10007u + static_cast<std::size_t>(state.t);
    }
};

struct Edge {
    int from_x = 0;
    int from_y = 0;
    int to_x = 0;
    int to_y = 0;
    int t = 0;
    bool operator==(const Edge& other) const {
        return from_x == other.from_x && from_y == other.from_y &&
               to_x == other.to_x && to_y == other.to_y && t == other.t;
    }
};

struct EdgeHash {
    std::size_t operator()(const Edge& edge) const noexcept {
        std::size_t hash = static_cast<std::size_t>(edge.from_x + 4096);
        hash = hash * 10007u + static_cast<std::size_t>(edge.from_y + 4096);
        hash = hash * 10007u + static_cast<std::size_t>(edge.to_x + 4096);
        hash = hash * 10007u + static_cast<std::size_t>(edge.to_y + 4096);
        return hash * 10007u + static_cast<std::size_t>(edge.t);
    }
};

struct QueueNode {
    State state;
    double cost = 0.0;
    double estimate = 0.0;
    bool operator<(const QueueNode& other) const {
        return estimate > other.estimate;
    }
};

struct ConstraintTable {
    std::unordered_set<State, StateHash> vertices;
    std::unordered_set<Edge, EdgeHash> edges;

    bool vertexReserved(int x, int y, int t) const {
        return vertices.count({x, y, t}) != 0;
    }

    bool edgeReserved(int from_x, int from_y, int to_x, int to_y,
                      int t) const {
        return edges.count({from_x, from_y, to_x, to_y, t}) != 0;
    }
};

struct ReservationTable {
    std::unordered_set<State, StateHash> vertices;
    std::unordered_set<Edge, EdgeHash> edges;
    int max_time = 0;

    bool vertexReserved(int x, int y, int t) const {
        return vertices.count({x, y, t}) != 0;
    }

    bool edgeReserved(int from_x, int from_y, int to_x, int to_y,
                      int t) const {
        return edges.count({from_x, from_y, to_x, to_y, t}) != 0;
    }

    void reserve(const std::vector<State>& path) {
        if (path.empty()) return;
        for (std::size_t index = 0; index < path.size(); ++index) {
            const auto& state = path[index];
            vertices.insert(state);
            if (index > 0) {
                const auto& previous = path[index - 1];
                edges.insert({previous.x, previous.y, state.x, state.y,
                              state.t});
            }
        }
        const auto& goal = path.back();
        for (int t = goal.t + 1; t <= max_time; ++t) {
            vertices.insert({goal.x, goal.y, t});
        }
    }
};

std::vector<autoplanner::Point2i> neighbors(
    const autoplanner::Point2i& point, bool diagonal, bool wait) {
    std::vector<autoplanner::Point2i> result;
    const int limit = diagonal ? 8 : 4;
    static constexpr int directions[8][2] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    for (int index = 0; index < limit; ++index) {
        result.emplace_back(point.x + directions[index][0],
                            point.y + directions[index][1]);
    }
    if (wait) result.push_back(point);
    return result;
}

double heuristic(const State& state, const autoplanner::Point2i& goal) {
    return std::hypot(static_cast<double>(state.x - goal.x),
                      static_cast<double>(state.y - goal.y));
}

bool samePoint(const State& state, const autoplanner::Point2i& point) {
    return state.x == point.x && state.y == point.y;
}

std::vector<State> lowLevelSearch(
    const autoplanner::GridMap& map,
    const autoplanner::Point2i& start,
    const autoplanner::Point2i& goal,
    const CooperativeAStarOptions& options,
    const ConstraintTable& constraints) {
    const State initial{start.x, start.y, 0};
    if (constraints.vertexReserved(initial.x, initial.y, initial.t)) {
        return {};
    }
    std::priority_queue<QueueNode> open;
    std::unordered_map<State, double, StateHash> costs;
    std::unordered_map<State, State, StateHash> parents;
    open.push({initial, 0.0, heuristic(initial, goal)});
    costs[initial] = 0.0;
    State final_state{};
    bool found = false;
    while (!open.empty()) {
        const auto current = open.top();
        open.pop();
        if (samePoint(current.state, goal)) {
            final_state = current.state;
            found = true;
            break;
        }
        if (current.state.t >= static_cast<int>(options.max_time_steps)) {
            continue;
        }
        for (const auto& next_point : neighbors(
                 {current.state.x, current.state.y}, options.allow_diagonal,
                 options.allow_wait)) {
            const State next{next_point.x, next_point.y,
                             current.state.t + 1};
            if (!map.isFree(next.x, next.y) ||
                constraints.vertexReserved(next.x, next.y, next.t) ||
                constraints.edgeReserved(current.state.x, current.state.y,
                                         next.x, next.y, next.t)) {
                continue;
            }
            const double next_cost = current.cost +
                ((next.x == current.state.x && next.y == current.state.y)
                     ? 1.25
                     : 1.0);
            const auto found_cost = costs.find(next);
            if (found_cost != costs.end() && found_cost->second <= next_cost) {
                continue;
            }
            costs[next] = next_cost;
            parents[next] = current.state;
            open.push({next, next_cost,
                       next_cost + heuristic(next, goal)});
        }
    }
    if (!found) {
        return {};
    }
    std::vector<State> path;
    for (State cursor = final_state;; cursor = parents.at(cursor)) {
        path.push_back(cursor);
        if (cursor == initial) break;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

struct Conflict {
    std::size_t first = 0;
    std::size_t second = 0;
    int time = 0;
    bool edge = false;
    State first_from{};
    State first_to{};
    State second_from{};
    State second_to{};
};

bool activeAt(const std::vector<State>& path, int time) {
    return time >= 0 && time < static_cast<int>(path.size());
}

bool isSharedGoalConflict(
    const Conflict& conflict,
    const std::vector<std::vector<State>>& paths,
    const std::vector<autoplanner::Point2i>& goals,
    bool allow_shared_goals) {
    if (!allow_shared_goals || conflict.edge) return false;
    const auto& first = paths[conflict.first][conflict.time];
    const auto& second = paths[conflict.second][conflict.time];
    return samePoint(first, goals[conflict.first]) &&
           samePoint(second, goals[conflict.second]) &&
           goals[conflict.first].x == goals[conflict.second].x &&
           goals[conflict.first].y == goals[conflict.second].y;
}

bool findConflict(
    const std::vector<std::vector<State>>& paths,
    const std::vector<autoplanner::Point2i>& goals,
    bool allow_shared_goals,
    Conflict* conflict) {
    for (std::size_t first = 0; first < paths.size(); ++first) {
        for (std::size_t second = first + 1; second < paths.size(); ++second) {
            const int horizon = static_cast<int>(std::max(
                paths[first].size(), paths[second].size()));
            for (int time = 0; time < horizon; ++time) {
                if (activeAt(paths[first], time) &&
                    activeAt(paths[second], time) &&
                    paths[first][time].x == paths[second][time].x &&
                    paths[first][time].y == paths[second][time].y) {
                    Conflict candidate;
                    candidate.first = first;
                    candidate.second = second;
                    candidate.time = time;
                    candidate.first_to = paths[first][time];
                    candidate.second_to = paths[second][time];
                    if (!isSharedGoalConflict(candidate, paths, goals,
                                              allow_shared_goals)) {
                        *conflict = candidate;
                        return true;
                    }
                }
                if (time == 0 || !activeAt(paths[first], time - 1) ||
                    !activeAt(paths[second], time - 1) ||
                    !activeAt(paths[first], time) ||
                    !activeAt(paths[second], time)) {
                    continue;
                }
                const auto& first_from = paths[first][time - 1];
                const auto& second_from = paths[second][time - 1];
                const auto& first_to = paths[first][time];
                const auto& second_to = paths[second][time];
                if (first_from.x == second_to.x &&
                    first_from.y == second_to.y &&
                    second_from.x == first_to.x &&
                    second_from.y == first_to.y &&
                    (first_from.x != first_to.x || first_from.y != first_to.y)) {
                    conflict->first = first;
                    conflict->second = second;
                    conflict->time = time;
                    conflict->edge = true;
                    conflict->first_from = first_from;
                    conflict->first_to = first_to;
                    conflict->second_from = second_from;
                    conflict->second_to = second_to;
                    return true;
                }
            }
        }
    }
    return false;
}

struct CBSNode {
    std::vector<std::vector<State>> paths;
    std::vector<ConstraintTable> constraints;
    double cost = 0.0;
    std::size_t serial = 0;
};

struct CBSNodeOrder {
    bool operator()(const CBSNode& first, const CBSNode& second) const {
        if (first.cost != second.cost) return first.cost > second.cost;
        return first.serial > second.serial;
    }
};

autoplanner::PlannerResult plannerResultFromPath(
    const std::vector<State>& states,
    const std::string& planner_name = "cooperative_astar_cbs",
    const std::string& success_message = "CBS path planned",
    const std::string& failure_message = "CBS path failed") {
    autoplanner::PlannerResult result;
    result.planner_name = planner_name;
    for (const auto& state : states) {
        result.path.emplace_back(static_cast<double>(state.x),
                                 static_cast<double>(state.y));
    }
    result.path_length = autoplanner::computePathLength(result.path);
    result.success = !states.empty();
    result.message = result.success ? success_message : failure_message;
    return result;
}

double admissibleHeuristic(const State& state,
                           const autoplanner::Point2i& goal,
                           bool allow_diagonal) {
    const int dx = std::abs(state.x - goal.x);
    const int dy = std::abs(state.y - goal.y);
    return static_cast<double>(allow_diagonal ? std::max(dx, dy) : dx + dy);
}

std::size_t stepConflictCount(
    const State& from,
    const State& to,
    std::size_t agent,
    const std::vector<std::vector<State>>& paths,
    const std::vector<autoplanner::Point2i>& goals,
    bool allow_shared_goals) {
    std::size_t conflicts = 0;
    for (std::size_t other = 0; other < paths.size(); ++other) {
        if (other == agent) continue;
        const auto& other_path = paths[other];
        if (!activeAt(other_path, to.t)) continue;
        const auto& other_to = other_path[to.t];
        if (other_to.x == to.x && other_to.y == to.y) {
            const bool shared_goal = allow_shared_goals &&
                samePoint(to, goals[agent]) &&
                samePoint(other_to, goals[other]) &&
                goals[agent].x == goals[other].x &&
                goals[agent].y == goals[other].y;
            if (!shared_goal) {
                ++conflicts;
            }
        }
        if (to.t > 0 && activeAt(other_path, to.t - 1)) {
            const auto& other_from = other_path[to.t - 1];
            if (other_from.x == to.x && other_from.y == to.y &&
                other_to.x == from.x && other_to.y == from.y &&
                (from.x != to.x || from.y != to.y)) {
                ++conflicts;
            }
        }
    }
    return conflicts;
}

void analyzeConflicts(
    const std::vector<std::vector<State>>& paths,
    const std::vector<autoplanner::Point2i>& goals,
    bool allow_shared_goals,
    Conflict* first_conflict,
    bool* has_conflict,
    std::size_t* total_conflicts) {
    *has_conflict = false;
    *total_conflicts = 0;
    for (std::size_t first = 0; first < paths.size(); ++first) {
        for (std::size_t second = first + 1; second < paths.size(); ++second) {
            const int horizon = static_cast<int>(std::max(
                paths[first].size(), paths[second].size()));
            for (int time = 0; time < horizon; ++time) {
                if (activeAt(paths[first], time) &&
                    activeAt(paths[second], time) &&
                    paths[first][time].x == paths[second][time].x &&
                    paths[first][time].y == paths[second][time].y) {
                    Conflict candidate;
                    candidate.first = first;
                    candidate.second = second;
                    candidate.time = time;
                    candidate.first_to = paths[first][time];
                    candidate.second_to = paths[second][time];
                    if (!isSharedGoalConflict(candidate, paths, goals,
                                              allow_shared_goals)) {
                        if (!*has_conflict) {
                            *first_conflict = candidate;
                            *has_conflict = true;
                        }
                        ++(*total_conflicts);
                    }
                }
                if (time == 0 || !activeAt(paths[first], time - 1) ||
                    !activeAt(paths[second], time - 1) ||
                    !activeAt(paths[first], time) ||
                    !activeAt(paths[second], time)) {
                    continue;
                }
                const auto& first_from = paths[first][time - 1];
                const auto& second_from = paths[second][time - 1];
                const auto& first_to = paths[first][time];
                const auto& second_to = paths[second][time];
                if (first_from.x == second_to.x &&
                    first_from.y == second_to.y &&
                    second_from.x == first_to.x &&
                    second_from.y == first_to.y &&
                    (first_from.x != first_to.x || first_from.y != first_to.y)) {
                    if (!*has_conflict) {
                        first_conflict->first = first;
                        first_conflict->second = second;
                        first_conflict->time = time;
                        first_conflict->edge = true;
                        first_conflict->first_from = first_from;
                        first_conflict->first_to = first_to;
                        first_conflict->second_from = second_from;
                        first_conflict->second_to = second_to;
                        *has_conflict = true;
                    }
                    ++(*total_conflicts);
                }
            }
        }
    }
}

struct LowLevelFocalResult {
    bool found = false;
    std::vector<State> path;
    double cost = 0.0;
    double f_min = 0.0;
};

struct LowLevelOpenKey {
    double f = 0.0;
    double g = 0.0;
    std::size_t conflicts = 0;
    State state{};
    bool operator<(const LowLevelOpenKey& other) const {
        return std::tie(f, g, conflicts, state.t, state.x, state.y) <
               std::tie(other.f, other.g, other.conflicts, other.state.t,
                        other.state.x, other.state.y);
    }
};

struct LowLevelFocalKey {
    std::size_t conflicts = 0;
    double f = 0.0;
    double g = 0.0;
    State state{};
    bool operator<(const LowLevelFocalKey& other) const {
        return std::tie(conflicts, f, g, state.t, state.x, state.y) <
               std::tie(other.conflicts, other.f, other.g, other.state.t,
                        other.state.x, other.state.y);
    }
};

struct LowLevelMeta {
    double g = 0.0;
    double f = 0.0;
    std::size_t conflicts = 0;
    State parent{};
    bool in_open = false;
    bool in_focal = false;
    bool closed = false;
};

LowLevelFocalResult lowLevelFocalSearch(
    const autoplanner::GridMap& map,
    const autoplanner::Point2i& start,
    const autoplanner::Point2i& goal,
    const std::vector<autoplanner::Point2i>& goals,
    std::size_t agent,
    const std::vector<std::vector<State>>& other_paths,
    const CooperativeAStarOptions& options,
    const ConstraintTable& constraints) {
    LowLevelFocalResult result;
    const State initial{start.x, start.y, 0};
    if (constraints.vertexReserved(initial.x, initial.y, initial.t)) {
        return result;
    }

    const double w = options.suboptimality_bound;
    std::set<LowLevelOpenKey> open_set;
    std::set<LowLevelFocalKey> focal_set;
    std::unordered_map<State, LowLevelMeta, StateHash> meta;

    const double h0 = admissibleHeuristic(initial, goal, options.allow_diagonal);
    open_set.insert({h0, 0.0, 0, initial});
    focal_set.insert({0, h0, 0.0, initial});
    meta[initial] = {0.0, h0, 0, initial, true, true, false};
    double current_limit = w * h0 + 1e-9;

    while (!open_set.empty()) {
        const double f_min = open_set.begin()->f;
        const double required_limit = w * f_min + 1e-9;
        if (required_limit > current_limit) {
            current_limit = required_limit;
            for (const auto& entry : open_set) {
                if (entry.f > current_limit) break;
                auto& entry_meta = meta.at(entry.state);
                if (!entry_meta.in_focal) {
                    focal_set.insert({entry.conflicts, entry.f, entry.g,
                                      entry.state});
                    entry_meta.in_focal = true;
                }
            }
        }
        if (focal_set.empty()) {
            const auto& fallback = *open_set.begin();
            meta.at(fallback.state).in_focal = true;
            focal_set.insert({fallback.conflicts, fallback.f, fallback.g,
                              fallback.state});
        }

        const LowLevelFocalKey current = *focal_set.begin();
        focal_set.erase(focal_set.begin());
        open_set.erase({current.f, current.g, current.conflicts, current.state});
        auto& current_meta = meta.at(current.state);
        current_meta.in_open = false;
        current_meta.in_focal = false;
        current_meta.closed = true;

        if (samePoint(current.state, goal)) {
            std::vector<State> path;
            for (State cursor = current.state;;
                 cursor = meta.at(cursor).parent) {
                path.push_back(cursor);
                if (cursor == initial) break;
            }
            std::reverse(path.begin(), path.end());
            result.found = true;
            result.path = std::move(path);
            result.cost = current.g;
            result.f_min = f_min;
            return result;
        }
        if (current.state.t >= static_cast<int>(options.max_time_steps)) {
            continue;
        }

        for (const auto& next_point : neighbors(
                 {current.state.x, current.state.y}, options.allow_diagonal,
                 options.allow_wait)) {
            const State next{next_point.x, next_point.y,
                             current.state.t + 1};
            if (!map.isFree(next.x, next.y) ||
                constraints.vertexReserved(next.x, next.y, next.t) ||
                constraints.edgeReserved(current.state.x, current.state.y,
                                         next.x, next.y, next.t)) {
                continue;
            }
            const double step_cost =
                (next.x == current.state.x && next.y == current.state.y)
                    ? 1.25 : 1.0;
            const double next_g = current.g + step_cost;
            const std::size_t next_conflicts = current.conflicts +
                stepConflictCount(current.state, next, agent, other_paths,
                                  goals, options.allow_shared_goals);
            const double next_f = next_g + admissibleHeuristic(
                next, goal, options.allow_diagonal);

            const auto found_meta = meta.find(next);
            if (found_meta != meta.end()) {
                auto& existing = found_meta->second;
                const bool strictly_cheaper = next_g < existing.g - 1e-9;
                const bool fewer_conflicts_open =
                    !existing.closed &&
                    std::abs(next_g - existing.g) <= 1e-9 &&
                    next_conflicts < existing.conflicts;
                if (!strictly_cheaper && !fewer_conflicts_open) {
                    continue;
                }
                if (existing.in_open) {
                    open_set.erase({existing.f, existing.g, existing.conflicts,
                                    next});
                    if (existing.in_focal) {
                        focal_set.erase({existing.conflicts, existing.f,
                                         existing.g, next});
                    }
                }
                existing.g = next_g;
                existing.f = next_f;
                existing.conflicts = next_conflicts;
                existing.parent = current.state;
                existing.closed = false;
                existing.in_open = true;
                existing.in_focal = next_f <= current_limit;
                open_set.insert({next_f, next_g, next_conflicts, next});
                if (existing.in_focal) {
                    focal_set.insert({next_conflicts, next_f, next_g, next});
                }
            } else {
                const bool in_focal = next_f <= current_limit;
                meta.emplace(next, LowLevelMeta{
                    next_g, next_f, next_conflicts, current.state, true,
                    in_focal, false});
                open_set.insert({next_f, next_g, next_conflicts, next});
                if (in_focal) {
                    focal_set.insert({next_conflicts, next_f, next_g, next});
                }
            }
        }
    }
    return result;
}

struct ECBSNode {
    std::vector<std::vector<State>> paths;
    std::vector<double> costs;
    std::vector<double> f_mins;
    std::vector<ConstraintTable> constraints;
    double sum_of_costs = 0.0;
    double lower_bound = 0.0;
    std::size_t conflict_count = 0;
    bool has_conflict = false;
    Conflict first_conflict{};
};

struct HLOpenKey {
    double lower_bound = 0.0;
    double sum_of_costs = 0.0;
    std::size_t conflict_count = 0;
    std::size_t id = 0;
    bool operator<(const HLOpenKey& other) const {
        return std::tie(lower_bound, sum_of_costs, conflict_count, id) <
               std::tie(other.lower_bound, other.sum_of_costs,
                        other.conflict_count, other.id);
    }
};

struct HLCostKey {
    double sum_of_costs = 0.0;
    std::size_t id = 0;
    bool operator<(const HLCostKey& other) const {
        return std::tie(sum_of_costs, id) < std::tie(other.sum_of_costs, other.id);
    }
};

struct HLFocalKey {
    std::size_t conflict_count = 0;
    double sum_of_costs = 0.0;
    double lower_bound = 0.0;
    std::size_t id = 0;
    bool operator<(const HLFocalKey& other) const {
        return std::tie(conflict_count, sum_of_costs, lower_bound, id) <
               std::tie(other.conflict_count, other.sum_of_costs,
                        other.lower_bound, other.id);
    }
};

MultiAgentPlanResult planECBS(
    const autoplanner::GridMap& map,
    const std::vector<autoplanner::Point2i>& starts,
    const std::vector<autoplanner::Point2i>& goals,
    const CooperativeAStarOptions& options) {
    MultiAgentPlanResult result;
    const double w = options.suboptimality_bound;

    ECBSNode root;
    root.constraints.resize(starts.size());
    root.paths.resize(starts.size());
    root.costs.resize(starts.size(), 0.0);
    root.f_mins.resize(starts.size(), 0.0);

    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        if (!map.isFree(starts[agent].x, starts[agent].y) ||
            !map.isFree(goals[agent].x, goals[agent].y)) {
            result.message = "invalid start or goal for agent " +
                             std::to_string(agent);
            return result;
        }
        auto low = lowLevelFocalSearch(
            map, starts[agent], goals[agent], goals, agent, root.paths,
            options, root.constraints[agent]);
        if (!low.found) {
            result.message = "agent " + std::to_string(agent) + " has no path";
            return result;
        }
        root.paths[agent] = std::move(low.path);
        root.costs[agent] = low.cost;
        root.f_mins[agent] = low.f_min;
        root.sum_of_costs += low.cost;
        root.lower_bound += low.f_min;
    }
    analyzeConflicts(root.paths, goals, options.allow_shared_goals,
                     &root.first_conflict, &root.has_conflict,
                     &root.conflict_count);

    std::vector<ECBSNode> arena;
    arena.reserve(std::min<std::size_t>(options.max_cbs_nodes * 2 + 1, 1024));
    std::set<HLOpenKey> open_hl;
    std::set<HLCostKey> non_focal_by_cost;
    std::set<HLFocalKey> focal_hl;

    const std::size_t root_id = arena.size();
    arena.push_back(std::move(root));
    double hl_limit = w * arena[root_id].lower_bound + 1e-9;
    open_hl.insert({arena[root_id].lower_bound, arena[root_id].sum_of_costs,
                    arena[root_id].conflict_count, root_id});
    if (arena[root_id].sum_of_costs <= hl_limit) {
        focal_hl.insert({arena[root_id].conflict_count,
                         arena[root_id].sum_of_costs,
                         arena[root_id].lower_bound, root_id});
    } else {
        non_focal_by_cost.insert({arena[root_id].sum_of_costs, root_id});
    }

    while (!open_hl.empty() &&
           result.expanded_high_level_nodes < options.max_cbs_nodes) {
        const double current_lb = open_hl.begin()->lower_bound;
        const double required_limit = w * current_lb + 1e-9;
        if (required_limit > hl_limit) {
            hl_limit = required_limit;
            while (!non_focal_by_cost.empty() &&
                   non_focal_by_cost.begin()->sum_of_costs <= hl_limit) {
                const std::size_t promoted_id = non_focal_by_cost.begin()->id;
                non_focal_by_cost.erase(non_focal_by_cost.begin());
                const auto& promoted = arena[promoted_id];
                focal_hl.insert({promoted.conflict_count, promoted.sum_of_costs,
                                 promoted.lower_bound, promoted_id});
            }
        }
        if (focal_hl.empty()) {
            const std::size_t fallback_id = open_hl.begin()->id;
            non_focal_by_cost.erase(
                {arena[fallback_id].sum_of_costs, fallback_id});
            const auto& fallback = arena[fallback_id];
            focal_hl.insert({fallback.conflict_count, fallback.sum_of_costs,
                             fallback.lower_bound, fallback_id});
        }

        const std::size_t node_id = focal_hl.begin()->id;
        focal_hl.erase(focal_hl.begin());
        const ECBSNode node = arena[node_id];
        open_hl.erase({node.lower_bound, node.sum_of_costs,
                       node.conflict_count, node_id});
        ++result.expanded_high_level_nodes;

        if (!node.has_conflict) {
            result.success = true;
            result.planned_agents = starts.size();
            result.lower_bound_cost = current_lb;
            result.solution_cost = node.sum_of_costs;
            result.message = "all agents planned with ECBS";
            result.plans.reserve(node.paths.size());
            for (const auto& path : node.paths) {
                result.plans.push_back(plannerResultFromPath(
                    path, "cooperative_astar_ecbs",
                    "ECBS path planned", "ECBS path failed"));
            }
            return result;
        }

        const Conflict& conflict = node.first_conflict;
        if (conflict.edge) {
            ++result.edge_conflicts;
        } else {
            ++result.vertex_conflicts;
        }

        for (const std::size_t agent : {conflict.first, conflict.second}) {
            ECBSNode child = node;
            ConstraintTable& table = child.constraints[agent];
            if (conflict.edge) {
                const auto& from = agent == conflict.first
                    ? conflict.first_from : conflict.second_from;
                const auto& to = agent == conflict.first
                    ? conflict.first_to : conflict.second_to;
                table.edges.insert({from.x, from.y, to.x, to.y,
                                    conflict.time});
            } else {
                const auto& state = agent == conflict.first
                    ? conflict.first_to : conflict.second_to;
                table.vertices.insert({state.x, state.y, conflict.time});
            }
            auto replacement = lowLevelFocalSearch(
                map, starts[agent], goals[agent], goals, agent, child.paths,
                options, table);
            if (!replacement.found) continue;
            child.sum_of_costs += replacement.cost - child.costs[agent];
            child.lower_bound += replacement.f_min - child.f_mins[agent];
            child.paths[agent] = std::move(replacement.path);
            child.costs[agent] = replacement.cost;
            child.f_mins[agent] = replacement.f_min;
            analyzeConflicts(child.paths, goals, options.allow_shared_goals,
                             &child.first_conflict, &child.has_conflict,
                             &child.conflict_count);

            const std::size_t child_id = arena.size();
            const double child_lb = child.lower_bound;
            const double child_soc = child.sum_of_costs;
            const std::size_t child_conflicts = child.conflict_count;
            arena.push_back(std::move(child));
            open_hl.insert({child_lb, child_soc, child_conflicts, child_id});
            if (child_soc <= hl_limit) {
                focal_hl.insert({child_conflicts, child_soc, child_lb,
                                 child_id});
            } else {
                non_focal_by_cost.insert({child_soc, child_id});
            }
        }
    }
    result.lower_bound_cost =
        open_hl.empty() ? arena[root_id].lower_bound : open_hl.begin()->lower_bound;
    result.message = "ECBS search exhausted conflict branches";
    return result;
}

MultiAgentPlanResult planCBS(
    const autoplanner::GridMap& map,
    const std::vector<autoplanner::Point2i>& starts,
    const std::vector<autoplanner::Point2i>& goals,
    const CooperativeAStarOptions& options) {
    MultiAgentPlanResult result;
    std::vector<ConstraintTable> root_constraints(starts.size());
    CBSNode root;
    root.constraints = root_constraints;
    root.paths.reserve(starts.size());
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        if (!map.isFree(starts[agent].x, starts[agent].y) ||
            !map.isFree(goals[agent].x, goals[agent].y)) {
            result.message = "invalid start or goal for agent " +
                             std::to_string(agent);
            return result;
        }
        auto path = lowLevelSearch(map, starts[agent], goals[agent], options,
                                   root.constraints[agent]);
        if (path.empty()) {
            result.message = "agent " + std::to_string(agent) + " has no path";
            return result;
        }
        root.paths.push_back(std::move(path));
    }
    for (const auto& path : root.paths) root.cost += path.size();

    std::priority_queue<CBSNode, std::vector<CBSNode>, CBSNodeOrder> open;
    open.push(std::move(root));
    std::size_t serial = 1;
    std::size_t expanded = 0;
    while (!open.empty() && expanded++ < options.max_cbs_nodes) {
        CBSNode node = open.top();
        open.pop();
        Conflict conflict;
        if (!findConflict(node.paths, goals, options.allow_shared_goals,
                          &conflict)) {
            result.success = true;
            result.planned_agents = starts.size();
            result.expanded_high_level_nodes = expanded;
            result.lower_bound_cost = node.cost;
            result.solution_cost = node.cost;
            result.message = "all agents planned with CBS";
            result.plans.reserve(node.paths.size());
            for (const auto& path : node.paths) {
                result.plans.push_back(plannerResultFromPath(path));
            }
            return result;
        }
        ++result.vertex_conflicts;
        if (conflict.edge) ++result.edge_conflicts;
        for (const std::size_t agent : {conflict.first, conflict.second}) {
            CBSNode child = node;
            ConstraintTable& table = child.constraints[agent];
            if (conflict.edge) {
                const auto& from = agent == conflict.first
                    ? conflict.first_from : conflict.second_from;
                const auto& to = agent == conflict.first
                    ? conflict.first_to : conflict.second_to;
                table.edges.insert({from.x, from.y, to.x, to.y,
                                    conflict.time});
            } else {
                const auto& state = agent == conflict.first
                    ? conflict.first_to : conflict.second_to;
                table.vertices.insert({state.x, state.y, conflict.time});
            }
            auto replacement = lowLevelSearch(
                map, starts[agent], goals[agent], options, table);
            if (replacement.empty()) continue;
            child.paths[agent] = std::move(replacement);
            child.cost = 0.0;
            for (const auto& path : child.paths) child.cost += path.size();
            child.serial = serial++;
            open.push(std::move(child));
        }
    }
    result.expanded_high_level_nodes =
        std::min(expanded, options.max_cbs_nodes);
    result.message = "CBS search exhausted conflict branches";
    return result;
}

}  // namespace

CooperativeAStarPlanner::CooperativeAStarPlanner(
    CooperativeAStarOptions options) : options_(options) {}

MultiAgentPlanResult CooperativeAStarPlanner::plan(
    const autoplanner::GridMap& map,
    const std::vector<autoplanner::Point2i>& starts,
    const std::vector<autoplanner::Point2i>& goals) const {
    MultiAgentPlanResult result;
    if (starts.empty() || starts.size() != goals.size() ||
        options_.max_time_steps == 0) {
        result.message = "starts, goals, and time horizon are invalid";
        return result;
    }
    if (options_.use_ecbs) {
        if (!std::isfinite(options_.suboptimality_bound) ||
            options_.suboptimality_bound < 1.0) {
            result.message = "ECBS suboptimality_bound must be >= 1.0";
            return result;
        }
        return planECBS(map, starts, goals, options_);
    }
    if (options_.use_cbs) {
        return planCBS(map, starts, goals, options_);
    }
    ReservationTable reservations;
    reservations.max_time = static_cast<int>(options_.max_time_steps);
    result.plans.resize(starts.size());
    std::vector<std::size_t> order = options_.priority_order;
    if (order.empty()) {
        order.resize(starts.size());
        std::iota(order.begin(), order.end(), 0);
    }
    std::vector<bool> seen(starts.size(), false);
    if (order.size() != starts.size()) {
        result.message = "priority order must contain every agent exactly once";
        return result;
    }
    for (const auto agent : order) {
        if (agent >= starts.size() || seen[agent]) {
            result.message = "priority order must contain every agent exactly once";
            return result;
        }
        seen[agent] = true;
    }

    for (const std::size_t agent : order) {
        const auto start = starts[agent];
        const auto goal = goals[agent];
        autoplanner::PlannerResult single;
        single.planner_name = "cooperative_astar";
        if (!map.isFree(start.x, start.y) || !map.isFree(goal.x, goal.y)) {
            single.message = "Start or Goal is outside the free map";
            result.plans[agent] = std::move(single);
            result.message = "invalid start or goal for agent " +
                             std::to_string(agent);
            return result;
        }

        const State initial{start.x, start.y, 0};
        std::priority_queue<QueueNode> open;
        std::unordered_map<State, double, StateHash> costs;
        std::unordered_map<State, State, StateHash> parents;
        open.push({initial, 0.0, heuristic(initial, goal)});
        costs[initial] = 0.0;
        State final_state{};
        bool found = false;
        while (!open.empty()) {
            const auto current = open.top();
            open.pop();
            if (current.state.x == goal.x && current.state.y == goal.y) {
                final_state = current.state;
                found = true;
                break;
            }
            if (current.state.t >= static_cast<int>(options_.max_time_steps)) {
                continue;
            }
            for (const auto& next_point : neighbors(
                     {current.state.x, current.state.y},
                     options_.allow_diagonal, options_.allow_wait)) {
                const State next{next_point.x, next_point.y,
                                 current.state.t + 1};
                if (!map.isFree(next.x, next.y)) {
                    continue;
                }
                if (reservations.vertexReserved(next.x, next.y, next.t)) {
                    ++result.vertex_conflicts;
                    continue;
                }
                if (reservations.edgeReserved(next.x, next.y,
                                              current.state.x, current.state.y,
                                              next.t)) {
                    ++result.edge_conflicts;
                    continue;
                }
                const double next_cost = current.cost +
                    ((next.x == current.state.x &&
                      next.y == current.state.y) ? 1.25 : 1.0);
                const auto found_cost = costs.find(next);
                if (found_cost != costs.end() && found_cost->second <= next_cost) {
                    continue;
                }
                costs[next] = next_cost;
                parents[next] = current.state;
                open.push({next, next_cost,
                           next_cost + heuristic(next, goal)});
            }
        }
        if (!found) {
            single.message = "no collision-free cooperative path within time horizon";
            result.plans[agent] = std::move(single);
            result.message = "agent " + std::to_string(agent) + " has no path";
            return result;
        }

        std::vector<State> states;
        for (State cursor = final_state;; cursor = parents.at(cursor)) {
            states.push_back(cursor);
            if (cursor == initial) break;
        }
        std::reverse(states.begin(), states.end());
        for (const auto& state : states) {
            single.path.emplace_back(static_cast<double>(state.x),
                                     static_cast<double>(state.y));
        }
        single.path_length = autoplanner::computePathLength(single.path);
        single.success = true;
        single.message = "cooperative path planned";
        reservations.reserve(states);
        result.plans[agent] = std::move(single);
        ++result.planned_agents;
    }
    result.success = result.planned_agents == starts.size();
    result.message = result.success ? "all agents planned" : "planning failed";
    return result;
}

}  // namespace robotnav
