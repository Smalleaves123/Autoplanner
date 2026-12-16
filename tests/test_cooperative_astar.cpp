#include <gtest/gtest.h>

#include <cmath>

#include "autoplanner/core/grid_map.h"
#include "robotnav/cooperative_astar.h"

namespace {

autoplanner::GridMap map() {
    autoplanner::GridMap result;
    EXPECT_TRUE(result.loadFromTxt(
        "autoplanner/data/maps/simple_50x50.txt"));
    return result;
}

}  // namespace

TEST(CooperativeAStarTest, PlansAgentsWithoutVertexConflicts) {
    robotnav::CooperativeAStarPlanner planner({false, true, 80, false, false, {}, 10000});
    const auto result = planner.plan(
        map(), {{2, 2}, {8, 2}}, {{8, 2}, {2, 2}});
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_EQ(result.plans.size(), 2u);
    ASSERT_EQ(result.planned_agents, 2u);
    const auto& first = result.plans[0].path;
    const auto& second = result.plans[1].path;
    const std::size_t horizon = std::max(first.size(), second.size());
    for (std::size_t time = 0; time < horizon; ++time) {
        const auto& a = first[std::min(time, first.size() - 1)];
        const auto& b = second[std::min(time, second.size() - 1)];
        EXPECT_FALSE(a.x == b.x && a.y == b.y) << "time=" << time;
    }
}

TEST(CooperativeAStarTest, RejectsInvalidAgentInput) {
    robotnav::CooperativeAStarPlanner planner;
    const auto result = planner.plan(map(), {{2, 2}}, {{8, 8}, {9, 9}});
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.planned_agents, 0u);
}

TEST(CooperativeAStarTest, ReportsNoPathWithinHorizon) {
    robotnav::CooperativeAStarPlanner planner({false, false, 1, false, false, {}, 10000});
    const auto result = planner.plan(map(), {{2, 2}}, {{8, 8}});
    EXPECT_FALSE(result.success);
    ASSERT_EQ(result.plans.size(), 1u);
    EXPECT_FALSE(result.plans.front().success);
}

TEST(CooperativeAStarTest, CBSResolvesSharedDestination) {
    robotnav::CooperativeAStarPlanner planner({false, true, 80, true, false, {}, 10000});
    const auto result = planner.plan(
        map(), {{2, 2}, {8, 2}, {2, 8}}, {{5, 5}, {5, 5}, {5, 5}});
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.planned_agents, 3u);
    ASSERT_EQ(result.plans.size(), 3u);
    for (const auto& plan : result.plans) EXPECT_TRUE(plan.success);
}

TEST(CooperativeAStarTest, PrioritizedOrderDoesNotReorderResults) {
    robotnav::CooperativeAStarPlanner planner(
        {false, true, 80, false, false, {1, 0}, 10000});
    const auto result = planner.plan(
        map(), {{2, 2}, {8, 2}}, {{8, 2}, {2, 2}});
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_EQ(result.plans.size(), 2u);
    EXPECT_EQ(result.plans[0].path.front().x, 2.0);
    EXPECT_EQ(result.plans[1].path.front().x, 8.0);
}

TEST(CooperativeAStarTest, ECBSPlansWithinSuboptimalityBoundAndAvoidsConflicts) {
    robotnav::CooperativeAStarOptions options;
    options.allow_diagonal = false;
    options.allow_wait = true;
    options.max_time_steps = 80;
    options.use_ecbs = true;
    options.suboptimality_bound = 1.5;
    options.max_cbs_nodes = 1000;

    robotnav::CooperativeAStarPlanner planner(options);
    const std::vector<autoplanner::Point2i> starts = {
        {2, 2}, {8, 2}, {2, 8}, {8, 8}};
    const std::vector<autoplanner::Point2i> goals = {
        {8, 8}, {2, 8}, {8, 2}, {2, 2}};
    const auto result = planner.plan(map(), starts, goals);
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_EQ(result.planned_agents, 4u);
    ASSERT_EQ(result.plans.size(), 4u);
    EXPECT_GE(result.expanded_high_level_nodes, 1u);
    EXPECT_GT(result.lower_bound_cost, 0.0);
    EXPECT_LE(result.solution_cost,
              options.suboptimality_bound * result.lower_bound_cost + 1e-6);

    std::size_t horizon = 0;
    for (const auto& plan : result.plans) {
        ASSERT_TRUE(plan.success);
        EXPECT_EQ(plan.planner_name, "cooperative_astar_ecbs");
        horizon = std::max(horizon, plan.path.size());
    }
    for (std::size_t time = 0; time < horizon; ++time) {
        for (std::size_t first = 0; first < result.plans.size(); ++first) {
            if (time >= result.plans[first].path.size()) continue;
            for (std::size_t second = first + 1; second < result.plans.size();
                 ++second) {
                if (time >= result.plans[second].path.size()) continue;
                const auto& a = result.plans[first].path[time];
                const auto& b = result.plans[second].path[time];
                EXPECT_FALSE(a.x == b.x && a.y == b.y)
                    << "vertex conflict at t=" << time;
                if (time > 0) {
                    const auto& a_prev = result.plans[first].path[time - 1];
                    const auto& b_prev = result.plans[second].path[time - 1];
                    const bool swapped =
                        a_prev.x == b.x && a_prev.y == b.y &&
                        b_prev.x == a.x && b_prev.y == a.y &&
                        (a_prev.x != a.x || a_prev.y != a.y);
                    EXPECT_FALSE(swapped) << "edge conflict at t=" << time;
                }
            }
        }
    }
}

TEST(CooperativeAStarTest, ECBSResolvesSharedGoalAndDiagonal) {
    robotnav::CooperativeAStarOptions options;
    options.allow_diagonal = true;
    options.allow_wait = true;
    options.max_time_steps = 80;
    options.use_ecbs = true;
    options.allow_shared_goals = true;
    options.suboptimality_bound = 1.25;

    robotnav::CooperativeAStarPlanner planner(options);
    const auto result = planner.plan(
        map(), {{2, 2}, {8, 2}, {2, 8}}, {{5, 5}, {5, 5}, {5, 5}});
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.planned_agents, 3u);
    EXPECT_LE(result.solution_cost,
              options.suboptimality_bound * result.lower_bound_cost + 1e-6);
}

TEST(CooperativeAStarTest, ECBSRejectsInvalidSuboptimalityBound) {
    robotnav::CooperativeAStarOptions options;
    options.use_ecbs = true;
    options.suboptimality_bound = 0.9;

    robotnav::CooperativeAStarPlanner planner(options);
    const auto result = planner.plan(map(), {{2, 2}}, {{8, 8}});
    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("suboptimality_bound"), std::string::npos);
}
