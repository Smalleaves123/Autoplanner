#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>

#include "robotnav/mppi_local_planner.h"
#include "robotnav/mppi_residual_monitor.h"
#include "robotnav/scenario_config.h"
#include "robotnav/navigation_pipeline.h"
#include "robotnav/dynamic_navigation_pipeline.h"
#include "test_file_utils.h"

namespace {

constexpr auto example = "autoplanner/data/models/mppi_residual_40.txt";

// Only the endpoint of the first timestep is relevant to this fixture.
class EndpointChecker final : public autoplanner::CollisionChecker {
public:
    explicit EndpointChecker(double blocked_y) : blocked_y_(blocked_y) {}
    bool isStateValid(const autoplanner::Point2d& p) const override {
        return p.x < 0.049 || std::abs(p.y - blocked_y_) > 1e-9;
    }
    bool isSegmentValid(const autoplanner::Point2d& a,
                        const autoplanner::Point2d& b) const override {
        return isStateValid(a) && isStateValid(b);
    }
    bool isPathValid(const std::vector<autoplanner::Point2d>& path) const override {
        for (const auto& point : path) if (!isStateValid(point)) return false;
        return true;
    }
private:
    double blocked_y_;
};

TEST(MppiResidual, RejectsCorruptedOrIncompatibleModels) {
    const auto path = robotnav_test::artifactPath("malformed_residual.txt");
    for (const auto* suffix : {"", "nan", "101", "1 2 3"}) {
        std::ofstream(path) << "ROBOTNAV_MPPI_RESIDUAL_V1\n0.05 0.5 0.5 20 10 80 80\n" << suffix;
        EXPECT_THROW(robotnav::MppiResidual::load(path.string()), std::invalid_argument);
    }
    std::ofstream(path) << std::ifstream(example).rdbuf() << " 1";
    EXPECT_THROW(robotnav::MppiResidual::load(path.string()), std::invalid_argument);
    robotnav::ScenarioConfig config;
    ASSERT_TRUE(robotnav::loadScenarioConfig(
        "autoplanner/data/configs/learning_mppi.yaml", config));
    const auto& options = config.pipeline.mppi_options;
    ASSERT_TRUE(options.residual);
    autompc::SimulationOptions simulation;
    EXPECT_FALSE(options.validPrediction(simulation));
    simulation.execution_model = "dynamic_bicycle";
    EXPECT_FALSE(options.validPrediction(simulation));
    simulation.front_cornering_stiffness = simulation.rear_cornering_stiffness = 40;
    EXPECT_TRUE(options.validPrediction(simulation));
    config.pipeline.mppi_options.horizon = 10;
    EXPECT_FALSE(options.validPrediction(simulation));
}

TEST(MppiResidual, BoundsAndMirrorsCorrectionsAndFallsBackOutsideDomain) {
    const auto model = robotnav::MppiResidual::load(example);
    const auto left = model->predict(1.2, 0.5, {0.1, 0.2});
    const auto right = model->predict(1.2, -0.5, {-0.1, -0.2});
    EXPECT_NE(left.velocity, 0.0);
    EXPECT_NE(left.yaw_rate, 0.0);
    EXPECT_DOUBLE_EQ(left.velocity, -right.velocity);
    EXPECT_DOUBLE_EQ(left.yaw_rate, -right.yaw_rate);
    EXPECT_LE(std::abs(left.velocity), 0.1);
    EXPECT_LE(std::abs(left.yaw_rate), 0.15);
    EXPECT_DOUBLE_EQ(model->predict(1.0, 0.0, {}).velocity, 0.0);
    for (double speed : {-1.0, 0.0, 0.49, 2.01}) {
        const auto delta = model->predict(speed, 0.5, {});
        EXPECT_DOUBLE_EQ(delta.velocity, 0.0);
        EXPECT_DOUBLE_EQ(delta.yaw_rate, 0.0);
    }
}

TEST(MppiResidualMonitor, BothPipelinesUseCompletedTransitionsOnly) {
    robotnav::ScenarioConfig scenario;
    ASSERT_TRUE(robotnav::loadScenarioConfig(
        "autoplanner/data/configs/learning_mppi.yaml", scenario));
    autoplanner::GridMap map;
    ASSERT_TRUE(map.loadFromTxt(scenario.map_path));
    auto& config = scenario.pipeline;
    config.adaptive_mppi_residual = true;
    config.max_steps = 30;
    config.mppi_options.rollouts = 4;
    const auto result = robotnav::NavigationPipeline{}.run(
        map, scenario.start, {12, 2}, config);
    EXPECT_EQ(result.metrics.status, robotnav::StatusCode::Timeout);
    EXPECT_EQ(result.metrics.mppi_residual_usage.fallback_cycles, 30u);
    EXPECT_EQ(result.metrics.mppi_residual_usage.cycles, 30u);
    robotnav::DynamicPipelineConfig dynamic;
    dynamic.pipeline = config;
    dynamic.auto_insert_obstacles = false;
    dynamic.frames = 3;
    dynamic.steps_per_frame = 10;
    const auto moving = robotnav::DynamicNavigationPipeline{}.run(
        map, scenario.start, {12, 2}, dynamic);
    EXPECT_EQ(moving.metrics.mppi_residual_usage.fallback_cycles, 30u);
    config.simulation_options.dt = 0.1;
    EXPECT_EQ(robotnav::NavigationPipeline{}.run(map, scenario.start, {12, 2}, config)
                  .metrics.status, robotnav::StatusCode::InvalidConfiguration);
    dynamic.pipeline.mppi_options.residual.reset();
    EXPECT_EQ(robotnav::DynamicNavigationPipeline{}.run(map, scenario.start, {12, 2}, dynamic)
                  .metrics.status, robotnav::StatusCode::InvalidConfiguration);
}

TEST(MppiResidualMonitor, WarmsUpTracksChangesAndResetsOnBadData) {
    autompc::SimulationOptions nominal;
    nominal.execution_model = "dynamic_bicycle";
    const auto model = robotnav::MppiResidual::load(example);
    robotnav::MppiResidualMonitor monitor(nominal, model);
    autompc::DynamicBicycleOptions options;
    options.front_cornering_stiffness = options.rear_cornering_stiffness = 40.0;
    autompc::DynamicBicycleSimulator plant({0, 0, 3.13, 1.5}, options);
    auto advance = [&](int step) {
        const auto before = plant.state();
        const auto steering = plant.steering();
        const auto motion = plant.lateralMotion();
        const autompc::Control command{1.5, step / 10 % 2 == 0 ? 0.5 : -0.5};
        auto after = plant.step(command);
        after.theta = std::atan2(std::sin(after.theta), std::cos(after.theta));
        monitor.observe(before, steering, motion, command, after);
    };
    for (int i = 0; i < 29; ++i) advance(i);
    EXPECT_DOUBLE_EQ(monitor.weight(), 0.0);
    advance(29);
    EXPECT_GT(monitor.weight(), 0.9);
    EXPECT_LE(monitor.weight(), 1.0);
    EXPECT_LT(monitor.standardError(), 0.1);

    // Preserve pose, motion and steering through a sudden tire change.
    const auto steering = plant.steering();
    plant = autompc::DynamicBicycleSimulator(plant.state(), {}, plant.lateralMotion());
    plant.setSteering(steering);
    for (int i = 30; i < 90; ++i) advance(i);
    EXPECT_DOUBLE_EQ(monitor.weight(), 0.0);

    plant = autompc::DynamicBicycleSimulator({0, 0, 0, 1.5}, options);
    for (int i = 0; i < 60; ++i) advance(i);
    ASSERT_GT(monitor.weight(), 0.9);
    monitor.observe({}, std::numeric_limits<double>::quiet_NaN(), {}, {}, {});
    EXPECT_DOUBLE_EQ(monitor.weight(), 0.0);
    for (int i = 0; i < 20; ++i) advance(i);
    EXPECT_DOUBLE_EQ(monitor.weight(), 0.0);
    nominal.dt = 0.1;
    EXPECT_THROW(robotnav::MppiResidualMonitor(nominal, model), std::invalid_argument);
}

TEST(MppiResidual, ChecksBothPhysicalAndLearnedPaths) {
    autompc::SimulationOptions simulation;
    simulation.execution_model = "dynamic_bicycle";
    robotnav::MppiOptions options;
    options.horizon = options.rollouts = 1;
    options.prediction_time = simulation.dt;
    options.residual = robotnav::MppiResidual::load(example);
    const autompc::State start{0, 0, 0, 1};
    const autompc::Control command{1, 0.3};
    const auto trajectory = autompc::makeStraightLine(0, 0, 2, 0, 1, 20);
    robotnav::RolloutSimulator physical(start, simulation.dt, simulation);
    physical.setSteering(0.3);
    auto learned = physical;
    const auto before = physical.step(command);
    const auto after = learned.step(command, options.residual.get());
    EXPECT_GT(std::abs(after.y - before.y), 1e-6);
    EXPECT_DOUBLE_EQ(before.v, after.v);
    robotnav::RolloutSimulator partial(start, simulation.dt, simulation);
    partial.setSteering(0.3);
    const auto mid = partial.step(command, options.residual.get(), 0.5);
    EXPECT_NEAR(mid.y, (before.y + after.y) / 2.0, 1e-12);
    for (const auto blocked : {before.y, mid.y, after.y, 10.0}) {
        EndpointChecker checker(blocked);
        robotnav::MppiLocalPlanner planner(checker, simulation, options);
        for (double weight : {0.0, 0.5, 1.0, -0.1, 1.1}) {
            robotnav::DynamicObstacleContext context;
            context.residual_weight = weight;
            const auto decision = planner.computeCommand(start, 0.3, trajectory, command, context);
            const bool valid = weight >= 0 && weight <= 1 && blocked != before.y &&
                !(weight == 0.5 && blocked == mid.y) && !(weight == 1 && blocked == after.y);
            EXPECT_EQ(decision.feasible, valid);
        }
    }
}

}  // namespace
