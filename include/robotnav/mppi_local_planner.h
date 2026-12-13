#pragma once

#include <cstddef>
#include <limits>
#include <mutex>
#include <vector>

#include "autompc/core/trajectory.h"
#include "autompc/core/types.h"
#include "autompc/simulation/kinematic_bicycle.h"
#include "autoplanner/collision/collision_checker.h"
#include "robotnav/dynamic_obstacle_context.h"
#include "robotnav/rollout_simulator.h"
#include "robotnav/mppi_residual.h"

namespace robotnav {

struct MppiOptions {
    double prediction_time = 1.0;
    int horizon = 20;
    int rollouts = 64;
    double temperature = 0.5;
    double velocity_noise = 0.35;
    double steering_noise = 0.12;
    double trajectory_weight = 1.0;
    double heading_weight = 0.25;
    double velocity_weight = 0.15;
    double control_weight = 0.2;
    double control_rate_weight = 0.1;
    double dynamic_obstacle_weight = 1.0;
    double dynamic_probability_weight = 0.0;
    double dynamic_clearance = 0.5;
    double dynamic_obstacle_margin = 0.0;
    int dynamic_collision_samples = 3;
    unsigned int random_seed = 42;
    bool warm_start = true;
    double warm_start_blend = 0.25;
    bool adaptive_sampling = true;
    double target_effective_sample_ratio = 0.5;
    double sampling_adaptation_gain = 0.1;
    double minimum_noise_scale = 0.5;
    double maximum_noise_scale = 2.0;
    double prediction_stiffness_scale = 1.0;
    std::shared_ptr<const MppiResidual> residual;

    autompc::SimulationOptions predictionOptions(autompc::SimulationOptions simulation) const;
    bool validPrediction(const autompc::SimulationOptions& simulation) const;
};

struct MppiDecision {
    bool feasible = false;
    autompc::Control command;
    double score = 0.0;
    std::size_t feasible_rollouts = 0;
    std::size_t dynamic_collision_rejections = 0;
    double minimum_dynamic_clearance = 0.0;
    bool warm_started = false;
    double effective_sample_size = 0.0;
    double effective_sample_ratio = 0.0;
    double sampling_noise_scale = 1.0;
    double maximum_collision_probability = 0.0;
    std::size_t workspace_allocation_count = 0;
    bool workspace_reused = false;
};

class MppiLocalPlanner {
public:
    MppiLocalPlanner(const autoplanner::CollisionChecker& collision_checker,
                     autompc::SimulationOptions simulation_options,
                     MppiOptions options = {});

    MppiDecision computeCommand(
        const autompc::State& state,
        double current_steering,
        const autompc::Trajectory& trajectory,
        const autompc::Control& nominal_command,
        const DynamicObstacleContext& dynamic_context = {}) const;

    void resetWarmStart();

private:
    struct RolloutResult {
        bool valid = false;
        double cost = 0.0;
        autompc::Control first_command;
        std::size_t dynamic_collision_rejections = 0;
        double minimum_dynamic_clearance =
            std::numeric_limits<double>::infinity();
        double maximum_collision_probability = 0.0;
    };

    const autoplanner::CollisionChecker& collision_checker_;
    autompc::SimulationOptions simulation_options_;
    MppiOptions options_;
    mutable std::mutex warm_start_mutex_;
    mutable std::vector<autompc::Control> previous_optimal_controls_;
    mutable double sampling_noise_scale_ = 1.0;
    mutable std::mutex workspace_mutex_;
    mutable std::vector<autompc::Control> base_controls_;
    mutable std::vector<autompc::Control> sampled_controls_;
    mutable std::vector<RolloutResult> rollout_results_;
    mutable std::vector<autompc::Control> weighted_controls_;
    mutable std::vector<autompc::Control> optimized_controls_;
};

}  // namespace robotnav
