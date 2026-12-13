#pragma once

#include <cstddef>
#include <string>

#include "autompc/simulation/kinematic_bicycle.h"
#include "autompc/simulation/dynamic_bicycle.h"
#include "autompc/trajectory/trajectory_generator.h"
#include "autoplanner/core/planner_factory.h"
#include "robotnav/dwa_local_planner.h"
#include "robotnav/mppi_local_planner.h"
#include "robotnav/safety_supervisor.h"

namespace robotnav {

// Configuration shared by the standalone C++ navigation pipeline and its
// Python/CLI callers. The pipeline intentionally keeps all numerical work in
// the existing AutoPlanner and AutoMPC libraries.
struct PipelineConfig {
    std::string execution_model = "kinematic_bicycle";
    std::string planner = "astar";
    std::string controller = "stanley";
    std::string footprint = "point";
    std::string smoother = "none";
    std::string local_planner = "none";

    double robot_radius = 0.0;
    double robot_length = 0.0;
    double robot_width = 0.0;
    bool inflate_map = false;
    int smoothing_iterations = 100;
    double smoothing_max_curvature = 0.5;
    bool enforce_kinematic_constraints = false;

    autoplanner::PlannerFactoryOptions planner_options;
    autompc::TrajectoryOptions trajectory_options;
    autompc::SimulationOptions simulation_options;
    autompc::DynamicBicycleOptions dynamic_bicycle_options;
    SafetyOptions safety_options;
    DwaOptions dwa_options;
    MppiOptions mppi_options;

    // Optional risk-aware cost used by the dynamic Space-Time A* planner.
    // Zero preserves hard-collision-only planning.
    double dynamic_prediction_risk_weight = 0.0;
    double dynamic_prediction_risk_clearance = 0.0;

    std::size_t max_steps = 2000;
    bool adaptive_mppi_residual = false;
};

}  // namespace robotnav
