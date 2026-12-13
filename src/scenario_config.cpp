#include "robotnav/scenario_config.h"

#include <stdexcept>

#include "autoplanner/io/config_loader.h"

namespace robotnav {

bool loadScenarioConfig(const std::string& file_path,
                        ScenarioConfig& scenario) {
    autoplanner::io::ConfigLoader loader;
    if (!loader.load(file_path)) return false;

    scenario.map_path = loader.getString("map.path", scenario.map_path);
    scenario.map_resolution = loader.getDouble(
        "map.resolution", scenario.map_resolution);
    scenario.start.x = loader.getInt("start.x", scenario.start.x);
    scenario.start.y = loader.getInt("start.y", scenario.start.y);
    scenario.goal.x = loader.getInt("goal.x", scenario.goal.x);
    scenario.goal.y = loader.getInt("goal.y", scenario.goal.y);

    auto& pipeline = scenario.pipeline;
    pipeline.planner = loader.getString("planner.name", pipeline.planner);
    pipeline.controller = loader.getString("controller.name", pipeline.controller);
    pipeline.footprint = loader.getString(
        "robot.footprint", pipeline.footprint);
    pipeline.smoother = loader.getString(
        "smoothing.name", pipeline.smoother);
    pipeline.local_planner = loader.getString(
        "local_planner.name", pipeline.local_planner);
    pipeline.robot_radius = loader.getDouble(
        "robot.radius", pipeline.robot_radius);
    pipeline.robot_length = loader.getDouble(
        "robot.length", pipeline.robot_length);
    pipeline.robot_width = loader.getDouble(
        "robot.width", pipeline.robot_width);
    pipeline.inflate_map = loader.getBool(
        "robot.inflate", pipeline.inflate_map);
    pipeline.smoothing_iterations = loader.getInt(
        "smoothing.iterations", pipeline.smoothing_iterations);
    pipeline.smoothing_max_curvature = loader.getDouble(
        "smoothing.max_curvature", pipeline.smoothing_max_curvature);
    const int max_steps = loader.getInt(
        "pipeline.max_steps", static_cast<int>(pipeline.max_steps));
    if (max_steps < 0) return false;
    pipeline.max_steps = static_cast<std::size_t>(max_steps);
    pipeline.dynamic_prediction_risk_weight = loader.getDouble(
        "dynamic_prediction.risk_weight",
        pipeline.dynamic_prediction_risk_weight);
    pipeline.dynamic_prediction_risk_clearance = loader.getDouble(
        "dynamic_prediction.risk_clearance",
        pipeline.dynamic_prediction_risk_clearance);

    pipeline.planner_options.allow_diagonal = loader.getBool(
        "planner.allow_diagonal", pipeline.planner_options.allow_diagonal);
    pipeline.planner_options.heuristic_weight = loader.getDouble(
        "planner.heuristic_weight", pipeline.planner_options.heuristic_weight);
    pipeline.planner_options.weighted_astar_weight = loader.getDouble(
        "planner.weighted_astar_weight",
        pipeline.planner_options.weighted_astar_weight);
    pipeline.planner_options.obstacle_weight = loader.getDouble(
        "planner.obstacle_weight", pipeline.planner_options.obstacle_weight);
    pipeline.planner_options.turning_weight = loader.getDouble(
        "planner.turning_weight", pipeline.planner_options.turning_weight);
    pipeline.planner_options.max_iterations = loader.getInt(
        "planner.max_iterations", pipeline.planner_options.max_iterations);
    pipeline.planner_options.step_size = loader.getDouble(
        "planner.step_size",
        loader.getDouble("hybrid_astar.step_size",
                         pipeline.planner_options.step_size));
    pipeline.planner_options.turning_radius = loader.getDouble(
        "planner.turning_radius",
        loader.getDouble("hybrid_astar.turning_radius",
                         pipeline.planner_options.turning_radius));
    pipeline.planner_options.angle_bins = loader.getInt(
        "planner.angle_bins",
        loader.getInt("hybrid_astar.angle_bins",
                      pipeline.planner_options.angle_bins));
    pipeline.planner_options.allow_reverse = loader.getBool(
        "planner.allow_reverse", pipeline.planner_options.allow_reverse);
    pipeline.planner_options.reverse_penalty = loader.getDouble(
        "planner.reverse_penalty", pipeline.planner_options.reverse_penalty);
    pipeline.planner_options.collision_check_resolution = loader.getDouble(
        "planner.collision_check_resolution",
        pipeline.planner_options.collision_check_resolution);

    pipeline.trajectory_options.sample_spacing = loader.getDouble(
        "trajectory.sample_spacing", pipeline.trajectory_options.sample_spacing);
    pipeline.trajectory_options.target_velocity = loader.getDouble(
        "trajectory.target_velocity", pipeline.trajectory_options.target_velocity);
    pipeline.trajectory_options.max_velocity = loader.getDouble(
        "trajectory.max_velocity", pipeline.trajectory_options.max_velocity);
    pipeline.trajectory_options.max_acceleration = loader.getDouble(
        "trajectory.max_acceleration",
        pipeline.trajectory_options.max_acceleration);
    pipeline.trajectory_options.max_deceleration = loader.getDouble(
        "trajectory.max_deceleration",
        pipeline.trajectory_options.max_deceleration);
    pipeline.trajectory_options.max_lateral_acceleration = loader.getDouble(
        "trajectory.max_lateral_acceleration",
        pipeline.trajectory_options.max_lateral_acceleration);
    pipeline.trajectory_options.allow_reverse = loader.getBool(
        "trajectory.allow_reverse", pipeline.trajectory_options.allow_reverse);
    pipeline.trajectory_options.max_reverse_velocity = loader.getDouble(
        "trajectory.max_reverse_velocity",
        pipeline.trajectory_options.max_reverse_velocity);
    pipeline.trajectory_options.max_curvature = loader.getDouble(
        "trajectory.max_curvature", pipeline.trajectory_options.max_curvature);
    pipeline.enforce_kinematic_constraints = loader.getBool(
        "trajectory.enforce_kinematic_constraints",
        pipeline.enforce_kinematic_constraints);

    pipeline.execution_model = loader.getString(
        "simulation.execution_model", pipeline.execution_model);
    pipeline.simulation_options.dt = loader.getDouble(
        "simulation.dt", pipeline.simulation_options.dt);
    pipeline.simulation_options.wheelbase = loader.getDouble(
        "simulation.wheelbase", pipeline.simulation_options.wheelbase);
    pipeline.simulation_options.max_velocity = loader.getDouble(
        "simulation.max_velocity", pipeline.simulation_options.max_velocity);
    pipeline.simulation_options.allow_reverse = loader.getBool(
        "simulation.allow_reverse", pipeline.simulation_options.allow_reverse);
    pipeline.simulation_options.max_reverse_velocity = loader.getDouble(
        "simulation.max_reverse_velocity",
        pipeline.simulation_options.max_reverse_velocity);
    pipeline.simulation_options.max_acceleration = loader.getDouble(
        "simulation.max_acceleration",
        pipeline.simulation_options.max_acceleration);
    pipeline.simulation_options.max_deceleration = loader.getDouble(
        "simulation.max_deceleration",
        pipeline.simulation_options.max_deceleration);
    pipeline.simulation_options.max_steering = loader.getDouble(
        "simulation.max_steering", pipeline.simulation_options.max_steering);
    pipeline.simulation_options.max_steering_rate = loader.getDouble(
        "simulation.max_steering_rate",
        pipeline.simulation_options.max_steering_rate);
    pipeline.dynamic_bicycle_options.front_axle = loader.getDouble(
        "simulation.front_axle", pipeline.dynamic_bicycle_options.front_axle);
    pipeline.dynamic_bicycle_options.rear_axle = loader.getDouble(
        "simulation.rear_axle", pipeline.dynamic_bicycle_options.rear_axle);
    pipeline.dynamic_bicycle_options.mass = loader.getDouble(
        "simulation.mass", pipeline.dynamic_bicycle_options.mass);
    pipeline.dynamic_bicycle_options.yaw_inertia = loader.getDouble(
        "simulation.yaw_inertia", pipeline.dynamic_bicycle_options.yaw_inertia);
    pipeline.dynamic_bicycle_options.front_cornering_stiffness = loader.getDouble(
        "simulation.front_cornering_stiffness",
        pipeline.dynamic_bicycle_options.front_cornering_stiffness);
    pipeline.dynamic_bicycle_options.rear_cornering_stiffness = loader.getDouble(
        "simulation.rear_cornering_stiffness",
        pipeline.dynamic_bicycle_options.rear_cornering_stiffness);

    pipeline.dwa_options.prediction_time = loader.getDouble(
        "local_planner.dwa.prediction_time",
        pipeline.dwa_options.prediction_time);
    pipeline.dwa_options.velocity_samples = loader.getInt(
        "local_planner.dwa.velocity_samples",
        pipeline.dwa_options.velocity_samples);
    pipeline.dwa_options.steering_samples = loader.getInt(
        "local_planner.dwa.steering_samples",
        pipeline.dwa_options.steering_samples);
    pipeline.dwa_options.trajectory_weight = loader.getDouble(
        "local_planner.dwa.trajectory_weight",
        pipeline.dwa_options.trajectory_weight);
    pipeline.dwa_options.heading_weight = loader.getDouble(
        "local_planner.dwa.heading_weight",
        pipeline.dwa_options.heading_weight);
    pipeline.dwa_options.speed_weight = loader.getDouble(
        "local_planner.dwa.speed_weight",
        pipeline.dwa_options.speed_weight);
    pipeline.dwa_options.command_weight = loader.getDouble(
        "local_planner.dwa.command_weight",
        pipeline.dwa_options.command_weight);
    pipeline.dwa_options.dynamic_obstacle_margin = loader.getDouble(
        "local_planner.dwa.dynamic_obstacle_margin",
        pipeline.dwa_options.dynamic_obstacle_margin);
    pipeline.dwa_options.dynamic_collision_samples = loader.getInt(
        "local_planner.dwa.dynamic_collision_samples",
        pipeline.dwa_options.dynamic_collision_samples);

    pipeline.adaptive_mppi_residual = loader.getBool(
        "local_planner.mppi.adaptive_residual", false);
    pipeline.mppi_options.prediction_stiffness_scale = loader.getDouble(
        "local_planner.mppi.prediction_stiffness_scale", 1.0);
    const auto residual_path = loader.getString("local_planner.mppi.residual_model", "");
    try {
        pipeline.mppi_options.residual = residual_path.empty()
            ? nullptr : MppiResidual::load(residual_path);
    } catch (const std::invalid_argument&) {
        return false;
    }
    pipeline.mppi_options.prediction_time = loader.getDouble(
        "local_planner.mppi.prediction_time",
        pipeline.mppi_options.prediction_time);
    pipeline.mppi_options.horizon = loader.getInt(
        "local_planner.mppi.horizon", pipeline.mppi_options.horizon);
    pipeline.mppi_options.rollouts = loader.getInt(
        "local_planner.mppi.rollouts", pipeline.mppi_options.rollouts);
    pipeline.mppi_options.temperature = loader.getDouble(
        "local_planner.mppi.temperature", pipeline.mppi_options.temperature);
    pipeline.mppi_options.velocity_noise = loader.getDouble(
        "local_planner.mppi.velocity_noise",
        pipeline.mppi_options.velocity_noise);
    pipeline.mppi_options.steering_noise = loader.getDouble(
        "local_planner.mppi.steering_noise",
        pipeline.mppi_options.steering_noise);
    pipeline.mppi_options.trajectory_weight = loader.getDouble(
        "local_planner.mppi.trajectory_weight",
        pipeline.mppi_options.trajectory_weight);
    pipeline.mppi_options.heading_weight = loader.getDouble(
        "local_planner.mppi.heading_weight",
        pipeline.mppi_options.heading_weight);
    pipeline.mppi_options.velocity_weight = loader.getDouble(
        "local_planner.mppi.velocity_weight",
        pipeline.mppi_options.velocity_weight);
    pipeline.mppi_options.control_weight = loader.getDouble(
        "local_planner.mppi.control_weight",
        pipeline.mppi_options.control_weight);
    pipeline.mppi_options.control_rate_weight = loader.getDouble(
        "local_planner.mppi.control_rate_weight",
        pipeline.mppi_options.control_rate_weight);
    pipeline.mppi_options.dynamic_obstacle_weight = loader.getDouble(
        "local_planner.mppi.dynamic_obstacle_weight",
        pipeline.mppi_options.dynamic_obstacle_weight);
    pipeline.mppi_options.dynamic_probability_weight = loader.getDouble(
        "local_planner.mppi.dynamic_probability_weight",
        pipeline.mppi_options.dynamic_probability_weight);
    pipeline.mppi_options.dynamic_clearance = loader.getDouble(
        "local_planner.mppi.dynamic_clearance",
        pipeline.mppi_options.dynamic_clearance);
    pipeline.mppi_options.dynamic_obstacle_margin = loader.getDouble(
        "local_planner.mppi.dynamic_obstacle_margin",
        pipeline.mppi_options.dynamic_obstacle_margin);
    pipeline.mppi_options.dynamic_collision_samples = loader.getInt(
        "local_planner.mppi.dynamic_collision_samples",
        pipeline.mppi_options.dynamic_collision_samples);
    pipeline.mppi_options.warm_start = loader.getBool(
        "local_planner.mppi.warm_start",
        pipeline.mppi_options.warm_start);
    pipeline.mppi_options.warm_start_blend = loader.getDouble(
        "local_planner.mppi.warm_start_blend",
        pipeline.mppi_options.warm_start_blend);
    pipeline.mppi_options.adaptive_sampling = loader.getBool(
        "local_planner.mppi.adaptive_sampling",
        pipeline.mppi_options.adaptive_sampling);
    pipeline.mppi_options.target_effective_sample_ratio = loader.getDouble(
        "local_planner.mppi.target_effective_sample_ratio",
        pipeline.mppi_options.target_effective_sample_ratio);
    pipeline.mppi_options.sampling_adaptation_gain = loader.getDouble(
        "local_planner.mppi.sampling_adaptation_gain",
        pipeline.mppi_options.sampling_adaptation_gain);
    pipeline.mppi_options.minimum_noise_scale = loader.getDouble(
        "local_planner.mppi.minimum_noise_scale",
        pipeline.mppi_options.minimum_noise_scale);
    pipeline.mppi_options.maximum_noise_scale = loader.getDouble(
        "local_planner.mppi.maximum_noise_scale",
        pipeline.mppi_options.maximum_noise_scale);
    const int mppi_seed = loader.getInt(
        "local_planner.mppi.random_seed",
        static_cast<int>(pipeline.mppi_options.random_seed));
    if (mppi_seed >= 0) {
        pipeline.mppi_options.random_seed = static_cast<unsigned int>(mppi_seed);
    }

    pipeline.safety_options.goal_tolerance = loader.getDouble(
        "safety.goal_tolerance", pipeline.safety_options.goal_tolerance);
    pipeline.safety_options.max_cross_track_error = loader.getDouble(
        "safety.max_cross_track_error",
        pipeline.safety_options.max_cross_track_error);
    pipeline.safety_options.max_velocity = loader.getDouble(
        "safety.max_velocity", pipeline.simulation_options.max_velocity);
    pipeline.safety_options.max_steering = loader.getDouble(
        "safety.max_steering", pipeline.simulation_options.max_steering);
    pipeline.safety_options.enforce_collision = loader.getBool(
        "safety.enforce_collision", pipeline.safety_options.enforce_collision);
    return true;
}

}  // namespace robotnav
