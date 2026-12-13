#include "robotnav/dynamic_navigation_pipeline.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <utility>
#include <variant>

#include "autompc/simulation/dynamic_bicycle.h"
#include "autompc/simulation/kinematic_bicycle.h"
#include "autompc/trajectory/trajectory_generator.h"
#include "autoplanner/collision/footprint_collision_checker.h"
#include "autoplanner/collision/grid_collision_checker.h"
#include "autoplanner/core/grid_map.h"
#include "autoplanner/core/path.h"
#include "autoplanner/costmap/costmap_2d.h"
#include "autoplanner/planners/graph_search/astar.h"
#include "autoplanner/planners/graph_search/dstar_lite.h"
#include "autoplanner/smoothing/smoother_factory.h"
#include "robotnav/component_catalog.h"
#include "robotnav/local_planner_registry.h"
#include "robotnav/safety_supervisor.h"
#include "robotnav/space_time_astar.h"
#include "robotnav/trajectory_controller.h"

namespace robotnav {
namespace {

using RuntimeSimulator = BicycleSimulator;

autompc::DynamicBicycleOptions dynamicOptionsFor(
    const PipelineConfig& config) {
    auto options = config.dynamic_bicycle_options;
    options.dt = config.simulation_options.dt;
    options.wheelbase = config.simulation_options.wheelbase;
    options.max_velocity = config.simulation_options.max_velocity;
    options.max_acceleration = config.simulation_options.max_acceleration;
    options.max_deceleration = config.simulation_options.max_deceleration;
    options.max_steering = config.simulation_options.max_steering;
    options.max_steering_rate = config.simulation_options.max_steering_rate;
    options.allow_reverse = config.simulation_options.allow_reverse;
    options.max_reverse_velocity = config.simulation_options.max_reverse_velocity;
    return options;
}

bool validDynamicOptions(const autompc::DynamicBicycleOptions& options) {
    return std::isfinite(options.dt) && options.dt > 0.0 &&
           std::isfinite(options.wheelbase) && options.wheelbase > 0.0 &&
           std::isfinite(options.front_axle) && options.front_axle > 0.0 &&
           std::isfinite(options.rear_axle) && options.rear_axle > 0.0 &&
           std::abs(options.front_axle + options.rear_axle -
                    options.wheelbase) <= 1e-6 &&
           std::isfinite(options.mass) && options.mass > 0.0 &&
           std::isfinite(options.yaw_inertia) && options.yaw_inertia > 0.0 &&
           std::isfinite(options.front_cornering_stiffness) &&
           options.front_cornering_stiffness >= 0.0 &&
           std::isfinite(options.rear_cornering_stiffness) &&
           options.rear_cornering_stiffness >= 0.0;
}

double simulatorSteering(const RuntimeSimulator& simulator) {
    return std::visit([](const auto& value) { return value.steering(); },
                      simulator);
}

struct PreparedGeometry {
    autoplanner::GridMap planning_map;
    autoplanner::RobotFootprint footprint;
    double circumscribed_radius = 0.0;
    std::unique_ptr<autoplanner::CollisionChecker> checker;
};

double configuredMaxCurvature(const PipelineConfig& config) {
    const double configured = config.trajectory_options.max_curvature;
    if (!config.enforce_kinematic_constraints) return configured;
    if (!std::isfinite(config.simulation_options.wheelbase) ||
        config.simulation_options.wheelbase <= 0.0 ||
        !std::isfinite(config.simulation_options.max_steering) ||
        config.simulation_options.max_steering < 0.0) {
        return -1.0;
    }
    const double vehicle_limit = std::tan(
        config.simulation_options.max_steering) /
        config.simulation_options.wheelbase;
    if (!std::isfinite(vehicle_limit) || vehicle_limit <= 0.0) return -1.0;
    return configured > 0.0 ? std::min(configured, vehicle_limit)
                            : vehicle_limit;
}

void refreshGeometryMap(const autoplanner::GridMap& map,
                        const PipelineConfig& config,
                        PreparedGeometry& geometry) {
    geometry.planning_map = map;
    if ((config.inflate_map || config.footprint != "point") &&
        geometry.circumscribed_radius > 0.0) {
        geometry.planning_map.inflateObstacles(
            geometry.circumscribed_radius);
    }

    if (config.footprint == "point") {
        geometry.checker =
            std::make_unique<autoplanner::GridCollisionChecker>(map);
    } else {
        geometry.checker =
            std::make_unique<autoplanner::FootprintCollisionChecker>(
                map, geometry.footprint);
    }
}

bool configureGeometry(const autoplanner::GridMap& map,
                       const PipelineConfig& config,
                       PreparedGeometry& geometry,
                       std::string& error) {
    geometry.circumscribed_radius = 0.0;
    if (config.footprint == "point") {
        geometry.footprint = autoplanner::RobotFootprint::circle(0.0);
    } else if (config.footprint == "circle" &&
               std::isfinite(config.robot_radius) &&
               config.robot_radius > 0.0) {
        geometry.footprint = autoplanner::RobotFootprint::circle(
            config.robot_radius);
        geometry.circumscribed_radius = config.robot_radius;
    } else if (config.footprint == "rectangle" &&
               std::isfinite(config.robot_length) &&
               std::isfinite(config.robot_width) &&
               config.robot_length > 0.0 && config.robot_width > 0.0) {
        geometry.footprint = autoplanner::RobotFootprint::rectangle(
            config.robot_length, config.robot_width);
        geometry.circumscribed_radius = std::hypot(
            0.5 * config.robot_length, 0.5 * config.robot_width);
    } else {
        error = "invalid robot footprint configuration";
        return false;
    }

    refreshGeometryMap(map, config, geometry);
    return true;
}

std::vector<autoplanner::Pose2d> makePoses(
    const autoplanner::Path2d& path) {
    std::vector<autoplanner::Pose2d> poses;
    poses.reserve(path.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
        const std::size_t next = std::min(i + 1, path.size() - 1);
        const std::size_t previous = i == 0 ? i : i - 1;
        poses.push_back({
            path[i].x, path[i].y,
            std::atan2(path[next].y - path[previous].y,
                       path[next].x - path[previous].x)});
    }
    return poses;
}

bool pathIsValid(const autoplanner::CollisionChecker& checker,
                 const std::string& footprint,
                 const autoplanner::Path2d& path) {
    if (footprint == "point") return checker.isPathValid(path);
    return checker.isPosePathValid(makePoses(path));
}

bool preparePath(const autoplanner::GridMap& map,
                 const PipelineConfig& config,
                 double max_curvature,
                 PreparedGeometry& geometry,
                 autoplanner::Path2d& path,
                 std::string& error) {
    if (!pathIsValid(*geometry.checker, config.footprint, path)) {
        error = "planned path failed footprint collision validation";
        return false;
    }
    if (config.smoother == "none") return true;
    if (!autoplanner::SmootherRegistry::instance().contains(config.smoother) ||
        config.smoothing_iterations < 0 ||
        (config.smoother == "curvature" &&
         config.smoothing_max_curvature <= 0.0)) {
        error = "unsupported path smoother configuration";
        return false;
    }

    std::unique_ptr<autoplanner::CollisionChecker> smoothing_checker;
    autoplanner::CollisionChecker* checker_for_smoothing =
        geometry.checker.get();
    if (config.footprint == "rectangle") {
        smoothing_checker =
            std::make_unique<autoplanner::FootprintCollisionChecker>(
                map,
                autoplanner::RobotFootprint::circle(
                    geometry.circumscribed_radius));
        checker_for_smoothing = smoothing_checker.get();
    }
    const double smoothing_curvature = max_curvature > 0.0
        ? std::min(config.smoothing_max_curvature, max_curvature)
        : config.smoothing_max_curvature;
    const autoplanner::SmootherFactoryOptions smoother_options{
        config.smoothing_iterations, smoothing_curvature};
    auto smoother = autoplanner::createSmoother(
        config.smoother, *checker_for_smoothing, smoother_options);
    if (!smoother) {
        error = "failed to create path smoother: " + config.smoother;
        return false;
    }
    path = smoother->smooth(path);
    if (!pathIsValid(*geometry.checker, config.footprint, path)) {
        error = "smoothed path failed footprint collision validation";
        return false;
    }
    return true;
}

autompc::Trajectory makeTrajectory(const autoplanner::Path2d& path,
                                   const PipelineConfig& config,
                                   double max_curvature) {
    autompc::Waypoints waypoints;
    waypoints.reserve(path.size());
    for (const auto& point : path) {
        waypoints.push_back({point.x, point.y});
    }
    auto options = config.trajectory_options;
    options.max_curvature = max_curvature;
    return autompc::generateTrajectory(waypoints, options);
}

autompc::TrajectoryPoint closestReference(
    const autompc::Trajectory& trajectory,
    const autompc::State& state) {
    autompc::TrajectoryPoint best = trajectory.front();
    double best_distance = std::numeric_limits<double>::max();
    for (const auto& point : trajectory) {
        const double distance = std::hypot(
            point.x - state.x, point.y - state.y);
        if (distance < best_distance) {
            best_distance = distance;
            best = point;
        }
    }
    return best;
}

double crossTrackError(const autompc::State& state,
                       const autompc::TrajectoryPoint& reference) {
    return std::hypot(reference.x - state.x, reference.y - state.y);
}

autoplanner::Point2i stateCell(const autompc::State& state,
                               const autoplanner::GridMap& map) {
    return {
        std::clamp(static_cast<int>(std::lround(state.x)), 0,
                   std::max(0, map.width() - 1)),
        std::clamp(static_cast<int>(std::lround(state.y)), 0,
                   std::max(0, map.height() - 1))};
}

bool alreadyPlaced(const std::vector<autoplanner::Point2i>& placed,
                   int x, int y) {
    return std::any_of(placed.begin(), placed.end(),
                       [x, y](const autoplanner::Point2i& point) {
                           return point.x == x && point.y == y;
                       });
}

bool sameCell(const autoplanner::Point2i& left,
              const autoplanner::Point2i& right) {
    return left.x == right.x && left.y == right.y;
}

bool isActiveMapState(const autoplanner::GridMap& map,
                      const autompc::State& state) {
    return map.isFree(static_cast<int>(std::floor(state.x)),
                      static_cast<int>(std::floor(state.y)));
}

bool containsCell(const std::vector<autoplanner::Point2i>& cells,
                  const autoplanner::Point2i& cell) {
    return std::any_of(cells.begin(), cells.end(),
                       [&cell](const autoplanner::Point2i& candidate) {
                           return sameCell(candidate, cell);
                       });
}

bool insertObstacleAhead(autoplanner::GridMap& map,
                         const autoplanner::Path2d& path,
                         const autompc::State& state,
                         const autoplanner::Point2i& goal,
                         bool allow_diagonal,
                         std::size_t ahead,
                         std::size_t margin_cells,
                         std::vector<autoplanner::Point2i>& placed,
                         autoplanner::Point2i& obstacle) {
    if (path.size() < 2) return false;
    std::vector<autoplanner::Point2d> samples;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto& previous = path[i - 1];
        const auto& current = path[i];
        const double distance = std::hypot(
            current.x - previous.x, current.y - previous.y);
        const int count = std::max(1, static_cast<int>(std::ceil(distance)));
        for (int step = 0; step < count; ++step) {
            const double t = static_cast<double>(step) /
                static_cast<double>(count);
            samples.push_back({
                previous.x + t * (current.x - previous.x),
                previous.y + t * (current.y - previous.y)});
        }
    }
    samples.push_back(path.back());
    if (samples.empty()) return false;

    std::size_t closest = 0;
    double best_distance = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const double distance = std::hypot(
            samples[i].x - state.x, samples[i].y - state.y);
        if (distance < best_distance) {
            best_distance = distance;
            closest = i;
        }
    }
    const std::size_t first = std::min(closest + ahead, samples.size() - 1);
    for (std::size_t index = first; index < samples.size(); ++index) {
        const int x = static_cast<int>(std::lround(samples[index].x));
        const int y = static_cast<int>(std::lround(samples[index].y));
        if ((x != goal.x || y != goal.y) && map.isInside(x, y) &&
            map.isFree(x, y) &&
            !alreadyPlaced(placed, x, y)) {
            std::vector<autoplanner::Point2i> added;
            const int margin = static_cast<int>(margin_cells);
            for (int dy = -margin; dy <= margin; ++dy) {
                for (int dx = -margin; dx <= margin; ++dx) {
                    const int candidate_x = x + dx;
                    const int candidate_y = y + dy;
                    if (!map.isInside(candidate_x, candidate_y) ||
                        (candidate_x == goal.x && candidate_y == goal.y) ||
                        !map.isFree(candidate_x, candidate_y)) {
                        continue;
                    }
                    map.setOccupied(candidate_x, candidate_y, true);
                    added.push_back({candidate_x, candidate_y});
                }
            }
            const auto current = stateCell(state, map);
            autoplanner::AStarPlanner reachability_check(allow_diagonal);
            const auto check = reachability_check.plan(map, current, goal);
            if (!check.success) {
                for (const auto& cell : added) {
                    map.setOccupied(cell.x, cell.y, false);
                }
                continue;
            }
            obstacle = {x, y};
            placed.push_back(obstacle);
            return true;
        }
    }
    return false;
}

std::string escapeJsonString(const std::string& value) {
    std::string escaped;
    for (const char character : value) {
        if (character == '"') escaped += "\\\"";
        else if (character == '\\') escaped += "\\\\";
        else escaped += character;
    }
    return escaped;
}

void writeJsonNumber(std::ofstream& output, double value) {
    if (std::isfinite(value)) output << value;
    else output << "null";
}

double percentile(std::vector<double> values, double quantile) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const double index = quantile * static_cast<double>(values.size() - 1);
    const auto lower = static_cast<std::size_t>(std::floor(index));
    const auto upper = static_cast<std::size_t>(std::ceil(index));
    const double fraction = index - static_cast<double>(lower);
    return values[lower] + fraction * (values[upper] - values[lower]);
}

}  // namespace

DynamicPipelineResult DynamicNavigationPipeline::run(
    const autoplanner::GridMap& map,
    const autoplanner::Point2i& start,
    const autoplanner::Point2i& goal,
    const DynamicPipelineConfig& config) const {
    DynamicPipelineResult result;
    result.metrics.status = StatusCode::InternalError;
    result.metrics.footprint = config.pipeline.footprint;
    result.metrics.smoother = config.pipeline.smoother;
    result.metrics.local_planner = config.pipeline.local_planner;
    result.metrics.frames_requested = config.frames;
    result.metrics.prediction_risk_weight =
        config.pipeline.dynamic_prediction_risk_weight;
    result.metrics.prediction_risk_clearance =
        config.pipeline.dynamic_prediction_risk_clearance;

    NavigationState navigation_state = NavigationState::Initializing;
    double time = 0.0;
    auto transitionTo = [&](NavigationState next, const std::string& reason,
                            std::size_t frame = 0,
                            std::size_t step = 0) {
        if (navigation_state != next) {
            result.state_transitions.push_back({
                frame, step, time, navigation_state, next, reason});
            navigation_state = next;
            ++result.metrics.state_transition_count;
        }
        result.metrics.final_state = navigation_state;
    };

    std::vector<double> compute_latency_samples;
    auto finalizeMetrics = [&]() {
        result.metrics.compute_latency_samples =
            compute_latency_samples.size();
        result.metrics.compute_latency_p50_ms = percentile(
            compute_latency_samples, 0.50);
        result.metrics.compute_latency_p95_ms = percentile(
            compute_latency_samples, 0.95);
        result.metrics.compute_latency_p99_ms = percentile(
            compute_latency_samples, 0.99);
    };

    auto fail = [&result, &transitionTo, &finalizeMetrics](
                    StatusCode status, const std::string& message) {
        transitionTo(result.metrics.safe_stop
                         ? NavigationState::SafeStop
                         : NavigationState::Failed,
                     message);
        result.metrics.status = status;
        result.message = message;
        finalizeMetrics();
        return result;
    };

    const auto component_selection = validateComponentSelection(
        config.pipeline, true);
    if (!component_selection.valid) {
        return fail(StatusCode::InvalidConfiguration,
                    component_selection.message);
    }

    if (map.isEmpty() || config.frames == 0 ||
        config.steps_per_frame == 0 || config.pipeline.max_steps == 0 ||
        !std::isfinite(config.pipeline.simulation_options.dt) ||
        config.pipeline.simulation_options.dt <= 0.0 ||
        config.recovery_stop_steps == 0) {
        return fail(StatusCode::InvalidConfiguration,
                    "dynamic pipeline configuration is invalid");
    }
    if (config.pipeline.execution_model != "kinematic_bicycle" &&
        config.pipeline.execution_model != "dynamic_bicycle") {
        return fail(StatusCode::InvalidConfiguration,
                    "unsupported execution model: " +
                        config.pipeline.execution_model);
    }
    if (config.pipeline.execution_model == "dynamic_bicycle" &&
        !validDynamicOptions(dynamicOptionsFor(config.pipeline))) {
        return fail(StatusCode::InvalidConfiguration,
                    "dynamic bicycle parameters are invalid");
    }
    if (!std::isfinite(config.pipeline.trajectory_options.max_curvature) ||
        config.pipeline.trajectory_options.max_curvature < 0.0) {
        return fail(StatusCode::InvalidConfiguration,
                    "trajectory curvature limit is invalid");
    }
    const double max_trajectory_curvature = configuredMaxCurvature(
        config.pipeline);
    if (max_trajectory_curvature < 0.0) {
        return fail(StatusCode::InvalidConfiguration,
                    "kinematic vehicle constraints are invalid");
    }
    for (const auto& obstacle : config.moving_obstacles) {
        if (!isValidMovingObstacle(obstacle)) {
            return fail(StatusCode::InvalidConfiguration,
                        "moving obstacle prediction is invalid");
        }
    }
    if (config.pipeline.local_planner != "none" &&
        !LocalPlannerRegistry::instance().contains(
            config.pipeline.local_planner)) {
        return fail(StatusCode::InvalidConfiguration,
                    "unsupported local planner: " +
                        config.pipeline.local_planner);
    }
    if (config.pipeline.local_planner == "dwa" &&
        (config.pipeline.dwa_options.prediction_time <= 0.0 ||
         config.pipeline.dwa_options.velocity_samples <= 0 ||
         config.pipeline.dwa_options.steering_samples <= 0 ||
         config.pipeline.dwa_options.dynamic_collision_samples <= 0 ||
         !std::isfinite(config.pipeline.dwa_options.dynamic_obstacle_margin) ||
         config.pipeline.dwa_options.dynamic_obstacle_margin < 0.0)) {
        return fail(StatusCode::InvalidConfiguration,
                    "invalid DWA local planner configuration");
    }
    if (config.pipeline.local_planner == "mppi" &&
        (config.pipeline.mppi_options.prediction_time <= 0.0 ||
         config.pipeline.mppi_options.horizon <= 0 ||
         config.pipeline.mppi_options.rollouts <= 0 ||
         !std::isfinite(config.pipeline.mppi_options.temperature) ||
         config.pipeline.mppi_options.temperature <= 0.0 ||
         !std::isfinite(config.pipeline.mppi_options.velocity_noise) ||
         config.pipeline.mppi_options.velocity_noise < 0.0 ||
         !std::isfinite(config.pipeline.mppi_options.steering_noise) ||
         config.pipeline.mppi_options.steering_noise < 0.0 ||
         config.pipeline.mppi_options.dynamic_collision_samples <= 0 ||
         !std::isfinite(config.pipeline.mppi_options.dynamic_clearance) ||
         config.pipeline.mppi_options.dynamic_clearance < 0.0 ||
         !std::isfinite(
             config.pipeline.mppi_options.dynamic_probability_weight) ||
         config.pipeline.mppi_options.dynamic_probability_weight < 0.0 ||
         !std::isfinite(
             config.pipeline.mppi_options.dynamic_obstacle_margin) ||
         config.pipeline.mppi_options.dynamic_obstacle_margin < 0.0 ||
         !std::isfinite(config.pipeline.mppi_options.warm_start_blend) ||
         config.pipeline.mppi_options.warm_start_blend < 0.0 ||
         config.pipeline.mppi_options.warm_start_blend > 1.0 ||
         !std::isfinite(
             config.pipeline.mppi_options.target_effective_sample_ratio) ||
         config.pipeline.mppi_options.target_effective_sample_ratio <= 0.0 ||
         config.pipeline.mppi_options.target_effective_sample_ratio > 1.0 ||
         !std::isfinite(
             config.pipeline.mppi_options.sampling_adaptation_gain) ||
         config.pipeline.mppi_options.sampling_adaptation_gain < 0.0 ||
         !std::isfinite(config.pipeline.mppi_options.minimum_noise_scale) ||
         config.pipeline.mppi_options.minimum_noise_scale <= 0.0 ||
         !std::isfinite(config.pipeline.mppi_options.maximum_noise_scale) ||
         config.pipeline.mppi_options.maximum_noise_scale <
             config.pipeline.mppi_options.minimum_noise_scale)) {
        return fail(StatusCode::InvalidConfiguration,
                    "invalid MPPI local planner configuration");
    }
    if (!std::isfinite(config.pipeline.dynamic_prediction_risk_weight) ||
        config.pipeline.dynamic_prediction_risk_weight < 0.0 ||
        !std::isfinite(config.pipeline.dynamic_prediction_risk_clearance) ||
        config.pipeline.dynamic_prediction_risk_clearance < 0.0) {
        return fail(StatusCode::InvalidConfiguration,
                    "invalid dynamic prediction risk configuration");
    }
    const double local_dynamic_margin =
        config.pipeline.local_planner == "mppi"
            ? config.pipeline.mppi_options.dynamic_obstacle_margin
            : config.pipeline.dwa_options.dynamic_obstacle_margin;
    const bool use_space_time_astar =
        config.pipeline.planner == "space_time_astar";
    if (use_space_time_astar && config.prediction_horizon_frames == 0) {
        return fail(StatusCode::InvalidConfiguration,
                    "space-time planner prediction horizon is invalid");
    }
    if (!map.isFree(start.x, start.y)) {
        return fail(StatusCode::InvalidStart, "start cell is invalid");
    }
    if (!map.isFree(goal.x, goal.y)) {
        return fail(StatusCode::InvalidGoal, "goal cell is invalid");
    }
    const double frame_period_seconds =
        static_cast<double>(config.steps_per_frame) *
        config.pipeline.simulation_options.dt;
    if (!std::isfinite(frame_period_seconds) ||
        frame_period_seconds <= 0.0) {
        return fail(StatusCode::InvalidConfiguration,
                    "dynamic pipeline time base is invalid");
    }

    autoplanner::GridMap dynamic_map = map;
    PreparedGeometry geometry;
    std::string error;
    if (!configureGeometry(dynamic_map, config.pipeline, geometry, error)) {
        return fail(StatusCode::InvalidConfiguration, error);
    }
    if (!geometry.planning_map.isFree(start.x, start.y) ||
        !geometry.planning_map.isFree(goal.x, goal.y)) {
        return fail(StatusCode::InvalidConfiguration,
                    "footprint makes start or goal invalid");
    }

    autoplanner::DStarLitePlanner dstar(
        config.pipeline.planner_options.allow_diagonal);
    autoplanner::AStarPlanner astar(
        config.pipeline.planner_options.allow_diagonal);
    SpaceTimeAStarPlanner space_time_astar({
        config.pipeline.planner_options.allow_diagonal,
        true,
        config.prediction_horizon_frames,
        geometry.circumscribed_radius +
            local_dynamic_margin,
        config.pipeline.dynamic_prediction_risk_weight,
        config.pipeline.dynamic_prediction_risk_clearance});
    auto initial = use_space_time_astar
        ? space_time_astar.planAtPredictionFrame(
              geometry.planning_map, start, goal,
              config.moving_obstacles,
              predictionFrameAtTime(time, frame_period_seconds))
        : dstar.plan(geometry.planning_map, start, goal);
    if (use_space_time_astar) {
        ++result.metrics.space_time_planning_count;
        result.metrics.total_space_time_planning_time_ms +=
            initial.planning_time_ms;
    }
    result.initial_planning = initial;
    if (!initial.success || initial.path.empty()) {
        return fail(initial.statusCode(),
                    use_space_time_astar
                        ? "initial space-time planning failed"
                        : "initial D* Lite planning failed");
    }
    autoplanner::Path2d current_path = initial.path;
    if (!preparePath(dynamic_map, config.pipeline, max_trajectory_curvature,
                     geometry,
                     current_path, error)) {
        return fail(StatusCode::Collision, error);
    }
    autompc::Trajectory trajectory = makeTrajectory(
        current_path, config.pipeline, max_trajectory_curvature);
    if (trajectory.empty()) {
        return fail(StatusCode::InvalidTrajectory,
                    "initial trajectory generation failed");
    }
    auto updateTrajectoryQuality = [&result, max_trajectory_curvature](
        const autompc::Trajectory& candidate) {
        const auto quality = autompc::assessTrajectory(
            candidate, max_trajectory_curvature);
        result.metrics.max_trajectory_curvature = quality.max_abs_curvature;
        result.metrics.minimum_turning_radius =
            quality.minimum_turning_radius;
        result.metrics.kinematic_feasible = quality.finite &&
                                             quality.curvature_feasible;
        return result.metrics.kinematic_feasible;
    };
    if (!updateTrajectoryQuality(trajectory)) {
        return fail(StatusCode::InvalidTrajectory,
                    "trajectory violates the configured turning-radius constraint");
    }
    transitionTo(NavigationState::Tracking, "initial path ready");

    SafetyOptions safety_options = config.pipeline.safety_options;
    safety_options.max_velocity = safety_options.max_velocity <= 0.0
        ? config.pipeline.simulation_options.max_velocity
        : std::min(safety_options.max_velocity,
                   config.pipeline.simulation_options.max_velocity);
    safety_options.max_steering = safety_options.max_steering <= 0.0
        ? config.pipeline.simulation_options.max_steering
        : std::min(safety_options.max_steering,
                   config.pipeline.simulation_options.max_steering);

    std::unique_ptr<SafetySupervisor> supervisor;
    std::unique_ptr<LocalPlanner> local_planner;
    auto rollout_options = config.pipeline.simulation_options;
    rollout_options.execution_model = config.pipeline.execution_model;
    rollout_options.front_axle = config.pipeline.dynamic_bicycle_options.front_axle;
    rollout_options.rear_axle = config.pipeline.dynamic_bicycle_options.rear_axle;
    rollout_options.mass = config.pipeline.dynamic_bicycle_options.mass;
    rollout_options.yaw_inertia = config.pipeline.dynamic_bicycle_options.yaw_inertia;
    rollout_options.front_cornering_stiffness =
        config.pipeline.dynamic_bicycle_options.front_cornering_stiffness;
    rollout_options.rear_cornering_stiffness =
        config.pipeline.dynamic_bicycle_options.rear_cornering_stiffness;
    result.metrics.mppi_residual_enabled = config.pipeline.mppi_options.residual != nullptr;
    if ((config.pipeline.mppi_options.residual && config.pipeline.local_planner != "mppi") ||
        !config.pipeline.mppi_options.validPrediction(rollout_options)) {
        return fail(StatusCode::InvalidConfiguration,
                    "MPPI prediction requires matching vehicle, timestep and local planner");
    }
    std::optional<MppiResidualMonitor> monitor;
    if (config.pipeline.adaptive_mppi_residual) {
        const auto& mppi = config.pipeline.mppi_options;
        const auto nominal = mppi.predictionOptions(rollout_options);
        if (!mppi.residual || !mppi.residual->compatible(nominal, nominal.dt)) {
            return fail(StatusCode::InvalidConfiguration,
                        "adaptive residual requires a model matching the execution timestep");
        }
        monitor.emplace(nominal, mppi.residual);
        result.metrics.mppi_residual_usage.adaptive = true;
    }
    auto rebuildRuntimeSafety = [&]() {
        supervisor.reset();
        local_planner.reset();
        supervisor = std::make_unique<SafetySupervisor>(
            dynamic_map, safety_options, geometry.checker.get());
        if (config.pipeline.local_planner != "none") {
            local_planner = createLocalPlanner(
                config.pipeline.local_planner, *geometry.checker,
                rollout_options,
                config.pipeline.dwa_options,
                config.pipeline.mppi_options);
        }
        return config.pipeline.local_planner == "none" ||
               local_planner != nullptr;
    };
    if (!rebuildRuntimeSafety()) {
        return fail(StatusCode::InvalidConfiguration,
                    "failed to create local planner: " +
                        config.pipeline.local_planner);
    }

    const auto trajectory_check = supervisor->validateTrajectory(trajectory);
    if (!trajectory_check.safe) {
        return fail(trajectory_check.status, trajectory_check.message);
    }

    autompc::State state{trajectory.front().x, trajectory.front().y,
                         trajectory.front().theta, 0.0};
    if (!supervisor->validateState(state).safe) {
        return fail(StatusCode::Collision,
                    "initial state is not safe for the configured footprint");
    }
    RuntimeSimulator simulator =
        config.pipeline.execution_model == "dynamic_bicycle"
            ? RuntimeSimulator(autompc::DynamicBicycleSimulator(
                  state, dynamicOptionsFor(config.pipeline)))
            : RuntimeSimulator(autompc::KinematicBicycleSimulator(
                  state, config.pipeline.simulation_options));
    auto controller = createController(
        config.pipeline.controller, config.pipeline.simulation_options);
    if (!controller) {
#ifndef AUTOMPC_HAS_EIGEN
        if (config.pipeline.controller == "mpc") {
            return fail(StatusCode::InvalidConfiguration,
                        "MPC controller requires Eigen3");
        }
#endif
        return fail(StatusCode::InvalidConfiguration,
                    "unknown controller: " + config.pipeline.controller);
    }

    std::vector<autoplanner::Point2i> placed_obstacles;
    std::vector<autoplanner::Point2i> active_moving_cells(
        config.moving_obstacles.size(), {-1, -1});
    std::vector<autoplanner::Point2i> externally_occupied_cells;
    autompc::Control previous_control{};
    bool has_previous_control = false;
    std::size_t total_control_samples = 0;
    double control_jump_sum = 0.0;
    std::size_t consecutive_replanning_failures = 0;
    std::size_t next_replanning_frame = 0;

    auto appendSample = [&](std::size_t frame, std::size_t step,
                            const autompc::Control& command,
                            bool replanned,
                            const autoplanner::Point2i& obstacle,
                            double dstar_ms, double astar_ms,
                            double compute_latency_ms,
                            bool safe_stop,
                            NavigationState sample_state) {
        const auto reference = closestReference(trajectory, state);
        const double steering_delta = has_previous_control
            ? std::abs(command.steering - previous_control.steering) : 0.0;
        const double velocity_delta = has_previous_control
            ? std::abs(command.velocity - previous_control.velocity) : 0.0;
        if (has_previous_control) {
            control_jump_sum += std::hypot(steering_delta, velocity_delta);
            result.metrics.max_control_jump = std::max(
                result.metrics.max_control_jump,
                std::hypot(steering_delta, velocity_delta));
            ++total_control_samples;
        }
        time += config.pipeline.simulation_options.dt;
        result.metrics.control_effort +=
            config.pipeline.simulation_options.dt *
            (command.velocity * command.velocity +
             command.steering * command.steering);
        if (safe_stop) ++result.metrics.safe_stop_steps;
        result.trace.push_back({
            frame, step, time, state, command, replanned, obstacle,
            dstar_ms, astar_ms, crossTrackError(state, reference),
            steering_delta, velocity_delta, compute_latency_ms,
            safe_stop, sample_state});
        ++result.metrics.steps;
        previous_control = command;
        has_previous_control = true;
    };

    for (std::size_t frame = 0;
         frame < config.frames && result.metrics.steps < config.pipeline.max_steps;
         ++frame) {
        autoplanner::Point2i obstacle{-1, -1};
        bool map_changed = false;
        for (std::size_t index = 0;
             index < config.moving_obstacles.size(); ++index) {
            const auto& moving = config.moving_obstacles[index];
            const bool active_this_frame =
                moving.end_frame >= moving.start_frame &&
                frame >= moving.start_frame && frame <= moving.end_frame;
            autoplanner::Point2i current{-1, -1};
            if (active_this_frame) {
                predictMovingObstacleCell(moving, frame, current);
            }
            const auto previous = active_moving_cells[index];
            if (dynamic_map.isInside(previous.x, previous.y) &&
                !sameCell(previous, current)) {
                const bool externally_owned = containsCell(
                    externally_occupied_cells, previous);
                if (!externally_owned &&
                    dynamic_map.isOccupied(previous.x, previous.y) &&
                    dynamic_map.setOccupied(previous.x, previous.y, false)) {
                    map_changed = true;
                    obstacle = previous;
                    ++result.metrics.moving_obstacle_update_count;
                } else if (externally_owned) {
                    ++result.metrics.moving_obstacle_conflict_count;
                }
                active_moving_cells[index] = {-1, -1};
            }
            if (!active_this_frame) continue;
            if (sameCell(previous, current) &&
                dynamic_map.isInside(current.x, current.y) &&
                dynamic_map.isOccupied(current.x, current.y)) {
                active_moving_cells[index] = current;
                continue;
            }
            if (!dynamic_map.isInside(current.x, current.y) ||
                !dynamic_map.isFree(current.x, current.y) ||
                (current.x == goal.x && current.y == goal.y)) {
                continue;
            }
            if (dynamic_map.setOccupied(current.x, current.y, true)) {
                map_changed = true;
                obstacle = current;
                active_moving_cells[index] = current;
                ++result.metrics.moving_obstacle_update_count;
            }
        }
        for (const auto& update : config.obstacle_updates) {
            if (update.frame != frame ||
                !dynamic_map.isInside(update.cell.x, update.cell.y)) {
                continue;
            }
            const bool was_occupied = dynamic_map.isOccupied(
                update.cell.x, update.cell.y);
            if (update.occupied) {
                if (!containsCell(externally_occupied_cells, update.cell)) {
                    externally_occupied_cells.push_back(update.cell);
                }
            } else {
                externally_occupied_cells.erase(
                    std::remove_if(
                        externally_occupied_cells.begin(),
                        externally_occupied_cells.end(),
                        [&update](const autoplanner::Point2i& cell) {
                            return sameCell(cell, update.cell);
                        }),
                    externally_occupied_cells.end());
            }
            if (dynamic_map.setOccupied(update.cell.x, update.cell.y,
                                        update.occupied) &&
                was_occupied != update.occupied) {
                map_changed = true;
                obstacle = update.cell;
                ++result.metrics.external_update_count;
            }
        }
        if (config.auto_insert_obstacles && frame > 0 &&
            placed_obstacles.size() < config.max_auto_obstacles) {
            map_changed = insertObstacleAhead(
                dynamic_map, current_path, state, goal,
                config.pipeline.planner_options.allow_diagonal,
                config.obstacle_insertion_ahead,
                config.auto_obstacle_margin_cells,
                placed_obstacles, obstacle) || map_changed;
        }

        if (map_changed) {
            // Collision-aware runtime components retain references to the
            // checker, so they must be destroyed before the map is refreshed.
            supervisor.reset();
            local_planner.reset();
            refreshGeometryMap(dynamic_map, config.pipeline, geometry);
            if (!rebuildRuntimeSafety()) {
                return fail(StatusCode::InvalidConfiguration,
                            "failed to rebuild local planner: " +
                                config.pipeline.local_planner);
            }
        }

        bool replanned = false;
        double dstar_ms = 0.0;
        double astar_ms = 0.0;
        const bool current_path_valid = pathIsValid(
            *geometry.checker, config.pipeline.footprint, current_path);
        const bool cooldown_active = frame < next_replanning_frame;
        if (map_changed && current_path_valid && cooldown_active) {
            ++result.metrics.suppressed_replanning_count;
        }
        if (!current_path_valid || (map_changed && !cooldown_active)) {
            transitionTo(NavigationState::Replanning,
                         current_path_valid
                             ? "map changed"
                             : "current path blocked",
                         frame);
            const auto current = stateCell(state, geometry.planning_map);
            const auto dstar_begin = std::chrono::steady_clock::now();
            const auto dstar_result = use_space_time_astar
                ? space_time_astar.planAtPredictionFrame(
                      geometry.planning_map, current, goal,
                      config.moving_obstacles,
                      predictionFrameAtTime(time, frame_period_seconds))
                : dstar.replan(geometry.planning_map, current);
            const auto dstar_end = std::chrono::steady_clock::now();
            dstar_ms = std::chrono::duration<double, std::milli>(
                dstar_end - dstar_begin).count();
            if (use_space_time_astar) {
                ++result.metrics.space_time_planning_count;
                result.metrics.total_space_time_planning_time_ms += dstar_ms;
            } else {
                result.metrics.total_dstar_replanning_time_ms += dstar_ms;
            }

            bool used_astar_fallback = false;
            if (config.compare_astar) {
                const auto astar_begin = std::chrono::steady_clock::now();
                const auto astar_result = astar.plan(
                    geometry.planning_map, current, goal);
                const auto astar_end = std::chrono::steady_clock::now();
                astar_ms = std::chrono::duration<double, std::milli>(
                    astar_end - astar_begin).count();
                result.metrics.total_astar_replanning_time_ms += astar_ms;

                if (!dstar_result.success && astar_result.success) {
                    current_path = astar_result.path;
                    used_astar_fallback = true;
                    ++result.metrics.astar_fallback_count;
                }
            }

            ++result.metrics.replanning_count;
            if (!dstar_result.success && !use_space_time_astar) {
                ++result.metrics.dstar_failure_count;
            }
            if ((!dstar_result.success && !used_astar_fallback) ||
                (dstar_result.success && dstar_result.path.empty())) {
                const bool can_retry =
                    consecutive_replanning_failures <
                        config.max_replanning_retries &&
                    frame + 1 < config.frames;
                if (can_retry) {
                    ++consecutive_replanning_failures;
                    ++result.metrics.recovery_attempt_count;
                    transitionTo(NavigationState::Recovery,
                                 "global replanning failed", frame);
                    transitionTo(NavigationState::Yielding,
                                 "waiting before bounded retry", frame);
                    for (std::size_t stop = 0;
                         stop < config.recovery_stop_steps &&
                         result.metrics.steps < config.pipeline.max_steps;
                         ++stop) {
                        const autompc::Control command{0.0, 0.0};
                        state = executeBicycleStep(simulator, command, monitor,
                                                   result.metrics.local_planner_time_ms);
                        appendSample(frame, stop, command, false, obstacle,
                                     dstar_ms, astar_ms,
                                     std::numeric_limits<double>::quiet_NaN(),
                                     false,
                                     NavigationState::Yielding);
                        ++result.metrics.yielding_steps;
                    }
                    ++result.metrics.frames_run;
                    continue;
                }

                result.metrics.safe_stop = true;
                transitionTo(NavigationState::SafeStop,
                             "replanning retry budget exhausted", frame);
                for (std::size_t stop = 0;
                     stop < config.steps_per_frame &&
                     result.metrics.steps < config.pipeline.max_steps;
                     ++stop) {
                    const autompc::Control command{0.0, 0.0};
                    state = executeBicycleStep(simulator, command, monitor,
                                               result.metrics.local_planner_time_ms);
                    appendSample(frame, stop, command, false, obstacle,
                                 dstar_ms, astar_ms,
                                 std::numeric_limits<double>::quiet_NaN(),
                                 true,
                                 NavigationState::SafeStop);
                    if (state.v <= 1e-6) break;
                }
                result.metrics.collision_steps += 1;
                return fail(StatusCode::ReplanningFailed,
                            use_space_time_astar
                                ? "space-time planner failed; vehicle entered safe stop"
                                : "D* Lite failed; vehicle entered safe stop");
            }

            consecutive_replanning_failures = 0;
            if (dstar_result.success) current_path = dstar_result.path;
            // Integer grid vertices lie on cell boundaries for the point
            // checker. Give the shortcut smoother interior targets on a
            // detour, preserving the requested endpoints and timed paths.
            if (!use_space_time_astar && config.pipeline.footprint == "point" &&
                config.pipeline.smoother == "shortcut" && current_path.size() > 2) {
                auto centered = current_path;
                for (std::size_t i = 1; i + 1 < centered.size(); ++i) {
                    centered[i].x = std::floor(centered[i].x) + 0.5;
                    centered[i].y = std::floor(centered[i].y) + 0.5;
                }
                if (geometry.checker->isPathValid(centered)) {
                    current_path = std::move(centered);
                }
            }
            if (!preparePath(dynamic_map, config.pipeline,
                             max_trajectory_curvature, geometry,
                             current_path, error)) {
                result.metrics.safe_stop = true;
                return fail(StatusCode::Collision, error);
            }
            trajectory = makeTrajectory(current_path, config.pipeline,
                                        max_trajectory_curvature);
            if (trajectory.empty()) {
                result.metrics.safe_stop = true;
                return fail(StatusCode::InvalidTrajectory,
                            "replanned trajectory generation failed");
            }
            if (!updateTrajectoryQuality(trajectory)) {
                result.metrics.safe_stop = true;
                return fail(StatusCode::InvalidTrajectory,
                            "replanned trajectory violates the configured turning-radius constraint");
            }
            controller->onTrajectoryChanged();
            if (local_planner) local_planner->onTrajectoryChanged();
            replanned = true;
            transitionTo(NavigationState::Tracking,
                         "global replanning succeeded", frame);
            next_replanning_frame = frame +
                config.replanning_cooldown_frames + 1;
        }

        transitionTo(NavigationState::Tracking, "tracking active path", frame);
        ++result.metrics.frames_run;
        for (std::size_t step = 0;
             step < config.steps_per_frame &&
             result.metrics.steps < config.pipeline.max_steps;
             ++step) {
            const auto control_begin = std::chrono::steady_clock::now();
            const auto reference = closestReference(trajectory, state);
            autompc::Control command = controller->compute(
                state, trajectory, reference);
            if (local_planner) {
                DynamicObstacleContext dynamic_context{
                    &config.moving_obstacles,
                    frame,
                    frame_period_seconds,
                    geometry.circumscribed_radius + local_dynamic_margin,
                    time, lateralMotionOf(simulator)};
                if (result.metrics.mppi_residual_enabled) {
                    dynamic_context.residual_weight = result.metrics.mppi_residual_usage.record(
                        monitor ? monitor->weight() : 1.0);
                }
                const auto local_planner_begin = std::chrono::steady_clock::now();
                const auto decision = local_planner->computeCommand(
                    state, simulatorSteering(simulator), trajectory, command,
                    dynamic_context);
                result.metrics.local_planner_time_ms +=
                    std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - local_planner_begin)
                        .count();
                result.metrics.dynamic_local_collision_rejections +=
                    decision.dynamic_collision_rejections;
                result.metrics.local_planner_rollouts +=
                    decision.feasible_rollouts;
                if (decision.warm_started) {
                    ++result.metrics.local_planner_warm_start_count;
                }
                if (std::isfinite(decision.effective_sample_size) &&
                    decision.effective_sample_size > 0.0 &&
                    std::isfinite(decision.effective_sample_ratio)) {
                    ++result.metrics.mppi_diagnostic_count;
                    const double samples = static_cast<double>(
                        result.metrics.mppi_diagnostic_count);
                    result.metrics.mean_mppi_effective_sample_size +=
                        (decision.effective_sample_size -
                         result.metrics.mean_mppi_effective_sample_size) /
                        samples;
                    result.metrics.mean_mppi_effective_sample_ratio +=
                        (decision.effective_sample_ratio -
                         result.metrics.mean_mppi_effective_sample_ratio) /
                        samples;
                    result.metrics.mppi_sampling_noise_scale =
                        decision.sampling_noise_scale;
                    result.metrics.maximum_mppi_collision_probability =
                        std::max(
                            result.metrics.maximum_mppi_collision_probability,
                            decision.maximum_collision_probability);
                    result.metrics.mppi_workspace_allocation_count +=
                        decision.workspace_allocation_count;
                    if (decision.workspace_reused) {
                        ++result.metrics.mppi_workspace_reuse_count;
                    }
                }
                if (std::isfinite(decision.minimum_dynamic_clearance)) {
                    if (result.metrics.minimum_dynamic_obstacle_clearance == 0.0) {
                        result.metrics.minimum_dynamic_obstacle_clearance =
                            decision.minimum_dynamic_clearance;
                    } else {
                        result.metrics.minimum_dynamic_obstacle_clearance =
                            std::min(
                                result.metrics.minimum_dynamic_obstacle_clearance,
                                decision.minimum_dynamic_clearance);
                    }
                }
                if (!decision.feasible) {
                    result.metrics.safe_stop = true;
                    return fail(StatusCode::ControllerInfeasible,
                                config.pipeline.local_planner +
                                    " found no collision-free local command");
                }
                if (std::abs(decision.command.velocity - command.velocity) >
                        1e-9 ||
                    std::abs(decision.command.steering - command.steering) >
                        1e-9) {
                    ++result.metrics.local_planner_adjustments;
                }
                command = decision.command;
            }
            const auto command_check = supervisor->validateCommand(command);
            if (!command_check.safe) {
                result.metrics.safe_stop = true;
                return fail(command_check.status, command_check.message);
            }
            const double compute_latency_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - control_begin).count();
            compute_latency_samples.push_back(compute_latency_ms);
            const auto previous_state = state;
            state = executeBicycleStep(simulator, command, monitor,
                                       result.metrics.local_planner_time_ms);
            const auto state_check = supervisor->validateTransition(previous_state, state);
            const double dynamic_frame = predictionFrameAtTime(
                time + config.pipeline.simulation_options.dt,
                frame_period_seconds);
            const double dynamic_clearance = predictedObstacleClearance(
                config.moving_obstacles, {state.x, state.y}, dynamic_frame);
            if (std::isfinite(dynamic_clearance) &&
                (result.metrics.minimum_dynamic_obstacle_clearance == 0.0 ||
                 dynamic_clearance <
                     result.metrics.minimum_dynamic_obstacle_clearance)) {
                result.metrics.minimum_dynamic_obstacle_clearance =
                    dynamic_clearance;
            }
            const bool active_map_state_safe = isActiveMapState(
                geometry.planning_map, state);
            const bool predicted_state_safe = !isPredictedCollision(
                config.moving_obstacles, {state.x, state.y}, dynamic_frame,
                geometry.circumscribed_radius +
                    local_dynamic_margin);
            appendSample(frame, step, command,
                         replanned && step == 0, obstacle,
                         step == 0 ? dstar_ms : 0.0,
                         step == 0 ? astar_ms : 0.0,
                         compute_latency_ms, false,
                         navigation_state);
            if (!state_check.safe || !active_map_state_safe ||
                !predicted_state_safe) {
                ++result.metrics.collision_steps;
                result.metrics.safe_stop = true;
                return fail(
                    StatusCode::Collision,
                    state_check.safe
                        ? "dynamic obstacle collision detected"
                        : state_check.message);
            }
            if (supervisor->goalReached(state, trajectory)) {
                result.metrics.goal_reached = true;
                result.metrics.goal_time_s = time;
                transitionTo(NavigationState::GoalReached,
                             "goal tolerance reached", frame, step);
                break;
            }
        }
        if (result.metrics.goal_reached) break;
    }

    result.final_path = current_path;
    if (!result.trace.empty()) {
        const auto& last = result.trace.back();
        result.metrics.goal_distance = std::hypot(
            last.state.x - static_cast<double>(goal.x),
            last.state.y - static_cast<double>(goal.y));
    }
    if (total_control_samples > 0) {
        result.metrics.mean_control_jump = control_jump_sum /
            static_cast<double>(total_control_samples);
    }
    if (!result.metrics.goal_reached) {
        const bool step_limit_reached =
            result.metrics.steps >= config.pipeline.max_steps;
        return fail(StatusCode::Timeout,
                    step_limit_reached
                        ? "dynamic pipeline reached the step limit before the goal"
                        : "dynamic pipeline reached the frame limit before the goal");
    }
    result.metrics.status = StatusCode::Success;
    transitionTo(NavigationState::GoalReached, "goal reached");
    result.message = "dynamic navigation pipeline completed";
    finalizeMetrics();
    return result;
}

bool saveDynamicTraceCsv(const DynamicPipelineResult& result,
                         const std::string& file_path) {
    std::ofstream output(file_path);
    if (!output.is_open()) return false;
    output << "frame,step,time,x,y,theta,velocity,command_velocity,"
              "command_steering,replanned,obstacle_x,obstacle_y,"
              "dstar_replan_ms,astar_replan_ms,cross_track_error,"
              "steering_delta,velocity_delta,compute_latency_ms,"
              "safe_stop,navigation_state\n";
    output << std::fixed << std::setprecision(8);
    for (const auto& sample : result.trace) {
        output << sample.frame << ',' << sample.step << ',' << sample.time << ','
               << sample.state.x << ',' << sample.state.y << ','
               << sample.state.theta << ',' << sample.state.v << ','
               << sample.command.velocity << ',' << sample.command.steering << ','
               << (sample.replanned ? 1 : 0) << ','
               << sample.obstacle.x << ',' << sample.obstacle.y << ','
               << sample.dstar_replan_ms << ',' << sample.astar_replan_ms << ','
               << sample.cross_track_error << ',' << sample.steering_delta << ','
               << sample.velocity_delta << ',' << sample.compute_latency_ms << ','
               << (sample.safe_stop ? 1 : 0) << ','
               << toString(sample.navigation_state) << '\n';
    }
    return true;
}

bool saveDynamicMetricsJson(const DynamicPipelineResult& result,
                            const std::string& file_path) {
    std::ofstream output(file_path);
    if (!output.is_open()) return false;
    output << std::fixed << std::setprecision(8)
           << "{\n"
           << "  \"status_code\": \""
           << toString(result.metrics.status) << "\",\n"
           << "  \"message\": \""
           << escapeJsonString(result.message) << "\",\n"
           << "  \"footprint\": \""
           << escapeJsonString(result.metrics.footprint) << "\",\n"
           << "  \"smoother\": \""
           << escapeJsonString(result.metrics.smoother) << "\",\n"
           << "  \"local_planner\": \""
           << escapeJsonString(result.metrics.local_planner) << "\",\n"
           << "  \"success\": "
           << (result.metrics.status == StatusCode::Success ? "true" : "false")
           << ",\n"
           << "  \"frames_requested\": "
           << result.metrics.frames_requested << ",\n"
           << "  \"frames_run\": " << result.metrics.frames_run << ",\n"
           << "  \"steps\": " << result.metrics.steps << ",\n"
           << "  \"replanning_count\": "
           << result.metrics.replanning_count << ",\n"
           << "  \"space_time_planning_count\": "
           << result.metrics.space_time_planning_count << ",\n"
           << "  \"local_planner_adjustments\": "
           << result.metrics.local_planner_adjustments << ",\n"
           << "  \"local_planner_rollouts\": "
           << result.metrics.local_planner_rollouts << ",\n"
           << "  \"local_planner_warm_start_count\": "
           << result.metrics.local_planner_warm_start_count << ",\n"
           << "  \"mppi_residual_enabled\": "
           << (result.metrics.mppi_residual_enabled ? "true" : "false") << ",\n"
           << "  \"mppi_adaptive_residual\": "
           << (result.metrics.mppi_residual_usage.adaptive ? "true" : "false") << ",\n"
           << "  \"mppi_residual_cycles\": "
           << result.metrics.mppi_residual_usage.cycles << ",\n"
           << "  \"mppi_residual_fallback_cycles\": "
           << result.metrics.mppi_residual_usage.fallback_cycles << ",\n"
           << "  \"mean_mppi_residual_weight\": "
           << result.metrics.mppi_residual_usage.mean_weight << ",\n"
           << "  \"mppi_diagnostic_count\": "
           << result.metrics.mppi_diagnostic_count << ",\n"
           << "  \"mean_mppi_effective_sample_size\": ";
    writeJsonNumber(output, result.metrics.mean_mppi_effective_sample_size);
    output << ",\n  \"mean_mppi_effective_sample_ratio\": ";
    writeJsonNumber(output, result.metrics.mean_mppi_effective_sample_ratio);
    output << ",\n  \"mppi_sampling_noise_scale\": ";
    writeJsonNumber(output, result.metrics.mppi_sampling_noise_scale);
    output << ",\n  \"maximum_mppi_collision_probability\": ";
    writeJsonNumber(
        output, result.metrics.maximum_mppi_collision_probability);
    output << ",\n  \"mppi_workspace_allocation_count\": "
           << result.metrics.mppi_workspace_allocation_count
           << ",\n  \"mppi_workspace_reuse_count\": "
           << result.metrics.mppi_workspace_reuse_count;
    output << ",\n"
           << "  \"external_update_count\": "
           << result.metrics.external_update_count << ",\n"
           << "  \"moving_obstacle_update_count\": "
           << result.metrics.moving_obstacle_update_count << ",\n"
           << "  \"moving_obstacle_conflict_count\": "
           << result.metrics.moving_obstacle_conflict_count << ",\n"
           << "  \"dynamic_local_collision_rejections\": "
           << result.metrics.dynamic_local_collision_rejections << ",\n"
           << "  \"dstar_failure_count\": "
           << result.metrics.dstar_failure_count << ",\n"
           << "  \"astar_fallback_count\": "
           << result.metrics.astar_fallback_count << ",\n"
           << "  \"collision_steps\": "
           << result.metrics.collision_steps << ",\n"
           << "  \"safe_stop_steps\": "
           << result.metrics.safe_stop_steps << ",\n"
           << "  \"compute_latency_samples\": "
           << result.metrics.compute_latency_samples << ",\n"
           << "  \"state_transition_count\": "
           << result.metrics.state_transition_count << ",\n"
           << "  \"recovery_attempt_count\": "
           << result.metrics.recovery_attempt_count << ",\n"
           << "  \"yielding_steps\": "
           << result.metrics.yielding_steps << ",\n"
           << "  \"suppressed_replanning_count\": "
           << result.metrics.suppressed_replanning_count << ",\n"
           << "  \"final_state\": \""
           << toString(result.metrics.final_state) << "\",\n"
           << "  \"goal_reached\": "
           << (result.metrics.goal_reached ? "true" : "false") << ",\n"
           << "  \"safe_stop\": "
           << (result.metrics.safe_stop ? "true" : "false") << ",\n"
           << "  \"total_space_time_planning_time_ms\": ";
    writeJsonNumber(output, result.metrics.total_space_time_planning_time_ms);
    output << ",\n  \"total_dstar_replanning_time_ms\": ";
    writeJsonNumber(output, result.metrics.total_dstar_replanning_time_ms);
    output << ",\n  \"total_astar_replanning_time_ms\": ";
    writeJsonNumber(output, result.metrics.total_astar_replanning_time_ms);
    output << ",\n  \"local_planner_time_ms\": ";
    writeJsonNumber(output, result.metrics.local_planner_time_ms);
    output << ",\n  \"control_effort\": ";
    writeJsonNumber(output, result.metrics.control_effort);
    output << ",\n  \"goal_time_s\": ";
    writeJsonNumber(output, result.metrics.goal_time_s);
    output << ",\n  \"compute_latency_p50_ms\": ";
    writeJsonNumber(output, result.metrics.compute_latency_p50_ms);
    output << ",\n  \"compute_latency_p95_ms\": ";
    writeJsonNumber(output, result.metrics.compute_latency_p95_ms);
    output << ",\n  \"compute_latency_p99_ms\": ";
    writeJsonNumber(output, result.metrics.compute_latency_p99_ms);
    output << ",\n  \"max_control_jump\": ";
    writeJsonNumber(output, result.metrics.max_control_jump);
    output << ",\n  \"mean_control_jump\": ";
    writeJsonNumber(output, result.metrics.mean_control_jump);
    output << ",\n  \"max_trajectory_curvature\": ";
    writeJsonNumber(output, result.metrics.max_trajectory_curvature);
    output << ",\n  \"minimum_turning_radius\": ";
    writeJsonNumber(output, result.metrics.minimum_turning_radius);
    output << ",\n  \"kinematic_feasible\": "
           << (result.metrics.kinematic_feasible ? "true" : "false");
    output << ",\n  \"minimum_dynamic_obstacle_clearance\": ";
    writeJsonNumber(output, result.metrics.minimum_dynamic_obstacle_clearance);
    output << ",\n  \"prediction_risk_weight\": ";
    writeJsonNumber(output, result.metrics.prediction_risk_weight);
    output << ",\n  \"prediction_risk_clearance\": ";
    writeJsonNumber(output, result.metrics.prediction_risk_clearance);
    output << ",\n  \"goal_distance\": ";
    writeJsonNumber(output, result.metrics.goal_distance);
    output << ",\n  \"state_transitions\": [";
    for (std::size_t index = 0; index < result.state_transitions.size();
         ++index) {
        const auto& transition = result.state_transitions[index];
        output << (index == 0 ? "\n" : ",\n")
               << "    {\"frame\": " << transition.frame
               << ", \"step\": " << transition.step
               << ", \"time\": ";
        writeJsonNumber(output, transition.time);
        output << ", \"from\": \"" << toString(transition.from)
               << "\", \"to\": \"" << toString(transition.to)
               << "\", \"reason\": \""
               << escapeJsonString(transition.reason) << "\"}";
    }
    if (!result.state_transitions.empty()) output << '\n';
    output << "  ]\n}\n";
    return true;
}

}  // namespace robotnav
