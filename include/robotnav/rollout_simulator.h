#pragma once

#include <cmath>
#include <variant>

#include "autompc/simulation/dynamic_bicycle.h"
#include "autompc/simulation/kinematic_bicycle.h"
#include "robotnav/mppi_residual.h"

namespace robotnav {

inline autompc::LateralMotion lateralMotionOf(
    const std::variant<autompc::KinematicBicycleSimulator,
                       autompc::DynamicBicycleSimulator>& simulator) {
    const auto* dynamic = std::get_if<autompc::DynamicBicycleSimulator>(&simulator);
    return dynamic ? dynamic->lateralMotion() : autompc::LateralMotion{};
}

// Per-rollout vehicle state. Each candidate trajectory owns one instance so
// MPPI can evaluate rollouts concurrently without sharing hidden dynamics.
class RolloutSimulator {
public:
    RolloutSimulator(const autompc::State& state,
                     double dt,
                     const autompc::SimulationOptions& options,
                     autompc::LateralMotion motion = {})
        : simulator_(makeSimulator(state, dt, options, motion)) {}

    void setSteering(double steering) {
        std::visit([steering](auto& simulator) {
            simulator.setSteering(steering);
        }, simulator_);
    }

    autompc::State step(const autompc::Control& command,
                        const MppiResidual* residual = nullptr,
                        double weight = 1.0) {
        if (residual && weight > 0.0 && weight <= 1.0) {
            auto& bicycle = std::get<autompc::DynamicBicycleSimulator>(simulator_);
            const auto previous = bicycle.lateralMotion();
            const double heading = bicycle.state().theta;
            auto next = bicycle.step(command);
            const double steering = bicycle.steering();
            auto delta = residual->predict(next.v, steering, previous);
            delta.velocity *= weight;
            delta.yaw_rate *= weight;
            // Correct the midpoint integral and carry the corrected hidden
            // state into the next prediction. Actuator limits stay physical.
            const double half_dt = 0.5 * bicycle.options().dt;
            next.x -= std::sin(heading) * delta.velocity * half_dt;
            next.y += std::cos(heading) * delta.velocity * half_dt;
            next.theta += delta.yaw_rate * half_dt;
            next.theta = std::atan2(std::sin(next.theta), std::cos(next.theta));
            bicycle = autompc::DynamicBicycleSimulator(next, bicycle.options(),
                {bicycle.lateralVelocity() + delta.velocity,
                 bicycle.yawRate() + delta.yaw_rate});
            bicycle.setSteering(steering);
            return next;
        }
        auto state = std::visit(
            [&command](auto& simulator) { return simulator.step(command); },
            simulator_);
        state.theta = std::atan2(std::sin(state.theta), std::cos(state.theta));
        return state;
    }

private:
    using Variant = std::variant<autompc::KinematicBicycleSimulator,
                                 autompc::DynamicBicycleSimulator>;

    static Variant makeSimulator(const autompc::State& state,
                                 double dt,
                                 const autompc::SimulationOptions& options,
                                 autompc::LateralMotion motion) {
        if (options.execution_model == "dynamic_bicycle") {
            autompc::DynamicBicycleOptions dynamic;
            dynamic.dt = dt;
            dynamic.wheelbase = options.wheelbase;
            dynamic.front_axle = options.front_axle;
            dynamic.rear_axle = options.rear_axle;
            dynamic.mass = options.mass;
            dynamic.yaw_inertia = options.yaw_inertia;
            dynamic.front_cornering_stiffness =
                options.front_cornering_stiffness;
            dynamic.rear_cornering_stiffness = options.rear_cornering_stiffness;
            dynamic.max_velocity = options.max_velocity;
            dynamic.max_acceleration = options.max_acceleration;
            dynamic.max_deceleration = options.max_deceleration;
            dynamic.max_steering = options.max_steering;
            dynamic.max_steering_rate = options.max_steering_rate;
            dynamic.allow_reverse = options.allow_reverse;
            dynamic.max_reverse_velocity = options.max_reverse_velocity;
            return Variant(std::in_place_type<autompc::DynamicBicycleSimulator>,
                           state, dynamic, motion);
        }
        auto kinematic = options;
        kinematic.dt = dt;
        return Variant(std::in_place_type<autompc::KinematicBicycleSimulator>,
                       state, kinematic);
    }

    Variant simulator_;
};

}  // namespace robotnav
