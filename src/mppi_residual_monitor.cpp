#include "robotnav/mppi_residual_monitor.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>
#include <stdexcept>

namespace robotnav {

MppiResidualMonitor::MppiResidualMonitor(autompc::SimulationOptions nominal,
                                         std::shared_ptr<const MppiResidual> model)
    : nominal_(nominal), model_(std::move(model)) {
    if (!model_ || !model_->compatible(nominal_, nominal_.dt)) {
        throw std::invalid_argument("adaptive MPPI requires a compatible execution timestep");
    }
}

void MppiResidualMonitor::reset() {
    baseline_.reset();
    learned_.reset();
    history_ = {};
    steps_ = blocks_ = 0;
    weight_ = standard_error_ = 0.0;
}

void MppiResidualMonitor::observe(
    const autompc::State& before, double steering, autompc::LateralMotion motion,
    const autompc::Control& command, const autompc::State& after) {
    for (double value : {before.x, before.y, before.theta, before.v, steering,
                         motion.velocity, motion.yaw_rate, command.velocity,
                         command.steering, after.x, after.y, after.theta, after.v}) {
        if (!std::isfinite(value)) {
            reset();
            return;
        }
    }
    if (steps_ == 0) {
        baseline_.emplace(before, nominal_.dt, nominal_, motion);
        baseline_->setSteering(steering);
        learned_ = baseline_;
    }
    const auto base = baseline_->step(command);
    const auto corrected = learned_->step(command, model_.get());
    if (++steps_ < 10) return;
    steps_ = 0;

    // Fit a scalar to the observed displacement relative to the nominal
    // prediction. Convert wrapped heading differences to axle displacement.
    auto angle = [&](double theta) {
        const double d = theta - base.theta;
        return nominal_.wheelbase * std::atan2(std::sin(d), std::cos(d));
    };
    Evidence block;
    auto add = [&](double delta, double error) {
        block.energy += delta * delta;
        block.projection += delta * error;
        block.error += error * error;
    };
    add(corrected.x - base.x, after.x - base.x);
    add(corrected.y - base.y, after.y - base.y);
    add(angle(corrected.theta), angle(after.theta));
    history_[blocks_ % history_.size()] = block;
    ++blocks_;
    updateWeight();
}

void MppiResidualMonitor::updateWeight() {
    Evidence total;
    for (const auto& block : history_) {
        total.energy += block.energy;
        total.projection += block.projection;
        total.error += block.error;
    }
    weight_ = standard_error_ = 0.0;
    const auto count = std::min(blocks_, history_.size());
    if (count < 3 || total.energy < 1e-6 * count) return;
    const double estimate = total.projection / total.energy;
    const double unexplained = total.error - estimate * total.projection;
    // Treat each block as a single observation. This is an empirical noise
    // penalty, not a calibrated confidence interval for correlated data.
    standard_error_ = std::sqrt(std::max(0.0, unexplained) /
                                ((count - 1) * total.energy));
    if (estimate > std::max(0.1, 1.5 * standard_error_)) {
        weight_ = std::min(1.0, estimate);
    }
}

autompc::State executeBicycleStep(BicycleSimulator& simulator,
                                  const autompc::Control& command,
                                  std::optional<MppiResidualMonitor>& monitor,
                                  double& planner_time_ms) {
    if (!monitor) {
        return std::visit([&](auto& value) { return value.step(command); }, simulator);
    }
    auto& vehicle = std::get<autompc::DynamicBicycleSimulator>(simulator);
    const auto before = vehicle.state();
    const auto steering = vehicle.steering();
    const auto motion = vehicle.lateralMotion();
    const auto after = vehicle.step(command);
    const auto start = std::chrono::steady_clock::now();
    monitor->observe(before, steering, motion, command, after);
    planner_time_ms += std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    return after;
}

}  // namespace robotnav
