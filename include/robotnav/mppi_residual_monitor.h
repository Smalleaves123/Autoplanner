#pragma once

#include <array>
#include <cstddef>
#include <optional>

#include "robotnav/rollout_simulator.h"

namespace robotnav {

// Caller owns one monitor per uninterrupted stream of executed controls.
// Model selection for the next control cycle uses only completed transitions.
class MppiResidualMonitor {
public:
    MppiResidualMonitor(autompc::SimulationOptions nominal,
                        std::shared_ptr<const MppiResidual> model);

    void observe(const autompc::State& before, double steering,
                 autompc::LateralMotion motion, const autompc::Control& command,
                 const autompc::State& after);
    void reset();
    double weight() const { return weight_; }
    double standardError() const { return standard_error_; }

private:
    struct Evidence {
        double energy = 0.0;
        double projection = 0.0;
        double error = 0.0;
    };
    void updateWeight();

    autompc::SimulationOptions nominal_;
    std::shared_ptr<const MppiResidual> model_;
    std::optional<RolloutSimulator> baseline_;
    std::optional<RolloutSimulator> learned_;
    std::array<Evidence, 6> history_{};
    std::size_t steps_ = 0;
    std::size_t blocks_ = 0;
    double weight_ = 0.0;
    double standard_error_ = 0.0;
};

// State shared by the static and dynamic pipelines, independent of replans.
struct ResidualUsage {
    bool adaptive = false;
    std::size_t cycles = 0;
    std::size_t fallback_cycles = 0;
    double mean_weight = 0.0;

    double record(double weight) {
        ++cycles;
        fallback_cycles += weight == 0.0;
        mean_weight += (weight - mean_weight) / static_cast<double>(cycles);
        return weight;
    }
};

using BicycleSimulator = std::variant<autompc::KinematicBicycleSimulator,
                                      autompc::DynamicBicycleSimulator>;

autompc::State executeBicycleStep(BicycleSimulator& simulator,
                                  const autompc::Control& command,
                                  std::optional<MppiResidualMonitor>& monitor,
                                  double& planner_time_ms);

}  // namespace robotnav
