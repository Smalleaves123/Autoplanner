#pragma once

#include <array>
#include <memory>
#include <string>

#include "autompc/simulation/dynamic_bicycle.h"
#include "autompc/simulation/kinematic_bicycle.h"

namespace robotnav {

// Immutable 4-16-2 network shared by all MPPI samples. The two outputs
// are one-step increments to lateral velocity (m/s) and yaw rate (rad/s).
class MppiResidual {
public:
    static std::shared_ptr<const MppiResidual> load(const std::string& path);
    bool compatible(const autompc::SimulationOptions& nominal, double dt) const;
    autompc::LateralMotion predict(double next_speed, double next_steering,
                                   autompc::LateralMotion previous) const;

private:
    MppiResidual() = default;
    std::array<double, 7> parameters_{};
    std::array<std::array<double, 7>, 16> units_{};
};

}  // namespace robotnav
