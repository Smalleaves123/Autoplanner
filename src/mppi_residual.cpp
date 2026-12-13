#include "robotnav/mppi_residual.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <locale>
#include <stdexcept>

namespace robotnav {

std::shared_ptr<const MppiResidual> MppiResidual::load(const std::string& path) {
    std::ifstream input(path);
    input.imbue(std::locale::classic());
    std::string version;
    if (!(input >> version) || version != "ROBOTNAV_MPPI_RESIDUAL_V1") {
        throw std::invalid_argument("missing or unsupported MPPI residual: " + path);
    }
    auto model = std::shared_ptr<MppiResidual>(new MppiResidual);
    for (double& value : model->parameters_) {
        if (!(input >> value) || !std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("invalid residual vehicle parameters: " + path);
        }
    }
    for (auto& unit : model->units_) {
        for (double& weight : unit) {
            if (!(input >> weight) || !std::isfinite(weight) || std::abs(weight) > 100.0) {
                throw std::invalid_argument("invalid residual weights: " + path);
            }
        }
    }
    input >> std::ws;
    if (!input.eof()) throw std::invalid_argument("trailing residual data: " + path);
    return model;
}

bool MppiResidual::compatible(const autompc::SimulationOptions& s, double dt) const {
    const std::array<double, 7> actual{dt, s.front_axle, s.rear_axle, s.mass,
        s.yaw_inertia, s.front_cornering_stiffness, s.rear_cornering_stiffness};
    return s.execution_model == "dynamic_bicycle" &&
           std::equal(actual.begin(), actual.end(), parameters_.begin(),
                      [](double a, double b) { return std::abs(a - b) < 1e-9; });
}

autompc::LateralMotion MppiResidual::predict(
    double speed, double steering, autompc::LateralMotion previous) const {
    if (!(speed >= 0.5 && speed <= 2.0 && std::abs(steering) <= 0.7 &&
          std::abs(previous.velocity) <= 1.0 && std::abs(previous.yaw_rate) <= 2.0)) {
        return {};
    }
    autompc::LateralMotion result;
    for (const auto& w : units_) {
        // Antisymmetrization makes mirrored turns agree and keeps zero drift
        // for straight driving even with nonzero hidden biases.
        const double offset = w[0] * speed + w[4];
        const double turn = w[1] * steering + w[2] * previous.velocity +
                            w[3] * previous.yaw_rate;
        const double h = 0.5 * (std::tanh(offset + turn) - std::tanh(offset - turn));
        result.velocity += h * w[5];
        result.yaw_rate += h * w[6];
    }
    return {std::clamp(result.velocity, -0.10, 0.10),
            std::clamp(result.yaw_rate, -0.15, 0.15)};
}

}  // namespace robotnav
