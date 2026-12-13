"""Compare open-loop MPPI predictions from identical noisy observations."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

import autompc
from robotnav import _robotnav


MODEL = Path(__file__).resolve().parents[1] / "data/models/mppi_residual_40.txt"
# Front/rear cornering stiffness, mass and yaw inertia of the execution vehicle.
PLANTS = {
    "training_vehicle": (40, 40, 20, 10),
    "softer": (25, 25, 20, 10),
    "intermediate": (60, 60, 20, 10),
    "nominal_vehicle": (80, 80, 20, 10),
    "stiffer": (120, 120, 20, 10),
    "asymmetric": (35, 65, 20, 10),
    "heavier": (40, 40, 30, 15),
}
# Position (m), heading (rad), speed (m/s), steering (rad), vy (m/s), yaw rate (rad/s).
NOISE_STD = np.array([0.002, 0.002, 0.002, 0.02, 0.005, 0.02, 0.02])
HORIZONS = (1, 5, 10, 20, 40)


def simulate(parameters, controls):
    options = autompc.DynamicBicycleOptions()
    (options.front_cornering_stiffness, options.rear_cornering_stiffness,
     options.mass, options.yaw_inertia) = parameters
    plant = autompc.DynamicBicycleSimulator(autompc.State(0, 0, 0, 1.2), options)

    def observation():
        s = plant.state
        return s.x, s.y, s.theta, s.v, plant.steering, plant.lateral_velocity, plant.yaw_rate

    trace = [observation()]
    for v, steering in controls:
        plant.step(autompc.Control(v, steering))
        trace.append(observation())
    return np.array(trace)


def evaluate(model=MODEL, seed=123, windows=64):
    if windows < 1 or seed < 0:
        raise ValueError("expected positive windows and a non-negative seed")
    horizon = max(HORIZONS)
    rng = np.random.default_rng(seed)
    controls = np.repeat(rng.uniform([0.55, -0.65], [1.95, 0.65],
                                     size=(windows * horizon // 8, 2)), 8, axis=0)
    noise = rng.normal(size=(len(controls) + 1, len(NOISE_STD))) * NOISE_STD
    rows, diagnostics = [], []
    for name, parameters in PLANTS.items():
        truth = simulate(parameters, controls)
        target = truth[1:, :3].reshape(windows, horizon, 3)
        for level in (0, 1, 3):
            measured = truth + level * noise
            forecasts, history = _robotnav.compare_mppi_rollouts(
                str(model), measured.tolist(), controls.tolist(), horizon)
            estimates = np.asarray(forecasts).reshape(windows, horizon, 3, 3)
            weights, errors = np.asarray(history).T
            diagnostics.append(dict(plant=name, noise=level, weights=weights.tolist(),
                                    standard_errors=errors.tolist(),
                                    mean_weight=float(weights.mean()),
                                    fallback_windows=int(np.sum(weights == 0))))
            for index, mode in enumerate(("nominal", "learned", "adaptive")):
                diff = estimates[:, :, index] - target
                distance = np.linalg.norm(diff[:, :, :2], axis=-1)
                heading = np.arctan2(np.sin(diff[:, :, 2]), np.cos(diff[:, :, 2]))
                for h in HORIZONS:
                    d = distance[:, h - 1]
                    rows.append(dict(plant=name, noise=level, mode=mode, steps=h,
                                     position_rmse_m=float(np.sqrt(np.mean(d**2))),
                                     position_p95_m=float(np.percentile(d, 95)),
                                     heading_rmse_rad=float(np.sqrt(np.mean(heading[:, h - 1]**2)))))
    return dict(seed=seed, windows=windows, dt=0.05, plants=PLANTS,
                noise_std=NOISE_STD.tolist(), rows=rows, diagnostics=diagnostics)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--seed", type=int, default=123)
    parser.add_argument("--windows", type=int, default=64)
    parser.add_argument("--output", type=Path, default=Path("build/learning_mppi/transfer.json"))
    args = parser.parse_args()
    report = evaluate(args.model, args.seed, args.windows)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(args.output)
