"""Fit a bounded lateral-dynamics residual and check the exported C++ model."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

import autompc
from robotnav import _robotnav


def collect(seed: int, episodes: int, stiffness: float) -> tuple[np.ndarray, np.ndarray]:
    """Pair a nominal step with the observed transition at the same full state."""
    rng = np.random.default_rng(seed)
    nominal = autompc.DynamicBicycleOptions()
    plant = autompc.DynamicBicycleOptions()
    plant.front_cornering_stiffness = plant.rear_cornering_stiffness = stiffness
    samples = []
    for _ in range(episodes):
        actual = autompc.DynamicBicycleSimulator(
            autompc.State(0, 0, 0, rng.uniform(0.5, 2.0)), plant)
        for step in range(100):
            if step % 8 == 0:
                command = autompc.Control(rng.uniform(0.5, 2.0), rng.uniform(-0.7, 0.7))
            vy, yaw = actual.lateral_velocity, actual.yaw_rate
            base = autompc.DynamicBicycleSimulator(
                actual.state, nominal, actual.steering, vy, yaw)
            predicted = base.step(command)
            actual.step(command)
            samples.append((predicted.v, base.steering, vy, yaw,
                            actual.lateral_velocity - base.lateral_velocity,
                            actual.yaw_rate - base.yaw_rate))
    rows = np.asarray(samples)
    return rows[:, :4], rows[:, 4:]


def fit(x: np.ndarray, y: np.ndarray, seed: int, iterations: int) -> np.ndarray:
    """Minibatch Adam on an antisymmetric tanh network, with scaling folded on export."""
    rng = np.random.default_rng(seed)
    scales = np.array([2.0, 0.7, 0.5, 1.0])
    features = np.column_stack((x / scales, np.ones(len(x))))
    mirror = np.array([1, -1, -1, -1, 1])
    weights = rng.normal(0, 0.45, (7, 16))
    first = np.zeros_like(weights)
    second = np.zeros_like(weights)
    for i in range(1, iterations + 1):
        indices = rng.integers(len(x), size=128)
        inputs = features[indices]
        reflected = inputs * mirror
        pos = np.tanh(inputs @ weights[:5])
        neg = np.tanh(reflected @ weights[:5])
        hidden = (pos - neg) * 0.5
        error = hidden @ weights[5:].T - y[indices] / 0.05
        dh = 0.5 * (error @ weights[5:])
        grad = np.vstack((inputs.T @ (dh * (1 - pos**2)) -
                          reflected.T @ (dh * (1 - neg**2)), error.T @ hidden)) / len(indices)
        first = 0.9 * first + 0.1 * grad
        second = 0.999 * second + 0.001 * grad**2
        rate = 0.01 / (1 + 4 * i / iterations)
        weights -= rate * (first / (1 - 0.9**i)) / (np.sqrt(second / (1 - 0.999**i)) + 1e-8)
    weights[:4] /= scales[:, None]
    weights[5:] *= 0.05
    return weights.T


def train(output: Path, seed: int = 42, episodes: int = 100,
          iterations: int = 2500, stiffness: float = 40.0) -> dict:
    if seed < 0 or episodes < 1 or iterations < 1 or not np.isfinite(stiffness) or stiffness <= 0:
        raise ValueError("expected a non-negative seed and positive training parameters")
    output.mkdir(parents=True, exist_ok=True)
    x, y = collect(seed, episodes, stiffness)
    test_x, test_y = collect(seed + 1, max(4, episodes // 5), stiffness)
    units = fit(x, y, seed, iterations)
    model = output / "residual.txt"
    nominal = autompc.DynamicBicycleOptions()
    parameters = [nominal.dt, nominal.front_axle, nominal.rear_axle, nominal.mass,
                  nominal.yaw_inertia, nominal.front_cornering_stiffness,
                  nominal.rear_cornering_stiffness]
    with model.open("w", encoding="ascii") as stream:
        stream.write("ROBOTNAV_MPPI_RESIDUAL_V1\n")
        stream.write(" ".join(map(str, parameters)) + "\n")
        np.savetxt(stream, units, fmt="%.17g")

    # Check native inference, including orientation of the exported matrices.
    delta = np.asarray(_robotnav.predict_mppi_residual(str(model), test_x.tolist()))
    bias = test_x[:, :1] * units[:, 0] + units[:, 4]
    turn = test_x[:, 1:] @ units[:, 1:4].T
    expected = 0.5 * (np.tanh(bias + turn) - np.tanh(bias - turn)) @ units[:, 5:]
    expected = np.clip(expected, [-0.1, -0.15], [0.1, 0.15])
    np.testing.assert_allclose(delta, expected, rtol=1e-10, atol=1e-12)
    summary = {
        "seed": seed, "test_seed": seed + 1, "iterations": iterations,
        "training_samples": len(x), "test_samples": len(test_x),
        "plant_stiffness": stiffness, "nominal_stiffness": parameters[-1],
        "outputs": ["lateral_velocity_m_s", "yaw_rate_rad_s"],
        "nominal_rmse": np.sqrt(np.mean(test_y**2, axis=0)).tolist(),
        "learned_rmse": np.sqrt(np.mean((test_y - delta)**2, axis=0)).tolist(),
    }
    (output / "training.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("build/learning_mppi"))
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--episodes", type=int, default=100)
    parser.add_argument("--iterations", type=int, default=2500)
    parser.add_argument("--stiffness", type=float, default=40.0)
    args = parser.parse_args()
    print(json.dumps(train(args.output_dir, args.seed, args.episodes,
                           args.iterations, args.stiffness), indent=2))
