"""Small deterministic fit with native inference on independent trajectories."""

from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
from robotnav import _robotnav

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "autoplanner" / "scripts"))
from benchmark_mppi_residual import VARIANTS, paired_summary
from train_mppi_residual import train
from evaluate_mppi_transfer import MODEL, PLANTS, evaluate, simulate


class PairedBenchmarkTest(unittest.TestCase):
    def test_common_success_filter_and_pairing(self):
        rows = [dict(plant_stiffness=k, route="turn", seed=7, variant=v,
                     success=True, mean_error_m=0.25, status="success")
                for k in (40, 80) for v in VARIANTS]
        rows[1].update(success=False, mean_error_m=0.001, status="controller_infeasible")
        rows[5]["mean_error_m"] = 0.125
        result = paired_summary(rows)
        self.assertEqual(result["common_successes_with_trace"], 1)
        learned = result["variants"]["learned"]
        self.assertEqual(learned["lost_vs_nominal"], 1)
        self.assertEqual(learned["mean_delta_vs_nominal_m"], -0.125)
        self.assertEqual(result["failures"][0]["plant_stiffness"], 40)
        self.assertIsNone(paired_summary(rows[:4])["variants"]["learned"]["mean_error_m"])
        with self.assertRaises(ValueError):
            paired_summary(rows[:-1])
        with self.assertRaises(ValueError):
            paired_summary(rows + rows[:1])


class ResidualTrainingTest(unittest.TestCase):
    def test_forecast_uses_only_observations_available_at_start(self):
        controls = np.array([[1.5, 0.5]] * 10 + [[1.5, -0.5]] * 10)
        controls = np.tile(controls, (4, 1))
        truth = simulate(PLANTS["training_vehicle"], controls)
        predicted, diagnostics = _robotnav.compare_mppi_rollouts(
            str(MODEL), truth.tolist(), controls.tolist(), 40)
        changed = truth.copy()
        changed[41:, :3] += 0.5
        other, other_diagnostics = _robotnav.compare_mppi_rollouts(
            str(MODEL), changed.tolist(), controls.tolist(), 40)
        self.assertEqual(predicted, other)
        self.assertEqual(diagnostics, other_diagnostics)
        self.assertEqual(diagnostics[0][0], 0)
        self.assertGreater(diagnostics[1][0], 0.9)
        with self.assertRaises(ValueError):
            _robotnav.compare_mppi_rollouts(str(MODEL), truth.tolist(), controls.tolist(), 30)

    def test_transfer_includes_noise_and_preserves_nominal_vehicle(self):
        report = evaluate(windows=5)
        self.assertEqual(len(report["rows"]), len(PLANTS) * 3 * 3 * 5)
        for row in report["rows"]:
            self.assertTrue(np.isfinite(row["position_rmse_m"]))
            if row["plant"] == "nominal_vehicle" and not row["noise"] and row["mode"] == "adaptive":
                self.assertLess(row["position_rmse_m"], 1e-10)

    def test_export_and_native_prediction_improve_both_channels(self):
        with tempfile.TemporaryDirectory() as tmp:
            metrics = train(Path(tmp), episodes=12, iterations=500)
            self.assertNotEqual(metrics["test_seed"], metrics["seed"])
            for learned, baseline in zip(metrics["learned_rmse"], metrics["nominal_rmse"]):
                self.assertLess(learned, 0.5 * baseline)


if __name__ == "__main__":
    unittest.main()
