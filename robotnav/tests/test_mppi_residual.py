"""Small deterministic fit with native inference on independent trajectories."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "autoplanner" / "scripts"))
from train_mppi_residual import train


class ResidualTrainingTest(unittest.TestCase):
    def test_export_and_native_prediction_improve_both_channels(self):
        with tempfile.TemporaryDirectory() as tmp:
            metrics = train(Path(tmp), episodes=12, iterations=500)
            self.assertNotEqual(metrics["test_seed"], metrics["seed"])
            for learned, baseline in zip(metrics["learned_rmse"], metrics["nominal_rmse"]):
                self.assertLess(learned, 0.5 * baseline)


if __name__ == "__main__":
    unittest.main()
