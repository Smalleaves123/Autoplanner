from __future__ import annotations

from dataclasses import replace
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import robotnav

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = ROOT / "autoplanner" / "scripts"
MAP = ROOT / "autoplanner" / "data" / "maps" / "simple_50x50.txt"


class MultiAgentTests(unittest.TestCase):
    def test_cooperative_plan_avoids_vertex_conflicts(self) -> None:
        result = robotnav.plan_cooperative(
            MAP, [(2, 2), (8, 2)], [(8, 2), (2, 2)],
            allow_diagonal=False)
        self.assertTrue(result.success)
        self.assertEqual(result.planned_agents, 2)
        self.assertEqual(len(result.plans), 2)
        first, second = result.plans
        horizon = max(len(first.path), len(second.path))
        for index in range(horizon):
            self.assertNotEqual(
                first.path[min(index, len(first.path) - 1)],
                second.path[min(index, len(second.path) - 1)])

    def test_rejects_mismatched_agents(self) -> None:
        with self.assertRaises(ValueError):
            robotnav.plan_cooperative(MAP, [(1, 1)], [(2, 2), (3, 3)])

    def test_cbs_resolves_shared_destination(self) -> None:
        result = robotnav.plan_cooperative(
            MAP,
            [(2, 2), (8, 2), (2, 8)],
            [(5, 5), (5, 5), (5, 5)],
            allow_diagonal=False,
            algorithm="cbs",
        )
        self.assertTrue(result.success, result.message)
        self.assertEqual(result.planned_agents, 3)
        self.assertTrue(all(plan.success for plan in result.plans))

    def test_rejects_invalid_priority_order(self) -> None:
        with self.assertRaises(ValueError):
            robotnav.plan_cooperative(
                MAP, [(2, 2), (8, 2)], [(8, 2), (2, 2)],
                priority_order=[0, 0])

    def test_ecbs_plans_within_bound(self) -> None:
        result = robotnav.plan_cooperative(
            MAP,
            [(2, 2), (8, 2), (2, 8), (8, 8)],
            [(8, 8), (2, 8), (8, 2), (2, 2)],
            allow_diagonal=False,
            algorithm="ecbs",
            suboptimality_bound=1.5,
        )
        self.assertTrue(result.success, result.message)
        self.assertEqual(result.planned_agents, 4)
        self.assertGreaterEqual(result.expanded_high_level_nodes, 1)
        self.assertGreater(result.lower_bound_cost, 0.0)
        self.assertLessEqual(
            result.solution_cost, 1.5 * result.lower_bound_cost + 1e-6)

    def test_rejects_invalid_suboptimality_bound(self) -> None:
        with self.assertRaises(ValueError):
            robotnav.plan_cooperative(
                MAP, [(2, 2)], [(8, 8)],
                algorithm="ecbs", suboptimality_bound=0.8)

    def test_continuous_simulation_across_execution_models(self) -> None:
        plan = robotnav.plan_cooperative(
            MAP, [(2, 2), (8, 2)], [(8, 2), (2, 2)],
            allow_diagonal=False, algorithm="ecbs", suboptimality_bound=1.5)
        self.assertTrue(plan.success, plan.message)
        base_config = robotnav.MultiAgentSimulationConfig()
        for model in ("kinematic_bicycle", "dynamic_bicycle", "differential_drive"):
            with self.subTest(execution_model=model):
                sim_result = robotnav.simulate_cooperative(
                    MAP,
                    plan,
                    replace(
                        base_config,
                        simulation=replace(
                            base_config.simulation, execution_model=model
                        ),
                    ),
                )
                self.assertTrue(sim_result.success, sim_result.message)
                self.assertEqual(sim_result.status, "goal_reached")
                self.assertEqual(sim_result.pairwise_collision_steps, 0)
                self.assertEqual(sim_result.map_collision_steps, 0)
                self.assertTrue(sim_result.all_goals_reached)
                self.assertGreater(sim_result.steps, 0)
                self.assertGreater(len(sim_result.trace), 0)

    def test_multi_agent_benchmark_writes_continuous_manifest(self) -> None:
        sys.path.insert(0, str(SCRIPTS_DIR))
        from experiment_schema import ExperimentManifest

        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "bench"
            completed = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS_DIR / "multi_agent_benchmark.py"),
                    "--map", str(MAP),
                    "--scenario", "crossing",
                    "--algorithm", "all",
                    "--continuous",
                    "--execution-model", "dynamic_bicycle",
                    "--output-dir", str(out_dir),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(completed.returncode, 0, completed.stderr)
            manifest_path = out_dir / "manifests" / "crossing.json"
            self.assertTrue(manifest_path.exists())
            manifest = ExperimentManifest.load_json(manifest_path)
            self.assertEqual(len(manifest.runs), 3)
            self.assertTrue(all(run.metrics.run_success for run in manifest.runs))
            self.assertTrue(all(
                run.scenario.backend.model == "constrained_dynamic_bicycle"
                for run in manifest.runs
            ))

    def test_multi_agent_sweep_resume_timeout_and_failure_bundle(self) -> None:
        sys.path.insert(0, str(SCRIPTS_DIR))
        from failure_replay import FailureBundle, replay_bundle

        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "sweep"
            sweep_script = SCRIPTS_DIR / "multi_agent_sweep.py"

            first = subprocess.run(
                [
                    sys.executable,
                    str(sweep_script),
                    "--map", str(MAP),
                    "--output-dir", str(out_dir),
                    "--seeds", "20260927",
                    "--agent-counts", "3",
                    "--cbs-node-budgets", "500",
                    "--algorithms", "cbs,ecbs",
                    "--suboptimality-bounds", "1.5",
                    "--scenarios-per-seed", "1",
                    "--max-time-steps", "2",
                    "--case-timeout-s", "15.0",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(first.returncode, 0, first.stderr)
            sweep_json = json.loads((out_dir / "multi_agent_sweep.json").read_text(encoding="utf-8"))
            self.assertEqual(sweep_json["resumed_cases"], 0)
            self.assertGreaterEqual(len(sweep_json["failure_bundles"]), 1)

            # Re-running with --resume reuses checkpoints without redoing cases.
            second = subprocess.run(
                [
                    sys.executable,
                    str(sweep_script),
                    "--map", str(MAP),
                    "--output-dir", str(out_dir),
                    "--seeds", "20260927",
                    "--agent-counts", "3",
                    "--cbs-node-budgets", "500",
                    "--algorithms", "cbs,ecbs",
                    "--suboptimality-bounds", "1.5",
                    "--scenarios-per-seed", "1",
                    "--max-time-steps", "2",
                    "--case-timeout-s", "15.0",
                    "--resume",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(second.returncode, 0, second.stderr)
            resumed_json = json.loads((out_dir / "multi_agent_sweep.json").read_text(encoding="utf-8"))
            self.assertEqual(resumed_json["resumed_cases"], 2)

            bundle_path = Path(sweep_json["failure_bundles"][0])
            self.assertTrue(bundle_path.exists())
            bundle = FailureBundle.load_json(bundle_path)
            rc, reproduced, artifact = replay_bundle(
                bundle, Path(tmp) / "replayed", ROOT)
            self.assertEqual(rc, 0)
            self.assertTrue(reproduced)
            self.assertTrue(artifact.exists())

            replay_cli = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS_DIR / "replay_failure.py"),
                    str(bundle_path),
                    "--output-dir", str(Path(tmp) / "replayed_cli"),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(replay_cli.returncode, 0, replay_cli.stderr)
            self.assertIn("Failure reproduced: yes", replay_cli.stdout)

    def test_multi_agent_sweep_records_per_case_timeout(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "timeout_sweep"
            completed = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS_DIR / "multi_agent_sweep.py"),
                    "--map", str(MAP),
                    "--output-dir", str(out_dir),
                    "--seeds", "20260927",
                    "--agent-counts", "3",
                    "--cbs-node-budgets", "500",
                    "--algorithms", "ecbs",
                    "--scenarios-per-seed", "1",
                    "--case-timeout-s", "0.0001",
                    "--no-minimize-failures",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(completed.returncode, 0, completed.stderr)
            sweep_json = json.loads((out_dir / "multi_agent_sweep.json").read_text(encoding="utf-8"))
            self.assertEqual(sweep_json["runs"][0]["timeouts"], 1)
            self.assertEqual(sweep_json["runs"][0]["successes"], 0)
            self.assertEqual(len(sweep_json["failure_bundles"]), 1)

    def test_continuous_simulation_saves_trace_csv(self) -> None:
        plan = robotnav.plan_cooperative(
            MAP, [(2, 2), (8, 2)], [(8, 2), (2, 2)],
            allow_diagonal=False, algorithm="ecbs")
        sim_result = robotnav.simulate_cooperative(MAP, plan)
        self.assertTrue(sim_result.success, sim_result.message)
        with tempfile.TemporaryDirectory() as tmp:
            trace_csv = Path(tmp) / "continuous_trace.csv"
            sim_result.save_trace_csv(trace_csv)
            lines = trace_csv.read_text(encoding="utf-8").splitlines()
            self.assertGreater(len(lines), 10)
            self.assertIn("cross_track_error", lines[0])



if __name__ == "__main__":
    unittest.main()
