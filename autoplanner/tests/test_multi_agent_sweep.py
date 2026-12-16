#!/usr/bin/env python3
"""Unit tests for multi-agent schema helpers, timeouts, manifests, and plotting."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIR))

from experiment_schema import ExperimentManifest, RunArtifact  # noqa: E402
from multi_agent_experiment import (  # noqa: E402
    atomic_write_json,
    build_timeout_artifact,
    summarize_sweep_group,
    write_scenario_manifests,
)
from plot_multi_agent_sweep import _aggregate  # noqa: E402
from validation_suites import MultiAgentCaseSpec  # noqa: E402


class MultiAgentSweepHelperTests(unittest.TestCase):
    def test_timeout_artifact_round_trips_and_marks_timed_out(self) -> None:
        case = MultiAgentCaseSpec(
            algorithm="ecbs",
            starts=((2, 2), (8, 2)),
            goals=((8, 2), (2, 2)),
            max_cbs_nodes=500,
            suboptimality_bound=1.5,
            continuous_execution=True,
            execution_model="dynamic_bicycle",
            controller="stanley",
        )
        row, artifact = build_timeout_artifact(
            scenario_id="timeout_case",
            map_path="simple_50x50.txt",
            case=case,
            seed=42,
            timeout_s=0.25,
        )
        self.assertFalse(row["success"])
        self.assertTrue(row["timed_out"])
        self.assertFalse(artifact.metrics.run_success)
        self.assertIsNotNone(artifact.multi_agent_metrics)
        assert artifact.multi_agent_metrics is not None
        self.assertTrue(artifact.multi_agent_metrics.timed_out)

        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            run_path = out / "run.json"
            atomic_write_json(run_path, artifact.to_dict())
            restored = RunArtifact.load_json(run_path)
            self.assertEqual(restored, artifact)

            manifests = write_scenario_manifests(out, [artifact])
            self.assertIn("timeout_case", manifests)
            restored_manifest = ExperimentManifest.load_json(manifests["timeout_case"])
            self.assertEqual(len(restored_manifest.runs), 1)
            index = json.loads((out / "experiment_index.json").read_text(encoding="utf-8"))
            self.assertEqual(index["total_runs"], 1)

            summary = summarize_sweep_group(
                algorithm="ecbs",
                suboptimality_bound=1.5,
                seed=42,
                agents=2,
                max_time_steps=120,
                max_cbs_nodes=500,
                artifacts=[artifact],
            )
            self.assertEqual(summary["timeouts"], 1)
            self.assertEqual(summary["successes"], 0)
            self.assertEqual(summary["success_rate"], 0.0)

    def test_plot_aggregate_distinguishes_prioritized_cbs_and_ecbs(self) -> None:
        rows = [
            {
                "algorithm": "prioritized",
                "suboptimality_bound": 1.0,
                "agents": 3,
                "max_cbs_nodes": 1000,
                "success_rate": 0.5,
                "mean_successful_makespan": 10.0,
                "mean_runtime_ms": 1.0,
                "mean_vertex_conflicts": 2.0,
            },
            {
                "algorithm": "cbs",
                "suboptimality_bound": 1.0,
                "agents": 3,
                "max_cbs_nodes": 1000,
                "success_rate": 0.8,
                "mean_successful_makespan": 9.0,
                "mean_runtime_ms": 5.0,
                "mean_vertex_conflicts": 4.0,
            },
            {
                "algorithm": "ecbs",
                "suboptimality_bound": 1.5,
                "agents": 3,
                "max_cbs_nodes": 1000,
                "success_rate": 1.0,
                "mean_successful_makespan": 9.5,
                "mean_runtime_ms": 2.0,
                "mean_vertex_conflicts": 1.0,
            },
        ]
        agg = _aggregate(rows)
        self.assertIn(("prioritized", 1.0, 3, 1000), agg)
        self.assertIn(("cbs", 1.0, 3, 1000), agg)
        self.assertIn(("ecbs", 1.5, 3, 1000), agg)
        self.assertEqual(agg[("ecbs", 1.5, 3, 1000)]["success_rate"], 1.0)


if __name__ == "__main__":
    unittest.main()
