"""Run paired closed-loop MPPI trials against a mismatched dynamic bicycle."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import subprocess


ROOT = Path(__file__).resolve().parents[2]
VARIANTS = ("nominal", "learned", "adaptive", "matched")
ROUTES = {"straight": (2, 2, 12, 2), "turn": (2, 2, 24, 4),
          "crossing": (2, 12, 25, 20)}


def compare(binary: Path, output: Path, seeds: list[int], max_steps: int = 1200,
            plant_stiffness: float | None = None) -> list[dict]:
    if max_steps < 1 or not seeds or any(seed < 0 for seed in seeds):
        raise ValueError("expected positive step budget and non-negative seeds")
    output = output.resolve()
    training = json.loads((output / "training.json").read_text())
    results = output / f"steps_{max_steps}"
    stiffness = training["plant_stiffness"] if plant_stiffness is None else plant_stiffness
    if not math.isfinite(stiffness) or stiffness <= 0:
        raise ValueError("expected finite positive plant stiffness")
    if plant_stiffness is not None:
        results = results / f"stiffness_{stiffness:g}"
    scale = training["nominal_stiffness"] / stiffness
    rows = []
    for route, (sx, sy, gx, gy) in ROUTES.items():
        for seed in seeds:
            for variant in VARIANTS:
                directory = results / route / str(seed) / variant
                directory.mkdir(parents=True, exist_ok=True)
                scenario = directory / "scenario.yaml"
                config = f"""map:
  path: {ROOT / 'autoplanner/data/maps/simple_50x50.txt'}
start:
  x: {sx}
  y: {sy}
goal:
  x: {gx}
  y: {gy}
planner:
  name: astar
controller:
  name: stanley
smoothing:
  name: shortcut
pipeline:
  max_steps: {max_steps}
trajectory:
  sample_spacing: 0.25
  target_velocity: 1.5
simulation:
  execution_model: dynamic_bicycle
  dt: 0.05
  front_cornering_stiffness: {stiffness}
  rear_cornering_stiffness: {stiffness}
safety:
  goal_tolerance: 0.75
  enforce_collision: true
local_planner:
  name: mppi
  mppi:
    rollouts: 32
    horizon: 20
    prediction_time: 1.0
    random_seed: {seed}
    prediction_stiffness_scale: {1.0 if variant == "matched" else scale}
"""
                if variant in ("learned", "adaptive"):
                    config += f"    residual_model: {output / 'residual.txt'}\n"
                if variant == "adaptive":
                    config += "    adaptive_residual: true\n"
                scenario.write_text(config)
                run = subprocess.run([binary, "--scenario", scenario, "--output-dir", directory],
                                     capture_output=True, text=True, timeout=120)
                if run.returncode not in (0, 2):
                    raise RuntimeError(run.stderr or run.stdout)
                metrics = json.loads((directory / "metrics.json").read_text())
                if metrics["status_code"] == "invalid_configuration":
                    raise RuntimeError(metrics["message"])
                if metrics["mppi_residual_enabled"] != (variant in ("learned", "adaptive")):
                    raise RuntimeError("MPPI model selection mismatch")
                if metrics["mppi_adaptive_residual"] != (variant == "adaptive"):
                    raise RuntimeError("MPPI adaptation setting mismatch")
                with (directory / "trace.csv").open() as stream:
                    errors = [abs(float(r["cross_track_error"])) for r in csv.DictReader(stream)]
                cycles = metrics["controller_trace_steps"]
                rows.append(dict(route=route, seed=seed, variant=variant, plant_stiffness=stiffness,
                                 status=metrics["status_code"], success=metrics["success"],
                                 safe_stop=metrics["safe_stop"], steps=len(errors),
                                 mean_weight=metrics["mean_mppi_residual_weight"],
                                 fallback_cycles=metrics["mppi_residual_fallback_cycles"],
                                 mean_error_m=statistics.fmean(errors) if errors else None,
                                 mean_planner_ms=metrics["local_planner_time_ms"] / cycles
                                 if cycles else None))
    save_results(results, rows)
    return rows


def save_results(results: Path, rows: list[dict]) -> None:
    results.mkdir(parents=True, exist_ok=True)
    (results / "comparison.json").write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")
    summary = {}
    for variant in VARIANTS:
        cases = [row for row in rows if row["variant"] == variant]
        summary[variant] = {"runs": len(cases),
                            "successes": sum(row["success"] for row in cases),
                            "collisions": sum(row["status"] == "collision" for row in cases),
                            "safe_stops": sum(row["safe_stop"] for row in cases)}
        for metric in ("mean_error_m", "mean_planner_ms"):
            values = [row[metric] for row in cases if row[metric] is not None]
            summary[variant][metric] = statistics.fmean(values) if values else None
    (results / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("build/learning_mppi"))
    parser.add_argument("--plant-stiffness", type=float, nargs="+",
                        help="one or more common front/rear execution stiffnesses")
    parser.add_argument("--max-steps", type=int, default=1200)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 17, 27])
    args = parser.parse_args()
    runs = []
    for stiffness in args.plant_stiffness or [None]:
        runs.extend(compare(args.binary, args.output_dir, args.seeds, args.max_steps, stiffness))
    if args.plant_stiffness and len(args.plant_stiffness) > 1:
        save_results(args.output_dir / f"steps_{args.max_steps}" / "combined", runs)
    for row in runs:
        print(json.dumps(row))
