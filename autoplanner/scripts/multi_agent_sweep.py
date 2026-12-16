#!/usr/bin/env python3
"""Sweep multi-agent solver settings over deterministic random scenarios."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from experiment_schema import ExperimentManifest, RunArtifact
from multi_agent_benchmark import _random_scenarios
from multi_agent_experiment import (
    atomic_write_json,
    execute_multi_agent_case,
    preserve_multi_agent_failure,
    run_case_subprocess,
    summarize_sweep_group,
    write_scenario_manifests,
)
from validation_suites import MultiAgentCaseSpec, ValidationCase

_SUPPORTED_ALGORITHMS = ("prioritized", "cbs", "ecbs")


def _ints(value: str, flag: str) -> list[int]:
    try:
        values = [int(item.strip()) for item in value.split(",") if item.strip()]
    except ValueError as error:
        raise SystemExit(f"{flag} must be comma-separated integers") from error
    if not values or any(item <= 0 for item in values):
        raise SystemExit(f"{flag} must contain positive integers")
    return values


def _floats(value: str, flag: str, *, minimum: float = 1.0) -> list[float]:
    try:
        values = [float(item.strip()) for item in value.split(",") if item.strip()]
    except ValueError as error:
        raise SystemExit(f"{flag} must be comma-separated numbers") from error
    if not values or any(item < minimum for item in values):
        raise SystemExit(f"{flag} values must be >= {minimum}")
    return values


def _algorithms(value: str) -> list[str]:
    values = [item.strip() for item in value.split(",") if item.strip()]
    if not values or any(item not in _SUPPORTED_ALGORITHMS for item in values):
        raise SystemExit(
            f"--algorithms must be comma-separated subset of {_SUPPORTED_ALGORITHMS}"
        )
    return values


def _run_replay_case(
    *,
    map_path: Path,
    case_path: Path,
    output_dir: Path,
    coordinate_agents: bool,
) -> int:
    case = ValidationCase.from_dict(json.loads(case_path.read_text(encoding="utf-8")))
    if case.kind != "multi_agent" or case.multi_agent is None:
        raise SystemExit("--replay-case requires a 'multi_agent' ValidationCase")
    spec = case.multi_agent
    _, artifact = execute_multi_agent_case(
        scenario_id=case.case_id,
        map_path=map_path,
        output_dir=output_dir,
        starts=spec.starts,
        goals=spec.goals,
        algorithm=spec.algorithm,
        allow_diagonal=spec.allow_diagonal,
        allow_wait=spec.allow_wait,
        allow_shared_goals=spec.allow_shared_goals,
        max_time_steps=spec.max_time_steps,
        max_cbs_nodes=spec.max_cbs_nodes,
        suboptimality_bound=spec.suboptimality_bound,
        priority_order=spec.priority_order or None,
        continuous_execution=spec.continuous_execution,
        execution_model=spec.execution_model,
        controller=spec.controller,
        coordinate_agents=coordinate_agents,
        seed=case.seed,
    )
    atomic_write_json(output_dir / "run_artifact.json", artifact.to_dict())
    manifest = ExperimentManifest(case.case_id, (artifact,))
    atomic_write_json(output_dir / "experiment_manifest.json", manifest.to_dict())
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", default="autoplanner/data/maps/simple_50x50.txt")
    parser.add_argument("--output-dir", default="autoplanner/results/multi_agent_sweep")
    parser.add_argument("--seeds", default="20260927,20260928")
    parser.add_argument("--agent-counts", default="2,3,4")
    parser.add_argument("--cbs-node-budgets", default="1000,5000,10000")
    parser.add_argument("--algorithms", default="prioritized,cbs,ecbs")
    parser.add_argument("--suboptimality-bounds", default="1.5")
    parser.add_argument("--scenarios-per-seed", type=int, default=5)
    parser.add_argument("--max-time-steps", type=int, default=120)
    parser.add_argument("--continuous", action="store_true")
    parser.add_argument(
        "--execution-model",
        choices=("kinematic_bicycle", "dynamic_bicycle", "differential_drive"),
        default="kinematic_bicycle",
    )
    parser.add_argument(
        "--controller",
        choices=("pid", "pure_pursuit", "stanley", "mpc"),
        default="pure_pursuit",
    )
    parser.add_argument("--no-coordinate-agents", action="store_true")
    parser.add_argument(
        "--resume", action="store_true",
        help="reuse valid per-case RunArtifact checkpoints under output-dir/cases/",
    )
    parser.add_argument(
        "--case-timeout-s", type=float, default=0.0,
        help="per-case subprocess wall-clock timeout in seconds (0 disables)",
    )
    parser.add_argument(
        "--no-minimize-failures", action="store_true",
        help="preserve failed cases without greedy agent minimization",
    )
    parser.add_argument(
        "--replay-case",
        help="execute one serialized multi-agent ValidationCase JSON into --output-dir",
    )
    args = parser.parse_args(argv)

    map_path = Path(args.map).expanduser()
    output_dir = Path(args.output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    if args.replay_case:
        return _run_replay_case(
            map_path=map_path,
            case_path=Path(args.replay_case).expanduser(),
            output_dir=output_dir,
            coordinate_agents=not args.no_coordinate_agents,
        )

    if args.scenarios_per_seed <= 0 or args.max_time_steps <= 0:
        raise SystemExit("scenario and time limits must be positive")
    if args.case_timeout_s < 0.0:
        raise SystemExit("--case-timeout-s must be non-negative")

    seeds = _ints(args.seeds, "--seeds")
    agent_counts = _ints(args.agent_counts, "--agent-counts")
    node_budgets = _ints(args.cbs_node_budgets, "--cbs-node-budgets")
    algorithms = _algorithms(args.algorithms)
    ecbs_bounds = _floats(args.suboptimality_bounds, "--suboptimality-bounds")

    cases_dir = output_dir / "cases"
    traces_dir = output_dir / "traces"
    failures_dir = output_dir / "failures"
    sweep_script = Path(__file__).resolve()

    rows: list[dict[str, object]] = []
    scenario_manifest: list[dict[str, object]] = []
    all_artifacts: list[RunArtifact] = []
    failure_bundles: list[str] = []
    resumed_cases = 0

    for agents in agent_counts:
        for seed in seeds:
            scenarios = _random_scenarios(
                map_path, args.scenarios_per_seed, agents, seed)
            scenario_manifest.append({
                "seed": seed,
                "agents": agents,
                "scenarios": [
                    {"name": name, "starts": starts, "goals": goals}
                    for name, (starts, goals), _ in scenarios
                ],
            })
            for max_cbs_nodes in node_budgets:
                for algorithm in algorithms:
                    bounds = ecbs_bounds if algorithm == "ecbs" else [1.0]
                    for bound in bounds:
                        group_artifacts: list[RunArtifact] = []
                        bound_tag = f"w{str(bound).replace('.', '_')}"
                        for sc_name, (starts, goals), sc_seed in scenarios:
                            case_id = (
                                f"a{agents}_s{seed}_b{max_cbs_nodes}_"
                                f"{algorithm}_{bound_tag}_{sc_name}"
                            )
                            checkpoint_path = cases_dir / f"{case_id}.json"
                            artifact: RunArtifact | None = None
                            if args.resume and checkpoint_path.exists():
                                try:
                                    artifact = RunArtifact.load_json(checkpoint_path)
                                    resumed_cases += 1
                                except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError):
                                    artifact = None

                            case_spec = MultiAgentCaseSpec(
                                algorithm=algorithm,
                                starts=tuple((int(p[0]), int(p[1])) for p in starts),
                                goals=tuple((int(p[0]), int(p[1])) for p in goals),
                                max_time_steps=args.max_time_steps,
                                max_cbs_nodes=max_cbs_nodes,
                                suboptimality_bound=bound,
                                continuous_execution=args.continuous,
                                execution_model=args.execution_model,
                                controller=args.controller,
                                case_timeout_s=args.case_timeout_s,
                            )
                            validation_case = ValidationCase(
                                case_id=case_id,
                                kind="multi_agent",
                                seed=int(sc_seed),
                                multi_agent=case_spec,
                            )

                            if artifact is None:
                                if args.case_timeout_s > 0.0:
                                    case_work = traces_dir / case_id
                                    _, artifact, _, _ = run_case_subprocess(
                                        sweep_script=sweep_script,
                                        map_path=map_path,
                                        case=validation_case,
                                        work_dir=case_work,
                                        timeout_s=args.case_timeout_s,
                                    )
                                    if artifact is None:
                                        raise SystemExit(
                                            f"subprocess produced no artifact for {case_id}"
                                        )
                                else:
                                    _, artifact = execute_multi_agent_case(
                                        scenario_id=case_id,
                                        map_path=map_path,
                                        output_dir=traces_dir,
                                        starts=starts,
                                        goals=goals,
                                        algorithm=algorithm,
                                        allow_diagonal=False,
                                        allow_wait=True,
                                        max_time_steps=args.max_time_steps,
                                        max_cbs_nodes=max_cbs_nodes,
                                        suboptimality_bound=bound,
                                        continuous_execution=args.continuous,
                                        execution_model=args.execution_model,
                                        controller=args.controller,
                                        coordinate_agents=not args.no_coordinate_agents,
                                        seed=int(sc_seed),
                                        trace_prefix=case_id,
                                    )
                                atomic_write_json(checkpoint_path, artifact.to_dict())

                            if not artifact.metrics.run_success:
                                existing_bundle = failures_dir / case_id / "failure_case.json"
                                if args.resume and existing_bundle.exists():
                                    bundle_path = existing_bundle
                                else:
                                    bundle_path = preserve_multi_agent_failure(
                                        failures_dir=failures_dir,
                                        sweep_script=sweep_script,
                                        map_path=map_path,
                                        case=validation_case,
                                        work_dir=traces_dir / f"{case_id}_failure",
                                        timeout_s=args.case_timeout_s,
                                        minimize=not args.no_minimize_failures,
                                    )
                                failure_bundles.append(str(bundle_path))

                            group_artifacts.append(artifact)
                            all_artifacts.append(artifact)

                        rows.append(summarize_sweep_group(
                            algorithm=algorithm,
                            suboptimality_bound=bound,
                            seed=seed,
                            agents=agents,
                            max_time_steps=args.max_time_steps,
                            max_cbs_nodes=max_cbs_nodes,
                            artifacts=group_artifacts,
                        ))

    write_scenario_manifests(output_dir, all_artifacts)

    csv_path = output_dir / "multi_agent_sweep.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=tuple(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    json_path = output_dir / "multi_agent_sweep.json"
    atomic_write_json(json_path, {
        "benchmark": "multi_agent_solver_sweep",
        "map": str(map_path),
        "resumed_cases": resumed_cases,
        "failure_bundles": failure_bundles,
        "parameters": {
            "seeds": seeds,
            "agent_counts": agent_counts,
            "cbs_node_budgets": node_budgets,
            "algorithms": algorithms,
            "suboptimality_bounds": ecbs_bounds,
            "scenarios_per_seed": args.scenarios_per_seed,
            "max_time_steps": args.max_time_steps,
            "continuous": args.continuous,
            "execution_model": args.execution_model if args.continuous else "discrete",
            "controller": args.controller if args.continuous else "none",
            "case_timeout_s": args.case_timeout_s,
        },
        "scenario_manifest": scenario_manifest,
        "runs": rows,
    })
    print(json_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
