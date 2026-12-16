#!/usr/bin/env python3
"""Shared execution, checkpoint, and schema helpers for multi-agent experiments."""

from __future__ import annotations

import csv
from dataclasses import replace
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time
from typing import Any, Sequence

from experiment_schema import (
    AgentEndpointSpec,
    BackendSpec,
    ExperimentManifest,
    MultiAgentRunMetrics,
    MultiAgentSpec,
    RunArtifact,
    RunMetrics,
    ScenarioSpec,
    SimulationSpec,
    save_json,
)
from failure_replay import (
    minimize_failure_case,
    preserve_failure_bundle,
)
from validation_suites import MultiAgentCaseSpec, ValidationCase

_EXECUTION_MODEL_MAP = {
    "kinematic_bicycle": "constrained_bicycle",
    "dynamic_bicycle": "constrained_dynamic_bicycle",
    "differential_drive": "constrained_differential_drive",
}


def atomic_write_json(path: str | Path, data: Any) -> Path:
    """Write JSON atomically via a temporary file in the same directory."""

    target = Path(path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_name(f".{target.name}.{os.getpid()}.tmp")
    with tmp.open("w", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write("\n")
    os.replace(tmp, target)
    return target


def write_discrete_trace(
    path: Path,
    starts: Sequence[Sequence[int]],
    goals: Sequence[Sequence[int]],
    result: Any,
) -> int:
    """Write a padded, long-form discrete multi-agent trace CSV."""

    makespan = max((len(plan.path) for plan in result.plans), default=0)
    fields = (
        "time_step", "agent", "x", "y", "start_x", "start_y",
        "goal_x", "goal_y", "active", "wait", "planned", "success",
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for agent, (start, goal) in enumerate(zip(starts, goals)):
            plan = result.plans[agent] if agent < len(result.plans) else None
            points = list(plan.path) if plan is not None else []
            planned = bool(plan is not None and plan.success)
            for time_step in range(makespan):
                if time_step < len(points):
                    point = points[time_step]
                elif points:
                    point = points[-1]
                else:
                    point = (float(start[0]), float(start[1]))
                previous = (
                    points[time_step - 1]
                    if 0 < time_step < len(points)
                    else point
                )
                writer.writerow({
                    "time_step": time_step,
                    "agent": agent,
                    "x": point[0],
                    "y": point[1],
                    "start_x": start[0],
                    "start_y": start[1],
                    "goal_x": goal[0],
                    "goal_y": goal[1],
                    "active": planned and time_step < len(points),
                    "wait": planned and time_step > 0 and point == previous,
                    "planned": planned,
                    "success": planned,
                })
    return makespan


def build_multi_agent_scenario_spec(
    *,
    scenario_id: str,
    map_path: str,
    trace_csv: str,
    algorithm: str,
    starts: Sequence[Sequence[int]],
    goals: Sequence[Sequence[int]],
    allow_diagonal: bool,
    allow_wait: bool,
    allow_shared_goals: bool,
    max_time_steps: int,
    max_cbs_nodes: int,
    suboptimality_bound: float,
    priority_order: Sequence[int],
    continuous_execution: bool,
    execution_model: str,
    controller: str,
    seed: int,
    agent_radius: float = 0.25,
    dt: float = 0.05,
    max_steps: int = 1,
    metadata: dict[str, Any] | None = None,
) -> ScenarioSpec:
    if continuous_execution:
        backend = BackendSpec("kinematic", _EXECUTION_MODEL_MAP[execution_model])
    else:
        backend = BackendSpec("discrete", "grid_2d")
    agents = tuple(
        AgentEndpointSpec(
            agent_id=f"agent_{index}",
            start=(float(s[0]), float(s[1])),
            goal=(float(g[0]), float(g[1])),
            radius=agent_radius,
        )
        for index, (s, g) in enumerate(zip(starts, goals))
    )
    ma_spec = MultiAgentSpec(
        algorithm=algorithm,
        agents=agents,
        allow_diagonal=allow_diagonal,
        allow_wait=allow_wait,
        allow_shared_goals=allow_shared_goals,
        max_time_steps=max_time_steps,
        max_cbs_nodes=max_cbs_nodes,
        suboptimality_bound=suboptimality_bound,
        priority_order=tuple(priority_order),
        continuous_execution=continuous_execution,
    )
    simulation_spec = SimulationSpec(dt=dt)
    if continuous_execution:
        simulation_spec = SimulationSpec(
            dt=dt,
            wheelbase=0.35,
            front_axle=0.175,
            rear_axle=0.175,
            mass=10.0,
            yaw_inertia=0.6,
            max_steering=0.7,
            max_steering_rate=4.0,
            max_acceleration=2.5,
            max_deceleration=3.0,
        )
    return ScenarioSpec(
        scenario_id=scenario_id,
        backend=backend,
        simulation=simulation_spec,
        map_path=str(map_path),
        path=trace_csv,
        start=(float(starts[0][0]), float(starts[0][1])),
        goal=(float(goals[0][0]), float(goals[0][1])),
        planner=algorithm,
        controller=controller if continuous_execution else "none",
        local_planner="cooperative_coordinator" if continuous_execution else "none",
        max_steps=max(1, int(max_steps)),
        seed=seed,
        metadata=dict(metadata or {}),
        multi_agent=ma_spec,
    )


def execute_multi_agent_case(
    *,
    scenario_id: str,
    map_path: str | Path,
    output_dir: str | Path,
    starts: Sequence[Sequence[int]],
    goals: Sequence[Sequence[int]],
    algorithm: str = "prioritized",
    allow_diagonal: bool = False,
    allow_wait: bool = True,
    allow_shared_goals: bool = False,
    max_time_steps: int = 120,
    max_cbs_nodes: int = 10000,
    suboptimality_bound: float = 1.5,
    priority_order: Sequence[int] | None = None,
    continuous_execution: bool = False,
    execution_model: str = "kinematic_bicycle",
    controller: str = "stanley",
    coordinate_agents: bool = True,
    seed: int = 0,
    trace_prefix: str = "",
) -> tuple[dict[str, Any], RunArtifact]:
    """Run planning (and optional continuous tracking) and emit a RunArtifact."""

    import robotnav

    out = Path(output_dir).expanduser().resolve()
    out.mkdir(parents=True, exist_ok=True)
    order = list(priority_order) if priority_order else []

    plan_start = time.perf_counter()
    plan_result = robotnav.plan_cooperative(
        map_path,
        starts,
        goals,
        allow_diagonal=allow_diagonal,
        allow_wait=allow_wait,
        max_time_steps=max_time_steps,
        algorithm=algorithm,
        allow_shared_goals=allow_shared_goals,
        priority_order=order or None,
        max_cbs_nodes=max_cbs_nodes,
        suboptimality_bound=suboptimality_bound,
    )
    planning_ms = (time.perf_counter() - plan_start) * 1000.0

    prefix = f"{trace_prefix}_" if trace_prefix else ""
    discrete_trace_name = f"{prefix}trace_{algorithm}_{scenario_id}.csv"
    discrete_trace_path = out / discrete_trace_name
    makespan = write_discrete_trace(discrete_trace_path, starts, goals, plan_result)

    wait_steps = sum(
        sum(1 for first, second in zip(plan.path, plan.path[1:]) if first == second)
        for plan in plan_result.plans
    )
    total_length = sum(plan.path_length for plan in plan_result.plans)

    sim_result = None
    continuous_trace_name = ""
    if continuous_execution and plan_result.success:
        base_sim = robotnav.MultiAgentSimulationConfig()
        sim_config = replace(
            base_sim,
            simulation=replace(base_sim.simulation, execution_model=execution_model),
            controller=replace(base_sim.controller, controller=controller),
            coordinate_agents=coordinate_agents,
        )
        sim_result = robotnav.simulate_cooperative(map_path, plan_result, sim_config)
        continuous_trace_name = f"{prefix}continuous_{algorithm}_{scenario_id}_{execution_model}.csv"
        sim_result.save_trace_csv(out / continuous_trace_name)

    primary_trace_name = continuous_trace_name or discrete_trace_name
    artifact_refs: dict[str, str] = {}
    if continuous_trace_name:
        artifact_refs["discrete_trace_csv"] = discrete_trace_name

    if sim_result is not None:
        run_status = (
            "goal_reached" if sim_result.status == "goal_reached"
            else "step_limit" if sim_result.status == "step_limit"
            else "failed"
        )
        run_success = bool(sim_result.success)
        goal_reached = bool(sim_result.all_goals_reached)
        steps = int(sim_result.steps)
        goal_time_s = float(sim_result.duration_s) if goal_reached else None
        goal_distance = max(
            (res.final_goal_distance for res in sim_result.agent_results),
            default=0.0,
        )
        actual_path_length = sum(
            res.actual_path_length for res in sim_result.agent_results
        )
        collision_steps = (
            sim_result.pairwise_collision_steps + sim_result.map_collision_steps
        )
        max_cross_track = sim_result.max_cross_track
        mean_cross_track = sim_result.mean_cross_track
        control_effort = sim_result.control_effort
        pairwise_collision_steps = sim_result.pairwise_collision_steps
        map_collision_steps = sim_result.map_collision_steps
        coordinate_yield_steps = sim_result.coordinate_yield_steps
    else:
        run_status = "goal_reached" if plan_result.success else "failed"
        run_success = bool(plan_result.success)
        goal_reached = bool(plan_result.success)
        steps = int(makespan)
        goal_time_s = float(makespan) if goal_reached else None
        goal_distance = 0.0 if goal_reached else float("inf")
        if not goal_reached:
            goal_distance = 1.0
        actual_path_length = float(total_length)
        collision_steps = 0
        max_cross_track = 0.0
        mean_cross_track = 0.0
        control_effort = 0.0
        pairwise_collision_steps = 0
        map_collision_steps = 0
        coordinate_yield_steps = 0

    scenario_spec = build_multi_agent_scenario_spec(
        scenario_id=scenario_id,
        map_path=str(map_path),
        trace_csv=primary_trace_name,
        algorithm=algorithm,
        starts=starts,
        goals=goals,
        allow_diagonal=allow_diagonal,
        allow_wait=allow_wait,
        allow_shared_goals=allow_shared_goals,
        max_time_steps=max_time_steps,
        max_cbs_nodes=max_cbs_nodes,
        suboptimality_bound=suboptimality_bound,
        priority_order=order,
        continuous_execution=continuous_execution,
        execution_model=execution_model,
        controller=controller,
        seed=seed,
        max_steps=max(steps, 1),
    )
    run_metrics = RunMetrics(
        status=run_status,
        run_success=run_success,
        goal_reached=goal_reached,
        steps=steps,
        goal_time_s=goal_time_s,
        goal_distance=goal_distance,
        actual_path_length=actual_path_length,
        collision_steps=collision_steps,
        max_cross_track=max_cross_track,
        mean_cross_track=mean_cross_track,
        control_effort=control_effort,
        compute_latency_ms={"planning_ms": planning_ms},
    )
    ma_metrics = MultiAgentRunMetrics(
        planned_agents=plan_result.planned_agents,
        total_agents=len(starts),
        makespan_steps=makespan,
        wait_steps=wait_steps,
        total_path_length=total_length,
        vertex_conflicts=plan_result.vertex_conflicts,
        edge_conflicts=plan_result.edge_conflicts,
        expanded_high_level_nodes=plan_result.expanded_high_level_nodes,
        lower_bound_cost=plan_result.lower_bound_cost,
        solution_cost=plan_result.solution_cost,
        pairwise_collision_steps=pairwise_collision_steps,
        map_collision_steps=map_collision_steps,
        coordinate_yield_steps=coordinate_yield_steps,
        timed_out=False,
    )
    artifact = RunArtifact(
        scenario=scenario_spec,
        metrics=run_metrics,
        trace_csv=primary_trace_name,
        planner_metrics={
            "algorithm": algorithm,
            "planning_ms": planning_ms,
            "expanded_high_level_nodes": plan_result.expanded_high_level_nodes,
            "lower_bound_cost": plan_result.lower_bound_cost,
            "solution_cost": plan_result.solution_cost,
            "message": plan_result.message,
        },
        artifact_refs=artifact_refs,
        multi_agent_metrics=ma_metrics,
    )

    row = {
        "scenario": scenario_id,
        "algorithm": algorithm,
        "suboptimality_bound": suboptimality_bound,
        "allow_shared_goals": allow_shared_goals,
        "priority_order": order,
        "max_cbs_nodes": max_cbs_nodes,
        "seed": seed,
        "starts": [list(p) for p in starts],
        "goals": [list(p) for p in goals],
        "agents": len(starts),
        "success": run_success,
        "planning_success": plan_result.success,
        "planned_agents": plan_result.planned_agents,
        "vertex_conflicts": plan_result.vertex_conflicts,
        "edge_conflicts": plan_result.edge_conflicts,
        "expanded_high_level_nodes": plan_result.expanded_high_level_nodes,
        "lower_bound_cost": plan_result.lower_bound_cost,
        "solution_cost": plan_result.solution_cost,
        "makespan_steps": makespan,
        "wait_steps": wait_steps,
        "total_path_length": total_length,
        "planning_ms": planning_ms,
        "continuous_execution": continuous_execution,
        "execution_model": execution_model if continuous_execution else "discrete",
        "controller": controller if continuous_execution else "none",
        "pairwise_collision_steps": pairwise_collision_steps,
        "map_collision_steps": map_collision_steps,
        "coordinate_yield_steps": coordinate_yield_steps,
        "timed_out": False,
        "trace_csv": discrete_trace_name,
        "continuous_trace_csv": continuous_trace_name,
        "agent_paths": [
            [[x, y] for x, y in plan.path] for plan in plan_result.plans
        ],
        "message": sim_result.message if sim_result is not None else plan_result.message,
    }
    return row, artifact


def build_timeout_artifact(
    *,
    scenario_id: str,
    map_path: str | Path,
    case: MultiAgentCaseSpec,
    seed: int,
    timeout_s: float,
) -> tuple[dict[str, Any], RunArtifact]:
    """Create a deterministic failed RunArtifact when a subprocess times out."""

    scenario_spec = build_multi_agent_scenario_spec(
        scenario_id=scenario_id,
        map_path=str(map_path),
        trace_csv="",
        algorithm=case.algorithm,
        starts=case.starts,
        goals=case.goals,
        allow_diagonal=case.allow_diagonal,
        allow_wait=case.allow_wait,
        allow_shared_goals=case.allow_shared_goals,
        max_time_steps=case.max_time_steps,
        max_cbs_nodes=case.max_cbs_nodes,
        suboptimality_bound=case.suboptimality_bound,
        priority_order=case.priority_order,
        continuous_execution=case.continuous_execution,
        execution_model=case.execution_model,
        controller=case.controller,
        seed=seed,
        metadata={"timed_out": True, "case_timeout_s": timeout_s},
    )
    run_metrics = RunMetrics(
        status="failed",
        run_success=False,
        goal_reached=False,
        steps=0,
        goal_time_s=None,
        goal_distance=1.0,
        actual_path_length=0.0,
        compute_latency_ms={"planning_ms": timeout_s * 1000.0},
    )
    ma_metrics = MultiAgentRunMetrics(
        planned_agents=0,
        total_agents=len(case.starts),
        makespan_steps=0,
        wait_steps=0,
        total_path_length=0.0,
        timed_out=True,
    )
    artifact = RunArtifact(
        scenario=scenario_spec,
        metrics=run_metrics,
        trace_csv="",
        planner_metrics={
            "algorithm": case.algorithm,
            "timed_out": True,
            "timeout_s": timeout_s,
            "message": f"case timed out after {timeout_s:.3f}s",
        },
        metadata={"timed_out": True},
        multi_agent_metrics=ma_metrics,
    )
    row = {
        "scenario": scenario_id,
        "algorithm": case.algorithm,
        "suboptimality_bound": case.suboptimality_bound,
        "allow_shared_goals": case.allow_shared_goals,
        "priority_order": list(case.priority_order),
        "max_cbs_nodes": case.max_cbs_nodes,
        "seed": seed,
        "starts": [list(p) for p in case.starts],
        "goals": [list(p) for p in case.goals],
        "agents": len(case.starts),
        "success": False,
        "planning_success": False,
        "planned_agents": 0,
        "vertex_conflicts": 0,
        "edge_conflicts": 0,
        "expanded_high_level_nodes": 0,
        "lower_bound_cost": 0.0,
        "solution_cost": 0.0,
        "makespan_steps": 0,
        "wait_steps": 0,
        "total_path_length": 0.0,
        "planning_ms": timeout_s * 1000.0,
        "continuous_execution": case.continuous_execution,
        "execution_model": case.execution_model if case.continuous_execution else "discrete",
        "controller": case.controller if case.continuous_execution else "none",
        "pairwise_collision_steps": 0,
        "map_collision_steps": 0,
        "coordinate_yield_steps": 0,
        "timed_out": True,
        "trace_csv": "",
        "continuous_trace_csv": "",
        "agent_paths": [],
        "message": f"case timed out after {timeout_s:.3f}s",
    }
    return row, artifact


def write_scenario_manifests(
    output_dir: Path,
    artifacts: Sequence[RunArtifact],
) -> dict[str, Path]:
    """Group RunArtifacts by scenario_id into versioned ExperimentManifests."""

    grouped: dict[str, list[RunArtifact]] = {}
    for item in artifacts:
        grouped.setdefault(item.scenario.scenario_id, []).append(item)
    manifests_dir = output_dir / "manifests"
    written: dict[str, Path] = {}
    for scenario_id, runs in sorted(grouped.items()):
        manifest = ExperimentManifest(scenario_id=scenario_id, runs=tuple(runs))
        manifest_path = manifests_dir / f"{scenario_id}.json"
        atomic_write_json(manifest_path, manifest.to_dict())
        written[scenario_id] = manifest_path
    index_payload = {
        "schema_version": 1,
        "artifact_type": "robotnav.experiment.manifest_index",
        "manifests": {
            sid: str(path.relative_to(output_dir))
            for sid, path in written.items()
        },
        "total_runs": len(artifacts),
    }
    atomic_write_json(output_dir / "experiment_index.json", index_payload)
    return written


def run_case_subprocess(
    *,
    sweep_script: Path,
    map_path: str | Path,
    case: ValidationCase,
    work_dir: Path,
    timeout_s: float,
) -> tuple[bool, RunArtifact | None, Path, list[str]]:
    """Run one ValidationCase via --replay-case in a bounded subprocess."""

    work_dir.mkdir(parents=True, exist_ok=True)
    case_json = work_dir / "case.json"
    atomic_write_json(case_json, case.to_dict())
    command = [
        sys.executable,
        str(sweep_script),
        "--map",
        str(Path(map_path).expanduser().resolve()),
        "--replay-case",
        str(case_json),
        "--output-dir",
        str(work_dir),
    ]
    manifest_path = work_dir / "experiment_manifest.json"
    run_path = work_dir / "run_artifact.json"
    try:
        subprocess.run(
            command,
            check=False,
            timeout=timeout_s if timeout_s > 0.0 else None,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
    except subprocess.TimeoutExpired:
        assert case.multi_agent is not None
        _, timeout_artifact = build_timeout_artifact(
            scenario_id=case.case_id,
            map_path=map_path,
            case=case.multi_agent,
            seed=case.seed,
            timeout_s=timeout_s,
        )
        atomic_write_json(run_path, timeout_artifact.to_dict())
        manifest = ExperimentManifest(case.case_id, (timeout_artifact,))
        atomic_write_json(manifest_path, manifest.to_dict())
        return False, timeout_artifact, run_path, command

    if run_path.exists():
        artifact = RunArtifact.load_json(run_path)
        return bool(artifact.metrics.run_success), artifact, run_path, command
    return False, None, run_path, command


def preserve_multi_agent_failure(
    *,
    failures_dir: Path,
    sweep_script: Path,
    map_path: str | Path,
    case: ValidationCase,
    work_dir: Path,
    timeout_s: float,
    minimize: bool = True,
) -> Path:
    """Optionally minimize and bundle a failed multi-agent ValidationCase."""

    def failure_persists(candidate: ValidationCase) -> bool:
        probe_dir = work_dir / "minimize_probe"
        ok, _, _, _ = run_case_subprocess(
            sweep_script=sweep_script,
            map_path=map_path,
            case=candidate,
            work_dir=probe_dir,
            timeout_s=timeout_s,
        )
        return not ok

    if minimize:
        minimized_case, attempts = minimize_failure_case(case, failure_persists)
    else:
        minimized_case, attempts = case, 0

    bundle_dir = failures_dir / case.case_id
    repro_dir = work_dir / "minimized_repro"
    _, _, artifact_path, replay_cmd = run_case_subprocess(
        sweep_script=sweep_script,
        map_path=map_path,
        case=minimized_case,
        work_dir=repro_dir,
        timeout_s=timeout_s,
    )
    return preserve_failure_bundle(
        bundle_dir,
        case,
        minimized_case,
        attempts,
        {
            "artifact": str(artifact_path),
            "command": replay_cmd,
        },
    )


def summarize_sweep_group(
    *,
    algorithm: str,
    suboptimality_bound: float,
    seed: int,
    agents: int,
    max_time_steps: int,
    max_cbs_nodes: int,
    artifacts: Sequence[RunArtifact],
) -> dict[str, Any]:
    """Compute aggregate sweep metrics from a list of RunArtifacts."""

    successful = [art for art in artifacts if art.metrics.run_success]
    timed_out_count = sum(
        1 for art in artifacts
        if art.multi_agent_metrics is not None and art.multi_agent_metrics.timed_out
    )
    durations = [
        float(art.metrics.compute_latency_ms.get("planning_ms") or 0.0)
        for art in artifacts
    ]
    sorted_durations = sorted(durations)
    p95_index = max(0, int(len(sorted_durations) * 0.95 + 0.999999) - 1) if sorted_durations else 0
    return {
        "algorithm": algorithm,
        "suboptimality_bound": suboptimality_bound,
        "seed": seed,
        "agents": agents,
        "scenarios": len(artifacts),
        "max_time_steps": max_time_steps,
        "max_cbs_nodes": max_cbs_nodes,
        "successes": len(successful),
        "timeouts": timed_out_count,
        "success_rate": len(successful) / len(artifacts) if artifacts else 0.0,
        "mean_runtime_ms": statistics.fmean(durations) if durations else 0.0,
        "p95_runtime_ms": sorted_durations[p95_index] if sorted_durations else 0.0,
        "mean_successful_makespan": (
            statistics.fmean(
                art.multi_agent_metrics.makespan_steps
                for art in successful
                if art.multi_agent_metrics is not None
            )
            if successful else 0.0
        ),
        "mean_successful_path_length": (
            statistics.fmean(
                art.multi_agent_metrics.total_path_length
                for art in successful
                if art.multi_agent_metrics is not None
            )
            if successful else 0.0
        ),
        "mean_vertex_conflicts": (
            statistics.fmean(
                art.multi_agent_metrics.vertex_conflicts
                for art in artifacts
                if art.multi_agent_metrics is not None
            )
            if artifacts else 0.0
        ),
        "mean_edge_conflicts": (
            statistics.fmean(
                art.multi_agent_metrics.edge_conflicts
                for art in artifacts
                if art.multi_agent_metrics is not None
            )
            if artifacts else 0.0
        ),
        "mean_expanded_nodes": (
            statistics.fmean(
                art.multi_agent_metrics.expanded_high_level_nodes
                for art in artifacts
                if art.multi_agent_metrics is not None
            )
            if artifacts else 0.0
        ),
    }
