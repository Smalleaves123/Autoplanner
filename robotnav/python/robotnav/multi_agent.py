"""Python facade for multi-robot Cooperative A*, ECBS, and continuous execution."""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any, Sequence

from .control import (
    ControlCommand,
    Controller,
    ControllerConfig,
    RobotState,
    SimulationConfig,
    TrajectoryConfig,
    TrajectoryResult,
    generate_trajectory,
)
from .planning import BackendUnavailableError
from .simulation import SimulationWorld, WorldConfig, WorldEntity


def _backend() -> Any:
    try:
        from . import _robotnav
    except ImportError as error:  # pragma: no cover
        raise BackendUnavailableError(
            "The compiled RobotNav backend is unavailable. Build with "
            "BUILD_PYTHON_BINDINGS=ON first.") from error
    return _robotnav


@dataclass(frozen=True)
class CooperativeAgentPlan:
    success: bool
    message: str
    path: tuple[tuple[float, float], ...]
    path_length: float


@dataclass(frozen=True)
class CooperativePlanResult:
    success: bool
    message: str
    planned_agents: int
    vertex_conflicts: int
    edge_conflicts: int
    plans: tuple[CooperativeAgentPlan, ...]
    expanded_high_level_nodes: int = 0
    lower_bound_cost: float = 0.0
    solution_cost: float = 0.0


def plan_cooperative(
    map_path: str | Path,
    starts: Sequence[Sequence[int]],
    goals: Sequence[Sequence[int]],
    *,
    allow_diagonal: bool = True,
    allow_wait: bool = True,
    max_time_steps: int = 200,
    algorithm: str = "prioritized",
    allow_shared_goals: bool = False,
    priority_order: Sequence[int] | None = None,
    max_cbs_nodes: int = 10000,
    suboptimality_bound: float = 1.5,
) -> CooperativePlanResult:
    if len(starts) == 0 or len(starts) != len(goals):
        raise ValueError("starts and goals must have the same non-zero length")
    if max_time_steps <= 0:
        raise ValueError("max_time_steps must be positive")
    if max_cbs_nodes <= 0:
        raise ValueError("max_cbs_nodes must be positive")
    if algorithm not in {"prioritized", "cbs", "ecbs"}:
        raise ValueError("algorithm must be 'prioritized', 'cbs', or 'ecbs'")
    if not math.isfinite(suboptimality_bound) or suboptimality_bound < 1.0:
        raise ValueError("suboptimality_bound must be finite and >= 1.0")
    order = [] if priority_order is None else [int(value) for value in priority_order]
    if order and (len(order) != len(starts) or sorted(order) != list(range(len(starts)))):
        raise ValueError("priority_order must contain every agent exactly once")

    def point(value: Sequence[int]) -> tuple[int, int]:
        if len(value) != 2:
            raise ValueError("agent points must contain exactly two integers")
        return int(value[0]), int(value[1])

    native = _backend().plan_cooperative(
        str(Path(map_path).expanduser()),
        [point(value) for value in starts],
        [point(value) for value in goals],
        allow_diagonal, allow_wait, max_time_steps, algorithm,
        allow_shared_goals, order, max_cbs_nodes, suboptimality_bound)
    plans = tuple(CooperativeAgentPlan(
        bool(item["success"]), str(item["message"]),
        tuple((float(x), float(y)) for x, y in item["path"]),
        float(item["path_length"])) for item in native["plans"])
    return CooperativePlanResult(
        bool(native["success"]), str(native["message"]),
        int(native["planned_agents"]), int(native["vertex_conflicts"]),
        int(native["edge_conflicts"]), plans,
        int(native.get("expanded_high_level_nodes", 0)),
        float(native.get("lower_bound_cost", 0.0)),
        float(native.get("solution_cost", 0.0)))


@dataclass(frozen=True)
class MultiAgentSimulationConfig:
    """Configuration for executing discrete multi-agent plans continuously."""

    simulation: SimulationConfig = field(
        default_factory=lambda: SimulationConfig(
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
    )
    controller: ControllerConfig = field(
        default_factory=lambda: ControllerConfig(
            controller="pure_pursuit",
            wheelbase=0.35,
            lookahead=0.45,
            stanley_gain=2.5,
            max_steering=0.7,
            max_acceleration=2.5,
            max_deceleration=3.0,
            max_steering_rate=4.0,
        )
    )
    trajectory: TrajectoryConfig = field(
        default_factory=lambda: TrajectoryConfig(
            sample_spacing=0.20,
            target_velocity=1.0,
            max_velocity=2.0,
            max_acceleration=2.5,
            max_deceleration=3.0,
            max_lateral_acceleration=0.45,
            max_curvature=2.25,
        )
    )
    agent_radius: float = 0.25
    step_duration_s: float | None = None
    max_time: float = 45.0
    goal_tolerance: float = 0.45
    coordinate_agents: bool = True
    safety_margin: float = 0.35
    yield_horizon_s: float = 1.0
    stop_distance: float = 0.20

    def __post_init__(self) -> None:
        if not isinstance(self.simulation, SimulationConfig):
            raise TypeError("simulation must be a SimulationConfig")
        if not isinstance(self.controller, ControllerConfig):
            raise TypeError("controller must be a ControllerConfig")
        if not isinstance(self.trajectory, TrajectoryConfig):
            raise TypeError("trajectory must be a TrajectoryConfig")
        if not math.isfinite(self.agent_radius) or self.agent_radius < 0.0:
            raise ValueError("agent_radius must be finite and non-negative")
        if self.step_duration_s is not None and (
            not math.isfinite(self.step_duration_s) or self.step_duration_s <= 0.0
        ):
            raise ValueError("step_duration_s must be finite and positive")
        if not math.isfinite(self.max_time) or self.max_time <= 0.0:
            raise ValueError("max_time must be finite and positive")
        if not math.isfinite(self.goal_tolerance) or self.goal_tolerance <= 0.0:
            raise ValueError("goal_tolerance must be finite and positive")
        if not math.isfinite(self.safety_margin) or self.safety_margin < 0.0:
            raise ValueError("safety_margin must be finite and non-negative")
        if not math.isfinite(self.yield_horizon_s) or self.yield_horizon_s <= 0.0:
            raise ValueError("yield_horizon_s must be finite and positive")
        if not math.isfinite(self.stop_distance) or self.stop_distance < 0.0:
            raise ValueError("stop_distance must be finite and non-negative")


@dataclass(frozen=True)
class MultiAgentContinuousSample:
    step: int
    time: float
    agent: int
    x: float
    y: float
    theta: float
    velocity: float
    command_velocity: float
    command_steering: float
    cross_track_error: float
    yielding: bool
    goal_reached: bool


@dataclass(frozen=True)
class MultiAgentAgentResult:
    agent: int
    goal_reached: bool
    goal_time_s: float | None
    final_goal_distance: float
    actual_path_length: float
    max_cross_track: float
    mean_cross_track: float
    control_effort: float


@dataclass(frozen=True)
class MultiAgentSimulationResult:
    success: bool
    status: str
    message: str
    execution_model: str
    controller: str
    all_goals_reached: bool
    steps: int
    duration_s: float
    pairwise_collision_steps: int
    map_collision_steps: int
    coordinate_yield_steps: int
    control_effort: float
    max_cross_track: float
    mean_cross_track: float
    agent_results: tuple[MultiAgentAgentResult, ...]
    trace: tuple[MultiAgentContinuousSample, ...]

    def save_trace_csv(self, path: str | Path) -> Path:
        output = Path(path).expanduser()
        output.parent.mkdir(parents=True, exist_ok=True)
        fields = (
            "step", "time", "agent", "x", "y", "theta", "velocity",
            "command_velocity", "command_steering", "cross_track_error",
            "yielding", "goal_reached",
        )
        with output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            for sample in self.trace:
                writer.writerow({
                    "step": sample.step,
                    "time": f"{sample.time:.6f}",
                    "agent": sample.agent,
                    "x": f"{sample.x:.6f}",
                    "y": f"{sample.y:.6f}",
                    "theta": f"{sample.theta:.6f}",
                    "velocity": f"{sample.velocity:.6f}",
                    "command_velocity": f"{sample.command_velocity:.6f}",
                    "command_steering": f"{sample.command_steering:.6f}",
                    "cross_track_error": f"{sample.cross_track_error:.6f}",
                    "yielding": str(sample.yielding).lower(),
                    "goal_reached": str(sample.goal_reached).lower(),
                })
        return output


def _load_occupancy_rows(map_path: str | Path) -> list[str]:
    path = Path(map_path).expanduser()
    rows = [line.strip() for line in path.read_text(encoding="utf-8").splitlines()]
    rows = [row for row in rows if row]
    if not rows:
        raise ValueError(f"empty occupancy map: {path}")
    width = len(rows[0])
    if any(len(row) != width for row in rows):
        raise ValueError(f"inconsistent occupancy map row widths: {path}")
    return rows


def _circle_collides_with_map(
    rows: list[str],
    x: float,
    y: float,
    radius: float,
) -> bool:
    height = len(rows)
    width = len(rows[0])
    min_x = int(math.floor(x - radius)) - 1
    max_x = int(math.ceil(x + radius)) + 1
    min_y = int(math.floor(y - radius)) - 1
    max_y = int(math.ceil(y + radius)) + 1
    radius_sq = radius * radius
    for cy in range(min_y, max_y + 1):
        for cx in range(min_x, max_x + 1):
            is_free = (0 <= cx < width and 0 <= cy < height and
                       rows[cy][cx] in {"0", "."})
            if is_free:
                continue
            closest_x = max(abs(float(cx) - x) - 0.5, 0.0)
            closest_y = max(abs(float(cy) - y) - 0.5, 0.0)
            if closest_x * closest_x + closest_y * closest_y <= radius_sq:
                return True
    return False


def _cumulative_path_arcs(path: Sequence[tuple[float, float]]) -> list[float]:
    arcs = [0.0]
    for prev, curr in zip(path, path[1:]):
        arcs.append(arcs[-1] + math.hypot(curr[0] - prev[0], curr[1] - prev[1]))
    return arcs


def _trajectory_cumulative_arcs(trajectory: TrajectoryResult) -> list[float]:
    arcs = [0.0]
    for prev, curr in zip(trajectory.points, trajectory.points[1:]):
        arcs.append(arcs[-1] + math.hypot(curr.x - prev.x, curr.y - prev.y))
    return arcs


def _initial_heading(path: Sequence[tuple[float, float]]) -> float:
    x0, y0 = path[0]
    for x1, y1 in path[1:]:
        dx, dy = x1 - x0, y1 - y0
        if dx * dx + dy * dy > 1e-12:
            return math.atan2(dy, dx)
    return 0.0


def _predict_trajectory_rollout(
    state: RobotState,
    trajectory: TrajectoryResult | None,
    cursor: int,
    speed: float,
    horizon_s: float,
    samples: int = 5,
) -> list[tuple[float, float]]:
    if trajectory is None or speed <= 1e-6:
        return [(state.x, state.y)] * (samples + 1)
    dt = horizon_s / float(samples)
    points: list[tuple[float, float]] = [(state.x, state.y)]
    idx = cursor
    x, y = state.x, state.y
    n = len(trajectory.points)
    for _ in range(samples):
        step_dist = speed * dt
        while idx + 1 < n and step_dist > 1e-6:
            nx, ny = trajectory.points[idx + 1].x, trajectory.points[idx + 1].y
            seg = math.hypot(nx - x, ny - y)
            if seg <= step_dist:
                x, y = nx, ny
                step_dist -= seg
                idx += 1
            else:
                ratio = step_dist / seg
                x += ratio * (nx - x)
                y += ratio * (ny - y)
                step_dist = 0.0
        points.append((x, y))
    return points


def simulate_cooperative(
    map_path: str | Path,
    plan_result: CooperativePlanResult,
    config: MultiAgentSimulationConfig | None = None,
    *,
    initial_headings: Sequence[float] | None = None,
) -> MultiAgentSimulationResult:
    """Execute discrete cooperative plans in a continuous multi-agent world."""

    config = config or MultiAgentSimulationConfig()
    if not isinstance(config, MultiAgentSimulationConfig):
        raise TypeError("config must be a MultiAgentSimulationConfig")
    if not plan_result.plans:
        raise ValueError("plan_result must contain at least one agent plan")
    num_agents = len(plan_result.plans)
    if initial_headings is not None and len(initial_headings) != num_agents:
        raise ValueError("initial_headings must match agent count")
    if not plan_result.success or any(
        not plan.success or not plan.path for plan in plan_result.plans
    ):
        return MultiAgentSimulationResult(
            success=False,
            status="planning_failed",
            message=plan_result.message or "cooperative planning failed",
            execution_model=config.simulation.execution_model,
            controller=config.controller.controller,
            all_goals_reached=False,
            steps=0,
            duration_s=0.0,
            pairwise_collision_steps=0,
            map_collision_steps=0,
            coordinate_yield_steps=0,
            control_effort=0.0,
            max_cross_track=0.0,
            mean_cross_track=0.0,
            agent_results=(),
            trace=(),
        )

    map_rows = _load_occupancy_rows(map_path)
    step_duration_s = (
        config.step_duration_s
        if config.step_duration_s is not None
        else 1.0 / max(config.trajectory.target_velocity, 0.25)
    )
    dt = config.simulation.dt
    max_steps = max(1, int(math.ceil(config.max_time / dt)))

    trajectories: list[TrajectoryResult | None] = []
    traj_arcs: list[list[float]] = []
    plan_arcs: list[list[float]] = []
    controllers: list[Controller | None] = []
    entities: list[WorldEntity] = []
    ref_cursors: list[int] = [0] * num_agents
    goal_times: list[float | None] = [None] * num_agents
    actual_lengths: list[float] = [0.0] * num_agents
    agent_efforts: list[float] = [0.0] * num_agents
    agent_errors: list[list[float]] = [[] for _ in range(num_agents)]

    for agent, plan in enumerate(plan_result.plans):
        path = plan.path
        heading = (
            float(initial_headings[agent])
            if initial_headings is not None
            else _initial_heading(path)
        )
        entities.append(WorldEntity(
            f"agent_{agent}",
            RobotState(path[0][0], path[0][1], heading, 0.0),
            radius=config.agent_radius,
        ))
        spatial: list[tuple[float, float]] = [path[0]]
        for point in path[1:]:
            if math.hypot(point[0] - spatial[-1][0], point[1] - spatial[-1][1]) > 1e-6:
                spatial.append(point)
        plan_arcs.append(_cumulative_path_arcs(path))
        if len(spatial) >= 2:
            traj = generate_trajectory(spatial, config.trajectory)
            trajectories.append(traj)
            traj_arcs.append(_trajectory_cumulative_arcs(traj))
            controllers.append(Controller(config.controller))
        else:
            trajectories.append(None)
            traj_arcs.append([0.0])
            controllers.append(None)
            goal_times[agent] = 0.0

    world = SimulationWorld(
        WorldConfig(simulation=config.simulation, collision_check=True, seed=0),
        entities,
    )
    observation = world.observation
    prev_positions = [
        (observation.state(f"agent_{i}").x, observation.state(f"agent_{i}").y)
        for i in range(num_agents)
    ]

    trace: list[MultiAgentContinuousSample] = []
    pairwise_collision_steps = 0
    map_collision_steps = 0
    coordinate_yield_steps = 0
    total_steps = 0

    for step_idx in range(max_steps):
        t = observation.clock.time
        states = [observation.state(f"agent_{i}") for i in range(num_agents)]

        for i in range(num_agents):
            if goal_times[i] is not None:
                continue
            goal_x, goal_y = plan_result.plans[i].path[-1]
            dist_to_goal = math.hypot(states[i].x - goal_x, states[i].y - goal_y)
            schedule_end = max(0.0, (len(plan_result.plans[i].path) - 1) * step_duration_s)
            near_end_cursor = (
                trajectories[i] is None or
                ref_cursors[i] >= max(0, len(trajectories[i].points) - 4)
            )
            if dist_to_goal <= config.goal_tolerance and (
                near_end_cursor or t >= max(0.0, schedule_end - step_duration_s)
            ):
                goal_times[i] = t

        if all(gt is not None for gt in goal_times):
            break

        nominal_commands: list[ControlCommand] = []
        in_wait_phase: list[bool] = [False] * num_agents
        leads: list[float] = [0.0] * num_agents
        step_errors: list[float] = [0.0] * num_agents

        for i in range(num_agents):
            traj = trajectories[i]
            ctrl = controllers[i]
            if goal_times[i] is not None or traj is None or ctrl is None:
                nominal_commands.append(ControlCommand(0.0, 0.0))
                continue

            path = plan_result.plans[i].path
            frame_float = t / step_duration_s
            frame_idx = min(int(math.floor(frame_float)), len(path) - 1)
            next_idx = min(frame_idx + 1, len(path) - 1)
            alpha = max(0.0, min(1.0, frame_float - frame_idx))

            arcs = plan_arcs[i]
            total_plan_arc = arcs[-1] if arcs[-1] > 1e-9 else 1.0
            scheduled_arc = arcs[frame_idx] + alpha * (arcs[next_idx] - arcs[frame_idx])
            scheduled_traj_arc = (scheduled_arc / total_plan_arc) * traj.length

            # Update monotonic nearest reference index
            start_idx = ref_cursors[i]
            end_idx = min(len(traj.points), start_idx + 24)
            best_idx = start_idx
            best_dist_sq = float("inf")
            for idx in range(start_idx, end_idx):
                pt = traj.points[idx]
                dist_sq = (pt.x - states[i].x) ** 2 + (pt.y - states[i].y) ** 2
                if dist_sq <= best_dist_sq:
                    best_dist_sq = dist_sq
                    best_idx = idx
            ref_cursors[i] = best_idx
            step_errors[i] = math.sqrt(best_dist_sq)
            actual_traj_arc = traj_arcs[i][best_idx]
            lead = actual_traj_arc - scheduled_traj_arc
            leads[i] = lead

            waiting = (
                next_idx > frame_idx and
                math.hypot(path[next_idx][0] - path[frame_idx][0],
                           path[next_idx][1] - path[frame_idx][1]) <= 1e-6
            )
            in_wait_phase[i] = waiting
            # Respect trajectory curvature slowdown and smooth end-of-path braking.
            traj_speed = max(0.30, traj.points[best_idx].velocity)
            lookahead_idx = min(best_idx + 2, len(traj.points) - 1)
            upcoming_speed = max(0.30, traj.points[lookahead_idx].velocity)
            desired_v = min(config.trajectory.target_velocity, traj_speed, upcoming_speed)

            remaining_arc = max(0.0, traj.length - actual_traj_arc)
            if remaining_arc < 1.0:
                brake_cap = math.sqrt(
                    2.0 * max(0.25, config.simulation.max_deceleration) * remaining_arc
                )
                desired_v = min(desired_v, max(0.25, brake_cap))

            if waiting and abs(lead) < 0.6:
                desired_v = 0.0
            elif lead > 0.35:
                desired_v = desired_v * max(0.0, 1.0 - (lead - 0.35) / 0.65)

            cmd = ctrl.compute(states[i], traj, desired_v)
            if desired_v <= 1e-6:
                cmd = ControlCommand(0.0, cmd.steering)
            else:
                cmd = ControlCommand(min(cmd.velocity, desired_v), cmd.steering)
            nominal_commands.append(cmd)

        adjusted_commands = list(nominal_commands)
        yielding_flags = [False] * num_agents

        if config.coordinate_agents:
            rollouts = [
                _predict_trajectory_rollout(
                    states[i],
                    trajectories[i],
                    ref_cursors[i],
                    max(nominal_commands[i].velocity, 0.4)
                    if goal_times[i] is None else 0.0,
                    config.yield_horizon_s,
                )
                for i in range(num_agents)
            ]
            conflict_threshold = 2.0 * config.agent_radius + config.safety_margin
            hard_stop_threshold = 2.0 * config.agent_radius + config.stop_distance

            for i in range(num_agents):
                for j in range(i + 1, num_agents):
                    if goal_times[i] is not None and goal_times[j] is not None:
                        continue
                    min_dist = min(
                        math.hypot(p1[0] - p2[0], p1[1] - p2[1])
                        for p1, p2 in zip(rollouts[i], rollouts[j])
                    )
                    current_dist = math.hypot(
                        states[i].x - states[j].x, states[i].y - states[j].y
                    )
                    if min_dist >= conflict_threshold and current_dist >= conflict_threshold:
                        continue

                    dx_ij = states[j].x - states[i].x
                    dy_ij = states[j].y - states[i].y
                    fwd_i = dx_ij * math.cos(states[i].theta) + dy_ij * math.sin(states[i].theta)
                    fwd_j = -dx_ij * math.cos(states[j].theta) - dy_ij * math.sin(states[j].theta)

                    # Lateral deviation of each rollout's end from the other's heading line:
                    # an agent actively stepping off the conflict axis should clear it rather
                    # than stopping inside the other agent's lane.
                    lat_exit_i = abs(
                        -(rollouts[i][-1][0] - states[j].x) * math.sin(states[j].theta) +
                        (rollouts[i][-1][1] - states[j].y) * math.cos(states[j].theta)
                    )
                    lat_exit_j = abs(
                        -(rollouts[j][-1][0] - states[i].x) * math.sin(states[i].theta) +
                        (rollouts[j][-1][1] - states[i].y) * math.cos(states[i].theta)
                    )

                    if goal_times[i] is not None:
                        yielder = j
                    elif goal_times[j] is not None:
                        yielder = i
                    elif in_wait_phase[i] != in_wait_phase[j]:
                        yielder = i if in_wait_phase[i] else j
                    elif abs(lat_exit_j - lat_exit_i) > 0.25:
                        yielder = i if lat_exit_j > lat_exit_i else j
                    elif abs(fwd_i - fwd_j) > 0.15:
                        yielder = i if fwd_i > fwd_j else j
                    else:
                        yielder = j

                    yielding_flags[yielder] = True
                    cmd = adjusted_commands[yielder]
                    if current_dist < hard_stop_threshold or min_dist < 2.0 * config.agent_radius + 0.08:
                        adjusted_commands[yielder] = ControlCommand(0.0, cmd.steering)
                    else:
                        denom = max(conflict_threshold - (2.0 * config.agent_radius + 0.08), 1e-6)
                        scale = max(0.0, min(1.0, (min_dist - (2.0 * config.agent_radius + 0.08)) / denom))
                        adjusted_commands[yielder] = ControlCommand(
                            cmd.velocity * scale, cmd.steering
                        )

            # Post-yield forward safety shield: no moving robot may drive into a
            # stopped or slower robot positioned ahead in its corridor.
            max_decel = max(0.5, config.simulation.max_deceleration)
            for ego in range(num_agents):
                if goal_times[ego] is not None or adjusted_commands[ego].velocity <= 1e-6:
                    continue
                ego_brake_dist = (states[ego].velocity ** 2) / (2.0 * max_decel)
                for other in range(num_agents):
                    if ego == other:
                        continue
                    dx = states[other].x - states[ego].x
                    dy = states[other].y - states[ego].y
                    dist = math.hypot(dx, dy)
                    fwd = dx * math.cos(states[ego].theta) + dy * math.sin(states[ego].theta)
                    lat = abs(-dx * math.sin(states[ego].theta) + dy * math.cos(states[ego].theta))
                    other_stopping = (
                        goal_times[other] is not None or
                        states[other].velocity < 0.2 or
                        adjusted_commands[other].velocity < 0.2
                    )
                    if (other_stopping and fwd > 0.0 and
                            lat < 2.0 * config.agent_radius + 0.20 and
                            dist < hard_stop_threshold + ego_brake_dist + 0.15):
                        yielding_flags[ego] = True
                        adjusted_commands[ego] = ControlCommand(
                            0.0, adjusted_commands[ego].steering
                        )
                        break

        if any(yielding_flags):
            coordinate_yield_steps += 1

        observation = world.step({
            f"agent_{i}": adjusted_commands[i] for i in range(num_agents)
        })
        total_steps += 1

        if observation.collisions:
            pairwise_collision_steps += 1
        step_map_collision = False
        for i in range(num_agents):
            next_state = observation.state(f"agent_{i}")
            actual_lengths[i] += math.hypot(
                next_state.x - prev_positions[i][0],
                next_state.y - prev_positions[i][1],
            )
            prev_positions[i] = (next_state.x, next_state.y)
            if _circle_collides_with_map(
                map_rows, next_state.x, next_state.y, config.agent_radius
            ):
                step_map_collision = True

            cmd = adjusted_commands[i]
            agent_efforts[i] += (cmd.velocity ** 2 + cmd.steering ** 2) * dt
            agent_errors[i].append(step_errors[i])
            trace.append(MultiAgentContinuousSample(
                step=step_idx,
                time=observation.clock.time,
                agent=i,
                x=next_state.x,
                y=next_state.y,
                theta=next_state.theta,
                velocity=next_state.velocity,
                command_velocity=cmd.velocity,
                command_steering=cmd.steering,
                cross_track_error=step_errors[i],
                yielding=yielding_flags[i],
                goal_reached=goal_times[i] is not None,
            ))
        if step_map_collision:
            map_collision_steps += 1

    # Final goal check after the last step
    final_states = [observation.state(f"agent_{i}") for i in range(num_agents)]
    for i in range(num_agents):
        if goal_times[i] is None:
            goal_x, goal_y = plan_result.plans[i].path[-1]
            if math.hypot(final_states[i].x - goal_x, final_states[i].y - goal_y) <= config.goal_tolerance:
                goal_times[i] = observation.clock.time

    agent_results: list[MultiAgentAgentResult] = []
    all_errors: list[float] = []
    for i in range(num_agents):
        goal_x, goal_y = plan_result.plans[i].path[-1]
        final_dist = math.hypot(final_states[i].x - goal_x, final_states[i].y - goal_y)
        errs = agent_errors[i]
        all_errors.extend(errs)
        agent_results.append(MultiAgentAgentResult(
            agent=i,
            goal_reached=goal_times[i] is not None,
            goal_time_s=goal_times[i],
            final_goal_distance=final_dist,
            actual_path_length=actual_lengths[i],
            max_cross_track=max(errs) if errs else 0.0,
            mean_cross_track=sum(errs) / len(errs) if errs else 0.0,
            control_effort=agent_efforts[i],
        ))

    all_goals_reached = all(res.goal_reached for res in agent_results)
    had_collision = pairwise_collision_steps > 0 or map_collision_steps > 0
    if had_collision:
        status = "collision"
        message = (
            f"collision during continuous multi-agent execution "
            f"(pairwise_steps={pairwise_collision_steps}, map_steps={map_collision_steps})"
        )
    elif all_goals_reached:
        status = "goal_reached"
        message = "all agents reached goals without collision"
    else:
        status = "step_limit"
        message = "step limit reached before all agents reached goals"

    return MultiAgentSimulationResult(
        success=all_goals_reached and not had_collision,
        status=status,
        message=message,
        execution_model=config.simulation.execution_model,
        controller=config.controller.controller,
        all_goals_reached=all_goals_reached,
        steps=total_steps,
        duration_s=observation.clock.time,
        pairwise_collision_steps=pairwise_collision_steps,
        map_collision_steps=map_collision_steps,
        coordinate_yield_steps=coordinate_yield_steps,
        control_effort=sum(agent_efforts),
        max_cross_track=max(all_errors) if all_errors else 0.0,
        mean_cross_track=sum(all_errors) / len(all_errors) if all_errors else 0.0,
        agent_results=tuple(agent_results),
        trace=tuple(trace),
    )
