#!/usr/bin/env python3
"""Plot aggregate metrics from ``multi_agent_sweep.py`` output."""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path


def _aggregate(rows: list[dict[str, object]]) -> dict[tuple[str, float, int, int], dict[str, float]]:
    grouped: dict[tuple[str, float, int, int], list[dict[str, object]]] = defaultdict(list)
    for row in rows:
        bound = float(row.get("suboptimality_bound", 1.0))
        key = (str(row["algorithm"]), bound, int(row["agents"]), int(row["max_cbs_nodes"]))
        grouped[key].append(row)
    result = {}
    for key, values in grouped.items():
        result[key] = {
            metric: sum(float(value[metric]) for value in values) / len(values)
            for metric in (
                "success_rate",
                "mean_successful_makespan",
                "mean_runtime_ms",
                "mean_vertex_conflicts",
            )
        }
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, help="multi_agent_sweep.json")
    parser.add_argument("--output", required=True, help="output PNG path")
    args = parser.parse_args(argv)

    import matplotlib.pyplot as plt

    source = Path(args.input).expanduser()
    data = json.loads(source.read_text(encoding="utf-8"))
    aggregate = _aggregate(data["runs"])
    if not aggregate:
        raise SystemExit("sweep JSON contains no runs")

    metrics = (
        ("success_rate", "success rate", "fraction"),
        ("mean_successful_makespan", "successful makespan", "steps"),
        ("mean_runtime_ms", "planning runtime", "milliseconds"),
        ("mean_vertex_conflicts", "vertex conflicts", "count"),
    )
    figure, axes = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
    colors = {"prioritized": "#4472c4", "cbs": "#ed7d31", "ecbs": "#2ca02c"}
    markers = {"prioritized": "o", "cbs": "s", "ecbs": "^"}
    shown_labels: set[str] = set()
    for axis, (metric, title, unit) in zip(axes.flat, metrics):
        for algorithm in ("prioritized", "cbs", "ecbs"):
            combos = sorted({
                (key[1], key[3])
                for key in aggregate
                if key[0] == algorithm
            })
            for bound, budget in combos:
                points = sorted(
                    (key[2], values[metric])
                    for key, values in aggregate.items()
                    if key[0] == algorithm and key[1] == bound and key[3] == budget)
                if not points:
                    continue
                if algorithm == "prioritized":
                    label = "prioritized"
                elif algorithm == "cbs":
                    label = f"cbs ({budget} nodes)"
                else:
                    label = f"ecbs (w={bound:g}, {budget} nodes)"
                if label in shown_labels:
                    label = "_nolegend_"
                else:
                    shown_labels.add(label)
                axis.plot(
                    [point[0] for point in points],
                    [point[1] for point in points],
                    color=colors[algorithm],
                    marker=markers[algorithm],
                    linewidth=1.8,
                    label=label,
                    alpha=0.9 if algorithm != "prioritized" else 0.65,
                )
        axis.set_title(title)
        axis.set_xlabel("agents")
        axis.set_ylabel(unit)
        axis.grid(alpha=0.25)
        axis.set_xticks(sorted({key[2] for key in aggregate}))
    axes[0, 0].set_ylim(0.0, 1.05)
    axes[0, 0].legend(fontsize="small")
    figure.suptitle("Multi-agent solver sweep")
    output = Path(args.output).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=160)
    print(output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
