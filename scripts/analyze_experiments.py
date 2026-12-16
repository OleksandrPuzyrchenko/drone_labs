#!/usr/bin/env python3
"""Analyze mission experiment JSON logs, build comparison tables, and generate charts (Sections 9-10).

Usage:
    python3 scripts/analyze_experiments.py results/
    python3 scripts/analyze_experiments.py results/run1.json results/run2.json results/run3.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_reports(inputs: List[str]) -> List[Dict[str, Any]]:
    files: List[Path] = []
    for item in inputs:
        p = Path(item)
        if p.is_dir():
            files.extend(sorted(p.glob("*.json")))
        elif p.is_file() and p.suffix == ".json":
            files.append(p)

    reports: List[Dict[str, Any]] = []
    for f in files:
        with f.open("r", encoding="utf-8") as handle:
            data = json.load(handle)
        if "summary" in data:
            data["_file"] = f.name
            reports.append(data)
    return reports


def build_markdown_table(reports: List[Dict[str, Any]]) -> str:
    headers = [
        "Сценарій",
        "Згладжування",
        "Запл. шлях (м)",
        "Факт. відст. (м)",
        "Час план. (мс)",
        "Розгорн. кліт.",
        "Перебудови",
        "Орт./Діаг.",
        "Повороти",
        "Час місії (с)",
        "Мін. LiDAR (м)",
        "Похибка сер./макс. (м)",
        "Успіх",
    ]
    lines = [
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join(["---"] * len(headers)) + " |",
    ]
    for rep in reports:
        s = rep["summary"]
        min_lidar = (
            f"{s['min_lidar_distance_m']:.2f}"
            if s.get("min_lidar_distance_m") is not None
            else "н/д"
        )
        row = [
            str(s.get("scenario_name", rep.get("_file", ""))),
            str(s.get("smoothing_mode", "")),
            f"{s.get('planned_path_length_m', 0.0):.2f}",
            f"{s.get('actual_distance_m', 0.0):.2f}",
            f"{s.get('planning_time_total_ms', 0.0):.2f}",
            str(s.get("expanded_cells", 0)),
            str(s.get("replan_count", 0)),
            f"{s.get('orthogonal_steps', 0)}/{s.get('diagonal_steps', 0)}",
            str(s.get("turn_count", 0)),
            f"{s.get('mission_duration_s', 0.0):.1f}",
            min_lidar,
            f"{s.get('mean_waypoint_error_m', 0.0):.3f} / {s.get('max_waypoint_error_m', 0.0):.3f}",
            "так" if s.get("success") else "ні",
        ]
        lines.append("| " + " | ".join(row) + " |")
    return "\n".join(lines)


def plot_trajectories(reports: List[Dict[str, Any]], out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(9, 6))
    colors = ["#d62728", "#ff7f0e", "#2ca02c", "#1f77b4", "#9467bd", "#17becf"]

    waypoints_plotted = False
    for idx, rep in enumerate(reports):
        s = rep["summary"]
        traj = rep.get("trajectory", [])
        if not traj:
            continue
        xs = [pt["x"] for pt in traj]
        ys = [pt["y"] for pt in traj]
        label = f"{s.get('scenario_name')} ({s.get('smoothing_mode')})"
        ax.plot(xs, ys, label=label, color=colors[idx % len(colors)], linewidth=2.0)

        if not waypoints_plotted and rep.get("waypoint_records"):
            for wp in rep["waypoint_records"]:
                ax.scatter(
                    wp["target_x"],
                    wp["target_y"],
                    color="black",
                    marker="x",
                    s=80,
                    zorder=5,
                )
                ax.annotate(
                    wp["name"],
                    (wp["target_x"], wp["target_y"]),
                    textcoords="offset points",
                    xytext=(6, 6),
                    fontsize=9,
                    fontweight="bold",
                )
            waypoints_plotted = True

    ax.set_title("Порівняння фактичних траєкторій польоту (Варіант 18, маршрут R04)")
    ax.set_xlabel("X, м")
    ax.set_ylabel("Y, м")
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.axis("equal")
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_metrics_bars(reports: List[Dict[str, Any]], out_path: Path) -> None:
    labels = [
        f"{r['summary'].get('scenario_name')}\n({r['summary'].get('smoothing_mode')})"
        for r in reports
    ]
    planned_len = [r["summary"].get("planned_path_length_m", 0.0) for r in reports]
    actual_len = [r["summary"].get("actual_distance_m", 0.0) for r in reports]
    turns = [r["summary"].get("turn_count", 0) for r in reports]
    durations = [r["summary"].get("mission_duration_s", 0.0) for r in reports]

    fig, axes = plt.subplots(1, 3, figsize=(15, 5.2))
    x = list(range(len(labels)))
    width = 0.35

    axes[0].bar([i - width / 2 for i in x], planned_len, width, label="Запланований")
    axes[0].bar([i + width / 2 for i in x], actual_len, width, label="Фактичний")
    axes[0].set_title("Довжина маршруту (м)")
    axes[0].legend()

    axes[1].bar(x, turns, color="#ff7f0e")
    axes[1].set_title("Кількість поворотів маршруту (шт.)")

    axes[2].bar(x, durations, color="#2ca02c")
    axes[2].set_title("Тривалість місії (с)")

    for ax in axes:
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=25, ha="right", fontsize=8)
        ax.grid(axis="y", linestyle="--", alpha=0.5)

    fig.suptitle("Вплив режиму згладжування маршруту (Варіант 18, Dijkstra 8-зв'язна)")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze UAV course project experiment logs")
    parser.add_argument(
        "inputs",
        nargs="+",
        help="Path(s) to results directory or individual experiment JSON files",
    )
    parser.add_argument(
        "--out-dir",
        default="results",
        help="Output directory for Markdown table and PNG charts",
    )
    args = parser.parse_args()

    reports = load_reports(args.inputs)
    if not reports:
        print("No valid experiment JSON files found.")
        return

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    table_md = build_markdown_table(reports)
    table_path = out_dir / "comparison_table.md"
    table_path.write_text(table_md + "\n", encoding="utf-8")

    traj_png = out_dir / "trajectories_comparison.png"
    bars_png = out_dir / "metrics_comparison.png"
    plot_trajectories(reports, traj_png)
    plot_metrics_bars(reports, bars_png)

    print(table_md)
    print(f"\nSaved Markdown table: {table_path}")
    print(f"Saved trajectory plot: {traj_png}")
    print(f"Saved metrics chart:   {bars_png}")


if __name__ == "__main__":
    main()

