"""Mission logger collecting all 12 metrics from Table 7 and exporting JSON/CSV reports."""

from __future__ import annotations

import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .geometry import Pose3D
from .mission_manager import Waypoint
from .planner import PlanResult


class MissionLogger:
    """Tracks all Table-7 metrics, trajectory history, and mission events."""

    def __init__(
        self,
        scenario_name: str,
        smoothing_mode: str,
        safety_margin_m: float,
        max_speed_mps: float,
        waypoint_tolerance_m: float,
        waypoints_total: int = 5,
        variant: int = 18,
        route_code: str = "R04",
        algorithm: str = "dijkstra",
    ) -> None:
        self.meta = {
            "variant": variant,
            "route_code": route_code,
            "scenario_name": scenario_name,
            "algorithm": algorithm,
            "smoothing_mode": smoothing_mode,
            "safety_margin_m": safety_margin_m,
            "max_speed_mps": max_speed_mps,
            "waypoint_tolerance_m": waypoint_tolerance_m,
            "waypoints_total": waypoints_total,
        }
        self.start_s: Optional[float] = None
        self.end_s: Optional[float] = None
        self._last_pose: Optional[Pose3D] = None

        self.actual_distance_m: float = 0.0
        self.min_lidar_m: Optional[float] = None
        self.plans: List[Dict[str, Any]] = []
        self.waypoints: List[Dict[str, Any]] = []
        self.trajectory: List[Dict[str, float]] = []
        self.events: List[Dict[str, Any]] = []
        self.success: bool = False
        self.reason: str = ""

    def mark_start(self, now_s: float) -> None:
        if self.start_s is None:
            self.start_s = now_s
            self.log_event(now_s, "start", "Takeoff accepted")

    def log_event(self, now_s: float, kind: str, message: str) -> None:
        t = 0.0 if self.start_s is None else round(now_s - self.start_s, 3)
        self.events.append({"t": t, "type": kind, "message": message})

    def log_state_transition(
        self, now_s: float, old_state: str, new_state: str, reason: str = ""
    ) -> None:
        msg = f"{old_state} -> {new_state}" + (f" ({reason})" if reason else "")
        self.log_event(now_s, "state", msg)

    def log_command(self, now_s: float, command: str, details: str = "") -> None:
        msg = f"{command}: {details}" if details else command
        self.log_event(now_s, "command", msg)

    def record_pose(self, pose: Pose3D, now_s: float, track_distance: bool = True) -> None:
        if track_distance and self._last_pose is not None:
            step = math.hypot(pose.x - self._last_pose.x, pose.y - self._last_pose.y)
            if 0.002 <= step <= 5.0:
                self.actual_distance_m += step
        if track_distance:
            self._last_pose = pose
        t = 0.0 if self.start_s is None else round(now_s - self.start_s, 3)
        self.trajectory.append(
            {"t": t, "x": round(pose.x, 4), "y": round(pose.y, 4), "z": round(pose.z, 4)}
        )

    def record_lidar_min(self, dist_m: Optional[float]) -> None:
        if dist_m is not None and math.isfinite(dist_m):
            if self.min_lidar_m is None or dist_m < self.min_lidar_m:
                self.min_lidar_m = float(dist_m)

    def record_plan(self, wp: Waypoint, plan: PlanResult, is_replan: bool, now_s: float) -> None:
        self.plans.append(
            {
                "waypoint": wp.name,
                "is_replan": is_replan,
                "planning_time_ms": round(plan.planning_time_ms, 3),
                "expanded_cells": plan.expanded_cells,
                "orthogonal_steps": plan.orthogonal_steps,
                "diagonal_steps": plan.diagonal_steps,
                "raw_length_m": round(plan.raw_length_m, 4),
                "smoothed_length_m": round(plan.smoothed_length_m, 4),
                "turn_count": plan.turn_count,
                "smoothing_iterations": plan.smoothing_iterations,
            }
        )
        self.log_event(
            now_s,
            "replan" if is_replan else "plan",
            f"{wp.name}: len={plan.smoothed_length_m:.2f}m, expanded={plan.expanded_cells}, turns={plan.turn_count}",
        )

    def record_waypoint(self, wp: Waypoint, pose: Pose3D, error_m: float, now_s: float) -> None:
        t = 0.0 if self.start_s is None else round(now_s - self.start_s, 3)
        self.waypoints.append(
            {
                "name": wp.name,
                "target_x": round(wp.target.x, 4),
                "target_y": round(wp.target.y, 4),
                "actual_x": round(pose.x, 4),
                "actual_y": round(pose.y, 4),
                "error_m": round(error_m, 4),
                "reached_at_s": t,
            }
        )
        self.log_event(now_s, "waypoint", f"Reached {wp.name}, error={error_m:.4f} m")

    def finish(self, success: bool, reason: str, now_s: float) -> None:
        self.success = bool(success)
        self.reason = str(reason)
        self.end_s = now_s
        self.log_event(now_s, "end", f"success={success}: {reason}")

    def summary(self) -> Dict[str, Any]:
        duration_s = (
            max(0.0, self.end_s - self.start_s)
            if self.start_s is not None and self.end_s is not None
            else 0.0
        )
        total_plan_ms = sum(p["planning_time_ms"] for p in self.plans)
        errors = [w["error_m"] for w in self.waypoints]
        return {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            **self.meta,
            "planned_path_length_m": round(sum(p["smoothed_length_m"] for p in self.plans), 4),
            "raw_planned_length_m": round(sum(p["raw_length_m"] for p in self.plans), 4),
            "actual_distance_m": round(self.actual_distance_m, 4),
            "planning_time_total_ms": round(total_plan_ms, 3),
            "planning_time_mean_ms": round(total_plan_ms / len(self.plans), 3) if self.plans else 0.0,
            "expanded_cells": sum(p["expanded_cells"] for p in self.plans),
            "replan_count": sum(1 for p in self.plans if p["is_replan"]),
            "orthogonal_steps": sum(p["orthogonal_steps"] for p in self.plans),
            "diagonal_steps": sum(p["diagonal_steps"] for p in self.plans),
            "turn_count": sum(p["turn_count"] for p in self.plans),
            "mission_duration_s": round(duration_s, 3),
            "min_lidar_distance_m": round(self.min_lidar_m, 4) if self.min_lidar_m is not None else None,
            "waypoints_reached": len(self.waypoints),
            "mean_waypoint_error_m": round(sum(errors) / len(errors), 4) if errors else 0.0,
            "max_waypoint_error_m": round(max(errors), 4) if errors else 0.0,
            "success": self.success,
            "termination_reason": self.reason,
        }

    def export(self, output_dir: str | Path) -> Tuple[Path, Path]:
        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)
        s = self.summary()
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        json_path = out / f"{stamp}_{s['scenario_name']}_{s['smoothing_mode']}.json"
        payload = {
            "summary": s,
            "plans": self.plans,
            "waypoint_records": self.waypoints,
            "events": self.events,
            "trajectory": self.trajectory,
        }
        json_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")

        csv_path = out / "experiments_summary.csv"
        exists = csv_path.is_file()
        with csv_path.open("a", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(s.keys()))
            if not exists:
                writer.writeheader()
            writer.writerow(s)
        return json_path, csv_path

    def format_report(self) -> str:
        s = self.summary()
        lidar_s = f"{s['min_lidar_distance_m']:.3f} м" if s["min_lidar_distance_m"] is not None else "н/д"
        lines = [
            "=" * 68,
            f"ЗВІТ МІСІЇ — ВАРІАНТ {s['variant']} ({s['route_code']}, {s['scenario_name']})",
            f"Алгоритм: {s['algorithm']} | Згладжування: {s['smoothing_mode']} | Відступ: {s['safety_margin_m']:.2f} м | Vmax: {s['max_speed_mps']:.2f} м/с",
            "-" * 68,
            f"1.  Довжина запланованого шляху:    {s['planned_path_length_m']:.3f} м",
            f"2.  Фактично пройдена відстань:     {s['actual_distance_m']:.3f} м",
            f"3.  Час планування (сума / серед.): {s['planning_time_total_ms']:.2f} / {s['planning_time_mean_ms']:.2f} мс",
            f"4.  Розгорнуті клітини:             {s['expanded_cells']} шт.",
            f"5.  Кількість перебудов маршруту:   {s['replan_count']} шт.",
            f"6.  Гориз./вертик. переходи:        {s['orthogonal_steps']} шт.",
            f"7.  Діагональні переходи:           {s['diagonal_steps']} шт.",
            f"8.  Кількість поворотів маршруту:   {s['turn_count']} шт.",
            f"9.  Час виконання місії:            {s['mission_duration_s']:.2f} с",
            f"10. Мінімальна відстань LiDAR:      {lidar_s}",
            f"11. Похибка точок (серед. / макс.): {s['mean_waypoint_error_m']:.4f} / {s['max_waypoint_error_m']:.4f} м",
            f"12. Успішність місії:               {'ТАК' if s['success'] else 'НІ'} ({s['termination_reason']})",
            "-" * 68,
            f"Контрольні точки ({s['waypoints_reached']}/{s['waypoints_total']}):",
        ]
        for wp in self.waypoints:
            lines.append(
                f"  - {wp['name']}: target=({wp['target_x']:.2f}, {wp['target_y']:.2f}), "
                f"actual=({wp['actual_x']:.2f}, {wp['actual_y']:.2f}), e={wp['error_m']:.4f} м"
            )
        lines.append("=" * 68)
        return "\n".join(lines)
