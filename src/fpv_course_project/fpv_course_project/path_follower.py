"""Path follower: generates bounded velocity commands along a planned/smoothed polyline."""

from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

from .geometry import Point2D, Pose3D, VelocityCommand


class PathFollower:
    """Tracks a 2D polyline at target altitude with Variant 18 speed limits (<= 0.70 m/s)."""

    def __init__(
        self,
        max_speed_mps: float = 0.70,
        min_speed_mps: float = 0.12,
        kp_xy: float = 0.75,
        kp_z: float = 0.60,
        max_climb_mps: float = 0.35,
        waypoint_tolerance_m: float = 0.20,
        intermediate_tolerance_m: float = 0.20,
        invert_cmd_vel_y: bool = True,
    ) -> None:
        if not (0.3 <= max_speed_mps <= 1.0):
            raise ValueError("max_speed_mps must be in [0.3, 1.0] m/s")
        self.max_speed_mps = float(max_speed_mps)
        self.min_speed_mps = float(min_speed_mps)
        self.kp_xy = float(kp_xy)
        self.kp_z = float(kp_z)
        self.max_climb_mps = float(max_climb_mps)
        self.waypoint_tolerance_m = float(waypoint_tolerance_m)
        self.intermediate_tolerance_m = float(intermediate_tolerance_m)
        self.invert_cmd_vel_y = bool(invert_cmd_vel_y)

        self.path: List[Point2D] = []
        self.active_index: int = 0

    def set_path(self, path: Sequence[Point2D], current_pos: Optional[Point2D] = None) -> None:
        """Assign a new polyline to track (keeps vertex 0 if escaping an inflation halo)."""
        self.path = list(path)
        if len(self.path) <= 1:
            self.active_index = 0
        elif current_pos is not None and current_pos.distance_to(self.path[0]) > 0.08:
            self.active_index = 0
        else:
            self.active_index = 1

    def clear_path(self) -> None:
        """Discard the active polyline (used upon obstacle stop / replanning)."""
        self.path = []
        self.active_index = 0

    def remaining_path(self, pos: Point2D) -> List[Point2D]:
        """Return remaining polyline from current drone position through remaining vertices."""
        if not self.path or self.active_index >= len(self.path):
            return []
        return [pos] + self.path[self.active_index :]

    def desired_heading_world(self, pose: Pose3D) -> Optional[float]:
        """Return world-frame bearing (rad) toward the currently tracked path vertex."""
        if not self.path or self.active_index >= len(self.path):
            return None
        sub = self.path[self.active_index]
        dx, dy = sub.x - pose.x, sub.y - pose.y
        return math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else None

    def _turn_slowdown(self, pos: Point2D) -> float:
        """Look ahead up to 0.90 m along the polyline to slow down before sharp bends.

        Works uniformly for dense unsmoothed grid paths (0.10 m steps) and sparse smoothed paths.
        """
        if self.active_index >= len(self.path) - 1:
            return 1.0
        base_pt = self.path[self.active_index]
        traveled = pos.distance_to(base_pt)
        lookahead_m = 0.90
        if traveled > lookahead_m:
            return 1.0

        v1x, v1y = base_pt.x - pos.x, base_pt.y - pos.y
        n1 = math.hypot(v1x, v1y)
        if n1 < 1e-6:
            return 1.0

        max_angle = 0.0
        prev = base_pt
        for idx in range(self.active_index + 1, len(self.path)):
            pt = self.path[idx]
            seg = prev.distance_to(pt)
            if seg < 1e-6:
                continue
            v2x, v2y = pt.x - base_pt.x, pt.y - base_pt.y
            n2 = math.hypot(v2x, v2y)
            if n2 >= 0.15:
                cos_a = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (n1 * n2)))
                angle = math.acos(cos_a)
                if angle > max_angle:
                    max_angle = angle
            traveled += seg
            prev = pt
            if traveled >= lookahead_m:
                break

        if max_angle < math.radians(20.0):
            return 1.0
        return 1.0 - min(1.0, max_angle / (math.pi / 2.0)) * 0.50

    def compute_command(self, pose: Pose3D, target_z: float) -> Tuple[VelocityCommand, bool]:
        """Return (VelocityCommand, reached_final_waypoint)."""
        if not self.path:
            return VelocityCommand.zero(), False

        pos = pose.xy()
        while self.active_index < len(self.path) - 1:
            if pos.distance_to(self.path[self.active_index]) <= self.intermediate_tolerance_m:
                self.active_index += 1
            else:
                break

        if self.active_index == len(self.path) - 1:
            if pos.distance_to(self.path[-1]) <= self.waypoint_tolerance_m:
                return VelocityCommand.zero(), True

        sub = self.path[self.active_index]
        dx, dy = sub.x - pos.x, sub.y - pos.y
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            vx, vy = 0.0, 0.0
        else:
            is_last = self.active_index == len(self.path) - 1
            raw_speed = self.kp_xy * dist if is_last else self.max_speed_mps * self._turn_slowdown(pos)
            speed = max(self.min_speed_mps, min(self.max_speed_mps, raw_speed))
            vx = speed * (dx / dist)
            vy = speed * (dy / dist)
            if self.invert_cmd_vel_y:
                vy = -vy

        vz = max(-self.max_climb_mps, min(self.max_climb_mps, self.kp_z * (target_z - pose.z)))
        return VelocityCommand(vx=vx, vy=vy, vz=vz), False
