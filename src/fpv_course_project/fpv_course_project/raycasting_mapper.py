"""2D log-odds OccupancyGrid SLAM/mapping using Bresenham raycasting from LiDAR scans."""

from __future__ import annotations

import math
from typing import List, Sequence, Tuple

from .geometry import Pose3D


class RaycastingMapper:
    """Incrementally builds and updates a 2D occupancy grid from 2D LaserScan rays."""

    def __init__(
        self,
        width: int = 240,
        height: int = 200,
        resolution: float = 0.10,
        origin_x: float = -16.0,
        origin_y: float = -10.0,
    ) -> None:
        if width <= 0 or height <= 0 or resolution <= 0.0:
            raise ValueError("Mapper grid dimensions and resolution must be positive")
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self._log_odds = [0.0] * (self.width * self.height)
        self._observed = [False] * (self.width * self.height)

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        return (
            math.floor((y - self.origin_y) / self.resolution),
            math.floor((x - self.origin_x) / self.resolution),
        )

    def _in_bounds(self, r: int, c: int) -> bool:
        return 0 <= r < self.height and 0 <= c < self.width

    @staticmethod
    def _bresenham(r0: int, c0: int, r1: int, c1: int) -> List[Tuple[int, int]]:
        cells: List[Tuple[int, int]] = []
        dr, dc = abs(r1 - r0), abs(c1 - c0)
        sr = 1 if r1 >= r0 else -1
        sc = 1 if c1 >= c0 else -1
        r, c = r0, c0
        if dc >= dr:
            err = dc // 2
            while c != c1:
                cells.append((r, c))
                err -= dr
                if err < 0:
                    r += sr
                    err += dc
                c += sc
        else:
            err = dr // 2
            while r != r1:
                cells.append((r, c))
                err -= dc
                if err < 0:
                    c += sc
                    err += dr
                r += sr
        cells.append((r1, c1))
        return cells

    def integrate_scan(
        self,
        pose: Pose3D,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        max_ray_range: float = 18.0,
    ) -> None:
        """Project each valid LiDAR beam onto the grid and update cell log-odds."""
        r0, c0 = self.world_to_grid(pose.x, pose.y)
        if not self._in_bounds(r0, c0):
            return
        eff_max = min(range_max, max_ray_range)

        for idx, raw_r in enumerate(ranges):
            if math.isnan(raw_r):
                continue
            is_hit = math.isfinite(raw_r) and (range_min <= raw_r < eff_max - 0.05)
            if math.isinf(raw_r) or raw_r >= eff_max - 0.05:
                dist = eff_max
            elif raw_r < range_min:
                continue
            else:
                dist = raw_r

            ang = pose.yaw + angle_min + idx * angle_increment
            r1, c1 = self.world_to_grid(
                pose.x + dist * math.cos(ang),
                pose.y + dist * math.sin(ang),
            )
            ray_cells = self._bresenham(r0, c0, r1, c1)

            for r, c in (ray_cells[:-1] if is_hit else ray_cells):
                if not self._in_bounds(r, c):
                    break
                i = r * self.width + c
                if not is_hit and self._log_odds[i] > 0.0:
                    continue
                self._observed[i] = True
                dec = 0.20 if not is_hit else 0.35
                self._log_odds[i] = max(-2.0, self._log_odds[i] - dec)

            if is_hit and self._in_bounds(r1, c1):
                i = r1 * self.width + c1
                self._observed[i] = True
                self._log_odds[i] = min(5.0, self._log_odds[i] + 1.8)

    def to_occupancy_grid(self) -> List[int]:
        """Export internal log-odds table to ROS OccupancyGrid values (-1, 0, 50, 100)."""
        out = [-1] * (self.width * self.height)
        for i, obs in enumerate(self._observed):
            if not obs:
                continue
            if self._log_odds[i] >= 0.6:
                out[i] = 100
            elif self._log_odds[i] <= 0.0:
                out[i] = 0
            else:
                out[i] = 50
        return out
