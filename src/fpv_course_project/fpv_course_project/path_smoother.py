"""Collision-free path smoother."""

from __future__ import annotations

from typing import List

from .geometry import Point2D, count_turns, polyline_length
from .grid_map import GridMap
from .planner import PlanResult

VALID_SMOOTHING_MODES = ("none", "one_iteration", "until_converged")


class PathSmoother:
    """Simplifies/smooths a planned path while preserving obstacle clearance on an inflated GridMap.

    Supported modes:
    - ``none``: disabled (returns raw grid path)
    - ``one_iteration``: single pass of triplet line-of-sight shortcutting
    - ``until_converged``: repeated passes until no further vertices can be removed (base mode)
    """

    def __init__(self, mode: str = "until_converged", turn_angle_deg: float = 5.0) -> None:
        if mode not in VALID_SMOOTHING_MODES:
            raise ValueError(f"Invalid smoothing mode '{mode}'. Valid: {VALID_SMOOTHING_MODES}")
        self.mode = mode
        self.turn_angle_deg = float(turn_angle_deg)

    @staticmethod
    def _single_pass(points: List[Point2D], grid: GridMap) -> List[Point2D]:
        if len(points) <= 2:
            return list(points)
        out = [points[0]]
        i = 0
        while i < len(points) - 1:
            if i + 2 < len(points) and grid.is_segment_free(out[-1], points[i + 2]):
                out.append(points[i + 2])
                i += 2
            else:
                out.append(points[i + 1])
                i += 1
        return out

    @staticmethod
    def _greedy_pass(points: List[Point2D], grid: GridMap) -> List[Point2D]:
        if len(points) <= 2:
            return list(points)
        out = [points[0]]
        i = 0
        while i < len(points) - 1:
            furthest = i + 1
            for j in range(len(points) - 1, i + 1, -1):
                if grid.is_segment_free(points[i], points[j]):
                    furthest = j
                    break
            out.append(points[furthest])
            i = furthest
        return out

    def apply(self, plan: PlanResult, grid: GridMap) -> PlanResult:
        """Apply configured smoothing to PlanResult and refresh smoothed length & turn metrics."""
        if not plan.success or not plan.world_path:
            return plan

        pts = list(plan.world_path)
        iters = 0
        if self.mode == "one_iteration" and len(pts) > 2:
            pts = self._single_pass(pts, grid)
            iters = 1
        elif self.mode == "until_converged" and len(pts) > 2:
            while iters < 100:
                nxt = self._single_pass(pts, grid)
                if len(nxt) == len(pts):
                    greedy = self._greedy_pass(pts, grid)
                    if len(greedy) == len(pts):
                        break
                    pts = greedy
                else:
                    pts = nxt
                iters += 1

        plan.smoothed_path = pts
        plan.smoothing_iterations = iters
        plan.smoothed_length_m = polyline_length(pts)
        plan.turn_count = count_turns(pts, threshold_deg=self.turn_angle_deg)
        return plan
