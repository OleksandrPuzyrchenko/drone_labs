"""Path planning interface and Variant 18 Algorithm D: 8-connected Dijkstra."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import heapq
import math
import time
from typing import Callable, Dict, List, Tuple

from .geometry import GridCell, Point2D, count_turns, polyline_length
from .grid_map import GridMap

SQRT2 = math.sqrt(2.0)
NEIGHBORS_8: Tuple[Tuple[int, int, float], ...] = (
    (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2),
)


@dataclass
class PlanResult:
    """Structured output of a path planner invocation."""

    success: bool
    algorithm: str = "dijkstra"
    grid_path: List[GridCell] = field(default_factory=list)
    world_path: List[Point2D] = field(default_factory=list)
    smoothed_path: List[Point2D] = field(default_factory=list)
    expanded_cells: int = 0
    planning_time_ms: float = 0.0
    orthogonal_steps: int = 0
    diagonal_steps: int = 0
    turn_count: int = 0
    raw_length_m: float = 0.0
    smoothed_length_m: float = 0.0
    smoothing_iterations: int = 0
    reason: str = ""


class BasePlanner(ABC):
    """Abstract planner interface allowing algorithm substitution without changing mission code."""

    @property
    @abstractmethod
    def name(self) -> str:
        """Identifier of the path planning algorithm."""

    @abstractmethod
    def plan(self, grid: GridMap, start: Point2D, goal: Point2D) -> PlanResult:
        """Compute a collision-free path from start to goal on an inflated GridMap."""


class DijkstraPlanner(BasePlanner):
    """Variant 18 Algorithm D: Dijkstra on an 8-connected grid (h(n) = 0, no corner-cutting)."""

    def __init__(self, escape_radius: int = 8) -> None:
        self.escape_radius = int(escape_radius)

    @property
    def name(self) -> str:
        return "dijkstra"

    def plan(self, grid: GridMap, start: Point2D, goal: Point2D) -> PlanResult:
        t0 = time.perf_counter()
        raw_start = grid.world_to_grid(start)
        goal_cell = grid.world_to_grid(goal)

        if not grid.in_bounds(raw_start) or not grid.in_bounds(goal_cell):
            return PlanResult(
                success=False,
                planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                reason="Start or goal is outside map bounds",
            )
        if not grid.is_traversable(goal_cell):
            return PlanResult(
                success=False,
                planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                reason="Goal cell is occupied or inside safety margin",
            )

        start_cell = raw_start
        if not grid.is_traversable(raw_start):
            escaped = grid.find_nearest_traversable(raw_start, max_radius=self.escape_radius)
            if escaped is None:
                return PlanResult(
                    success=False,
                    planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                    reason="Start cell is blocked with no safe escape nearby",
                )
            start_cell = escaped

        if start_cell == goal_cell:
            pts = (
                [start, goal]
                if start_cell == raw_start
                else [grid.grid_to_world(start_cell), goal]
            )
            length = polyline_length(pts)
            return PlanResult(
                success=True,
                grid_path=[start_cell],
                world_path=pts,
                smoothed_path=list(pts),
                expanded_cells=1,
                planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                raw_length_m=length,
                smoothed_length_m=length,
                reason="Start and goal share the same cell",
            )

        open_heap: List[Tuple[float, int, GridCell]] = [(0.0, 0, start_cell)]
        counter = 0
        g_cost: Dict[GridCell, float] = {start_cell: 0.0}
        came_from: Dict[GridCell, GridCell] = {}
        closed: set[GridCell] = set()
        expanded = 0
        found = False

        while open_heap:
            cur_g, _, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            closed.add(cur)
            expanded += 1
            if cur == goal_cell:
                found = True
                break

            for dr, dc, step_w in NEIGHBORS_8:
                nxt = GridCell(cur.row + dr, cur.col + dc)
                if nxt in closed or not grid.is_traversable(nxt):
                    continue
                if dr != 0 and dc != 0:
                    if not (
                        grid.is_traversable(GridCell(cur.row + dr, cur.col))
                        and grid.is_traversable(GridCell(cur.row, cur.col + dc))
                    ):
                        continue
                new_g = cur_g + step_w * grid.cell_cost(nxt)
                if new_g + 1e-12 < g_cost.get(nxt, math.inf):
                    g_cost[nxt] = new_g
                    came_from[nxt] = cur
                    counter += 1
                    heapq.heappush(open_heap, (new_g, counter, nxt))

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if not found:
            return PlanResult(
                success=False,
                expanded_cells=expanded,
                planning_time_ms=elapsed_ms,
                reason="No collision-free path found",
            )

        grid_path = [goal_cell]
        cur = goal_cell
        while cur in came_from:
            cur = came_from[cur]
            grid_path.append(cur)
        grid_path.reverse()

        ortho = sum(
            1
            for i in range(len(grid_path) - 1)
            if abs(grid_path[i + 1].row - grid_path[i].row)
            + abs(grid_path[i + 1].col - grid_path[i].col)
            == 1
        )
        diag = (len(grid_path) - 1) - ortho

        world_path = [grid.grid_to_world(c) for c in grid_path]
        if start_cell == raw_start:
            world_path[0] = start
        world_path[-1] = goal
        raw_len = polyline_length(world_path)

        return PlanResult(
            success=True,
            grid_path=grid_path,
            world_path=world_path,
            smoothed_path=list(world_path),
            expanded_cells=expanded,
            planning_time_ms=elapsed_ms,
            orthogonal_steps=ortho,
            diagonal_steps=diag,
            turn_count=count_turns(world_path),
            raw_length_m=raw_len,
            smoothed_length_m=raw_len,
            reason="Path found",
        )


PLANNER_REGISTRY: Dict[str, Callable[[], BasePlanner]] = {
    "dijkstra": DijkstraPlanner,
}


def register_planner(name: str, factory: Callable[[], BasePlanner]) -> None:
    """Register an alternative BasePlanner implementation without editing mission code (NFR-8)."""
    PLANNER_REGISTRY[name.strip().lower()] = factory


def create_planner(name: str) -> BasePlanner:
    """Instantiate a registered path planner by configuration name (NFR-2, NFR-8)."""
    key = name.strip().lower()
    if key not in PLANNER_REGISTRY:
        raise ValueError(
            f"Unknown planner '{name}'. Registered planners: {sorted(PLANNER_REGISTRY)}"
        )
    return PLANNER_REGISTRY[key]()
