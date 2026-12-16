"""2D OccupancyGrid representation: coordinate transforms (Eq. 5-6), inflation, and line-of-sight."""

from __future__ import annotations

from collections import deque
import math
from typing import Iterable, List, Optional, Sequence

from .geometry import GridCell, Point2D


class GridMap:
    """Encapsulates OccupancyGrid operations needed for path planning and obstacle checks."""

    def __init__(
        self,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        data: Sequence[int],
        occupied_threshold: int = 50,
        allow_unknown: bool = True,
        unknown_cost: float = 2.5,
    ) -> None:
        if width <= 0 or height <= 0 or resolution <= 0.0:
            raise ValueError("Grid dimensions and resolution must be positive")
        if len(data) != width * height:
            raise ValueError("Grid data length must equal width * height")

        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.data = list(data)
        self.occupied_threshold = int(occupied_threshold)
        self.allow_unknown = bool(allow_unknown)
        self.unknown_cost = float(unknown_cost)
        self._raw_occupied = [v >= self.occupied_threshold for v in self.data]
        self._inflated = list(self._raw_occupied)

    @classmethod
    def from_ros_msg(
        cls,
        msg,
        occupied_threshold: int = 50,
        allow_unknown: bool = True,
        unknown_cost: float = 2.5,
    ) -> GridMap:
        return cls(
            width=msg.info.width,
            height=msg.info.height,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            data=msg.data,
            occupied_threshold=occupied_threshold,
            allow_unknown=allow_unknown,
            unknown_cost=unknown_cost,
        )

    def _idx(self, row: int, col: int) -> int:
        return row * self.width + col

    def in_bounds(self, cell: GridCell) -> bool:
        return 0 <= cell.row < self.height and 0 <= cell.col < self.width

    def world_to_grid(self, pt: Point2D) -> GridCell:
        """Equations (5) and (6): world meters -> grid (row, col)."""
        col = math.floor((pt.x - self.origin_x) / self.resolution)
        row = math.floor((pt.y - self.origin_y) / self.resolution)
        return GridCell(row=row, col=col)

    def grid_to_world(self, cell: GridCell) -> Point2D:
        """Convert grid cell indices to world coordinates of the cell center (meters)."""
        return Point2D(
            x=self.origin_x + (cell.col + 0.5) * self.resolution,
            y=self.origin_y + (cell.row + 0.5) * self.resolution,
        )

    def is_raw_occupied(self, cell: GridCell) -> bool:
        return (not self.in_bounds(cell)) or self._raw_occupied[self._idx(cell.row, cell.col)]

    def is_occupied(self, cell: GridCell) -> bool:
        return (not self.in_bounds(cell)) or self._inflated[self._idx(cell.row, cell.col)]

    def is_unknown(self, cell: GridCell) -> bool:
        return self.in_bounds(cell) and self.data[self._idx(cell.row, cell.col)] < 0

    def is_traversable(self, cell: GridCell) -> bool:
        if not self.in_bounds(cell) or self._inflated[self._idx(cell.row, cell.col)]:
            return False
        if not self.allow_unknown and self.is_unknown(cell):
            return False
        return True

    def cell_cost(self, cell: GridCell) -> float:
        """Unknown cells receive higher traversal cost per Section 8.1."""
        return self.unknown_cost if self.is_unknown(cell) else 1.0

    def inflate(self, safety_margin_m: float) -> GridMap:
        """Return a new GridMap with occupied cells expanded by safety_margin_m (circular disk)."""
        result = GridMap(
            self.width, self.height, self.resolution, self.origin_x, self.origin_y,
            self.data, self.occupied_threshold, self.allow_unknown, self.unknown_cost,
        )
        radius_cells = math.ceil(max(0.0, safety_margin_m) / self.resolution)
        if radius_cells <= 0:
            return result

        r_sq = (safety_margin_m / self.resolution) ** 2 + 1e-9
        offsets = [
            (dr, dc)
            for dr in range(-radius_cells, radius_cells + 1)
            for dc in range(-radius_cells, radius_cells + 1)
            if dr * dr + dc * dc <= r_sq
        ]
        mask = list(self._raw_occupied)
        for r in range(self.height):
            base = r * self.width
            for c in range(self.width):
                if not self._raw_occupied[base + c]:
                    continue
                for dr, dc in offsets:
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < self.height and 0 <= nc < self.width:
                        mask[nr * self.width + nc] = True
        result._inflated = mask
        return result

    def with_box_obstacle(self, center: Point2D, size_x: float, size_y: float) -> GridMap:
        """Return a copy of this raw GridMap with an additional axis-aligned box marked occupied."""
        new_data = list(self.data)
        c_min = self.world_to_grid(Point2D(center.x - size_x / 2.0, center.y - size_y / 2.0))
        c_max = self.world_to_grid(Point2D(center.x + size_x / 2.0, center.y + size_y / 2.0))
        for r in range(max(0, c_min.row), min(self.height - 1, c_max.row) + 1):
            base = r * self.width
            for c in range(max(0, c_min.col), min(self.width - 1, c_max.col) + 1):
                new_data[base + c] = 100
        return GridMap(
            self.width, self.height, self.resolution, self.origin_x, self.origin_y,
            new_data, self.occupied_threshold, self.allow_unknown, self.unknown_cost,
        )

    def is_box_clear_of_raw_obstacles(
        self,
        center: Point2D,
        size_x: float,
        size_y: float,
        clearance_m: float = 0.0,
        require_known_free: bool = True,
    ) -> bool:
        """Return True if the box footprint expanded by clearance_m is completely clear.

        When ``require_known_free`` is True, unknown (-1) cells are also rejected so
        a dynamic obstacle is never spawned blindly behind an unscanned maze wall.
        """
        half_x = size_x / 2.0 + clearance_m
        half_y = size_y / 2.0 + clearance_m
        c_min = self.world_to_grid(Point2D(center.x - half_x, center.y - half_y))
        c_max = self.world_to_grid(Point2D(center.x + half_x, center.y + half_y))
        if not self.in_bounds(c_min) or not self.in_bounds(c_max):
            return False
        for r in range(c_min.row, c_max.row + 1):
            base = r * self.width
            for c in range(c_min.col, c_max.col + 1):
                if self._raw_occupied[base + c]:
                    return False
                if require_known_free and self.data[base + c] < 0:
                    return False
        return True

    def find_nearest_traversable(self, start: GridCell, max_radius: int = 8) -> Optional[GridCell]:
        """Escape a start cell located inside an inflation halo (not inside a raw obstacle)."""
        if self.is_traversable(start):
            return start
        if not self.in_bounds(start) or self.is_raw_occupied(start):
            return None
        visited = {start}
        queue = deque([(start, 0)])
        while queue:
            cell, dist = queue.popleft()
            if dist >= max_radius:
                continue
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
                nxt = GridCell(cell.row + dr, cell.col + dc)
                if nxt in visited or not self.in_bounds(nxt) or self.is_raw_occupied(nxt):
                    continue
                if self.is_traversable(nxt):
                    return nxt
                visited.add(nxt)
                queue.append((nxt, dist + 1))
        return None

    def supercover_line(self, start: GridCell, end: GridCell) -> List[GridCell]:
        """Return all cells touched by segment start->end (prevents diagonal corner grazing)."""
        r0, c0, r1, c1 = start.row, start.col, end.row, end.col
        cells = [GridCell(r0, c0)]
        dr, dc = abs(r1 - r0), abs(c1 - c0)
        sr = 1 if r1 > r0 else (-1 if r1 < r0 else 0)
        sc = 1 if c1 > c0 else (-1 if c1 < c0 else 0)
        r, c, err, n = r0, c0, dr - dc, dr + dc
        while n > 0:
            if err > 0:
                r += sr
                err -= 2 * dc
                n -= 1
                cells.append(GridCell(r, c))
            elif err < 0:
                c += sc
                err += 2 * dr
                n -= 1
                cells.append(GridCell(r, c))
            else:
                cells.append(GridCell(r + sr, c))
                cells.append(GridCell(r, c + sc))
                r += sr
                c += sc
                err += 2 * (dr - dc)
                n -= 2
                cells.append(GridCell(r, c))
        return cells

    def is_segment_free(self, start: Point2D, end: Point2D) -> bool:
        c0, c1 = self.world_to_grid(start), self.world_to_grid(end)
        if not self.in_bounds(c0) or not self.in_bounds(c1):
            return False
        return all(self.is_traversable(c) for c in self.supercover_line(c0, c1))

    def is_segment_raw_free(self, start: Point2D, end: Point2D) -> bool:
        """Check segment against raw (uninflated) obstacles only (for escaping an inflation halo)."""
        c0, c1 = self.world_to_grid(start), self.world_to_grid(end)
        if not self.in_bounds(c0) or not self.in_bounds(c1):
            return False
        return all(not self.is_raw_occupied(c) for c in self.supercover_line(c0, c1))

    def find_blocked_segment(self, path: Iterable[Point2D]) -> Optional[int]:
        pts = list(path)
        for i in range(len(pts) - 1):
            if not self.is_segment_free(pts[i], pts[i + 1]):
                return i
        return None
