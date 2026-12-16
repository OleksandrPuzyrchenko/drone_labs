"""Mission manager: stores Route R04, computes target coordinates (Eq. 3-4), tracks arrival (Eq. 8)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .geometry import Point2D


@dataclass(frozen=True)
class Waypoint:
    """Target waypoint with relative offset and computed world position."""

    index: int
    name: str
    dx: float
    dy: float
    target: Point2D


class MissionManager:
    """Manages ordered mission waypoints and target progression (FR-4, FR-8)."""

    def __init__(self, offsets: Sequence[Tuple[str, float, float]], tolerance_m: float = 0.20) -> None:
        if len(offsets) < 4:
            raise ValueError(f"Route must have at least 4 waypoints (FR-4), got {len(offsets)}")
        if tolerance_m <= 0.0:
            raise ValueError("waypoint tolerance must be positive")
        self._offsets = list(offsets)
        self.tolerance_m = float(tolerance_m)
        self.waypoints: List[Waypoint] = []
        self.current_index: int = 0

    def initialize(self, origin: Point2D) -> List[Waypoint]:
        """Compute absolute target positions using Equations (3) and (4):
        x_target = x0 - Delta_x, y_target = y0 - Delta_y.
        """
        self.waypoints = [
            Waypoint(
                index=i,
                name=name,
                dx=float(dx),
                dy=float(dy),
                target=Point2D(origin.x - float(dx), origin.y - float(dy)),
            )
            for i, (name, dx, dy) in enumerate(self._offsets)
        ]
        self.current_index = 0
        return list(self.waypoints)

    def current(self) -> Optional[Waypoint]:
        """Return active waypoint or None if not initialized or completed."""
        if not self.waypoints or self.current_index >= len(self.waypoints):
            return None
        return self.waypoints[self.current_index]

    @staticmethod
    def position_error(actual: Point2D, target: Point2D) -> float:
        """Compute positioning error via Equation (8)."""
        return actual.distance_to(target)

    def is_reached(self, actual: Point2D) -> bool:
        """Check whether actual position is within tolerance of the active waypoint."""
        wp = self.current()
        return wp is not None and self.position_error(actual, wp.target) <= self.tolerance_m

    def advance(self) -> Optional[Waypoint]:
        """Advance to the next waypoint and return it (or None if route complete)."""
        if self.current_index < len(self.waypoints):
            self.current_index += 1
        return self.current()
