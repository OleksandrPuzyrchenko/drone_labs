"""Basic geometric value objects and 2D math utilities."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class Point2D:
    """Immutable 2D point in world/map coordinates (meters)."""

    x: float
    y: float

    def distance_to(self, other: Point2D) -> float:
        return math.hypot(self.x - other.x, self.y - other.y)


@dataclass(frozen=True)
class GridCell:
    """Immutable index in a 2D OccupancyGrid (row = Y index, col = X index)."""

    row: int
    col: int


@dataclass(frozen=True)
class Pose3D:
    """UAV pose in world/map frame."""

    x: float
    y: float
    z: float
    yaw: float = 0.0

    def xy(self) -> Point2D:
        return Point2D(self.x, self.y)


@dataclass(frozen=True)
class VelocityCommand:
    """3D linear velocity command published to ArduPilot."""

    vx: float
    vy: float
    vz: float

    @classmethod
    def zero(cls) -> VelocityCommand:
        return cls(0.0, 0.0, 0.0)


def polyline_length(points: Sequence[Point2D]) -> float:
    """Compute total Euclidean length of a polyline in meters."""
    if len(points) < 2:
        return 0.0
    return sum(points[i].distance_to(points[i + 1]) for i in range(len(points) - 1))


def count_turns(points: Sequence[Point2D], threshold_deg: float = 5.0) -> int:
    """Count direction changes larger than threshold_deg between consecutive segments (Table 7)."""
    if len(points) < 3:
        return 0
    threshold_rad = math.radians(threshold_deg)
    turns = 0
    for i in range(1, len(points) - 1):
        v1x, v1y = points[i].x - points[i - 1].x, points[i].y - points[i - 1].y
        v2x, v2y = points[i + 1].x - points[i].x, points[i + 1].y - points[i].y
        n1, n2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
        if n1 < 1e-6 or n2 < 1e-6:
            continue
        cos_a = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (n1 * n2)))
        if math.acos(cos_a) > threshold_rad:
            turns += 1
    return turns


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract yaw angle (radians) from a unit quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_angle(angle: float) -> float:
    """Normalize angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
