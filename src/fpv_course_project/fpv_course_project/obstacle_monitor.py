"""Obstacle detection and extensible obstacle reaction strategies."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
from typing import Callable, Dict, Iterable, Optional, Sequence

from .flight_state import FlightState
from .geometry import Point2D, normalize_angle
from .grid_map import GridMap


@dataclass
class ObstacleCheck:
    """Result of evaluating LiDAR and map-based obstacle detection."""

    detected: bool
    source: str = "none"
    min_lidar_m: Optional[float] = None
    reason: str = ""


@dataclass(frozen=True)
class ReactionDecision:
    """Action returned by an obstacle reaction strategy."""

    target_state: FlightState
    stop_motion: bool
    clear_path: bool
    message: str


class BaseObstacleReaction(ABC):
    """Strategy interface allowing new obstacle reactions without modifying mission code."""

    @property
    @abstractmethod
    def name(self) -> str:
        """Strategy identifier."""

    @abstractmethod
    def decide(self, check: ObstacleCheck) -> ReactionDecision:
        """Choose the FSM response to a detected obstacle."""


class StopAndReplanReaction(BaseObstacleReaction):
    """Default Section 8.4 reaction: stop horizontal motion, cancel stale path, replan."""

    @property
    def name(self) -> str:
        return "stop_and_replan"

    def decide(self, check: ObstacleCheck) -> ReactionDecision:
        if check.source == "lidar_critical":
            return ReactionDecision(
                target_state=FlightState.EMERGENCY_LANDING,
                stop_motion=True,
                clear_path=True,
                message=f"Critical proximity ({check.reason}) -> EMERGENCY_LANDING",
            )
        return ReactionDecision(
            target_state=FlightState.OBSTACLE_STOP,
            stop_motion=True,
            clear_path=True,
            message=f"Obstacle ({check.source}): {check.reason} -> STOP & REPLAN",
        )


class EmergencyLandReaction(BaseObstacleReaction):
    """Conservative reaction: immediately initiate safe emergency landing upon any obstacle."""

    @property
    def name(self) -> str:
        return "emergency_land"

    def decide(self, check: ObstacleCheck) -> ReactionDecision:
        return ReactionDecision(
            target_state=FlightState.EMERGENCY_LANDING,
            stop_motion=True,
            clear_path=True,
            message=f"Obstacle ({check.source}): {check.reason} -> EMERGENCY_LANDING",
        )


REACTION_REGISTRY: Dict[str, Callable[[], BaseObstacleReaction]] = {
    "stop_and_replan": StopAndReplanReaction,
    "emergency_land": EmergencyLandReaction,
}


def register_obstacle_reaction(name: str, factory: Callable[[], BaseObstacleReaction]) -> None:
    """Register a custom obstacle reaction policy without editing existing modules."""
    REACTION_REGISTRY[name.strip().lower()] = factory


def create_obstacle_reaction(name: str) -> BaseObstacleReaction:
    """Instantiate an obstacle reaction strategy by configuration name."""
    key = name.strip().lower()
    if key not in REACTION_REGISTRY:
        raise ValueError(
            f"Unknown obstacle reaction '{name}'. Available: {sorted(REACTION_REGISTRY)}"
        )
    return REACTION_REGISTRY[key]()


class ObstacleMonitor:
    """Detects obstacles ahead of the UAV using LiDAR sector checks and inflated map checks."""

    def __init__(
        self,
        stop_distance_m: float = 0.85,
        critical_distance_m: float = 0.35,
        sector_half_angle_deg: float = 30.0,
    ) -> None:
        if critical_distance_m <= 0.0 or stop_distance_m <= critical_distance_m:
            raise ValueError("Require 0 < critical_distance_m < stop_distance_m")
        self.stop_distance_m = float(stop_distance_m)
        self.critical_distance_m = float(critical_distance_m)
        self.sector_half_rad = math.radians(sector_half_angle_deg)

    def check_scan(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        heading_body_rad: Optional[float] = None,
    ) -> ObstacleCheck:
        """Inspect 2D LaserScan for 360-deg critical proximity and forward motion sector hits."""
        overall_min: Optional[float] = None
        sector_min: Optional[float] = None

        for i, d in enumerate(ranges):
            if not math.isfinite(d) or d < range_min or d > range_max:
                continue
            if overall_min is None or d < overall_min:
                overall_min = d
            if heading_body_rad is None:
                sector_min = overall_min
            else:
                ray_angle = angle_min + i * angle_increment
                if abs(normalize_angle(ray_angle - heading_body_rad)) <= self.sector_half_rad:
                    if sector_min is None or d < sector_min:
                        sector_min = d

        if overall_min is not None and overall_min < self.critical_distance_m:
            return ObstacleCheck(
                True,
                "lidar_critical",
                overall_min,
                f"Critical LiDAR proximity: {overall_min:.2f} m < {self.critical_distance_m:.2f} m",
            )
        if sector_min is not None and sector_min < self.stop_distance_m:
            return ObstacleCheck(
                True,
                "lidar",
                overall_min,
                f"Obstacle ahead (LiDAR): {sector_min:.2f} m < {self.stop_distance_m:.2f} m",
            )
        return ObstacleCheck(False, "none", overall_min, "Clear")

    def evaluate(
        self,
        ranges: Optional[Sequence[float]],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        heading_body_rad: Optional[float],
        remaining_path: Iterable[Point2D],
        inflated_map: Optional[GridMap],
    ) -> ObstacleCheck:
        """Combine LiDAR and map obstruction checks (priority: lidar_critical -> map -> lidar)."""
        lidar = ObstacleCheck(False)
        if ranges is not None:
            lidar = self.check_scan(
                ranges, angle_min, angle_increment, range_min, range_max, heading_body_rad
            )
            if lidar.source == "lidar_critical":
                return lidar

        if inflated_map is not None:
            pts = list(remaining_path)
            if len(pts) >= 2:
                start_cell = inflated_map.world_to_grid(pts[0])
                in_halo = (
                    inflated_map.in_bounds(start_cell)
                    and inflated_map.is_occupied(start_cell)
                    and not inflated_map.is_raw_occupied(start_cell)
                )
                if in_halo:
                    next_cell = inflated_map.world_to_grid(pts[1])
                    if not inflated_map.is_traversable(next_cell) or not inflated_map.is_segment_raw_free(
                        pts[0], pts[1]
                    ):
                        blocked_idx: Optional[int] = 0
                    else:
                        tail = inflated_map.find_blocked_segment(pts[1:])
                        blocked_idx = None if tail is None else tail + 1
                else:
                    blocked_idx = inflated_map.find_blocked_segment(pts)
                if blocked_idx is not None:
                    return ObstacleCheck(
                        True,
                        "map",
                        lidar.min_lidar_m,
                        f"Updated map blocks active path at segment {blocked_idx}",
                    )
        return lidar
