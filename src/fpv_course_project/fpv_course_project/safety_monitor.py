"""Safety monitor verifying all 7 error and timeout conditions."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

from .flight_state import FlightState

IN_FLIGHT_STATES = {
    FlightState.HOVERING,
    FlightState.PLANNING,
    FlightState.FOLLOWING_PATH,
    FlightState.OBSTACLE_STOP,
    FlightState.REPLANNING,
}

NAVIGATING_STATES = {
    FlightState.PLANNING,
    FlightState.FOLLOWING_PATH,
    FlightState.OBSTACLE_STOP,
    FlightState.REPLANNING,
}


@dataclass
class SafetyStatus:
    """Decision emitted by SafetyMonitor on every control tick."""

    is_safe: bool
    severity: str = "ok"
    reason: str = ""


class SafetyMonitor:
    """Monitors sensor freshness, TF availability, ArduPilot status, LiDAR safety, and timeouts."""

    def __init__(
        self,
        odom_timeout_s: float = 3.0,
        map_timeout_s: float = 5.0,
        lidar_timeout_s: float = 3.0,
        takeoff_timeout_s: float = 30.0,
        waypoint_timeout_s: float = 90.0,
        replan_timeout_s: float = 15.0,
        mission_timeout_s: float = 360.0,
        critical_distance_m: float = 0.35,
    ) -> None:
        self.odom_timeout_s = float(odom_timeout_s)
        self.map_timeout_s = float(map_timeout_s)
        self.lidar_timeout_s = float(lidar_timeout_s)
        self.takeoff_timeout_s = float(takeoff_timeout_s)
        self.waypoint_timeout_s = float(waypoint_timeout_s)
        self.replan_timeout_s = float(replan_timeout_s)
        self.mission_timeout_s = float(mission_timeout_s)
        self.critical_distance_m = float(critical_distance_m)

    def check(
        self,
        state: FlightState,
        now_s: float,
        last_odom_s: Optional[float],
        last_map_s: Optional[float],
        last_lidar_s: Optional[float],
        tf_ok: bool,
        armed: Optional[bool],
        failsafes: Optional[Sequence[int]] = None,
        takeoff_started_s: Optional[float] = None,
        waypoint_started_s: Optional[float] = None,
        replan_started_s: Optional[float] = None,
        mission_started_s: Optional[float] = None,
        min_lidar_m: Optional[float] = None,
    ) -> SafetyStatus:
        """Evaluate all safety invariants for the current FlightState."""
        in_flight = state in IN_FLIGHT_STATES
        navigating = state in NAVIGATING_STATES
        if not in_flight and state != FlightState.TAKING_OFF:
            return SafetyStatus(True)

        if in_flight and armed is False:
            return SafetyStatus(False, "abort", "Drone disarmed unexpectedly during flight")
        if in_flight and failsafes:
            return SafetyStatus(
                False, "emergency_land", f"ArduPilot failsafe active: {list(failsafes)}"
            )
        if last_odom_s is None or (now_s - last_odom_s) > self.odom_timeout_s:
            return SafetyStatus(False, "emergency_land", "Odometry missing or timed out")

        if navigating:
            if last_lidar_s is None or (now_s - last_lidar_s) > self.lidar_timeout_s:
                return SafetyStatus(False, "emergency_land", "LiDAR scan missing or timed out")
            if last_map_s is None or (now_s - last_map_s) > self.map_timeout_s:
                return SafetyStatus(False, "emergency_land", "OccupancyGrid map missing or timed out")
            if not tf_ok:
                return SafetyStatus(False, "emergency_land", "Required TF (map->base_link) unavailable")

        if (
            state in {FlightState.FOLLOWING_PATH, FlightState.OBSTACLE_STOP, FlightState.REPLANNING}
            and min_lidar_m is not None
            and min_lidar_m < self.critical_distance_m
        ):
            return SafetyStatus(
                False, "emergency_land",
                f"Critical distance to obstacle: {min_lidar_m:.2f} m < {self.critical_distance_m:.2f} m",
            )

        if state in {FlightState.TAKING_OFF, FlightState.HOVERING} and takeoff_started_s is not None:
            if (now_s - takeoff_started_s) > self.takeoff_timeout_s:
                return SafetyStatus(False, "emergency_land", "Takeoff timeout exceeded")
        if (
            state in {FlightState.PLANNING, FlightState.FOLLOWING_PATH, FlightState.OBSTACLE_STOP}
            and waypoint_started_s is not None
        ):
            if (now_s - waypoint_started_s) > self.waypoint_timeout_s:
                return SafetyStatus(False, "emergency_land", "Waypoint leg timeout exceeded")
        if state == FlightState.REPLANNING and replan_started_s is not None:
            if (now_s - replan_started_s) > self.replan_timeout_s:
                return SafetyStatus(False, "emergency_land", "Replanning timeout exceeded")
        if in_flight and mission_started_s is not None:
            if (now_s - mission_started_s) > self.mission_timeout_s:
                return SafetyStatus(False, "emergency_land", "Total mission timeout exceeded")

        return SafetyStatus(True)
