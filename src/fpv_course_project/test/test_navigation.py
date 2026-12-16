"""Unit tests for MissionManager (R04), PathFollower, ObstacleMonitor/Reactions, SafetyMonitor."""

import math
from pathlib import Path
import yaml
import pytest

from fpv_course_project.flight_state import FlightState
from fpv_course_project.geometry import Point2D, Pose3D
from fpv_course_project.grid_map import GridMap
from fpv_course_project.mission_manager import MissionManager
from fpv_course_project.obstacle_monitor import (
    BaseObstacleReaction,
    ObstacleCheck,
    ObstacleMonitor,
    ReactionDecision,
    create_obstacle_reaction,
    register_obstacle_reaction,
)
from fpv_course_project.path_follower import PathFollower
from fpv_course_project.safety_monitor import SafetyMonitor

CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "variant18.yaml"


def test_variant18_yaml_complete_nfr2_and_mission_manager_r04():
    cfg = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))
    assert cfg["algorithm"] == "dijkstra"
    assert cfg["smoothing_mode"] == "until_converged"
    assert cfg["obstacle_reaction"] == "stop_and_replan"
    assert cfg["safety_margin_m"] == pytest.approx(0.50)
    assert cfg["max_speed_mps"] == pytest.approx(0.70)
    assert cfg["waypoint_tolerance_m"] == pytest.approx(0.20)
    assert cfg["map_width"] > 0 and cfg["map_resolution"] > 0

    offsets = [(w["name"], w["dx"], w["dy"]) for w in cfg["waypoints"]]
    mgr = MissionManager(offsets, tolerance_m=cfg["waypoint_tolerance_m"])
    wps = mgr.initialize(Point2D(1.0, -0.5))

    assert len(wps) == 5
    assert wps[0].target == Point2D(pytest.approx(1.0 - 5.8), pytest.approx(-0.5 - 0.8))
    assert wps[2].target == Point2D(pytest.approx(1.0 - 7.0), pytest.approx(-0.5 - (-0.8)))

    assert not mgr.is_reached(Point2D(wps[0].target.x + 0.30, wps[0].target.y))
    assert mgr.is_reached(Point2D(wps[0].target.x + 0.10, wps[0].target.y - 0.10))

    visited = []
    while mgr.current() is not None:
        visited.append(mgr.current().name)
        mgr.advance()
    assert visited == ["P1", "P2", "P3", "P4", "P5"]

    with pytest.raises(ValueError):
        MissionManager([("P1", 1, 0), ("P2", 2, 0)], tolerance_m=0.2)


def test_path_follower_speed_limit_deceleration_and_arrival():
    follower = PathFollower(max_speed_mps=0.70, waypoint_tolerance_m=0.20, invert_cmd_vel_y=True)
    follower.set_path([Point2D(0.0, 0.0), Point2D(-5.0, 0.0)])

    cmd_far, done_far = follower.compute_command(Pose3D(0.0, 0.0, 1.4), target_z=1.4)
    assert not done_far
    assert math.hypot(cmd_far.vx, cmd_far.vy) == pytest.approx(0.70)

    cmd_near, done_near = follower.compute_command(Pose3D(-4.6, 0.0, 1.4), target_z=1.4)
    assert not done_near
    assert math.hypot(cmd_near.vx, cmd_near.vy) < 0.70

    cmd_stop, done_stop = follower.compute_command(Pose3D(-4.85, 0.0, 1.4), target_z=1.4)
    assert done_stop and cmd_stop.vx == 0.0 and cmd_stop.vy == 0.0

    dense_corner = [Point2D(0.1 * k, 0.0) for k in range(6)] + [Point2D(0.5, -0.1 * k) for k in range(1, 6)]
    follower.set_path(dense_corner)
    cmd_corner, _ = follower.compute_command(Pose3D(0.0, 0.0, 1.1), target_z=1.1)
    assert math.hypot(cmd_corner.vx, cmd_corner.vy) < 0.70

    with pytest.raises(ValueError):
        PathFollower(max_speed_mps=1.5)


def test_obstacle_monitor_and_reaction_strategies_nfr9():
    obs = ObstacleMonitor(stop_distance_m=0.85, critical_distance_m=0.35, sector_half_angle_deg=30.0)
    ranges = [10.0] * 360
    ang_min, ang_inc = -math.pi, 2.0 * math.pi / 360.0

    ranges[270] = 0.65
    assert not obs.check_scan(ranges, ang_min, ang_inc, 0.25, 20.0, heading_body_rad=0.0).detected

    ranges[180] = 0.75
    res_front = obs.check_scan(ranges, ang_min, ang_inc, 0.25, 20.0, heading_body_rad=0.0)
    assert res_front.detected and res_front.source == "lidar"

    ranges[0] = 0.30
    res_crit = obs.check_scan(ranges, ang_min, ang_inc, 0.25, 20.0, heading_body_rad=0.0)
    assert res_crit.detected and res_crit.source == "lidar_critical"

    replan_policy = create_obstacle_reaction("stop_and_replan")
    assert replan_policy.decide(res_front).target_state == FlightState.OBSTACLE_STOP
    assert replan_policy.decide(res_crit).target_state == FlightState.EMERGENCY_LANDING

    land_policy = create_obstacle_reaction("emergency_land")
    assert land_policy.decide(res_front).target_state == FlightState.EMERGENCY_LANDING

    class HoverOnlyReaction(BaseObstacleReaction):
        @property
        def name(self) -> str:
            return "hover_only"

        def decide(self, check: ObstacleCheck) -> ReactionDecision:
            return ReactionDecision(FlightState.OBSTACLE_STOP, True, False, "hover")

    register_obstacle_reaction("hover_only", HoverOnlyReaction)
    assert create_obstacle_reaction("hover_only").decide(res_front).clear_path is False

    with pytest.raises(ValueError):
        create_obstacle_reaction("unknown_policy")

    data = [0] * (30 * 30)
    for r in range(30):
        data[r * 30 + 2] = 100
    inflated = GridMap(30, 30, resolution=0.1, origin_x=0.0, origin_y=0.0, data=data).inflate(0.50)
    halo_pos = Point2D(0.65, 1.50)
    safe_escape = Point2D(0.85, 1.50)
    safe_goal = Point2D(2.00, 1.50)

    ev_escape = obs.evaluate(None, 0, 0, 0, 0, None, [halo_pos, safe_escape, safe_goal], inflated)
    assert not ev_escape.detected

    ev_tail = obs.evaluate(None, 0, 0, 0, 0, None, [halo_pos, safe_escape, Point2D(0.10, 1.50)], inflated)
    assert ev_tail.detected and ev_tail.source == "map"

    follower = PathFollower(max_speed_mps=0.70)
    follower.set_path([safe_escape, safe_goal], current_pos=halo_pos)
    assert follower.active_index == 0


def test_safety_monitor_section_8_5_error_cases():
    sm = SafetyMonitor()
    now = 100.0

    assert sm.check(
        FlightState.FOLLOWING_PATH, now, now, now, now, True, True, [], None, now - 5, None, now - 10, 2.0
    ).is_safe
    assert sm.check(FlightState.FOLLOWING_PATH, now, now, now, now, True, False).severity == "abort"
    assert not sm.check(FlightState.FOLLOWING_PATH, now, now - 5, now, now, True, True).is_safe
    assert not sm.check(FlightState.FOLLOWING_PATH, now, now, now - 10, now, True, True).is_safe
    assert not sm.check(FlightState.FOLLOWING_PATH, now, now, now, now - 5, True, True).is_safe
    assert not sm.check(FlightState.FOLLOWING_PATH, now, now, now, now, False, True).is_safe
    assert not sm.check(FlightState.FOLLOWING_PATH, now, now, now, now, True, True, min_lidar_m=0.25).is_safe
    assert not sm.check(FlightState.HOVERING, now, now, now, now, True, True, takeoff_started_s=now - 40).is_safe
    assert not sm.check(FlightState.REPLANNING, now, now, now, now, True, True, replan_started_s=now - 20).is_safe
    assert not sm.check(FlightState.FOLLOWING_PATH, now, now, now, now, True, True, mission_started_s=now - 400).is_safe
