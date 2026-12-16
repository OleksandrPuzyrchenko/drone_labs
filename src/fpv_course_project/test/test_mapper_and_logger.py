"""Unit tests for RaycastingMapper (dynamic obstacle updates) and MissionLogger."""

import csv
import json
import pytest

from fpv_course_project.geometry import Point2D, Pose3D
from fpv_course_project.mission_logger import MissionLogger
from fpv_course_project.mission_manager import Waypoint
from fpv_course_project.planner import PlanResult
from fpv_course_project.raycasting_mapper import RaycastingMapper


def test_raycasting_mapper_updates_static_and_dynamic_obstacles():
    mapper = RaycastingMapper(width=60, height=60, resolution=0.10, origin_x=-3.0, origin_y=-3.0)
    pose = Pose3D(0.0, 0.0, 2.0, yaw=0.0)

    for _ in range(3):
        mapper.integrate_scan(pose, [2.0], 0.0, 0.1, 0.25, 10.0)

    grid = mapper.to_occupancy_grid()
    r_mid, c_mid = mapper.world_to_grid(1.0, 0.0)
    r_hit, c_hit = mapper.world_to_grid(2.0, 0.0)
    assert grid[r_mid * mapper.width + c_mid] == 0
    assert grid[r_hit * mapper.width + c_hit] == 100

    for _ in range(4):
        mapper.integrate_scan(pose, [1.0], 0.0, 0.1, 0.25, 10.0)
    assert mapper.to_occupancy_grid()[r_mid * mapper.width + c_mid] == 100

    for _ in range(15):
        mapper.integrate_scan(pose, [float("inf")], 0.0, 0.1, 0.25, 10.0)
    assert mapper.to_occupancy_grid()[r_hit * mapper.width + c_hit] == 100


def test_mission_logger_tracks_table7_kpis_states_commands_and_exports(tmp_path):
    log = MissionLogger("Flight2_static_and_dynamic", "until_converged", 0.5, 0.7, 0.20)
    log.mark_start(10.0)
    log.log_state_transition(11.0, "TAKING_OFF", "HOVERING", "takeoff accepted")
    log.log_command(12.0, "CMD_VEL", "v=(0.50, 0.00, 0.00)")
    log.record_pose(Pose3D(0.0, 0.0, 1.4), 14.0)
    log.record_pose(Pose3D(-3.0, -4.0, 1.4), 24.0)
    log.record_lidar_min(0.92)

    wp = Waypoint(0, "P1", 5.8, 0.8, Point2D(-5.8, -0.8))
    plan = PlanResult(
        success=True,
        expanded_cells=250,
        planning_time_ms=11.5,
        orthogonal_steps=18,
        diagonal_steps=12,
        turn_count=3,
        raw_length_m=6.2,
        smoothed_length_m=5.9,
        smoothing_iterations=4,
    )
    log.record_plan(wp, plan, is_replan=False, now_s=15.0)
    log.record_plan(wp, plan, is_replan=True, now_s=20.0)
    log.record_waypoint(wp, Pose3D(-5.7, -0.8, 2.0), 0.10, 30.0)
    log.finish(True, "Done", 40.0)

    s = log.summary()
    assert s["actual_distance_m"] == pytest.approx(5.0)
    assert s["replan_count"] == 1
    assert s["expanded_cells"] == 500
    assert s["orthogonal_steps"] == 36 and s["diagonal_steps"] == 24
    assert s["turn_count"] == 6
    assert s["mission_duration_s"] == pytest.approx(30.0)
    assert s["min_lidar_distance_m"] == pytest.approx(0.92)
    assert s["mean_waypoint_error_m"] == pytest.approx(0.10)
    assert s["success"] is True

    j_path, c_path = log.export(tmp_path)
    exported = json.loads(j_path.read_text(encoding="utf-8"))
    assert exported["summary"]["replan_count"] == 1
    assert any(e["type"] == "state" for e in exported["events"])
    assert any(e["type"] == "command" for e in exported["events"])
    with c_path.open("r", encoding="utf-8") as f:
        assert len(list(csv.DictReader(f))) == 1
    report = log.format_report()
    assert "ВАРІАНТ 18" in report
    assert "12. Успішність місії" in report
