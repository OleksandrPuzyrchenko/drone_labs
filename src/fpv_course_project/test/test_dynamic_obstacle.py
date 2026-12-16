"""Unit tests for automatic random dynamic obstacle placement (DynamicObstacleSelector)."""

from fpv_course_project.dynamic_obstacle_spawner import (
    DynamicObstacleSelector,
    GazeboObstacleSpawner,
    SpawnedObstacle,
)
from fpv_course_project.geometry import Point2D
from fpv_course_project.grid_map import GridMap
from fpv_course_project.path_smoother import PathSmoother
from fpv_course_project.planner import DijkstraPlanner


def test_selector_places_random_valid_obstacle_on_labyrinth_path(labyrinth_factory):
    raw_map = labyrinth_factory(include_static_obstacle=True)
    inflated = raw_map.inflate(0.50)
    planner = DijkstraPlanner()
    smoother = PathSmoother("until_converged")

    all_waypoints = [
        Point2D(-5.8, -0.8),
        Point2D(-8.2, -0.2),
        Point2D(-7.0, 0.8),
        Point2D(-5.2, 0.1),
        Point2D(-4.0, -0.8),
    ]
    drone_pos = Point2D(-2.2, -2.5)
    goal = all_waypoints[0]

    plan = smoother.apply(planner.plan(inflated, drone_pos, goal), inflated)
    assert plan.success

    chosen_points = set()
    for seed in (1, 7, 42):
        selector = DynamicObstacleSelector(
            size_x=0.50,
            size_y=0.50,
            min_drone_distance_m=1.4,
            max_drone_distance_m=3.8,
            min_waypoint_distance_m=0.90,
            wall_clearance_m=0.35,
            seed=seed,
        )
        obs = selector.select_spawn_point(
            raw_map=raw_map,
            remaining_path=plan.smoothed_path,
            drone_pos=drone_pos,
            current_goal=goal,
            all_waypoints=all_waypoints,
            planner=planner,
            safety_margin_m=0.50,
        )
        assert obs is not None
        assert obs.center.distance_to(drone_pos) >= 1.4 - 1e-6
        assert all(obs.center.distance_to(wp) >= 0.90 - 1e-6 for wp in all_waypoints)
        assert raw_map.is_box_clear_of_raw_obstacles(
            obs.center, obs.size_x, obs.size_y, clearance_m=0.35, require_known_free=True
        )
        sim_inflated = raw_map.with_box_obstacle(obs.center, obs.size_x, obs.size_y).inflate(0.50)
        assert sim_inflated.find_blocked_segment(plan.smoothed_path) is not None
        assert planner.plan(sim_inflated, drone_pos, goal).success
        chosen_points.add((round(obs.center.x, 2), round(obs.center.y, 2)))

    assert len(chosen_points) >= 2


def test_selector_refuses_to_block_narrow_only_corridor():
    grid = GridMap(60, 20, resolution=0.1, origin_x=0.0, origin_y=0.0, data=[0] * 1200)
    grid = grid.with_box_obstacle(Point2D(3.0, 0.15), 6.0, 0.3)
    grid = grid.with_box_obstacle(Point2D(3.0, 1.85), 6.0, 0.3)

    selector = DynamicObstacleSelector(size_x=0.50, size_y=0.50, wall_clearance_m=0.25, seed=1)
    obs = selector.select_spawn_point(
        raw_map=grid,
        remaining_path=[Point2D(0.5, 1.0), Point2D(5.5, 1.0)],
        drone_pos=Point2D(0.5, 1.0),
        current_goal=Point2D(5.5, 1.0),
        all_waypoints=[Point2D(5.5, 1.0)],
        planner=DijkstraPlanner(),
        safety_margin_m=0.50,
    )
    assert obs is None


def test_selector_skips_unexplored_unknown_cells():
    grid = GridMap(60, 40, resolution=0.1, origin_x=0.0, origin_y=0.0, data=[-1] * 2400)
    selector = DynamicObstacleSelector(size_x=0.50, size_y=0.50, seed=1)
    obs = selector.select_spawn_point(
        raw_map=grid,
        remaining_path=[Point2D(0.5, 2.0), Point2D(5.5, 2.0)],
        drone_pos=Point2D(0.5, 2.0),
        current_goal=Point2D(5.5, 2.0),
        all_waypoints=[Point2D(5.5, 2.0)],
        planner=DijkstraPlanner(),
        safety_margin_m=0.50,
    )
    assert obs is None


def test_gazebo_spawner_builds_valid_sdf():
    obs = SpawnedObstacle("dyn_test", Point2D(-3.0, -2.0), 0.5, 0.5, 2.3)
    sdf = GazeboObstacleSpawner.build_sdf(obs)
    assert "model name='dyn_test'" in sdf
    assert "-3.000 -2.000 1.150" in sdf
    assert "0.50 0.50 2.30" in sdf


def test_gazebo_spawner_checks_boolean_reply_and_timeout(monkeypatch):
    from subprocess import CompletedProcess

    obs = SpawnedObstacle("dyn_test", Point2D(2.85, -0.10), 0.5, 0.5, 2.3)
    spawner = GazeboObstacleSpawner(world_name="course_project_world")

    monkeypatch.setattr(
        "fpv_course_project.dynamic_obstacle_spawner.subprocess.run",
        lambda *a, **kw: CompletedProcess(a[0], 0, stdout="data: true\n", stderr=""),
    )
    assert spawner.spawn(obs) is True
    assert spawner.last_error == ""

    monkeypatch.setattr(
        "fpv_course_project.dynamic_obstacle_spawner.subprocess.run",
        lambda *a, **kw: CompletedProcess(a[0], 0, stdout="Service call timed out\n", stderr=""),
    )
    assert spawner.spawn(obs) is False
    assert "timed out" in spawner.last_error.lower()

    monkeypatch.setattr(
        "fpv_course_project.dynamic_obstacle_spawner.subprocess.run",
        lambda *a, **kw: CompletedProcess(a[0], 0, stdout="data: false\n", stderr=""),
    )
    assert spawner.spawn(obs) is False
