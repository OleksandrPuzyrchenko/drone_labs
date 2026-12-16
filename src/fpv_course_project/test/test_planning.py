"""Unit tests for GridMap, 8-connected Dijkstra (Algorithm D), planner registry, and PathSmoother."""

import math
import pytest

from fpv_course_project.geometry import GridCell, Point2D
from fpv_course_project.grid_map import GridMap
from fpv_course_project.path_smoother import PathSmoother
from fpv_course_project.planner import (
    BasePlanner,
    DijkstraPlanner,
    PlanResult,
    create_planner,
    register_planner,
)


def test_world_to_grid_equations_5_and_6_and_inflation():
    data = [0] * (21 * 21)
    data[10 * 21 + 10] = 100
    raw = GridMap(21, 21, resolution=0.1, origin_x=-1.0, origin_y=-1.0, data=data)

    cell = raw.world_to_grid(Point2D(-0.55, -0.25))
    assert cell == GridCell(row=7, col=4)

    inflated = raw.inflate(safety_margin_m=0.5)
    assert inflated.is_occupied(GridCell(10, 15))
    assert not inflated.is_occupied(GridCell(10, 16))
    assert not inflated.is_occupied(GridCell(14, 14))
    assert inflated.is_occupied(GridCell(13, 13))


def test_dijkstra_optimal_diagonal_and_no_corner_cutting():
    open_grid = GridMap(20, 20, resolution=0.1, origin_x=0.0, origin_y=0.0, data=[0] * 400)
    planner = DijkstraPlanner()
    res = planner.plan(open_grid, Point2D(0.15, 0.15), Point2D(1.15, 1.15))
    assert res.success
    assert res.diagonal_steps == 10
    assert res.orthogonal_steps == 0
    assert res.raw_length_m == pytest.approx(math.hypot(1.0, 1.0), rel=1e-3)

    barrier = [0] * 49
    for k in range(7):
        barrier[k * 7 + (6 - k)] = 100
    blocked_grid = GridMap(7, 7, resolution=0.1, origin_x=0.0, origin_y=0.0, data=barrier)
    assert not planner.plan(blocked_grid, Point2D(0.15, 0.15), Point2D(0.55, 0.55)).success


def test_planner_registry_extensibility_nfr8():
    assert isinstance(create_planner("dijkstra"), DijkstraPlanner)

    class DummyPlanner(BasePlanner):
        @property
        def name(self) -> str:
            return "dummy"

        def plan(self, grid: GridMap, start: Point2D, goal: Point2D) -> PlanResult:
            return PlanResult(success=True, algorithm="dummy", world_path=[start, goal], smoothed_path=[start, goal])

    register_planner("dummy", DummyPlanner)
    p = create_planner("dummy")
    assert p.name == "dummy"

    with pytest.raises(ValueError):
        create_planner("nonexistent_planner")


def test_full_r04_route_through_labyrinth(labyrinth_factory):
    r04_points = [
        Point2D(0.0, 0.0),
        Point2D(-5.8, -0.8),
        Point2D(-8.2, -0.2),
        Point2D(-7.0, 0.8),
        Point2D(-5.2, 0.1),
        Point2D(-4.0, -0.8),
    ]
    planner = DijkstraPlanner()
    smoother = PathSmoother("until_converged")

    for with_static in (False, True):
        inflated = labyrinth_factory(include_static_obstacle=with_static).inflate(0.50)
        for i in range(len(r04_points) - 1):
            plan = planner.plan(inflated, r04_points[i], r04_points[i + 1])
            assert plan.success, f"Failed leg {i} (static={with_static}): {plan.reason}"
            smoother.apply(plan, inflated)
            assert inflated.find_blocked_segment(plan.smoothed_path) is None


def test_path_smoothing_three_modes_variant18(labyrinth_factory):
    inflated = labyrinth_factory(include_static_obstacle=True).inflate(0.50)
    start, goal = Point2D(0.0, 0.0), Point2D(-5.8, -0.8)
    planner = DijkstraPlanner()

    p_none = PathSmoother("none").apply(planner.plan(inflated, start, goal), inflated)
    p_one = PathSmoother("one_iteration").apply(planner.plan(inflated, start, goal), inflated)
    p_conv = PathSmoother("until_converged").apply(planner.plan(inflated, start, goal), inflated)

    assert p_none.smoothing_iterations == 0
    assert p_one.smoothing_iterations == 1
    assert p_conv.smoothing_iterations >= 1
    assert len(p_none.smoothed_path) > len(p_one.smoothed_path) >= len(p_conv.smoothed_path)
    assert p_conv.smoothed_length_m <= p_one.smoothed_length_m + 1e-6 <= p_none.smoothed_length_m + 1e-6
    assert p_conv.turn_count <= p_none.turn_count

    for p in (p_none, p_one, p_conv):
        assert p.smoothed_path[0] == start and p.smoothed_path[-1] == goal
        assert inflated.find_blocked_segment(p.smoothed_path) is None

    with pytest.raises(ValueError):
        PathSmoother("bad_mode")


def test_dijkstra_escapes_inflation_halo_without_blocked_start():
    data = [0] * (30 * 30)
    for r in range(30):
        data[r * 30 + 2] = 100
    inflated = GridMap(30, 30, resolution=0.1, origin_x=0.0, origin_y=0.0, data=data).inflate(0.50)

    halo_start = Point2D(0.65, 1.50)
    goal = Point2D(2.00, 1.50)
    assert inflated.is_occupied(inflated.world_to_grid(halo_start))
    assert not inflated.is_raw_occupied(inflated.world_to_grid(halo_start))

    plan = DijkstraPlanner().plan(inflated, halo_start, goal)
    assert plan.success
    assert inflated.is_traversable(inflated.world_to_grid(plan.world_path[0]))
    PathSmoother("until_converged").apply(plan, inflated)
    assert inflated.find_blocked_segment(plan.smoothed_path) is None
