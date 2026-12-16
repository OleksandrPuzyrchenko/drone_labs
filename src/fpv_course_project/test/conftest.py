"""Shared pytest fixtures for fpv_course_project unit tests (NFR-10)."""

import pytest

from fpv_course_project.geometry import Point2D
from fpv_course_project.grid_map import GridMap


@pytest.fixture
def labyrinth_factory():
    """Return a builder creating a representative labyrinth GridMap for planning/obstacle tests."""

    def _build(include_static_obstacle: bool = False) -> GridMap:
        grid = GridMap(
            width=180,
            height=120,
            resolution=0.10,
            origin_x=-13.0,
            origin_y=-6.0,
            data=[0] * (180 * 120),
        )
        walls = [
            (Point2D(-11.5, 0.0), 0.25, 10.25),
            (Point2D(2.5, 0.0), 0.25, 10.25),
            (Point2D(-4.5, 5.0), 14.25, 0.25),
            (Point2D(-4.5, -5.0), 14.25, 0.25),
            (Point2D(-2.2, 0.0), 0.25, 3.6),
            (Point2D(-6.8, -2.8), 4.0, 0.25),
            (Point2D(-6.8, 2.8), 4.0, 0.25),
            (Point2D(-7.0, -1.65), 0.25, 2.3),
            (Point2D(-9.6, 0.0), 0.25, 3.0),
            (Point2D(0.2, 3.75), 0.25, 2.5),
        ]
        if include_static_obstacle:
            walls.append((Point2D(-1.1, -1.5), 0.6, 0.6))
        for center, sx, sy in walls:
            grid = grid.with_box_obstacle(center, sx, sy)
        return grid

    return _build
