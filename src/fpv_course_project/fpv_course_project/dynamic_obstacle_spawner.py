"""Automatic random dynamic obstacle selection and Ignition Gazebo spawning.

Guarantees all rules from Section 9 and instructor clarifications:
1. Placed directly ON the drone's active remaining planned path (so the UAV must detour).
2. Placed randomly among valid path positions.
3. Never placed on the UAV itself (distance >= min_drone_distance_m).
4. Never placed on any target waypoint (distance >= min_waypoint_distance_m).
5. Never overlaps existing labyrinth walls or static obstacles (wall_clearance_m).
6. Never seals off all passages — verified by simulating the obstacle on the grid and
   confirming the planner still finds a collision-free bypass route!
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
import subprocess
from typing import List, Optional, Sequence

from .geometry import Point2D
from .grid_map import GridMap
from .planner import BasePlanner


@dataclass(frozen=True)
class SpawnedObstacle:
    """Descriptor of a dynamically placed box obstacle."""

    name: str
    center: Point2D
    size_x: float
    size_y: float
    size_z: float


class DynamicObstacleSelector:
    """Pure-Python selector choosing a random, guaranteed-valid dynamic obstacle pose on a path."""

    def __init__(
        self,
        size_x: float = 0.50,
        size_y: float = 0.50,
        size_z: float = 2.3,
        min_drone_distance_m: float = 1.2,
        max_drone_distance_m: float = 3.8,
        min_waypoint_distance_m: float = 0.85,
        wall_clearance_m: float = 0.30,
        sample_step_m: float = 0.15,
        seed: Optional[int] = None,
    ) -> None:
        self.size_x = float(size_x)
        self.size_y = float(size_y)
        self.size_z = float(size_z)
        self.min_drone_distance_m = float(min_drone_distance_m)
        self.max_drone_distance_m = float(max_drone_distance_m)
        self.min_waypoint_distance_m = float(min_waypoint_distance_m)
        self.wall_clearance_m = float(wall_clearance_m)
        self.sample_step_m = float(sample_step_m)
        self._rng = random.Random(seed)

    def _sample_path_candidates(self, path: Sequence[Point2D]) -> List[Point2D]:
        """Sample candidate points uniformly along the drone's active remaining polyline."""
        if len(path) < 2:
            return []
        candidates: List[Point2D] = []
        traveled = 0.0
        for i in range(len(path) - 1):
            p0, p1 = path[i], path[i + 1]
            seg_len = p0.distance_to(p1)
            if seg_len < 1e-6:
                continue
            steps = max(1, int(math.ceil(seg_len / self.sample_step_m)))
            for s in range(1, steps + 1):
                frac = s / steps
                dist_along = traveled + frac * seg_len
                if self.min_drone_distance_m <= dist_along <= self.max_drone_distance_m:
                    candidates.append(
                        Point2D(
                            x=p0.x + frac * (p1.x - p0.x),
                            y=p0.y + frac * (p1.y - p0.y),
                        )
                    )
            traveled += seg_len
        return candidates

    def select_spawn_point(
        self,
        raw_map: GridMap,
        remaining_path: Sequence[Point2D],
        drone_pos: Point2D,
        current_goal: Point2D,
        all_waypoints: Sequence[Point2D],
        planner: BasePlanner,
        safety_margin_m: float,
        obstacle_name: str = "dynamic_obstacle_auto",
    ) -> Optional[SpawnedObstacle]:
        """Select a random point ON remaining_path satisfying all safety and passability rules."""
        candidates = self._sample_path_candidates(remaining_path)
        if not candidates:
            return None

        self._rng.shuffle(candidates)

        for pt in candidates:
            if pt.distance_to(drone_pos) < self.min_drone_distance_m:
                continue

            if any(pt.distance_to(wp) < self.min_waypoint_distance_m for wp in all_waypoints):
                continue

            if not raw_map.is_box_clear_of_raw_obstacles(
                pt,
                self.size_x,
                self.size_y,
                clearance_m=self.wall_clearance_m,
                require_known_free=True,
            ):
                continue

            sim_raw = raw_map.with_box_obstacle(pt, self.size_x, self.size_y)
            sim_inflated = sim_raw.inflate(safety_margin_m)
            detour_plan = planner.plan(sim_inflated, drone_pos, current_goal)
            if not detour_plan.success:
                continue

            return SpawnedObstacle(
                name=obstacle_name,
                center=pt,
                size_x=self.size_x,
                size_y=self.size_y,
                size_z=self.size_z,
            )

        return None


class GazeboObstacleSpawner:
    """Spawns a SpawnedObstacle into a running Ignition Gazebo world via `ign service`."""

    def __init__(self, world_name: str = "course_project_world") -> None:
        self.world_name = world_name
        self.last_error: str = ""

    @staticmethod
    def build_sdf(obstacle: SpawnedObstacle) -> str:
        z_center = obstacle.size_z / 2.0
        return (
            f"<sdf version='1.7'>"
            f"<model name='{obstacle.name}'>"
            f"<static>true</static>"
            f"<pose>{obstacle.center.x:.3f} {obstacle.center.y:.3f} {z_center:.3f} 0 0 0</pose>"
            f"<link name='link'>"
            f"<collision name='col'><geometry><box>"
            f"<size>{obstacle.size_x:.2f} {obstacle.size_y:.2f} {obstacle.size_z:.2f}</size>"
            f"</box></geometry></collision>"
            f"<visual name='vis'><geometry><box>"
            f"<size>{obstacle.size_x:.2f} {obstacle.size_y:.2f} {obstacle.size_z:.2f}</size>"
            f"</box></geometry>"
            f"<material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material>"
            f"</visual>"
            f"</link></model></sdf>"
        )

    def spawn(self, obstacle: SpawnedObstacle, timeout_s: float = 4.0) -> bool:
        """Send EntityFactory creation request to Ignition Gazebo and verify Boolean=true reply."""
        self.last_error = ""
        sdf = self.build_sdf(obstacle)
        cmd = [
            "ign", "service",
            "-s", f"/world/{self.world_name}/create",
            "--reqtype", "ignition.msgs.EntityFactory",
            "--reptype", "ignition.msgs.Boolean",
            "--timeout", str(int(timeout_s * 1000)),
            "--req", f'sdf: "{sdf}"',
        ]
        try:
            proc = subprocess.run(
                cmd, capture_output=True, text=True, timeout=timeout_s + 2.0, check=False
            )
            stdout = (proc.stdout or "").strip()
            stderr = (proc.stderr or "").strip()
            combined = f"{stdout} {stderr}".lower()
            if proc.returncode != 0 or "timed out" in combined or "data: false" in combined:
                self.last_error = f"rc={proc.returncode} stdout='{stdout}' stderr='{stderr}'"
                return False
            if "data: true" not in stdout.lower():
                self.last_error = f"unexpected reply: stdout='{stdout}' stderr='{stderr}'"
                return False
            return True
        except Exception as err:
            self.last_error = str(err)
            return False
