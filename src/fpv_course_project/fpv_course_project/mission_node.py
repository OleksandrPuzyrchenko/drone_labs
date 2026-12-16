"""Main ROS 2 node coordinating FSM flight control, Dijkstra planning, obstacle reactions, and logging."""

from __future__ import annotations

from functools import partial
import os
from pathlib import Path
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import yaml

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

from .dynamic_obstacle_spawner import DynamicObstacleSelector, GazeboObstacleSpawner, SpawnedObstacle
from .flight_state import FlightState
from .geometry import Point2D, Pose3D, VelocityCommand, normalize_angle, quaternion_to_yaw
from .grid_map import GridMap
from .mission_logger import MissionLogger
from .mission_manager import MissionManager
from .obstacle_monitor import (
    BaseObstacleReaction,
    ObstacleMonitor,
    create_obstacle_reaction,
)
from .path_follower import PathFollower
from .path_smoother import PathSmoother
from .planner import BasePlanner, create_planner
from .safety_monitor import SafetyMonitor

DEFAULT_R04: List[Tuple[str, float, float]] = [
    ("P1", 5.8, 0.8),
    ("P2", 8.2, 0.2),
    ("P3", 7.0, -0.8),
    ("P4", 5.2, -0.1),
    ("P5", 4.0, 0.8),
]


def load_yaml_config(path: str) -> Dict[str, Any]:
    if not path:
        return {}
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"Config file not found: {p}")
    return yaml.safe_load(p.read_text(encoding="utf-8")) or {}


class MissionNode(Node):
    """Coordinates autonomous labyrinth navigation, obstacle reaction strategies, and telemetry."""

    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(
        self,
        planner: Optional[BasePlanner] = None,
        reaction: Optional[BaseObstacleReaction] = None,
    ) -> None:
        super().__init__("mission_node")

        self.declare_parameter("config_file", "")
        self.declare_parameter("scenario_name", "")
        self.declare_parameter("algorithm", "")
        self.declare_parameter("smoothing_mode", "")
        self.declare_parameter("obstacle_reaction", "")
        self.declare_parameter("safety_margin_m", -1.0)
        self.declare_parameter("max_speed_mps", -1.0)
        self.declare_parameter("auto_spawn_dynamic_obstacle", False)
        self.declare_parameter("results_dir", "results")

        cfg = load_yaml_config(str(self.get_parameter("config_file").value).strip())

        self.scenario_name = (
            str(self.get_parameter("scenario_name").value).strip()
            or str(cfg.get("scenario_name", "Flight1_maze_only"))
        )
        self.algorithm_name = (
            str(self.get_parameter("algorithm").value).strip()
            or str(cfg.get("algorithm", "dijkstra"))
        )
        self.smoothing_mode = (
            str(self.get_parameter("smoothing_mode").value).strip()
            or str(cfg.get("smoothing_mode", "until_converged"))
        )
        self.reaction_name = (
            str(self.get_parameter("obstacle_reaction").value).strip()
            or str(cfg.get("obstacle_reaction", "stop_and_replan"))
        )
        margin_override = float(self.get_parameter("safety_margin_m").value)
        self.safety_margin_m = (
            margin_override if margin_override > 0.0 else float(cfg.get("safety_margin_m", 0.50))
        )
        hysteresis_m = max(0.0, float(cfg.get("monitor_margin_hysteresis_m", 0.10)))
        self.monitor_margin_m = max(0.30, self.safety_margin_m - hysteresis_m)
        speed_override = float(self.get_parameter("max_speed_mps").value)
        self.max_speed_mps = (
            speed_override if speed_override > 0.0 else float(cfg.get("max_speed_mps", 0.70))
        )
        self.auto_spawn_enabled = bool(
            self.get_parameter("auto_spawn_dynamic_obstacle").value
            or cfg.get("auto_spawn_dynamic_obstacle", False)
        )
        self.auto_spawn_delay_s = float(cfg.get("auto_spawn_delay_s", 6.0))
        self.allow_unknown_cells = bool(cfg.get("allow_unknown_cells", True))
        self.unknown_cell_cost = float(cfg.get("unknown_cell_cost", 2.5))
        self.occupied_threshold = int(cfg.get("occupied_threshold", 50))
        self.waypoint_tolerance_m = float(cfg.get("waypoint_tolerance_m", 0.20))
        self.takeoff_altitude_m = float(cfg.get("takeoff_altitude_m", 1.1))
        self.hover_duration_s = float(cfg.get("hover_duration_s", 4.0))
        self.obstacle_settle_s = float(cfg.get("obstacle_settle_s", 0.6))
        self.replan_retry_interval_s = float(cfg.get("replan_retry_interval_s", 0.6))
        self.replan_cooldown_s = float(cfg.get("replan_cooldown_s", 1.2))
        self.service_timeout_s = float(cfg.get("service_timeout_s", 12.0))
        self.results_dir = str(self.get_parameter("results_dir").value).strip() or "results"

        if self.safety_margin_m < 0.3:
            raise ValueError("safety_margin_m must be >= 0.3 m (Section 9)")

        raw_wps = cfg.get("waypoints")
        waypoints = (
            [(str(w["name"]), float(w["dx"]), float(w["dy"])) for w in raw_wps]
            if raw_wps
            else list(DEFAULT_R04)
        )

        self.mission = MissionManager(waypoints, tolerance_m=self.waypoint_tolerance_m)
        self.planner: BasePlanner = planner if planner is not None else create_planner(self.algorithm_name)
        self.reaction: BaseObstacleReaction = (
            reaction if reaction is not None else create_obstacle_reaction(self.reaction_name)
        )
        self.smoother = PathSmoother(
            mode=self.smoothing_mode,
            turn_angle_deg=float(cfg.get("turn_angle_deg", 5.0)),
        )
        self.follower = PathFollower(
            max_speed_mps=self.max_speed_mps,
            min_speed_mps=float(cfg.get("min_speed_mps", 0.12)),
            kp_xy=float(cfg.get("kp_xy", 0.75)),
            kp_z=float(cfg.get("kp_z", 0.60)),
            max_climb_mps=float(cfg.get("max_climb_mps", 0.35)),
            waypoint_tolerance_m=self.waypoint_tolerance_m,
            intermediate_tolerance_m=float(cfg.get("intermediate_tolerance_m", 0.20)),
            invert_cmd_vel_y=bool(cfg.get("invert_cmd_vel_y", True)),
        )
        self.obstacles = ObstacleMonitor(
            stop_distance_m=float(cfg.get("obstacle_stop_distance_m", 0.65)),
            critical_distance_m=float(cfg.get("critical_obstacle_distance_m", 0.35)),
            sector_half_angle_deg=float(cfg.get("lidar_sector_half_angle_deg", 30.0)),
        )
        self.safety = SafetyMonitor(
            odom_timeout_s=float(cfg.get("odom_timeout_s", 3.0)),
            map_timeout_s=float(cfg.get("map_timeout_s", 5.0)),
            lidar_timeout_s=float(cfg.get("lidar_timeout_s", 3.0)),
            takeoff_timeout_s=float(cfg.get("takeoff_timeout_s", 30.0)),
            waypoint_timeout_s=float(cfg.get("waypoint_timeout_s", 160.0)),
            replan_timeout_s=float(cfg.get("replan_timeout_s", 15.0)),
            mission_timeout_s=float(cfg.get("mission_timeout_s", 420.0)),
            critical_distance_m=float(cfg.get("critical_obstacle_distance_m", 0.35)),
        )
        self.obstacle_selector = DynamicObstacleSelector(
            size_x=float(cfg.get("dynamic_obstacle_size_m", 0.50)),
            size_y=float(cfg.get("dynamic_obstacle_size_m", 0.50)),
            min_drone_distance_m=float(cfg.get("dynamic_min_drone_dist_m", 1.2)),
            max_drone_distance_m=float(cfg.get("dynamic_max_drone_dist_m", 3.8)),
            min_waypoint_distance_m=float(cfg.get("dynamic_min_waypoint_dist_m", 0.85)),
            wall_clearance_m=float(cfg.get("dynamic_wall_clearance_m", 0.30)),
        )
        self.gazebo_spawner = GazeboObstacleSpawner(
            world_name=str(cfg.get("gazebo_world_name", "course_project_world"))
        )
        self.logger = MissionLogger(
            scenario_name=self.scenario_name,
            smoothing_mode=self.smoothing_mode,
            safety_margin_m=self.safety_margin_m,
            max_speed_mps=self.max_speed_mps,
            waypoint_tolerance_m=self.waypoint_tolerance_m,
            waypoints_total=len(waypoints),
            algorithm=self.planner.name,
        )

        self.state = FlightState.WAITING_FOR_SYSTEM
        self.busy = False
        self.service_started_s: Optional[float] = None
        self.status: Optional[Status] = None
        self.pose: Optional[Pose3D] = None
        self.scan: Optional[LaserScan] = None
        self.raw_map: Optional[GridMap] = None
        self.inflated_map: Optional[GridMap] = None
        self.monitor_map: Optional[GridMap] = None

        self.last_odom_s: Optional[float] = None
        self.last_scan_s: Optional[float] = None
        self.last_map_s: Optional[float] = None
        self.takeoff_s: Optional[float] = None
        self.hover_s: Optional[float] = None
        self.mission_s: Optional[float] = None
        self.nav_started_s: Optional[float] = None
        self.waypoint_s: Optional[float] = None
        self.stop_s: Optional[float] = None
        self.replan_s: Optional[float] = None
        self.last_replan_try_s = 0.0
        self.last_replan_done_s = -1e9
        self.last_log_s = 0.0
        self.last_cmd_log_s = 0.0
        self.prearm_tries = 0
        self.arm_tries = 0
        self.last_arm_s = 0.0
        self.emergency_reason = ""
        self._saved = False
        self._actual_poses: List[PoseStamped] = []

        self.dynamic_spawn_done = False
        self.dynamic_spawn_in_progress = False
        self.last_spawn_check_s = 0.0
        self.spawned_obstacle: Optional[SpawnedObstacle] = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Status, "/ap/v1/status", self._status_cb, 10)
        self.create_subscription(Odometry, "/odometry", self._odom_cb, 10)
        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        self.create_subscription(LaserScan, "/scan", self._scan_cb, scan_qos)
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, map_qos)

        self.cmd_pub = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self.raw_path_pub = self.create_publisher(RosPath, "/planned_path", 10)
        self.smooth_path_pub = self.create_publisher(RosPath, "/smoothed_path", 10)
        self.actual_path_pub = self.create_publisher(RosPath, "/actual_path", 10)
        self.markers_pub = self.create_publisher(MarkerArray, "/mission_markers", 10)

        self.prearm_cli = self.create_client(Trigger, "/ap/v1/prearm_check")
        self.mode_cli = self.create_client(ModeSwitch, "/ap/v1/mode_switch")
        self.arm_cli = self.create_client(ArmMotors, "/ap/v1/arm_motors")
        self.takeoff_cli = self.create_client(Takeoff, "/ap/v1/experimental/takeoff")

        loop_hz = max(2.0, float(cfg.get("control_loop_hz", 10.0)))
        self.control_timer = self.create_timer(1.0 / loop_hz, self._loop)
        self.get_logger().info(
            f"MissionNode ready | Variant 18 (R04) | planner={self.planner.name} | "
            f"smoothing={self.smoothing_mode} | reaction={self.reaction.name} | "
            f"margin={self.safety_margin_m}m | vmax={self.max_speed_mps}m/s | "
            f"auto_dynamic_obstacle={self.auto_spawn_enabled}"
        )

    def _set_state(self, new_state: FlightState, reason: str = "") -> None:
        if new_state == self.state:
            return
        old_name = self.state.name
        self.state = new_state
        now = time.monotonic()
        self.logger.log_state_transition(now, old_name, new_state.name, reason)
        suffix = f" ({reason})" if reason else ""
        self.get_logger().info(f"STATE: {old_name} -> {new_state.name}{suffix}")

    def _begin_service_call(self, cmd_name: str, details: str = "") -> None:
        now = time.monotonic()
        self.busy = True
        self.service_started_s = now
        self.logger.log_command(now, cmd_name, details)

    def _end_service_call(self) -> None:
        self.busy = False
        self.service_started_s = None

    def _status_cb(self, msg: Status) -> None:
        self.status = msg

    def _odom_cb(self, msg: Odometry) -> None:
        now = time.monotonic()
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = Pose3D(p.x, p.y, p.z, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        self.last_odom_s = now
        navigating = self.state in {
            FlightState.PLANNING,
            FlightState.FOLLOWING_PATH,
            FlightState.OBSTACLE_STOP,
            FlightState.REPLANNING,
        }
        if self.mission_s is not None:
            self.logger.record_pose(self.pose, now, track_distance=navigating)
            if navigating:
                self._push_actual_path(self.pose)

    def _scan_cb(self, msg: LaserScan) -> None:
        self.scan = msg
        self.last_scan_s = time.monotonic()

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.last_map_s = time.monotonic()
        self.raw_map = GridMap.from_ros_msg(
            msg,
            occupied_threshold=self.occupied_threshold,
            allow_unknown=self.allow_unknown_cells,
            unknown_cost=self.unknown_cell_cost,
        )
        self.inflated_map = self.raw_map.inflate(self.safety_margin_m)
        self.monitor_map = self.raw_map.inflate(self.monitor_margin_m)

    def _tf_ok(self) -> bool:
        try:
            return self.tf_buffer.can_transform(
                "map", "base_link", rclpy.time.Time(), Duration(seconds=0.05)
            )
        except Exception:
            return False

    def _services_ready(self) -> bool:
        return (
            self.prearm_cli.service_is_ready()
            and self.mode_cli.service_is_ready()
            and self.arm_cli.service_is_ready()
            and self.takeoff_cli.service_is_ready()
        )

    def send_vel(self, cmd: VelocityCommand) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(cmd.vx)
        msg.twist.linear.y = float(cmd.vy)
        msg.twist.linear.z = float(cmd.vz)
        self.cmd_pub.publish(msg)

    def send_zero(self) -> None:
        self.send_vel(VelocityCommand.zero())

    def _publish_path(self, pub, points: List[Point2D]) -> None:
        msg = RosPath()
        now = self.get_clock().now().to_msg()
        msg.header.stamp, msg.header.frame_id = now, "map"
        for pt in points:
            ps = PoseStamped()
            ps.header.stamp, ps.header.frame_id = now, "map"
            ps.pose.position.x = pt.x
            ps.pose.position.y = pt.y
            ps.pose.position.z = self.takeoff_altitude_m
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        pub.publish(msg)

    def _push_actual_path(self, pose: Pose3D) -> None:
        now = self.get_clock().now().to_msg()
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = now, "map"
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pose.x, pose.y, pose.z
        ps.pose.orientation.w = 1.0
        self._actual_poses.append(ps)
        if len(self._actual_poses) % 3 == 0:
            msg = RosPath()
            msg.header.stamp, msg.header.frame_id = now, "map"
            msg.poses = self._actual_poses
            self.actual_path_pub.publish(msg)

    def _publish_markers(self) -> None:
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        for wp in self.mission.waypoints:
            m = Marker()
            m.header.stamp, m.header.frame_id = now, "map"
            m.ns, m.id, m.type, m.action = "waypoints", wp.index, Marker.SPHERE, Marker.ADD
            m.pose.position.x = wp.target.x
            m.pose.position.y = wp.target.y
            m.pose.position.z = self.takeoff_altitude_m
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.35
            m.color.a = 0.9
            if wp.index < self.mission.current_index:
                m.color.r, m.color.g, m.color.b = 0.1, 0.85, 0.2
            elif wp.index == self.mission.current_index:
                m.color.r, m.color.g, m.color.b = 1.0, 0.8, 0.0
            else:
                m.color.r, m.color.g, m.color.b = 0.2, 0.5, 1.0
            arr.markers.append(m)
        self.markers_pub.publish(arr)

    def _try_auto_spawn_dynamic_obstacle(self, now: float) -> None:
        """Automatically select & spawn a random dynamic obstacle ON the active path."""
        if (
            not self.auto_spawn_enabled
            or self.dynamic_spawn_done
            or self.dynamic_spawn_in_progress
            or self.nav_started_s is None
            or (now - self.nav_started_s) < self.auto_spawn_delay_s
            or (now - self.last_spawn_check_s) < 0.5
            or self.pose is None
            or self.raw_map is None
        ):
            return

        self.last_spawn_check_s = now
        wp = self.mission.current()
        if wp is None:
            return

        remaining = self.follower.remaining_path(self.pose.xy())
        all_targets = [w.target for w in self.mission.waypoints]
        candidate = self.obstacle_selector.select_spawn_point(
            raw_map=self.raw_map,
            remaining_path=remaining,
            drone_pos=self.pose.xy(),
            current_goal=wp.target,
            all_waypoints=all_targets,
            planner=self.planner,
            safety_margin_m=self.safety_margin_m,
            obstacle_name="dynamic_obstacle_auto",
        )
        if candidate is None:
            return

        self.dynamic_spawn_in_progress = True
        self.spawned_obstacle = candidate
        self.get_logger().warn(
            f"AUTO-SPAWNING RANDOM DYNAMIC OBSTACLE '{candidate.name}' on path toward {wp.name} "
            f"at ({candidate.center.x:.2f}, {candidate.center.y:.2f})..."
        )

        def _worker() -> None:
            ok = self.gazebo_spawner.spawn(candidate)
            self.dynamic_spawn_in_progress = False
            if ok:
                self.dynamic_spawn_done = True
                self.logger.log_event(
                    time.monotonic(),
                    "dynamic_obstacle_spawn",
                    f"Auto-spawned {candidate.name} at ({candidate.center.x:.2f}, {candidate.center.y:.2f})",
                )
                self.get_logger().warn(
                    f"Dynamic obstacle '{candidate.name}' spawned in Gazebo at "
                    f"({candidate.center.x:.2f}, {candidate.center.y:.2f})"
                )
            else:
                self.get_logger().error(
                    f"Failed to spawn dynamic obstacle via ign service: {self.gazebo_spawner.last_error}"
                )

        threading.Thread(target=_worker, daemon=True).start()

    def _emergency_land(self, reason: str) -> None:
        if self.state in {
            FlightState.EMERGENCY_LANDING,
            FlightState.WAITING_FOR_LANDING,
            FlightState.FINISHED,
            FlightState.ERROR,
        }:
            return
        self.get_logger().error(f"EMERGENCY LANDING: {reason}")
        self.emergency_reason = reason
        self.logger.log_event(time.monotonic(), "error", f"EMERGENCY_LANDING: {reason}")
        self.follower.clear_path()
        self.send_zero()
        self._end_service_call()
        self._set_state(FlightState.EMERGENCY_LANDING, reason)

    def _fail(self, reason: str) -> None:
        self.get_logger().error(f"MISSION ERROR: {reason}")
        self.logger.log_event(time.monotonic(), "error", reason)
        self.follower.clear_path()
        self.send_zero()
        self.control_timer.cancel()
        self._set_state(FlightState.ERROR, reason)
        self._save_report(False, reason)

    def _save_report(self, success: bool, reason: str) -> None:
        if self._saved:
            return
        self._saved = True
        self.logger.finish(success, reason, time.monotonic())
        self.get_logger().info("\n" + self.logger.format_report())
        out_dir = Path(self.results_dir)
        if not out_dir.is_absolute():
            out_dir = Path(os.getcwd()) / out_dir
        try:
            j, c = self.logger.export(out_dir)
            self.get_logger().info(f"Saved: {j} & {c}")
        except Exception as err:
            self.get_logger().error(f"Failed to save report: {err}")

    def _loop(self) -> None:
        now = time.monotonic()

        if self.busy and self.service_started_s is not None:
            if (now - self.service_started_s) > self.service_timeout_s:
                self._end_service_call()
                if self.state in {FlightState.LANDING, FlightState.EMERGENCY_LANDING}:
                    self._fail("LAND mode service call timed out")
                else:
                    self._emergency_land("ArduPilot service call timed out")
                return

        min_lidar = None
        if self.scan is not None and self.state in {
            FlightState.HOVERING,
            FlightState.PLANNING,
            FlightState.FOLLOWING_PATH,
            FlightState.OBSTACLE_STOP,
            FlightState.REPLANNING,
        }:
            min_lidar = self.obstacles.check_scan(
                self.scan.ranges,
                self.scan.angle_min,
                self.scan.angle_increment,
                self.scan.range_min,
                self.scan.range_max,
                None,
            ).min_lidar_m
            self.logger.record_lidar_min(min_lidar)

        st = self.safety.check(
            state=self.state,
            now_s=now,
            last_odom_s=self.last_odom_s,
            last_map_s=self.last_map_s,
            last_lidar_s=self.last_scan_s,
            tf_ok=self._tf_ok(),
            armed=self.status.armed if self.status else None,
            failsafes=self.status.failsafe if self.status else None,
            takeoff_started_s=self.takeoff_s,
            waypoint_started_s=self.waypoint_s,
            replan_started_s=self.replan_s,
            mission_started_s=self.mission_s,
            min_lidar_m=min_lidar,
        )
        if not st.is_safe:
            (self._fail if st.severity == "abort" else self._emergency_land)(st.reason)
            return

        if self.state == FlightState.WAITING_FOR_SYSTEM:
            if (
                self.status and self.pose and self.scan and self.inflated_map
                and self._services_ready() and self._tf_ok()
            ):
                self._set_state(FlightState.PREARM_CHECK, "ArduPilot, topics, /map, TF ready")
            elif now - self.last_log_s >= 3.0:
                self.last_log_s = now
                self.get_logger().info(
                    f"Waiting... status={self.status is not None}, odom={self.pose is not None}, "
                    f"scan={self.scan is not None}, map={self.inflated_map is not None}, "
                    f"tf={self._tf_ok()}, services={self._services_ready()}"
                )

        elif self.state == FlightState.PREARM_CHECK and not self.busy:
            self._begin_service_call("PREARM_CHECK")
            self.prearm_cli.call_async(Trigger.Request()).add_done_callback(self._prearm_cb)

        elif self.state == FlightState.SETTING_GUIDED and not self.busy:
            self._begin_service_call("MODE_SWITCH", f"mode={self.GUIDED_MODE} (GUIDED)")
            req = ModeSwitch.Request()
            req.mode = self.GUIDED_MODE
            self.mode_cli.call_async(req).add_done_callback(self._guided_cb)

        elif self.state == FlightState.ARMING and not self.busy and (now - self.last_arm_s) >= 0.5:
            self.last_arm_s = now
            self._begin_service_call("ARM_MOTORS", "arm=True")
            req = ArmMotors.Request()
            req.arm = True
            self.arm_cli.call_async(req).add_done_callback(self._arm_cb)

        elif self.state == FlightState.TAKING_OFF and not self.busy:
            self.takeoff_s = now
            self._begin_service_call("TAKEOFF", f"alt={self.takeoff_altitude_m:.2f}m")
            req = Takeoff.Request()
            req.alt = float(self.takeoff_altitude_m)
            self.takeoff_cli.call_async(req).add_done_callback(self._takeoff_cb)

        elif self.state == FlightState.HOVERING and self.pose and self.hover_s is not None:
            if self.pose.z < self.takeoff_altitude_m - 0.20 or (now - self.hover_s) < self.hover_duration_s:
                return
            wps = self.mission.initialize(self.pose.xy())
            self.get_logger().info(
                f"Origin=({self.pose.x:.2f}, {self.pose.y:.2f}). Route R04 initialized ({len(wps)} pts)."
            )
            self._publish_markers()
            self.nav_started_s = now
            self.waypoint_s = now
            self._set_state(FlightState.PLANNING, f"origin=({self.pose.x:.2f}, {self.pose.y:.2f})")

        elif self.state == FlightState.PLANNING:
            self._run_planner(now, is_replan=False)

        elif self.state == FlightState.FOLLOWING_PATH:
            self._follow_step(now)

        elif self.state == FlightState.OBSTACLE_STOP:
            self.send_zero()
            if self.stop_s is not None and (now - self.stop_s) >= self.obstacle_settle_s:
                self.last_replan_try_s = 0.0
                self._set_state(FlightState.REPLANNING, "settle complete")

        elif self.state == FlightState.REPLANNING:
            self.send_zero()
            if (now - self.last_replan_try_s) >= self.replan_retry_interval_s:
                self.last_replan_try_s = now
                self._run_planner(now, is_replan=True)

        elif self.state in {FlightState.LANDING, FlightState.EMERGENCY_LANDING}:
            self.send_zero()
            if not self.busy:
                is_emerg = self.state == FlightState.EMERGENCY_LANDING
                self._begin_service_call(
                    "MODE_SWITCH", f"mode={self.LAND_MODE} ({'EMERGENCY_LAND' if is_emerg else 'LAND'})"
                )
                req = ModeSwitch.Request()
                req.mode = self.LAND_MODE
                self.mode_cli.call_async(req).add_done_callback(partial(self._land_cb, is_emerg))

        elif self.state == FlightState.WAITING_FOR_LANDING and self.status and not self.status.flying:
            self.send_zero()
            self.control_timer.cancel()
            self._set_state(FlightState.FINISHED, "touchdown detected")
            if self.emergency_reason:
                self._save_report(False, f"Emergency landing: {self.emergency_reason}")
            else:
                self._save_report(True, "All R04 waypoints reached and landed")

    def _run_planner(self, now: float, is_replan: bool) -> None:
        if not self.pose or not self.inflated_map:
            return
        wp = self.mission.current()
        if wp is None:
            self._set_state(FlightState.LANDING, "no remaining waypoints")
            return

        t_start = time.perf_counter()
        plan = self.planner.plan(self.inflated_map, self.pose.xy(), wp.target)
        if not plan.success:
            self.get_logger().warn(f"Plan to {wp.name} failed: {plan.reason}")
            if not is_replan:
                self.replan_s = now
                self.last_replan_try_s = now
                self._set_state(FlightState.REPLANNING, plan.reason)
            return

        self.smoother.apply(plan, self.inflated_map)
        if self.inflated_map.find_blocked_segment(plan.smoothed_path) is not None:
            plan.smoothed_path = list(plan.world_path)
            plan.smoothed_length_m = plan.raw_length_m

        self._publish_path(self.raw_path_pub, plan.world_path)
        self._publish_path(self.smooth_path_pub, plan.smoothed_path)
        plan.planning_time_ms = (time.perf_counter() - t_start) * 1000.0

        self.logger.record_plan(wp, plan, is_replan, now)
        self._publish_markers()
        self.follower.set_path(plan.smoothed_path, current_pos=self.pose.xy())
        self.replan_s = None
        if is_replan:
            self.last_replan_done_s = now

        self.get_logger().info(
            f"{'REPLAN' if is_replan else 'PLAN'} -> {wp.name}: len={plan.smoothed_length_m:.2f}m, "
            f"pts={len(plan.world_path)}->{len(plan.smoothed_path)}, turns={plan.turn_count}, "
            f"expanded={plan.expanded_cells}, time={plan.planning_time_ms:.1f}ms"
        )
        self._set_state(FlightState.FOLLOWING_PATH, f"target={wp.name}")

    def _follow_step(self, now: float) -> None:
        if not self.pose:
            return
        wp = self.mission.current()
        if wp is None:
            self._set_state(FlightState.LANDING, "route completed")
            return

        self._try_auto_spawn_dynamic_obstacle(now)

        heading_w = self.follower.desired_heading_world(self.pose)
        heading_b = normalize_angle(heading_w - self.pose.yaw) if heading_w is not None else None
        obs = self.obstacles.evaluate(
            ranges=self.scan.ranges if self.scan else None,
            angle_min=self.scan.angle_min if self.scan else 0.0,
            angle_increment=self.scan.angle_increment if self.scan else 0.0,
            range_min=self.scan.range_min if self.scan else 0.0,
            range_max=self.scan.range_max if self.scan else 0.0,
            heading_body_rad=heading_b,
            remaining_path=self.follower.remaining_path(self.pose.xy()),
            inflated_map=self.monitor_map,
        )
        if obs.detected:
            in_cooldown = (
                obs.source == "lidar"
                and (now - self.last_replan_done_s) < self.replan_cooldown_s
            )
            if not in_cooldown:
                decision = self.reaction.decide(obs)
                if decision.stop_motion:
                    self.send_zero()
                    self.logger.log_command(now, "STOP", obs.reason)
                if decision.clear_path:
                    self.follower.clear_path()
                self.logger.log_event(now, "obstacle", decision.message)
                self.get_logger().warn(decision.message)

                if decision.target_state == FlightState.EMERGENCY_LANDING:
                    self._emergency_land(obs.reason)
                else:
                    self.stop_s = now
                    self.replan_s = now
                    self._set_state(decision.target_state, obs.source)
                return

        cmd, reached = self.follower.compute_command(self.pose, self.takeoff_altitude_m)
        if reached:
            self.send_zero()
            self.logger.log_command(now, "ZERO_VEL", f"arrived at {wp.name}")
            err = self.mission.position_error(self.pose.xy(), wp.target)
            self.logger.record_waypoint(wp, self.pose, err, now)
            self.get_logger().info(f"REACHED {wp.name} | error e={err:.4f} m")
            nxt = self.mission.advance()
            self._publish_markers()
            if nxt is None:
                self._set_state(FlightState.LANDING, "all R04 waypoints reached")
            else:
                self.waypoint_s = now
                self._set_state(FlightState.PLANNING, f"next={nxt.name}")
            return

        self.send_vel(cmd)
        if (now - self.last_cmd_log_s) >= 2.0:
            self.last_cmd_log_s = now
            self.logger.log_command(
                now,
                "CMD_VEL",
                f"target={wp.name}, v=({cmd.vx:.2f}, {cmd.vy:.2f}, {cmd.vz:.2f}) m/s",
            )

    def _prearm_cb(self, future) -> None:
        self._end_service_call()
        try:
            resp = future.result()
        except Exception as err:
            self._fail(f"Pre-arm error: {err}")
            return
        if not resp.success:
            self.prearm_tries += 1
            if self.prearm_tries >= 40:
                self._fail(f"Pre-arm failed: {resp.message}")
            return
        self._set_state(FlightState.SETTING_GUIDED, "pre-arm passed")

    def _guided_cb(self, future) -> None:
        self._end_service_call()
        try:
            resp = future.result()
        except Exception as err:
            self._fail(f"GUIDED error: {err}")
            return
        if not resp.status or resp.curr_mode != self.GUIDED_MODE:
            self._fail(f"Failed to enter GUIDED (mode={resp.curr_mode})")
            return
        self._set_state(FlightState.ARMING, "GUIDED active")

    def _arm_cb(self, future) -> None:
        self._end_service_call()
        try:
            resp = future.result()
        except Exception as err:
            self._fail(f"Arm error: {err}")
            return
        if not resp.result:
            self.arm_tries += 1
            if self.arm_tries >= 80:
                self._fail("ArduPilot rejected arming")
            return
        self._set_state(FlightState.TAKING_OFF, "motors armed")

    def _takeoff_cb(self, future) -> None:
        self._end_service_call()
        try:
            resp = future.result()
        except Exception as err:
            self._fail(f"Takeoff error: {err}")
            return
        if not resp.status:
            self._fail("Takeoff rejected")
            return
        now = time.monotonic()
        self.hover_s = now
        self.mission_s = now
        self.logger.mark_start(now)
        self._set_state(FlightState.HOVERING, "takeoff accepted")

    def _land_cb(self, is_emergency: bool, future) -> None:
        self._end_service_call()
        try:
            resp = future.result()
        except Exception as err:
            self._fail(f"LAND error: {err}")
            return
        if not resp.status or resp.curr_mode != self.LAND_MODE:
            self._fail(f"Failed to enter LAND (mode={resp.curr_mode})")
            return
        self._set_state(
            FlightState.WAITING_FOR_LANDING,
            "EMERGENCY LAND active" if is_emergency else "LAND active",
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and node.state not in {FlightState.FINISHED, FlightState.ERROR}:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.send_zero()
        node.control_timer.cancel()
        node._save_report(False, "Interrupted by user")
    finally:
        node.send_zero()
        node.control_timer.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
