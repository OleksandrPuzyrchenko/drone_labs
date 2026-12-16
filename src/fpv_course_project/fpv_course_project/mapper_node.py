"""ROS 2 node wrapping RaycastingMapper to publish /map (OccupancyGrid) and TF frames."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple
import yaml

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .geometry import Pose3D, quaternion_to_yaw
from .raycasting_mapper import RaycastingMapper


def _tilt_rad(x: float, y: float, z: float, w: float) -> Tuple[float, float]:
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch


def _load_yaml(path: str) -> Dict[str, Any]:
    if not path:
        return {}
    p = Path(path)
    return (yaml.safe_load(p.read_text(encoding="utf-8")) or {}) if p.is_file() else {}


class MapperNode(Node):
    """Subscribes to /scan and /odometry, publishes /map and TF (map->odom->base_link->lidar_link)."""

    def __init__(self) -> None:
        super().__init__("mapper_node")

        self.declare_parameter("config_file", "")
        self.declare_parameter("map_width", -1)
        self.declare_parameter("map_height", -1)
        self.declare_parameter("map_resolution", -1.0)
        self.declare_parameter("map_origin_x", float("nan"))
        self.declare_parameter("map_origin_y", float("nan"))
        self.declare_parameter("map_publish_hz", -1.0)

        cfg = _load_yaml(str(self.get_parameter("config_file").value).strip())

        def _int_param(name: str, default: int) -> int:
            v = int(self.get_parameter(name).value)
            return v if v > 0 else int(cfg.get(name, default))

        def _float_param(name: str, default: float) -> float:
            v = float(self.get_parameter(name).value)
            return v if (math.isfinite(v) and v > 0.0) else float(cfg.get(name, default))

        ox_p = float(self.get_parameter("map_origin_x").value)
        oy_p = float(self.get_parameter("map_origin_y").value)
        origin_x = ox_p if math.isfinite(ox_p) else float(cfg.get("map_origin_x", -16.0))
        origin_y = oy_p if math.isfinite(oy_p) else float(cfg.get("map_origin_y", -12.0))

        self.mapper = RaycastingMapper(
            width=_int_param("map_width", 240),
            height=_int_param("map_height", 200),
            resolution=_float_param("map_resolution", 0.10),
            origin_x=origin_x,
            origin_y=origin_y,
        )
        self.pose: Optional[Pose3D] = None
        self.tilt: Tuple[float, float] = (0.0, 0.0)
        self.max_tilt_rad = math.radians(float(cfg.get("max_tilt_deg", 15.0)))
        self.max_ray_range = float(cfg.get("max_ray_range", 18.0))
        lidar_offset_z = float(cfg.get("lidar_offset_z", 0.08))
        publish_hz = _float_param("map_publish_hz", 2.0)

        self.tf_pub = TransformBroadcaster(self)
        self.static_tf_pub = StaticTransformBroadcaster(self)
        self._send_static_lidar_tf(lidar_offset_z)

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
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)

        self.create_timer(1.0 / publish_hz, self._publish_map)
        self.create_timer(0.1, self._publish_map_odom_tf)
        self.get_logger().info(
            f"MapperNode started: {self.mapper.width}x{self.mapper.height} @ "
            f"{self.mapper.resolution:.2f}m, origin=({origin_x:.1f}, {origin_y:.1f})"
        )

    def _send_static_lidar_tf(self, lidar_z: float) -> None:
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "base_link"
        tf.child_frame_id = "lidar_link"
        tf.transform.translation.z = lidar_z
        tf.transform.rotation.w = 1.0
        self.static_tf_pub.sendTransform(tf)

    def _publish_map_odom_tf(self) -> None:
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "map"
        tf.child_frame_id = "odom"
        tf.transform.rotation.w = 1.0
        self.tf_pub.sendTransform(tf)

    def _odom_cb(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = Pose3D(p.x, p.y, p.z, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        self.tilt = _tilt_rad(q.x, q.y, q.z, q.w)

        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x = p.x
        tf.transform.translation.y = p.y
        tf.transform.translation.z = p.z
        tf.transform.rotation = q
        self.tf_pub.sendTransform(tf)

    def _scan_cb(self, msg: LaserScan) -> None:
        if self.pose is None:
            return
        roll, pitch = self.tilt
        if abs(roll) > self.max_tilt_rad or abs(pitch) > self.max_tilt_rad:
            return
        self.mapper.integrate_scan(
            self.pose,
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            max_ray_range=self.max_ray_range,
        )

    def _publish_map(self) -> None:
        now = self.get_clock().now().to_msg()
        msg = OccupancyGrid()
        msg.header.stamp = now
        msg.header.frame_id = "map"
        msg.info.map_load_time = now
        msg.info.resolution = self.mapper.resolution
        msg.info.width = self.mapper.width
        msg.info.height = self.mapper.height
        msg.info.origin.position.x = self.mapper.origin_x
        msg.info.origin.position.y = self.mapper.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = self.mapper.to_occupancy_grid()
        self.map_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
