from __future__ import annotations

import math
import time
from typing import Sequence

from .fallback_mapper import CorrelativeScanMatcher2D, FallbackOccupancyMapper, PoseEkfSE2

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_ros import TransformBroadcaster

    RCLPY_AVAILABLE = True
except ImportError:
    rclpy = None
    Node = object
    RCLPY_AVAILABLE = False


def quat_to_yaw(w: float, x: float, y: float, z: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class FallbackMapperNode(Node):
    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy is not available in this Python environment")
        super().__init__("fallback_mapper_node")

        self.declare_parameter("resolution_m", 0.04)
        self.declare_parameter("width_cells", 200)
        self.declare_parameter("height_cells", 200)
        self.declare_parameter("origin_x_m", -4.0)
        self.declare_parameter("origin_y_m", -4.0)
        self.declare_parameter("publish_map_to_odom_tf", False)
        self.declare_parameter("publish_rate_hz", 2.0)

        res_m = float(self.get_parameter("resolution_m").value)
        width_c = int(self.get_parameter("width_cells").value)
        height_c = int(self.get_parameter("height_cells").value)
        orig_x = float(self.get_parameter("origin_x_m").value)
        orig_y = float(self.get_parameter("origin_y_m").value)
        self._publish_tf = bool(self.get_parameter("publish_map_to_odom_tf").value)
        pub_rate = max(0.5, float(self.get_parameter("publish_rate_hz").value))

        self._mapper = FallbackOccupancyMapper(
            resolution_m=res_m,
            width_cells=width_c,
            height_cells=height_c,
            origin_x_m=orig_x,
            origin_y_m=orig_y,
        )
        self._ekf = PoseEkfSE2()
        self._scan_matcher = CorrelativeScanMatcher2D()
        self._pose: tuple[float, float, float] | None = None
        self._last_filtered_odom_time = 0.0
        self._last_wheel_time: float | None = None
        self._latest_imu_gyro_z = 0.0
        self._latest_imu_yaw: float | None = None
        self._latest_odom_yaw: float | None = None

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub_map = self.create_publisher(OccupancyGrid, "/rover/map_fallback", map_qos)
        self._tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, "/odometry/filtered", self._on_filtered_odom, 10)
        self.create_subscription(Odometry, "/odom/wheel", self._on_wheel_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/front_us/scan", self._on_front_us_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/rear/scan", self._on_rear_scan, qos_profile_sensor_data)

        self.create_timer(1.0 / pub_rate, self._publish_grid)
        if self._publish_tf:
            self.create_timer(0.05, self._broadcast_map_to_odom)

    def _on_filtered_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.w, q.x, q.y, q.z)
        self._pose = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y), yaw)
        self._last_filtered_odom_time = time.monotonic()

    def _on_imu(self, msg: Imu) -> None:
        self._latest_imu_gyro_z = float(msg.angular_velocity.z)
        q = msg.orientation
        self._latest_imu_yaw = quat_to_yaw(q.w, q.x, q.y, q.z)

    def _on_wheel_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self._latest_odom_yaw = quat_to_yaw(q.w, q.x, q.y, q.z)
        now = time.monotonic()
        if (now - self._last_filtered_odom_time) < 0.5:
            self._last_wheel_time = now
            return
        dt = 0.04 if self._last_wheel_time is None else max(0.001, min(0.2, now - self._last_wheel_time))
        self._last_wheel_time = now
        self._pose = self._ekf.step(
            dt=dt,
            wheel_linear_vel_mps=float(msg.twist.twist.linear.x),
            wheel_angular_vel_radps=float(msg.twist.twist.angular.z),
            imu_gyro_z_radps=self._latest_imu_gyro_z,
            imu_yaw_rad=self._latest_imu_yaw,
            odom_x_m=float(msg.pose.pose.position.x),
            odom_y_m=float(msg.pose.pose.position.y),
            odom_yaw_rad=self._latest_odom_yaw,
        )

    def _on_scan(self, msg: LaserScan) -> None:
        if self._pose is None:
            return
        px, py, pyaw = self._pose
        if (time.monotonic() - self._last_filtered_odom_time) >= 0.5:
            mx, my, myaw, matched = self._scan_matcher.match_scan(
                self._mapper,
                px,
                py,
                pyaw,
                msg.ranges,
                float(msg.angle_min),
                float(msg.angle_increment),
                float(msg.range_min),
                float(msg.range_max),
            )
            if matched:
                self._ekf.update_odom_xy(mx, my, r_xy=0.020)
                px, py, pyaw = self._ekf.update_yaw(myaw, r_yaw=0.010)
                self._pose = (px, py, pyaw)
        self._mapper.integrate_scan(
            pose_x_m=px,
            pose_y_m=py,
            pose_yaw_rad=pyaw,
            ranges=msg.ranges,
            angle_min_rad=float(msg.angle_min),
            angle_increment_rad=float(msg.angle_increment),
            range_min_m=float(msg.range_min),
            range_max_m=float(msg.range_max),
        )

    def _on_front_us_scan(self, msg: LaserScan) -> None:
        if self._pose is None:
            return
        px, py, pyaw = self._pose
        self._mapper.integrate_scan(
            pose_x_m=px,
            pose_y_m=py,
            pose_yaw_rad=pyaw,
            ranges=msg.ranges,
            angle_min_rad=float(msg.angle_min),
            angle_increment_rad=float(msg.angle_increment),
            range_min_m=float(msg.range_min),
            range_max_m=float(msg.range_max),
            sensor_offset_x_m=0.065,
            sensor_offset_y_m=0.0,
        )

    def _on_rear_scan(self, msg: LaserScan) -> None:
        if self._pose is None:
            return
        px, py, pyaw = self._pose
        self._mapper.integrate_scan(
            pose_x_m=px,
            pose_y_m=py,
            pose_yaw_rad=pyaw,
            ranges=msg.ranges,
            angle_min_rad=math.pi + float(msg.angle_min),
            angle_increment_rad=float(msg.angle_increment),
            range_min_m=float(msg.range_min),
            range_max_m=float(msg.range_max),
            sensor_offset_x_m=-0.065,
            sensor_offset_y_m=0.0,
        )

    def _publish_grid(self) -> None:
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = "map"
        grid.info.resolution = self._mapper.resolution_m
        grid.info.width = self._mapper.width_cells
        grid.info.height = self._mapper.height_cells
        grid.info.origin.position.x = self._mapper.origin_x_m
        grid.info.origin.position.y = self._mapper.origin_y_m
        grid.info.origin.position.z = 0.0
        grid.info.origin.orientation.w = 1.0
        grid.data = self._mapper.get_occupancy_grid()
        self._pub_map.publish(grid)

    def _broadcast_map_to_odom(self) -> None:
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = "map"
        tf_msg.child_frame_id = "odom"
        tf_msg.transform.rotation.w = 1.0
        self._tf_broadcaster.sendTransform(tf_msg)


def main(args: Sequence[str] | None = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy is required to launch fallback_mapper_node")
    rclpy.init(args=args)
    node = FallbackMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
