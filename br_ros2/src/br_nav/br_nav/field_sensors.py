"""Synthetic 2-D lidar and IMU for the simulator.

Takes the simulator's TRUE pose (/br/body_state, in the odom frame) and the robot's start pose in the field, ray-casts the
team's field model (br_nav.field_model) and publishes what a real sensor would:

  pub  /scan            sensor_msgs/LaserScan   2-D lidar, frame "lidar"
  pub  /imu/data        sensor_msgs/Imu         yaw-rate gyro with bias, random walk and noise (BNO-class)
  pub  /br/nav/truth    geometry_msgs/PoseStamped   true pose in the field frame (for tests / the dashboard ONLY)
  sub  /br/nav/origin   geometry_msgs/PoseStamped   "the odom origin is now at this field pose" (sim handover)

On the real robot this node does not exist: the lidar and the IMU driver publish /scan and /imu/data.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan

from br_common.params import load_robot
from br_interfaces.msg import BodyState
from br_nav.field_model import FieldModel
from br_nav.geometry import compose, wrap, yaw_from_quat
from br_nav.lidar_model import ImuModel, LidarModel


class FieldSensors(Node):
    def __init__(self):
        super().__init__("field_sensors")
        cfg = load_robot()
        # field pose of the body_state frame origin (a typed default, because ROS cannot infer the type of an empty list)
        self.declare_parameter("origin_pose", [float(v) for v in cfg["nav"]["start_pose"]])
        self.cfg = cfg
        self.field = FieldModel(cfg)
        self.rng = np.random.default_rng(7)
        self.lidar = LidarModel(cfg, self.field)
        self.imu = ImuModel(cfg, self.rng)
        self.origin = tuple(float(v) for v in self.get_parameter("origin_pose").value)      # body_state frame origin in the field
        self.body = None
        self.last_yaw = None
        self.last_t = None
        self.pub_scan = self.create_publisher(LaserScan, "/scan", 5)
        self.pub_imu = self.create_publisher(Imu, "/imu/data", 20)
        self.pub_truth = self.create_publisher(PoseStamped, "/br/nav/truth", 5)
        self.create_subscription(BodyState, "/br/body_state", self._on_body, 10)
        self.create_subscription(PoseStamped, "/br/nav/origin", self._on_origin, 5)
        L = cfg["nav"]["lidar"]
        self.create_timer(1.0 / float(L["rate_hz"]), self._scan)
        self.create_timer(0.01, self._imu)
        self.get_logger().info("field_sensors up: lidar %d beams @ %.0f Hz, z = %.2f m; start pose in the field %s"
                               % (L["beams"], L["rate_hz"], L["z"], [round(v, 3) for v in self.origin]))

    def _on_origin(self, m):
        self.origin = (m.pose.position.x, m.pose.position.y, yaw_from_quat(m.pose.orientation))
        self.last_yaw = None
        self.get_logger().info("odom origin moved to field pose %s" % [round(v, 3) for v in self.origin])

    def _on_body(self, b):
        self.body = b

    def _pose_field(self):
        b = self.body
        return compose(self.origin, (b.x, b.y, b.yaw)), b.height

    def _imu(self):
        b = self.body
        if b is None:
            return
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.last_yaw is not None and t > self.last_t:
            dt = t - self.last_t
            wz = wrap(b.yaw - self.last_yaw) / dt
            m = Imu()
            m.header.stamp = now.to_msg()
            m.header.frame_id = "imu"
            m.angular_velocity.z = float(self.imu.sample(wz, dt))
            m.orientation_covariance[0] = -1.0                    # no absolute orientation: gyro only
            self.pub_imu.publish(m)
        self.last_yaw, self.last_t = b.yaw, t

    def _scan(self):
        if self.body is None:
            return
        pose, h = self._pose_field()
        L = self.lidar
        r = L.scan(pose, h, self.rng)
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "lidar"
        m.angle_min, m.angle_max, m.angle_increment = L.angle_min, L.angle_min + L.angle_inc * (L.n - 1), L.angle_inc
        m.range_min, m.range_max = L.rmin, L.rmax
        m.scan_time = 1.0 / float(self.cfg["nav"]["lidar"]["rate_hz"])
        m.ranges = [float(v) if math.isfinite(v) else float("inf") for v in r]
        self.pub_scan.publish(m)
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = m.header.stamp, "field"
        p.pose.position.x, p.pose.position.y = float(pose[0]), float(pose[1])
        p.pose.orientation.z, p.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self.pub_truth.publish(p)


def main(args=None):
    rclpy.init(args=args)
    node = FieldSensors()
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
