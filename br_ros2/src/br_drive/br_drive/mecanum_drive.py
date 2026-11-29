"""Mecanum drive controller.

  /cmd_vel                 geometry_msgs/Twist   teleop / navigation (body frame, m/s and rad/s)
  /br/climb/cmd_vel        geometry_msgs/Twist   the climb sequencer; wins over /cmd_vel while it is fresh
  /br/estop                std_msgs/Bool
  /br/leg/<n>/state        br_interfaces/LegState   used to cap speed while the body is raised
  /br/wheel_state          br_interfaces/DriveState  measured wheel speeds -> odometry
  ->  /br/wheel_cmd        std_msgs/Float32MultiArray  FL FR RL RR in rad/s (to the STM32 / motor drivers)
  ->  /odom                nav_msgs/Odometry,  TF odom -> base_footprint
  ->  /br/drive/status     std_msgs/String (JSON) which source is active and which limits apply
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Empty, Float32MultiArray, String
from tf2_ros import TransformBroadcaster

from br_common.kinematics import Mecanum
from br_common.params import load_robot
from br_interfaces.msg import DriveState, LegState


class MecanumDrive(Node):
    RATE = 50.0

    def __init__(self):
        super().__init__("mecanum_drive")
        cfg = load_robot()
        # SIM ONLY: wheel-radius / slip error and gyro-free yaw drift in the wheel odometry, so a localiser has real work
        self.declare_parameter("odom_scale", 1.0)
        self.declare_parameter("odom_yaw_bias", 0.0)
        # Heading hold for CLIMB drive commands (open-loop mecanum drifts in yaw by several degrees over a ramp): needs /imu/data
        self.declare_parameter("heading_hold", True)
        self.declare_parameter("heading_hold_kp", 2.0)         # rad/s per rad of heading error
        self.declare_parameter("heading_hold_max", 0.3)        # rad/s
        w = cfg["robot"]["wheels"]
        self.d = cfg["drive"]
        self.max_w = float(w["max_rad_s"])
        self.kin = Mecanum(w["radius"], w["x_front"], w["y_half"], w["sign"])

        self.cmd = np.zeros(3)
        self.cmd_t = -1e9
        self.climb = np.zeros(3)
        self.climb_t = -1e9
        self.out = np.zeros(3)          # slew-limited command actually sent
        self.estop = False
        self.leg_pos = {"front": 0.0, "rear": 0.0}
        self.wheel_vel = np.zeros(4)
        self.x = self.y = self.yaw = 0.0
        self.last = time.monotonic()
        self._odom_t = None
        self.source = "none"
        self.yaw_imu = 0.0                 # gyro-integrated heading (drifts slowly: only used to hold a heading over a few seconds)
        self.imu_t = None
        self.imu_seen = -1e9
        self.hold_ref = None

        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 5)
        self.create_subscription(Twist, "/br/climb/cmd_vel", self._on_climb, 5)
        self.create_subscription(Bool, "/br/estop", lambda m: setattr(self, "estop", bool(m.data)), 5)
        for n in ("front", "rear"):
            self.create_subscription(LegState, "/br/leg/%s/state" % n,
                                     lambda m, n=n: self.leg_pos.__setitem__(n, float(m.position)), 5)
        self.create_subscription(DriveState, "/br/wheel_state", self._on_wheels, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 50)
        self.create_subscription(Empty, "/br/sim/reset_event", self._on_reset, 5)
        self.pub_cmd = self.create_publisher(Float32MultiArray, "/br/wheel_cmd", 10)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.pub_status = self.create_publisher(String, "/br/drive/status", 5)
        self.tf = TransformBroadcaster(self)
        self.create_timer(1.0 / self.RATE, self._tick)
        self.create_timer(0.2, self._status)
        self._lim = (self.d["max_linear"], self.d["max_angular"], False)
        self.get_logger().info("mecanum_drive ready (wheel max %.1f rad/s -> %.2f m/s)"
                               % (self.max_w, self.max_w * w["radius"]))

    def _on_cmd(self, m):
        self.cmd = np.array([m.linear.x, m.linear.y, m.angular.z])
        self.cmd_t = time.monotonic()

    def _on_climb(self, m):
        self.climb = np.array([m.linear.x, m.linear.y, m.angular.z])
        self.climb_t = time.monotonic()

    def _on_reset(self, _m):
        self.x = self.y = self.yaw = 0.0
        self.out[:] = 0.0
        self._odom_t = None

    def _on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_t is not None and 0.0 < t - self.imu_t < 0.2:
            self.yaw_imu += m.angular_velocity.z * (t - self.imu_t)
        self.imu_t = t
        self.imu_seen = time.monotonic()

    def _on_wheels(self, m):
        """Dead-reckon on the encoder message timestamps (trapezoidal), independent of our control loop."""
        v = np.asarray(m.wheel_vel, dtype=float)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self._odom_t is not None and 0.0 < t - self._odom_t < 0.2:
            dt = t - self._odom_t
            vx, vy, wz = self.kin.forward(0.5 * (v + self.wheel_vel))
            k = self.get_parameter("odom_scale").value
            vx, vy, wz = vx * k, vy * k, wz * k + self.get_parameter("odom_yaw_bias").value * (abs(vx) + abs(vy) > 0.02)
            yaw_mid = self.yaw + 0.5 * wz * dt
            c, s = math.cos(yaw_mid), math.sin(yaw_mid)
            self.x += (vx * c - vy * s) * dt
            self.y += (vx * s + vy * c) * dt
            self.yaw += wz * dt
        self._odom_t = t
        self.wheel_vel = v

    # ------------------------------------------------------------------
    def _limits(self):
        raised = max(self.leg_pos.values()) > self.d["raised_leg_threshold"]
        lin, ang = self.d["max_linear"], self.d["max_angular"]
        if raised:
            lin = min(lin, self.d["raised_limits"]["linear"])
            ang = min(ang, self.d["raised_limits"]["angular"])
        return lin, ang, raised

    def _tick(self):
        now = time.monotonic()
        dt = min(0.1, max(1e-3, now - self.last))
        self.last = now

        if now - self.climb_t < 0.25:
            target, self.source = self.climb, "climb"
        elif now - self.cmd_t < self.d["cmd_timeout"]:
            target, self.source = self.cmd, "teleop"
        else:
            target, self.source = np.zeros(3), "none"
        if self.estop:
            target, self.source = np.zeros(3), "estop"

        lin, ang, raised = self._limits()
        self._lim = (lin, ang, raised)
        v = float(np.hypot(target[0], target[1]))
        if v > lin:
            target = np.array([target[0] * lin / v, target[1] * lin / v, target[2]])
        # heading hold while a CLIMB command drives straight: close the loop on the gyro-integrated heading
        if (self.source == "climb" and self.get_parameter("heading_hold").value and now - self.imu_seen < 0.5
                and abs(target[2]) < 0.02 and math.hypot(target[0], target[1]) > 0.05):
            if self.hold_ref is None:
                self.hold_ref = self.yaw_imu
            hmax = self.get_parameter("heading_hold_max").value
            target[2] += float(np.clip(self.get_parameter("heading_hold_kp").value * (self.hold_ref - self.yaw_imu), -hmax, hmax))
        else:
            self.hold_ref = None
        target[2] = float(np.clip(target[2], -ang, ang))

        # acceleration limit
        a_lin = self.d["max_linear_accel"] * dt
        a_ang = self.d["max_angular_accel"] * dt
        step = target - self.out
        n = float(np.hypot(step[0], step[1]))
        if n > a_lin:
            step[:2] *= a_lin / n
        step[2] = float(np.clip(step[2], -a_ang, a_ang))
        self.out = self.out + step

        w = self.kin.inverse(*self.out)
        peak = float(np.max(np.abs(w)))
        if peak > self.max_w:                       # keep the direction, scale everything down
            w *= self.max_w / peak
        self.pub_cmd.publish(Float32MultiArray(data=[float(x) for x in w]))

        # odometry (integrated in _on_wheels from the measured wheel speeds; assumes every wheel is on the floor)
        vx, vy, wz = self.kin.forward(self.wheel_vel)
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id, o.child_frame_id = "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
        self.pub_odom.publish(o)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id, t.child_frame_id = "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.tf.sendTransform(t)

    def _status(self):
        lin, ang, raised = self._lim
        self.pub_status.publish(String(data=json.dumps({
            "source": self.source, "limit_linear": lin, "limit_angular": ang,
            "body_raised": raised, "estop": self.estop})))


def main(args=None):
    rclpy.init(args=args)
    node = MecanumDrive()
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
