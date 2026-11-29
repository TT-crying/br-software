"""Body state estimator: BodyState from MEASURED quantities only (chassis pose + leg joint positions).

  sub  /br/gz/odometry            nav_msgs/Odometry   chassis pose from Gazebo (via gz_hw_bridge) (on the robot: odometry corrected by ToF)
  sub  /joint_states              leg extensions
  sub  /br/wheel_cmd              to detect a stall (commanded to drive, not moving)
  pub  /br/body_state             br_interfaces/BodyState
  pub  /br/tof/front              sensor_msgs/Range   SYNTHETIC: ray-cast against the terrain model (until the
                                                      Gazebo lidar sensor is added; it needs the rendering engine)
  pub  TF base_footprint -> base_link   z = measured height

Which supports carry weight is inferred with the same static model the planner uses (br_common.physics), fed with the
measured chassis x and leg extensions. The real robot will need this node too, fed by its own sensors.
"""
import json
import math
import random
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Range
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster

from br_common.params import load_robot
from br_common.physics import BodyModel, make_terrain
from std_msgs.msg import String

from br_interfaces.msg import BodyState


class BodyEstimator(Node):
    def __init__(self):
        super().__init__("body_estimator")
        self.declare_parameter("scenario", "")
        self.declare_parameter("spawn", [0.0, 0.0, 0.0, 0.0])   # world x, y, floor z, yaw (rad) of the start pose
        cfg = load_robot()
        scen = self.get_parameter("scenario").value or cfg["terrain"]["scenario"]
        self.terrain = make_terrain(cfg, scen)           # stepped or a sloped profile (ramp)
        self.model = BodyModel(cfg, self.terrain)
        self.tof = cfg["robot"]["tof_front"]
        self.r = cfg["robot"]["wheels"]["radius"]
        self.spawn_z = cfg["gz"]["spawn_z"]
        self.spawn = [float(v) for v in self.get_parameter("spawn").value]
        self.tol = float(cfg["gz"].get("load_tol", 0.004))   # real contacts are soft and legs are a few mm off
        self.u = {"front": 0.0, "rear": 0.0}
        self.pose = None
        self.vx = 0.0
        self.pitch = 0.0
        self._last_d = None
        self._last_t = 0.0
        self.cmd_v = 0.0
        self.stall_t = 0.0
        self.tf = TransformBroadcaster(self)
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, "/br/gz/odometry", self._on_odom, 20)
        self.create_subscription(JointState, "/joint_states", self._on_js, 20)
        self.create_subscription(Float32MultiArray, "/br/wheel_cmd",
                                 lambda m: setattr(self, "cmd_v", float(np.mean(m.data)) * self.r), 5)
        self.cfg = cfg
        self.create_subscription(String, "/br/gz/terrain", self._on_terrain, 5)
        self.pub = self.create_publisher(BodyState, "/br/body_state", 10)
        self.pub_tof = self.create_publisher(Range, "/br/tof/front", be)
        self.create_timer(0.02, self._tick)
        self.create_timer(0.1, self._tof)
        self.get_logger().info("body_estimator ready (scenario %s)" % scen)

    def _on_terrain(self, m):
        """Re-anchor the terrain model while running (the mission moves from the ramp to the L1 -> L2 step).
        JSON: {"scenario": "step_300", "spawn": [world x, y, floor z, yaw]}"""
        d = json.loads(m.data)
        self.terrain = make_terrain(self.cfg, d["scenario"])
        self.model = BodyModel(self.cfg, self.terrain)
        self.spawn = [float(v) for v in d["spawn"]]
        self.get_logger().info("terrain -> %s, anchored at %s" % (d["scenario"], [round(v, 3) for v in self.spawn]))

    def _on_odom(self, m):
        """World pose -> the terrain frame the planner uses: x along the start heading, z above the start floor."""
        p = m.pose.pose
        q = p.orientation
        x0, y0, z0, yaw0 = self.spawn
        c, s = math.cos(yaw0), math.sin(yaw0)
        dx, dy = p.position.x - x0, p.position.y - y0
        fx, fy, fz = 1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y + q.w * q.z), 2 * (q.x * q.z - q.w * q.y)
        self.pitch = math.asin(max(-1.0, min(1.0, fz)))               # nose-up elevation of the body x axis
        yaw = math.atan2(fy, fx) - yaw0
        self.pose = (dx * c + dy * s, -dx * s + dy * c, p.position.z - z0, (yaw + math.pi) % (2 * math.pi) - math.pi)
        # speed along the start heading: differentiate the measured position (the odometry twist is in the body frame
        # or the world frame depending on the plugin, so it cannot be projected blindly)
        now = time.monotonic()
        if self._last_d is not None and now > self._last_t:
            v = (self.pose[0] - self._last_d) / (now - self._last_t)
            self.vx = 0.7 * self.vx + 0.3 * v
        self._last_d, self._last_t = self.pose[0], now

    def _on_js(self, m):
        for i, n in enumerate(m.name):
            if n == "leg_front_joint":
                self.u["front"] = float(m.position[i])
            elif n == "leg_rear_joint":
                self.u["rear"] = float(m.position[i])

    def _tick(self):
        if self.pose is None:
            return
        x, y, z, yaw = self.pose
        slope = getattr(self.terrain, "has_slope", False)
        st = (self.model.settle_pitch if slope else self.model.settle)(x, dict(self.u), tol=self.tol)
        stalled = abs(self.cmd_v) > 0.15 and abs(self.vx) < 0.02
        self.stall_t = self.stall_t + 0.02 if stalled else 0.0
        b = BodyState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.header.frame_id = "odom"
        b.x, b.y, b.yaw, b.height = float(x), float(y), float(yaw), float(z)
        b.pitch = float(self.pitch)
        b.terrain_height = float(st.terrain_under)
        b.loaded = list(st.loaded)
        b.load_n = [float(st.load_n[k]) for k in ("FW", "RW", "FC", "RC")]
        b.com_x = float(st.com_x)
        b.margin_front, b.margin_rear, b.stable = float(st.margin_front), float(st.margin_rear), bool(st.stable)
        b.clearance_min, b.clearance_part = float(st.clearance_min), st.clearance_part
        b.blocked = self.stall_t > 0.3
        b.blocked_by = "stalled (commanded to drive, not moving)" if b.blocked else ""
        self.pub.publish(b)
        t = TransformStamped()
        t.header.stamp = b.header.stamp
        t.header.frame_id, t.child_frame_id = "base_footprint", "base_link"
        t.transform.translation.z = float(z)
        t.transform.rotation.y = -math.sin(self.pitch / 2.0)        # nose up = rotation about +y by -pitch
        t.transform.rotation.w = math.cos(self.pitch / 2.0)
        self.tf.sendTransform(t)

    def _tof(self):
        if self.pose is None:
            return
        x, _, z, _ = self.pose
        xw, zw = x + self.tof["x"], z + self.tof["z"]
        dist = self.terrain.ray_forward(xw, zw)
        m = Range()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "tof_front"
        m.radiation_type, m.field_of_view = Range.INFRARED, 0.47
        m.min_range, m.max_range = 0.04, float(self.tof["max_range"])
        m.range = float("inf") if dist > m.max_range else float(max(m.min_range, dist + random.gauss(0, self.tof["noise_sigma"])))
        self.pub_tof.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = BodyEstimator()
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
