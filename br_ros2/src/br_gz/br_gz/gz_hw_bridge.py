"""Hardware shim + bridge for Gazebo: the same topics as br_sim's motor / wheel / latch part.

Talks to Gazebo directly through gz-transport's Python bindings (no ros_gz_bridge needed).

  Gazebo -> here   /world/<w>/model/<m>/joint_state (gz.msgs.Model)    /model/<m>/odometry (gz.msgs.Odometry)
  here -> Gazebo   /model/<m>/joint/leg_<n>_joint/cmd_force (Double)   /model/<m>/joint/wheel_*_joint/cmd_vel (Double)
  ROS in           /br/wheel_cmd, /br/hw/leg/<n>/{position_cmd,motor_enable,latch_cmd}, /br/estop
  ROS out          /joint_states, /br/gz/odometry, /br/hw/leg/<n>/feedback (LegHw), /br/wheel_state (DriveState)

The leg force loop (motor + latch pin, br_gz/hw_model.py) runs inside the Gazebo joint-state callback, once per
physics step, using simulation time.
"""
import threading
import time

import numpy as np
import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.msgs10.model_pb2 import Model
from gz.msgs10.odometry_pb2 import Odometry as GzOdometry
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float32MultiArray

from br_common.params import load_robot
from br_gz.hw_model import LegHwModel
from br_interfaces.msg import BodyState, DriveState, LegHw

LEGS = ("front", "rear")
WHEELS = ("fl", "fr", "rl", "rr")


class GzHwBridge(Node):
    RATE = 50.0

    def __init__(self):
        super().__init__("gz_hw_bridge")
        cfg = load_robot()
        self.lp, self.gz = cfg["robot"]["legs"], cfg["gz"]
        self.sign = np.asarray(cfg["robot"]["wheels"]["sign"], dtype=float)
        self.max_w = float(cfg["robot"]["wheels"]["max_rad_s"])
        w, m = self.gz["world"], self.gz["model"]
        self.hw = {n: LegHwModel(self.lp, self.gz) for n in LEGS}
        self.cmd = {n: {"sp": 0.0, "enable": False, "latch": True} for n in LEGS}
        names = ["leg_front_joint", "leg_rear_joint"] + ["wheel_%s_joint" % x for x in WHEELS]
        self.names = names
        self.pos = {k: 0.0 for k in names}
        self.vel = {k: 0.0 for k in names}
        self.have_js = False
        self.wcmd = np.zeros(4)
        self.estop = False
        self.loaded = [False] * 4
        self.fb = {n: LegHw() for n in LEGS}
        self.sim_t = None
        self.stamp_ros = None

        # ---- Gazebo side (callbacks run on gz-transport threads: they only store values)
        self.gzn = GzNode()
        if not self.gzn.subscribe(Model, "/world/%s/model/%s/joint_state" % (w, m), self._gz_joint_state):
            raise RuntimeError("cannot subscribe to the Gazebo joint_state topic")
        if not self.gzn.subscribe(GzOdometry, "/model/%s/odometry" % m, self._gz_odom):
            raise RuntimeError("cannot subscribe to the Gazebo odometry topic")
        self.gz_pub = {}
        for n in LEGS:
            self.gz_pub["leg_" + n] = self.gzn.advertise("/model/%s/joint/leg_%s_joint/cmd_force" % (m, n), Double)
        for x in WHEELS:
            self.gz_pub["wheel_" + x] = self.gzn.advertise("/model/%s/joint/wheel_%s_joint/cmd_vel" % (m, x), Double)
        self.odom_msg = None

        # ---- ROS side
        self.create_subscription(Float32MultiArray, "/br/wheel_cmd", lambda x: setattr(self, "wcmd", np.asarray(x.data, float)), 5)
        self.create_subscription(Bool, "/br/estop", lambda x: setattr(self, "estop", bool(x.data)), 5)
        self.create_subscription(BodyState, "/br/body_state", self._on_body, 5)
        for n in LEGS:
            self.create_subscription(Float32, "/br/hw/leg/%s/position_cmd" % n, lambda x, n=n: self.cmd[n].__setitem__("sp", float(x.data)), 5)
            self.create_subscription(Bool, "/br/hw/leg/%s/motor_enable" % n, lambda x, n=n: self.cmd[n].__setitem__("enable", bool(x.data)), 5)
            self.create_subscription(Bool, "/br/hw/leg/%s/latch_cmd" % n, lambda x, n=n: self.cmd[n].__setitem__("latch", bool(x.data)), 5)
        self.pub_fb = {n: self.create_publisher(LegHw, "/br/hw/leg/%s/feedback" % n, 10) for n in LEGS}
        self.pub_drive = self.create_publisher(DriveState, "/br/wheel_state", 10)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_odom = self.create_publisher(Odometry, "/br/gz/odometry", 10)
        self.create_timer(1.0 / self.RATE, self._tick)
        self.get_logger().info("gz_hw_bridge ready; the leg force loop runs once per Gazebo physics step. Waiting for joint states...")
        # PAUSED START: with `unpause:=true` the launch file starts Gazebo paused. This node releases it only when it is ready, so the
        # leg controller acts from the very first physics step (the legs otherwise sag ~5 mm onto the latch pin before it takes over).
        self.declare_parameter("unpause", False)
        if self.get_parameter("unpause").value:
            self.pub_running = self.create_publisher(
                Bool, "/br/gz/running", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            threading.Thread(target=self._unpause, daemon=True).start()

    def _unpause(self):
        req = WorldControl()
        req.pause = False
        t0 = time.monotonic()
        wname = self.gz["world"]
        while rclpy.ok():
            # wait for the first joint state (published while paused) or give up waiting after 10 s
            if self.have_js or time.monotonic() - t0 > 10.0:
                ok, rep = self.gzn.request("/world/%s/control" % wname, req, WorldControl, Boolean, 1000)
                if ok and rep.data:
                    self.get_logger().info("Gazebo unpaused (joint states %s)" % ("received" if self.have_js else "NOT received: timed out"))
                    self.pub_running.publish(Bool(data=True))       # autostart waits for this: the physics is really running now
                    return
            time.sleep(0.3)

    # ---------------------------------------------------------------- Gazebo callbacks
    def _gz_joint_state(self, msg):
        """Runs once per Gazebo physics step on a gz-transport thread: the leg motor / latch loop lives here, so it
        has no ROS timer jitter or message latency (a stiff pin spring is unstable with them)."""
        for j in msg.joint:
            if j.name in self.pos:
                self.pos[j.name] = float(j.axis1.position)
                self.vel[j.name] = float(j.axis1.velocity)
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        dt = t - self.sim_t if self.sim_t is not None else 0.0
        self.sim_t = t
        self.have_js = True
        if not (0.0 < dt < 0.05):
            return
        stamp_ros = self.stamp_ros
        for n in LEGS:
            j = "leg_%s_joint" % n
            c = self.cmd[n]
            out = self.hw[n].step(self.pos[j], self.vel[j], dt, c["sp"], c["enable"], c["latch"], powered=not self.estop)
            self.gz_pub["leg_" + n].publish(Double(data=float(out.force)))
            f = self.fb[n]
            f.position, f.velocity, f.torque = self.pos[j], self.vel[j], float(out.torque)
            f.motor_enabled, f.latch_engaged, f.latch_jammed = bool(out.motor_enabled), bool(out.engaged), bool(out.jammed)
        w = np.zeros(4) if self.estop else np.clip(self.wcmd, -self.max_w, self.max_w) * self.sign
        for i, x in enumerate(WHEELS):
            self.gz_pub["wheel_" + x].publish(Double(data=float(w[i])))

    def _gz_odom(self, msg):
        self.odom_msg = msg

    def _on_body(self, b):
        self.loaded = [bool(b.load_n[0] > 1.0)] * 2 + [bool(b.load_n[1] > 1.0)] * 2

    # ---------------------------------------------------------------- ROS-facing publishing (50 Hz)
    def _tick(self):
        if not self.have_js:
            return
        now = self.get_clock().now()
        stamp = now.to_msg()
        self.stamp_ros = stamp
        for n in LEGS:
            f = self.fb[n]
            f.header.stamp = stamp
            self.pub_fb[n].publish(f)
        d = DriveState()
        d.header.stamp = stamp
        d.wheel_cmd = [float(v) for v in self.wcmd]
        d.wheel_vel = [float(self.vel["wheel_%s_joint" % x] * s) for x, s in zip(WHEELS, self.sign)]
        d.wheel_loaded = list(self.loaded)
        self.pub_drive.publish(d)
        js = JointState()
        js.header.stamp = stamp
        js.name = list(self.names)
        js.position = [self.pos[k] for k in self.names]
        js.velocity = [self.vel[k] for k in self.names]
        self.pub_js.publish(js)
        o = self.odom_msg
        if o is not None:
            r = Odometry()
            r.header.stamp, r.header.frame_id, r.child_frame_id = stamp, "odom", "base_link"
            p, q, t = o.pose.position, o.pose.orientation, o.twist.linear
            r.pose.pose.position.x, r.pose.pose.position.y, r.pose.pose.position.z = p.x, p.y, p.z
            r.pose.pose.orientation.x, r.pose.pose.orientation.y = q.x, q.y
            r.pose.pose.orientation.z, r.pose.pose.orientation.w = q.z, q.w
            r.twist.twist.linear.x, r.twist.twist.linear.y, r.twist.twist.linear.z = t.x, t.y, t.z
            self.pub_odom.publish(r)


def main(args=None):
    rclpy.init(args=args)
    node = GzHwBridge()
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
