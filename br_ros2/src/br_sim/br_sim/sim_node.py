"""br_sim: stands in for the robot hardware (STM32 + motor drivers + sensors) and the field.

Hardware-facing topics (the real CAN / STM32 bridge node must provide the same ones):
  sub  /br/wheel_cmd                      Float32MultiArray  4 x rad/s   FL FR RL RR
  sub  /br/hw/leg/<front|rear>/position_cmd   Float32        m, leg extension setpoint
  sub  /br/hw/leg/<front|rear>/motor_enable   Bool
  sub  /br/hw/leg/<front|rear>/latch_cmd      Bool           true = let the spring pin engage, false = pull it out
  sub  /br/estop                          Bool
  pub  /br/wheel_state                    br_interfaces/DriveState
  pub  /br/hw/leg/<n>/feedback            br_interfaces/LegHw
  pub  /br/tof/front                      sensor_msgs/Range
  pub  /joint_states                      sensor_msgs/JointState

Truth topics (on the robot these come from a state estimator):
  pub  /br/body_state                     br_interfaces/BodyState
  pub  TF base_footprint -> base_link     z = body height H
  pub  /br/field_markers                  visualization_msgs/MarkerArray (latched)
Sim control:
  srv  /br/sim/reset                      std_srvs/Trigger
  sub  /br/sim/scenario                   std_msgs/String   (step_300 | stairs_4x150 | flat) also resets
"""
import math
import random

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Range
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from br_common.kinematics import Mecanum
from br_common.params import load_robot, terrain_risers
from br_common.physics import BodyModel, G, make_terrain
from br_interfaces.msg import BodyState, DriveState, LegHw

LEGS = ("front", "rear")
WHEEL_NAMES = ("fl", "fr", "rl", "rr")


class Leg:
    """One leg unit: M3508 + rack/pinion + spring-loaded latch pin."""

    def __init__(self, slots, stroke):
        self.u = 0.0
        self.v = 0.0
        self.a = 0.0
        self.sp = 0.0
        self.enable = False
        self.latch_cmd = True
        self.engaged = True            # starts standing, pinned at slot 0
        self.jammed = False
        self.torque = 0.0
        self.timer = 0.0
        self.pending = None            # "engage" | "release" in progress
        self.slots = slots
        self.stroke = stroke

    def nearest_slot(self):
        return min(self.slots, key=lambda s: abs(s - self.u))


class SimNode(Node):
    DT = 0.01

    def __init__(self):
        super().__init__("br_sim")
        self.declare_parameter("scenario", "")
        self.declare_parameter("tof_noise", True)
        self.cfg = load_robot()
        rb = self.cfg["robot"]
        w = rb["wheels"]
        self.kin = Mecanum(w["radius"], w["x_front"], w["y_half"], w["sign"])
        self.wp = w
        self.lp = rb["legs"]
        self.tof_cfg = rb["tof_front"]
        scen = self.get_parameter("scenario").value or self.cfg["terrain"]["scenario"]
        self._set_scenario(scen)

        self.legs = {n: Leg(self.lp["latch_slots"], self.lp["stroke"]) for n in LEGS}
        self.w = np.zeros(4)
        self.wangle = np.zeros(4)
        self.wcmd = np.zeros(4)
        self.estop = False
        self.D = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.blocked = False
        self.blocked_by = ""
        self.st = self.model.settle(self.D, self._u())
        self._tick_n = 0
        self._last = self.get_clock().now()

        self.tf = TransformBroadcaster(self)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Float32MultiArray, "/br/wheel_cmd", self._on_wheel_cmd, 5)
        self.create_subscription(Bool, "/br/estop", self._on_estop, 5)
        self.create_subscription(String, "/br/sim/scenario", self._on_scenario, 5)
        for n in LEGS:
            self.create_subscription(Float32, "/br/hw/leg/%s/position_cmd" % n,
                                     lambda m, n=n: setattr(self.legs[n], "sp", float(m.data)), 5)
            self.create_subscription(Bool, "/br/hw/leg/%s/motor_enable" % n,
                                     lambda m, n=n: setattr(self.legs[n], "enable", bool(m.data)), 5)
            self.create_subscription(Bool, "/br/hw/leg/%s/latch_cmd" % n,
                                     lambda m, n=n: self._on_latch(n, bool(m.data)), 5)
        self.pub_drive = self.create_publisher(DriveState, "/br/wheel_state", 10)
        self.pub_body = self.create_publisher(BodyState, "/br/body_state", 10)
        self.pub_hw = {n: self.create_publisher(LegHw, "/br/hw/leg/%s/feedback" % n, 10) for n in LEGS}
        self.pub_tof = self.create_publisher(Range, "/br/tof/front", sensor_qos)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_markers = self.create_publisher(
            MarkerArray, "/br/field_markers",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_reset = self.create_publisher(Empty, "/br/sim/reset_event", 5)
        self.create_service(Trigger, "/br/sim/reset", self._on_reset)
        self._publish_markers()
        self.create_timer(self.DT, self._tick)
        self.get_logger().info("br_sim up: scenario '%s', %d risers" % (self.scenario, len(self.terrain.risers)))

    # ---------------------------------------------------------------- setup
    def _set_scenario(self, name):
        self.scenario = name
        self.terrain = make_terrain(self.cfg, name)
        self.model = BodyModel(self.cfg, self.terrain)

    def _u(self):
        return {n: self.legs[n].u for n in LEGS}

    def _reset_state(self):
        for n in LEGS:
            self.legs[n] = Leg(self.lp["latch_slots"], self.lp["stroke"])
        self.w[:] = 0
        self.wcmd[:] = 0
        self.D = self.y = self.yaw = 0.0
        self.blocked = False
        self.blocked_by = ""
        self.estop = False
        self.st = self.model.settle(self.D, self._u())
        self.pub_reset.publish(Empty())

    def _on_reset(self, _req, res):
        self._reset_state()
        res.success = True
        res.message = "reset to the start pose, legs standing and latched"
        return res

    def _on_scenario(self, msg):
        try:
            self._set_scenario(msg.data)
        except KeyError as e:
            self.get_logger().error(str(e))
            return
        self._reset_state()
        self._publish_markers()
        self.get_logger().info("scenario -> %s" % msg.data)

    # ---------------------------------------------------------------- inputs
    def _on_wheel_cmd(self, msg):
        if len(msg.data) == 4:
            self.wcmd = np.asarray(msg.data, dtype=float)

    def _on_estop(self, msg):
        self.estop = bool(msg.data)

    def _on_latch(self, n, engage):
        leg = self.legs[n]
        if engage == leg.latch_cmd:        # the controller repeats its command at 50 Hz: only edges start the solenoid
            return
        leg.latch_cmd = engage
        leg.pending = "engage" if engage else "release"
        leg.timer = self.lp["latch_travel_s"]

    # ---------------------------------------------------------------- physics
    def _step_leg(self, n, leg, dt, load_n):
        lp = self.lp
        lo, hi = lp["stroke"]
        powered = not self.estop
        tol = lp["latch_tol"]
        r, eta = lp["pinion_radius"], lp["efficiency"]
        spring_engage = (not powered)      # power off: the spring pushes the pin in whenever it is over a hole
        u_old = leg.u

        # latch solenoid
        if leg.pending is not None:
            leg.timer -= dt
            if leg.timer <= 0:
                if leg.pending == "engage":
                    slot = leg.nearest_slot()
                    if abs(leg.u - slot) <= tol:
                        leg.engaged, leg.u = True, slot
                    leg.pending = None
                else:
                    pin_loaded = load_n > 15.0 and not (leg.enable and powered and abs(leg.sp - leg.u) < 0.0015)
                    if leg.engaged and pin_loaded:
                        leg.jammed = True           # the solenoid cannot pull a loaded pin (design review C5)
                        leg.timer = 0.05            # keeps trying
                    else:
                        leg.engaged, leg.jammed, leg.pending = False, False, None

        # motion
        v_prev, leg.v = leg.v, 0.0
        if leg.engaged:
            stall = powered and leg.enable and abs(leg.sp - leg.u) > 0.003
            leg.torque = lp["torque_fault"] if stall else 0.0     # motor pulling against its own pin
        elif powered and leg.enable:
            err = leg.sp - leg.u
            v = max(-0.8, min(0.8, err / 0.03))
            leg.u = max(lo, min(hi, leg.u + v * dt))
            v_new = (leg.u - u_old) / dt
            leg.a += ((v_new - v_prev) / dt - leg.a) * min(1.0, dt / 0.10)   # low-pass: rotor inertia + current loop
            leg.v = v_new
            m_eff = load_n / G + lp["unit_mass"]                  # what the pinion has to accelerate
            leg.torque = (load_n + m_eff * leg.a) * r / eta
        else:
            leg.torque = 0.0
            if load_n > 15.0:                        # unpowered / disabled and unpinned: the leg collapses under load
                leg.u = max(lo, leg.u - lp["unpowered_drop_speed"] * dt)
                leg.v = (leg.u - u_old) / dt
            # spring pin catches the next hole it passes
            if spring_engage or leg.latch_cmd:
                for s in leg.slots:
                    if (u_old - s) * (leg.u - s) <= 0 and abs(u_old - leg.u) > 0 and not leg.engaged:
                        leg.u, leg.engaged, leg.v = s, True, 0.0
                        break

    def _tick(self):
        now = self.get_clock().now()
        dt = min(0.05, max(1e-3, (now - self._last).nanoseconds * 1e-9))
        self._last = now
        self._tick_n += 1
        mx = self.wp["max_rad_s"]

        # wheels (PG45 + Cytron driver, first-order speed loop)
        cmd = np.zeros(4) if self.estop else np.clip(self.wcmd, -mx, mx)
        self.w += (cmd - self.w) * (1.0 - math.exp(-dt / self.wp["motor_tau"]))
        self.wangle = (self.wangle + self.w * dt) % (2 * math.pi)

        # legs, loaded by the weight on their wheel pair from the previous step
        loads = self.model.leg_load(self.st)
        for n in LEGS:
            self._step_leg(n, self.legs[n], dt, loads[n])

        # drive: only wheels that carry weight push the robot
        loaded = [self.st.load_n["FW"] > 1.0, self.st.load_n["FW"] > 1.0,
                  self.st.load_n["RW"] > 1.0, self.st.load_n["RW"] > 1.0]
        vx, vy, wz = self.kin.forward(self.w, loaded)
        u = self._u()
        D_new = self.D + (vx * math.cos(self.yaw) - vy * math.sin(self.yaw)) * dt
        # driving cannot lift the body: if the new x would need a higher rest height than the SAME leg
        # positions give at the current x, the chassis / a wheel has run into the terrain
        if self.terrain.has_slope:
            # on a ramp the body rises as it advances: that is fine up to a slope of 0.6 (31 deg); a wall is not
            tent = self.model.settle(D_new, u)
            hit = (not tent.valid) or tent.height > self.st.height + 0.6 * abs(D_new - self.D) + 0.012
            who = "terrain (no rest pose)" if not tent.valid else "a wall"
        else:
            base_h = self.model.settle(self.D, u).height
            tent = self.model.settle(D_new, u)
            hit = tent.height > base_h + 0.002
            who = max(tent.bounds, key=tent.bounds.get) if hit else ""
        if hit:
            self.blocked, self.blocked_by = True, who
            self.st = self.model.settle(self.D, u)
        else:
            self.blocked, self.blocked_by = False, ""
            self.D = D_new
            self.y += (vx * math.sin(self.yaw) + vy * math.cos(self.yaw)) * dt
            self.st = tent if self.terrain.has_slope else self.model.settle(self.D, u)
        self.yaw += wz * dt

        if self._tick_n % 2 == 0:
            self._publish(now)
        if self._tick_n % 5 == 0:
            self._publish_tof(now)

    # ---------------------------------------------------------------- outputs
    def _publish(self, now):
        stamp = now.to_msg()
        st = self.st
        d = DriveState()
        d.header.stamp = stamp
        d.wheel_cmd = [float(v) for v in self.wcmd]
        d.wheel_vel = [float(v) for v in self.w]
        d.wheel_loaded = [st.load_n["FW"] > 1.0] * 2 + [st.load_n["RW"] > 1.0] * 2
        self.pub_drive.publish(d)

        b = BodyState()
        b.header.stamp = stamp
        b.header.frame_id = "odom"
        b.x, b.y, b.yaw = float(self.D), float(self.y), float(self.yaw)
        b.height = float(st.height)
        b.pitch = float(st.pitch)
        b.terrain_height = float(st.terrain_under)
        b.loaded = list(st.loaded)
        b.load_n = [float(st.load_n[k]) for k in ("FW", "RW", "FC", "RC")]
        b.com_x = float(st.com_x)
        b.margin_front, b.margin_rear = float(st.margin_front), float(st.margin_rear)
        b.stable = bool(st.stable)
        b.clearance_min = float(st.clearance_min)
        b.clearance_part = st.clearance_part
        b.blocked = bool(self.blocked)
        b.blocked_by = self.blocked_by
        self.pub_body.publish(b)

        for n in LEGS:
            L = self.legs[n]
            m = LegHw()
            m.header.stamp = stamp
            m.position, m.velocity, m.torque = float(L.u), float(L.v), float(L.torque)
            m.motor_enabled = bool(L.enable and not self.estop)
            m.latch_engaged, m.latch_jammed = bool(L.engaged), bool(L.jammed)
            self.pub_hw[n].publish(m)

        js = JointState()
        js.header.stamp = stamp
        js.name = ["leg_front_joint", "leg_rear_joint"] + ["wheel_%s_joint" % n for n in WHEEL_NAMES]
        js.position = [float(self.legs["front"].u), float(self.legs["rear"].u)] + [float(a) for a in self.wangle]
        js.velocity = [float(self.legs["front"].v), float(self.legs["rear"].v)] + [float(v) for v in self.w]
        self.pub_js.publish(js)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "base_footprint"
        t.child_frame_id = "base_link"
        t.transform.translation.z = float(st.height)
        t.transform.rotation.y = -math.sin(st.pitch / 2.0)     # nose up = rotation about +y by -pitch
        t.transform.rotation.w = math.cos(st.pitch / 2.0)
        self.tf.sendTransform(t)

    def _publish_tof(self, now):
        c = self.tof_cfg
        th = self.st.pitch
        xw = self.D + c["x"] * math.cos(th) - c["z"] * math.sin(th)
        zw = self.st.height + c["x"] * math.sin(th) + c["z"] * math.cos(th)
        dist = self.terrain.ray_forward(xw, zw)         # horizontal beam
        m = Range()
        m.header.stamp = now.to_msg()
        m.header.frame_id = "tof_front"
        m.radiation_type = Range.INFRARED
        m.field_of_view = 0.47
        m.min_range, m.max_range = 0.04, float(c["max_range"])
        if dist > c["max_range"]:
            m.range = float("inf")
        else:
            noise = random.gauss(0.0, c["noise_sigma"]) if self.get_parameter("tof_noise").value else 0.0
            m.range = float(max(m.min_range, dist + noise))
        self.pub_tof.publish(m)

    def _publish_markers(self):
        ma = MarkerArray()
        W = float(self.cfg["terrain"]["field_width"])
        if self.terrain.has_slope:
            for i, ((xa, za), (xb, zb)) in enumerate(zip(self.terrain.pts[:-1], self.terrain.pts[1:])):
                if xb - xa < 1e-9:
                    continue
                m = Marker()
                m.header.frame_id = "odom"
                m.ns, m.id, m.type, m.action = "field", i, Marker.CUBE, Marker.ADD
                length = math.hypot(xb - xa, zb - za)
                ang = -math.atan2(zb - za, xb - xa)                # rotation about +y: rising segment = negative angle
                m.pose.position.x, m.pose.position.z = (xa + xb) / 2.0, (za + zb) / 2.0 - 0.01
                m.pose.orientation.y, m.pose.orientation.w = math.sin(ang / 2.0), math.cos(ang / 2.0)
                m.scale.x, m.scale.y, m.scale.z = length, W, 0.02
                m.color.r, m.color.g, m.color.b, m.color.a = 0.5, 0.6, 0.75, 0.95
                ma.markers.append(m)
            clear = Marker()
            clear.header.frame_id = "odom"
            clear.ns, clear.id, clear.action = "field", 99, Marker.DELETEALL
            self.pub_markers.publish(MarkerArray(markers=[clear]))
            self.pub_markers.publish(ma)
            return
        edges = [(-1.5, self.terrain.h0)] + [(x, h) for x, h in self.terrain.risers]
        for i, (x0, h) in enumerate(edges):
            x1 = edges[i + 1][0] if i + 1 < len(edges) else x0 + 1.6
            m = Marker()
            m.header.frame_id = "odom"
            m.ns, m.id = "field", i
            m.type, m.action = Marker.CUBE, Marker.ADD
            m.pose.position.x = (x0 + x1) / 2.0
            m.pose.position.z = (h - 0.01) / 2.0 if h > 0 else -0.005
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = x1 - x0, W, max(h + 0.01, 0.01)
            shade = 0.45 + 0.12 * i
            m.color.r, m.color.g, m.color.b, m.color.a = shade * 0.8, shade * 0.9, shade, 0.9
            ma.markers.append(m)
        clear = Marker()
        clear.header.frame_id = "odom"
        clear.ns, clear.id, clear.action = "field", 99, Marker.DELETEALL
        self.pub_markers.publish(MarkerArray(markers=[clear]))
        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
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
