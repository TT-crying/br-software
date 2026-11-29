"""Leg manager: sequencing for the two leg units (M3508 P19 rack-and-pinion + JF-1039B latch pin).

Why this exists (design-review C5): the solenoid cannot pull a loaded pin, and at u < 0 the pin hits the
pillar wall. So every move is:

   IDLE (pinned) -> HOLDING   motor enabled, holding the current position so IT carries the load
                 -> UNLATCHING solenoid pulls the pin
                 -> MOVING    trapezoidal trajectory to the target (setpoints sent at 50 Hz)
                 -> LATCHING  only if the target is a latch hole (0 / 200 / 305 mm): pin drops in
                 -> IDLE      after a delay the motor is relaxed; the pin carries the weight

Targets that are not a hole (the climb plan uses 70, 130, 220, 280 mm ...) leave the motor holding the
load for as long as it lasts: watch the torque (rated 3 N.m) and temperature on the real robot.

  sub  /br/leg/<n>/target          std_msgs/Float32   m
  sub  /br/hw/leg/<n>/feedback     br_interfaces/LegHw
  sub  /br/estop                   std_msgs/Bool      (falling edge clears faults)
  sub  /br/speed_scale             std_msgs/Float32
  pub  /br/hw/leg/<n>/{position_cmd,motor_enable,latch_cmd}
  pub  /br/leg/<n>/state           br_interfaces/LegState
  srv  /br/leg/clear_fault         std_srvs/Trigger
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger

from br_common.params import load_robot
from br_interfaces.msg import LegHw, LegState

IDLE, HOLDING, UNLATCHING, MOVING, LATCHING, FAULT, UNPOWERED = range(7)
PHASE_NAMES = ["IDLE", "HOLDING", "UNLATCHING", "MOVING", "LATCHING", "FAULT", "UNPOWERED"]


class LegCtl:
    def __init__(self, name):
        self.name = name
        self.target = 0.0
        self.sp = 0.0
        self.sv = 0.0
        self.phase = IDLE
        self.t_phase = 0.0
        self.fb = LegHw()
        self.fb_ok = False
        self.fault = ""
        self.warned = ""
        self.settled_t = 0.0
        self.motor_en = False
        self.latch_cmd = True
        self.relax_t = 0.0
        self.over_t = 0.0


class LegManager(Node):
    RATE = 50.0

    def __init__(self):
        super().__init__("leg_manager")
        cfg = load_robot()
        self.lp = cfg["robot"]["legs"]
        self.lo, self.hi = self.lp["stroke"]
        self.scale = 1.0
        self.estop = False
        self.legs = {n: LegCtl(n) for n in ("front", "rear")}
        self.pub_pos, self.pub_en, self.pub_latch, self.pub_state = {}, {}, {}, {}
        for n, L in self.legs.items():
            self.create_subscription(Float32, "/br/leg/%s/target" % n, lambda m, L=L: self._on_target(L, m.data), 5)
            self.create_subscription(LegHw, "/br/hw/leg/%s/feedback" % n, lambda m, L=L: self._on_fb(L, m), 10)
            self.pub_pos[n] = self.create_publisher(Float32, "/br/hw/leg/%s/position_cmd" % n, 10)
            self.pub_en[n] = self.create_publisher(Bool, "/br/hw/leg/%s/motor_enable" % n, 10)
            self.pub_latch[n] = self.create_publisher(Bool, "/br/hw/leg/%s/latch_cmd" % n, 10)
            self.pub_state[n] = self.create_publisher(LegState, "/br/leg/%s/state" % n, 10)
        self.create_subscription(Bool, "/br/estop", self._on_estop, 5)
        self.create_subscription(Float32, "/br/speed_scale", lambda m: setattr(self, "scale", max(0.05, min(1.5, float(m.data)))), 5)
        self.create_service(Trigger, "/br/leg/clear_fault", self._on_clear)
        self.create_timer(1.0 / self.RATE, self._tick)
        self.get_logger().info("leg_manager ready: stroke %.0f..%.0f mm, latch holes %s mm, rated %.1f N.m"
                               % (self.lo * 1e3, self.hi * 1e3, [int(s * 1e3) for s in self.lp["latch_slots"]],
                                  self.lp["torque_rated"]))

    # ------------------------------------------------------------------ inputs
    def _on_fb(self, L, m):
        L.fb, L.fb_ok = m, True
        if not hasattr(L, "init_done"):
            L.init_done = True
            hole = min(self.lp["latch_slots"], key=lambda h: abs(h - m.position))
            L.sp = L.target = float(hole if (m.latch_engaged and abs(hole - m.position) < 0.01) else m.position)

    def _on_target(self, L, v):
        v = float(v)
        if math.isnan(v):
            return
        clamped = max(self.lo, min(self.hi, v))
        if abs(clamped - v) > 1e-4:
            self.get_logger().warn("%s leg target %.0f mm clamped to the stroke (%.0f..%.0f mm)"
                                   % (L.name, v * 1e3, self.lo * 1e3, self.hi * 1e3))
        L.target = clamped

    def _on_estop(self, m):
        was, self.estop = self.estop, bool(m.data)
        if was and not self.estop:
            self._clear_faults()

    def _on_clear(self, _req, res):
        self._clear_faults()
        res.success, res.message = True, "faults cleared"
        return res

    def _clear_faults(self):
        for L in self.legs.values():
            if L.fb_ok:
                L.sp = L.target = L.fb.position
            L.sv, L.fault, L.phase, L.t_phase = 0.0, "", IDLE, 0.0
            L.relax_t = 0.0

    # ------------------------------------------------------------------ state machine
    def _set(self, L, phase, now):
        L.phase, L.t_phase = phase, now

    def _slot_of(self, x):
        for i, s in enumerate(self.lp["latch_slots"]):
            if abs(x - s) <= self.lp["latch_tol"]:
                return i
        return -1

    def _trajectory(self, L, dt):
        vmax = self.lp["max_speed"] * self.scale
        amax = self.lp["max_accel"] * self.scale
        err = L.target - L.sp
        vdes = math.copysign(min(vmax, math.sqrt(2.0 * amax * abs(err))), err)
        dv = max(-amax * dt, min(amax * dt, vdes - L.sv))
        L.sv += dv
        L.sp += L.sv * dt
        # settle test scales with the speed step per tick (a fixed 0.02 m/s chatters once amax * dt exceeds it)
        if abs(L.target - L.sp) < 3e-4 and abs(L.sv) < max(0.02, 1.5 * amax * dt):
            L.sp, L.sv = L.target, 0.0
            return True
        return False

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 1.0 / self.RATE
        for n, L in self.legs.items():
            if not L.fb_ok:
                continue
            self._update(L, now, dt)
            self._send(L)
            self._publish(L)

    def _update(self, L, now, dt):
        fb = L.fb
        if self.estop:
            if L.phase != UNPOWERED:
                self._set(L, UNPOWERED, now)
            L.sp, L.sv = fb.position, 0.0
            L.motor_en, L.latch_cmd = False, True       # power is cut anyway; the spring pin drops into a hole
            return
        if L.phase == UNPOWERED:
            self._clear_faults()

        # torque protection
        over = abs(fb.torque) > self.lp["torque_fault"] and fb.motor_enabled
        L.over_t = (L.over_t + dt) if over else 0.0          # debounce: a single current spike must not abort a climb
        if L.phase != FAULT and L.over_t >= 0.08:
            L.fault = "motor torque %.1f N.m over the %.1f N.m limit for 80 ms" % (abs(fb.torque), self.lp["torque_fault"])
            L.sp, L.sv, L.target = fb.position, 0.0, fb.position
            self._set(L, FAULT, now)
            self.get_logger().error("%s leg FAULT: %s" % (L.name, L.fault))
        if L.phase == FAULT:
            L.motor_en = True            # hold where we are; clear the fault (e-stop cycle or /br/leg/clear_fault) to resume
            return

        # Where the leg IS: while the pin holds it, the hole it sits in (a leg that sags a few mm into its pin right after power-up
        # is already at that hole; releasing the pin to "correct" it would hand the whole weight to the motor for nothing).
        at = fb.position
        if fb.latch_engaged:
            hole = min(self.lp["latch_slots"], key=lambda s: abs(s - fb.position))
            if abs(hole - fb.position) <= 0.02:
                at = hole
        want_move = abs(L.target - L.sp) > 5e-4 or (L.phase == IDLE and abs(L.target - fb.position) > 2e-3)

        if L.phase == IDLE:
            if want_move:
                L.relax_t = 0.0
                if fb.latch_engaged:
                    L.sp, L.sv, L.motor_en = fb.position, 0.0, True    # motor takes the load first
                    self._set(L, HOLDING, now)
                else:
                    L.motor_en = True
                    self._set(L, MOVING, now)
            else:
                # latched and idle: after a moment let the pin carry the weight and rest the motor
                if fb.latch_engaged and L.motor_en:
                    L.relax_t += dt
                    if L.relax_t > 0.5:
                        L.motor_en = False
                elif not fb.latch_engaged:
                    L.motor_en = True          # not pinned: the motor must keep holding the leg
                L.latch_cmd = True if fb.latch_engaged else L.latch_cmd
            return

        if L.phase == HOLDING:
            L.motor_en, L.sp = True, fb.position
            if now - L.t_phase >= self.lp["hold_time"]:
                L.latch_cmd = False
                self._set(L, UNLATCHING, now)
            return

        if L.phase == UNLATCHING:
            L.motor_en, L.latch_cmd = True, False
            if not fb.latch_engaged:
                self._set(L, MOVING, now)
            elif now - L.t_phase > 1.0:
                L.fault = "latch pin did not release%s" % (" (jammed: pin is loaded)" if fb.latch_jammed else "")
                self._set(L, FAULT, now)
                self.get_logger().error("%s leg FAULT: %s" % (L.name, L.fault))
            return

        if L.phase == MOVING:
            L.motor_en, L.latch_cmd = True, False
            if self._trajectory(L, dt) and abs(fb.position - L.target) < 1e-3:
                L.settled_t += dt
                if L.settled_t > 0.04:
                    L.settled_t = 0.0
                    if self._slot_of(L.target) >= 0:
                        L.latch_cmd = True
                        self._set(L, LATCHING, now)
                    else:
                        self._set(L, IDLE, now)      # motor keeps holding: the target is not a latch hole
            else:
                L.settled_t = 0.0
            return

        if L.phase == LATCHING:
            L.motor_en, L.latch_cmd = True, True
            if fb.latch_engaged:
                self._set(L, IDLE, now)
            elif now - L.t_phase > 0.6:
                self.get_logger().warn("%s leg: latch pin missed the hole at %.0f mm; the motor keeps holding"
                                       % (L.name, L.target * 1e3))
                self._set(L, IDLE, now)

    def _send(self, L):
        n = L.name
        self.pub_pos[n].publish(Float32(data=float(L.sp)))
        self.pub_en[n].publish(Bool(data=bool(L.motor_en)))
        self.pub_latch[n].publish(Bool(data=bool(L.latch_cmd)))

    def _publish(self, L):
        fb = L.fb
        s = LegState()
        s.header.stamp = self.get_clock().now().to_msg()
        s.name = L.name
        s.position, s.target, s.velocity = float(fb.position), float(L.target), float(fb.velocity)
        s.torque, s.torque_rated = float(fb.torque), float(self.lp["torque_rated"])
        s.phase = L.phase
        s.latch_engaged = bool(fb.latch_engaged)
        s.latch_slot = self._slot_of(fb.position) if fb.latch_engaged else -1
        s.motor_enabled = bool(fb.motor_enabled)
        s.at_target = bool(L.phase == IDLE and abs(fb.position - L.target) < 1.5e-3)
        s.fault = L.fault
        self.pub_state[L.name].publish(s)


def main(args=None):
    rclpy.init(args=args)
    node = LegManager()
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
