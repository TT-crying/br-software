"""Climb sequencer: executes a stored plan (plans/<name>.yaml, made by br_climb.planner).

  action /br/climb               br_interfaces/action/Climb   {plan, speed_scale}
  pub    /br/climb_status        br_interfaces/ClimbStatus    (10 Hz, always)
  pub    /br/climb/cmd_vel       geometry_msgs/Twist          drive commands (beat /cmd_vel in mecanum_drive)
  pub    /br/leg/<n>/target      std_msgs/Float32             leg targets for leg_manager
  pub    /br/speed_scale         std_msgs/Float32

Each plan op sets leg targets and/or drives to a chassis position, waits for it, then VERIFIES which
supports really carry the weight (br/body_state) against what the plan expects. Any hazard aborts the
climb: drive stops, legs hold where they are (they never retract on their own), the status says why.

Position along the terrain comes from odometry, calibrated once at the start by the front ToF sensor
measuring the distance to the first riser (the plan was computed from a known start distance).
"""
import math
import os
import statistics
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32

from br_common.params import load_robot
from br_common.physics import BodyModel, Terrain
from br_interfaces.action import Climb
from br_interfaces.msg import BodyState, ClimbStatus, LegState

LEGS = ("front", "rear")


class Abort(Exception):
    pass


class Canceled(Exception):
    pass


def find_plan(name, plan_dir=""):
    cands = []
    if plan_dir:
        cands.append(os.path.join(plan_dir, name + ".yaml"))
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(os.path.join(get_package_share_directory("br_climb"), "plans", name + ".yaml"))
    except Exception:
        pass
    cands.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "plans", name + ".yaml"))
    for c in cands:
        if os.path.exists(c):
            return c
    raise FileNotFoundError("plan '%s' not found (looked in %s)" % (name, cands))


class ClimbManager(Node):
    def __init__(self):
        super().__init__("climb_manager")
        self.declare_parameter("plan_dir", "")
        self.declare_parameter("verify_supports", True)
        self.declare_parameter("use_tof_align", True)
        self.declare_parameter("drive_speed", 0.50)       # m/s
        self.declare_parameter("drive_decel", 0.80)       # m/s^2: must stay well below what the wheels can brake (drive.max_linear_accel)
        self.declare_parameter("drive_tol", 0.003)        # m
        self.declare_parameter("drive_lead", 0.10)        # s: wheel-loop lag compensation
        self.declare_parameter("wheel_preload", 0.0)       # m: extra leg extension on loaded drive wheels so they really press down
        self.declare_parameter("drive_kp", 8.0)           # 1/s: position gain (stable while kp * wheel lag < 1)
        # Measure the distance driven from the estimator's chassis position (/br/body_state: Gazebo's real pose in the simulator,
        # odometry corrected by the ToF on the robot) instead of from the wheels. Wheels slip on a ramp, so wheel odometry over-reads
        # (up to 0.4 m short on the real chassis), and the climb stopped short of the platform and then slid back down it.
        self.declare_parameter("use_body_pose", True)
        self.cfg = load_robot()
        self.lp = self.cfg["robot"]["legs"]
        self.tof_cfg = self.cfg["robot"]["tof_front"]
        # Sensor subscriptions (~150 msgs/s) run on their own node + single-threaded executor thread: on rclpy's
        # MultiThreadedExecutor they burned a full CPU core. Only the blocking action server uses the multi-threaded
        # executor, so cancel requests are still served while a climb runs.
        self.cb_action = ReentrantCallbackGroup()
        self.io = rclpy.create_node("climb_manager_io")
        self.io_ex = rclpy.executors.SingleThreadedExecutor()
        self.io_ex.add_node(self.io)       # the thread is started at the END of __init__: attaching subscriptions to a
                                           # node that is already spinning crashes rclpy's wait set

        self.odom_x = 0.0
        self.odom_vx = 0.0
        self.odom_raw = (0.0, 0.0, 0.0)
        self.odom_ref = (0.0, 0.0, 0.0)      # odom pose at the start of the plan: origin and heading of the plan's x axis
        self.body = None
        self.body_t = 0.0
        self.body_ref = (0.0, 0.0, 0.0)      # body_state pose at the start of the plan: origin and heading of the plan's x axis
        self.body_x = 0.0                    # distance driven along that heading, from the chassis position
        self._use_body = False               # latched at plan start: measure from body_state (True) or wheel odometry (False)
        self.tof = []
        self.legs = {}
        self.estop = False
        self._blocked_t = self._unstable_t = None
        self.status = ClimbStatus(state="IDLE")
        self._busy = threading.Lock()
        self.last_target = {"front": 0.0, "rear": 0.0}
        self._model = None

        tof_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.io.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.io.create_subscription(BodyState, "/br/body_state", self._on_body, 10)
        self.io.create_subscription(Range, "/br/tof/front", self._on_tof, tof_qos)
        self.io.create_subscription(Bool, "/br/estop", lambda m: setattr(self, "estop", bool(m.data)), 5)
        for n in LEGS:
            self.io.create_subscription(LegState, "/br/leg/%s/state" % n,
                                        lambda m, n=n: self.legs.__setitem__(n, m), 10)
        self.pub_vel = self.create_publisher(Twist, "/br/climb/cmd_vel", 10)
        self.pub_scale = self.create_publisher(Float32, "/br/speed_scale", 5)
        self.pub_target = {n: self.create_publisher(Float32, "/br/leg/%s/target" % n, 10) for n in LEGS}
        self.pub_status = self.create_publisher(ClimbStatus, "/br/climb_status", 10)
        self.io.create_timer(0.1, self._publish_status)
        self.server = ActionServer(self, Climb, "/br/climb", execute_callback=self._execute,
                                   goal_callback=self._on_goal, cancel_callback=lambda gh: CancelResponse.ACCEPT,
                                   callback_group=self.cb_action)
        threading.Thread(target=self.io_ex.spin, daemon=True).start()
        self.get_logger().info("climb_manager ready; action /br/climb")

    # ------------------------------------------------------------------ inputs
    def _on_odom(self, m):
        # odom_x = distance travelled along the heading the robot had when the plan started (the plan's x axis), NOT the odom frame's x:
        # after a navigation turn the robot can face any way (in the arena it starts facing north and reaches the ramp facing south),
        # and with plain odom x a forward drive would count backwards and never reach its target.
        o = m.pose.pose
        q = o.orientation
        self.odom_raw = (o.position.x, o.position.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        rx, ry, ryaw = self.odom_ref
        self.odom_x = (o.position.x - rx) * math.cos(ryaw) + (o.position.y - ry) * math.sin(ryaw)
        self.odom_vx = m.twist.twist.linear.x

    def _on_body(self, m):
        self.body, self.body_t = m, time.monotonic()
        rx, ry, ryaw = self.body_ref
        self.body_x = (m.x - rx) * math.cos(ryaw) + (m.y - ry) * math.sin(ryaw)

    def _on_tof(self, m):
        if math.isfinite(m.range) and m.min_range <= m.range <= m.max_range:
            self.tof.append(m.range)
            self.tof = self.tof[-9:]
        else:
            self.tof = []

    def _on_goal(self, goal):
        if not self._busy.acquire(blocking=False):
            self.get_logger().warn("climb rejected: one is already running")
            return GoalResponse.REJECT
        self._busy.release()
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------ status
    def _set(self, **kw):
        for k, v in kw.items():
            setattr(self.status, k, v)

    def _publish_status(self):
        s = self.status
        if s.state == "RUNNING":
            s.elapsed = float(time.monotonic() - self._t0)
        s.header.stamp = self.get_clock().now().to_msg()
        self.pub_status.publish(s)

    # ------------------------------------------------------------------ helpers
    def _D(self):
        # the source is latched at plan start (_align): switching between two measurements that can differ by 0.4 m mid-drive
        # would make D jump. If body_state goes stale during a drive, _check aborts the climb.
        travelled = self.body_x if self._use_body else self.odom_x
        return self.start_D + (travelled - self.x0)

    def _check(self, gh):
        if gh.is_cancel_requested:
            raise Canceled()
        if self.estop:
            raise Abort("E-stop pressed")
        b = self.body
        if b is None or time.monotonic() - self.body_t > 0.5:
            raise Abort("no /br/body_state: the estimator or simulator is not running")
        now = time.monotonic()
        if b.blocked:      # wheels slip against the obstacle, so odometry is wrong from here on: stop at once
            raise Abort("drive blocked by the terrain (%s): the robot ran into the riser" % b.blocked_by)
        if not b.stable:
            self._unstable_t = self._unstable_t or now
            if now - self._unstable_t > 0.4:
                raise Abort("unstable: centre of mass is outside the loaded supports "
                            "(front margin %.0f mm, rear %.0f mm)" % (b.margin_front * 1e3, b.margin_rear * 1e3))
        else:
            self._unstable_t = None
        if b.clearance_min < 0.001:
            raise Abort("chassis part '%s' is touching the terrain" % b.clearance_part)
        for n in LEGS:
            st = self.legs.get(n)
            if st is None:
                raise Abort("no /br/leg/%s/state: leg_manager is not running" % n)
            if st.phase in (5, 6):
                raise Abort("%s leg %s: %s" % (n, "fault" if st.phase == 5 else "unpowered", st.fault))

    def _sleep_check(self, gh, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self._check(gh)
            time.sleep(0.02)

    def _stop_drive(self):
        self.pub_vel.publish(Twist())

    def _wait(self, gh, cond, timeout, what):
        end = time.monotonic() + timeout
        while not cond():
            self._check(gh)
            if time.monotonic() > end:
                raise Abort("timeout waiting for %s" % what)
            time.sleep(0.02)

    def _legs_done(self):
        for n in LEGS:
            st = self.legs.get(n)
            if st is None or not (st.phase == 0 and abs(st.position - self.last_target[n]) < 1.5e-3):
                return False
        return True

    def _with_preload(self, op):
        """A planned wheel sits exactly on its surface (zero force). If a rigid caster at the SAME end of the robot
        touches too, the caster takes all the weight and the wheel has no traction (it just spins). So during drive
        steps, press such a wheel down by `wheel_preload`."""
        pl = float(self.get_parameter("wheel_preload").value)
        legs = dict(op["legs"])
        if pl > 0.0 and op["op"] == "drive" and self._model is not None:
            st = self._model.settle(float(op["D"]), dict(legs))
            hi = self.lp["stroke"][1]
            if "FW" in st.loaded and "FC" in st.loaded:
                legs["front"] = min(hi, legs["front"] + pl)
            if "RW" in st.loaded and "RC" in st.loaded:
                legs["rear"] = min(hi, legs["rear"] + pl)
        return legs

    def _set_legs(self, targets):
        for n in LEGS:
            t = float(targets[n])
            if abs(t - self.last_target[n]) > 5e-4:
                self.last_target[n] = t
                self.pub_target[n].publish(Float32(data=t))

    def _drive_to(self, gh, D_target, vmax, what):
        """Move the chassis to the absolute position D_target (m along the terrain), using odometry.

        v = min(vmax, sqrt(2 a e), Kp e) with e = err - T * v_measured. The wheel speed loop lags by about
        T = 0.1 s, so without the lead term the robot overshoots by v * T (30-40 mm at 0.4 m/s)."""
        tol = self.get_parameter("drive_tol").value
        a = self.get_parameter("drive_decel").value
        kp = self.get_parameter("drive_kp").value
        t_end = time.monotonic() + abs(D_target - self._D()) / max(0.05, 0.4 * vmax) + 5.0
        settled = 0
        while True:
            self._check(gh)
            err = D_target - self._D()
            e_eff = err - self.get_parameter("drive_lead").value * self.odom_vx
            if abs(err) < tol and abs(self.odom_vx) < 0.03:
                settled += 1
                self.pub_vel.publish(Twist())
                if settled > 2:
                    break
            else:
                settled = 0
                v = 0.0
                if abs(err) >= tol or abs(e_eff) >= tol:
                    v = math.copysign(min(vmax, math.sqrt(2 * a * abs(e_eff)), kp * abs(e_eff)), e_eff)
                tw = Twist()
                tw.linear.x = v
                self.pub_vel.publish(tw)
            if time.monotonic() > t_end:
                self._stop_drive()
                raise Abort("timeout while driving (%s): %.0f mm short of the target" % (what, err * 1e3))
            time.sleep(0.02)
        self._stop_drive()

    # ------------------------------------------------------------------ the plan
    def _preflight(self, gh, plan):
        self._check(gh)
        self._set(phase="pre-flight: legs to the standing pose")
        self._set_legs({"front": 0.0, "rear": 0.0})
        self._wait(gh, self._legs_done, 12.0, "legs to reach the standing pose")

    def _align(self, gh, plan):
        """Localise the chassis against the first riser. Plan drive targets are absolute positions along the
        terrain, so knowing where we are is all that is needed (no corrective move)."""
        self.start_D = float(plan["start_D"])
        self.odom_ref = self.odom_raw                   # the plan's x axis = where the robot is facing now
        self.odom_x = 0.0
        self._use_body = bool(self.get_parameter("use_body_pose").value) and self.body is not None \
            and time.monotonic() - self.body_t < 0.5
        if self._use_body:
            self.body_ref = (self.body.x, self.body.y, self.body.yaw)
        self.body_x = 0.0
        self.x0 = 0.0
        risers = plan["terrain"]
        if not self.get_parameter("use_tof_align").value or not risers:
            return
        self._set(phase="locating the riser with the front ToF sensor")
        self._sleep_check(gh, 0.6)
        if len(self.tof) < 3:
            self.get_logger().warn("no ToF reading: assuming the robot is at the plan start pose D=%.3f m" % self.start_D)
            return
        d = statistics.median(self.tof)
        D_now = risers[0][0] - self.tof_cfg["x"] - d
        self.get_logger().info("ToF %.3f m -> chassis is %+.0f mm from the plan start pose" % (d, (D_now - self.start_D) * 1e3))
        if not (-1.5 <= D_now <= self.start_D + 0.05):
            raise Abort("start position out of range: ToF says the chassis is at D=%.2f m (plan starts at %.2f m, "
                        "needs to be between -1.5 and %.2f m)" % (D_now, self.start_D, self.start_D + 0.05))
        self.start_D = D_now

    def _verify(self, gh, op, timeout=1.2):
        want = set(op["loaded"])
        wheels = {"FW", "RW"}
        end = time.monotonic() + timeout
        while True:
            self._check(gh)
            got = set(self.body.loaded)
            # casters may touch without carrying load; wheels must match exactly
            casters_ok = (want - wheels) <= got or self.get_parameter("wheel_preload").value > 0.0
            if casters_ok and (got & wheels) == (want & wheels):
                return
            if time.monotonic() > end:
                raise Abort("plan expects supports %s loaded but the robot reports %s"
                            % ("+".join(sorted(want)), "+".join(sorted(got)) or "none"))
            time.sleep(0.03)

    def _execute(self, gh):
        goal = gh.request
        result = Climb.Result()
        self._busy.acquire()
        self._t0 = time.monotonic()
        scale = goal.speed_scale if goal.speed_scale > 0 else 1.0
        scale = max(0.1, min(1.5, scale))
        speed = self.get_parameter("drive_speed").value * scale
        self._blocked_t = self._unstable_t = None
        try:
            plan = yaml.safe_load(open(find_plan(goal.plan, self.get_parameter("plan_dir").value), encoding="utf-8"))
            ops = plan["ops"]
            total = len(ops)
            self._model = BodyModel(self.cfg, Terrain([tuple(r) for r in plan["terrain"]]))
            self._set(state="RUNNING", plan=goal.plan, phase="starting", step=0, total=total, progress=0.0,
                      estimated_total=float(plan.get("est_time_s", 0.0)), expected_loaded=[], message="")
            self.get_logger().info("climb '%s' started: %d steps, plan estimate %.1f s, speed x%.2f"
                                   % (goal.plan, total, plan.get("est_time_s", 0), scale))
            self.pub_scale.publish(Float32(data=float(scale)))
            self._preflight(gh, plan)
            self._align(gh, plan)
            for i, op in enumerate(ops):
                label = "%d/%d  %s" % (i + 1, total, op.get("note", op["op"]))
                self._set(step=i + 1, phase=label, progress=i / total, expected_loaded=list(op["loaded"]))
                gh.publish_feedback(Climb.Feedback(state="RUNNING", phase=label, step=i + 1, total=total,
                                                   progress=i / total))
                self.get_logger().info(label)
                if op.get("precheck"):          # e.g. the casters must really carry weight before a wheel is lifted
                    self._verify(gh, {"loaded": op["precheck"]}, timeout=0.5)
                self._set_legs(self._with_preload(op))
                if op["op"] == "drive":
                    self._drive_to(gh, float(op["D"]), speed, label)
                self._wait(gh, self._legs_done, 15.0, "legs (%s)" % label)
                self._sleep_check(gh, 0.03)
                if self.get_parameter("verify_supports").value and plan.get("verify", True):
                    self._verify(gh, op)
            dur = time.monotonic() - self._t0
            self._stop_drive()
            self._set(state="DONE", phase="done", progress=1.0, message="climb finished in %.1f s" % dur,
                      expected_loaded=[])
            self.get_logger().info("climb '%s' DONE in %.1f s (plan estimate %.1f s)"
                                   % (goal.plan, dur, plan.get("est_time_s", 0)))
            gh.succeed()
            result.success, result.message, result.duration = True, self.status.message, float(dur)
        except Canceled:
            self._abort_cleanup("CANCELED", "canceled by the operator")
            gh.canceled()
            result.success, result.message = False, "canceled"
        except Exception as e:      # Abort, a missing plan, or a bug: always leave the robot safe and the goal finished
            msg = str(e) if isinstance(e, (Abort, FileNotFoundError, KeyError)) else "internal error: %r" % e
            self._abort_cleanup("FAILED", msg)
            gh.abort()
            result.success, result.message = False, msg
        finally:
            result.duration = float(time.monotonic() - self._t0)
            self.pub_scale.publish(Float32(data=1.0))
            self._busy.release()
        return result

    def _abort_cleanup(self, state, msg):
        self._stop_drive()
        for n in LEGS:                     # hold the legs where they are; never retract on a failure
            st = self.legs.get(n)
            if st is not None:
                self.last_target[n] = float(st.position)
                self.pub_target[n].publish(Float32(data=float(st.position)))
        self._set(state=state, message=msg)
        self.get_logger().error("climb %s: %s (step %d/%d: %s)" % (state, msg, self.status.step, self.status.total,
                                                                   self.status.phase))


def main(args=None):
    rclpy.init(args=args)
    node = ClimbManager()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
