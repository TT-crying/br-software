"""Gripper manager: thin ROS wrapper around gripper_logic.step (all the decisions are in the pure module).

Pick-up is at the transport area only; HOLDING is the carry state while driving/climbing.

  sub  /br/gripper/cmd              std_msgs/String        "open" | "close:earth" | "close:sky" | "close:mustika"
                                    (the kind selects the accepted grip width from the rulebook sizes; a pre-stacked
                                    pair of Earth Blocks is "close:earth", the width is the same 350 mm)
  sub  /br/gripper/release_ok       std_msgs/Bool          interlock: True only at a drop pose (default False)
  sub  /br/hw/gripper/feedback      std_msgs/Float32MultiArray  [position, velocity, effort]
                                    TODO: replace with br_interfaces/GripperHw (header, position, velocity,
                                    effort, motor_enabled) once that msg exists; the layout above is a stand-in.
  sub  /br/estop                    std_msgs/Bool
  pub  /br/hw/gripper/{position_cmd,effort_limit}  std_msgs/Float32
  pub  /br/hw/gripper/motor_enable  std_msgs/Bool
  pub  /br/gripper/state            std_msgs/String        "<PHASE>|<fault>|box_held=<0/1>"
                                    TODO: br_interfaces/GripperState like LegState.
  srv  /br/gripper/clear_fault      std_srvs/Trigger

Config: robot.yaml `robot.gripper` (see GRIPPER_DESIGN.md). The node refuses to start without it: no invented numbers.
Arm joint sequencing (PICK_SEQUENCE) and the pick/place action server are NOT here yet (see the design doc to-do).
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from std_srvs.srv import Trigger

from br_common.params import load_robot
from br_gripper import gripper_logic as gl


def cfg_from_dict(d):
    """Build GripperCfg from the robot.yaml `gripper` section (KeyError names the missing key)."""
    j = d["jaws"]
    return gl.GripperCfg(
        open_pos=float(j["open_pos"]), closed_pos=float(j["closed_pos"]), open_tol=float(j["open_tol"]),
        min_grip=0.0, max_grip=1e9,   # replaced per object kind by cfg_for_kind (rulebook sizes)
        grip_effort=float(j["grip_effort"]), hold_effort=float(j["hold_effort"]),
        stall_effort=float(j["stall_effort"]), stall_vel=float(j["stall_vel"]), stall_time=float(j["stall_time"]),
        slip_tol=float(j["slip_tol"]), close_timeout=float(j["close_timeout"]),
        release_timeout=float(j["release_timeout"]), fb_timeout=float(j["fb_timeout"]),
        hold_on_fault=bool(j.get("hold_on_fault", True)))


class GripperManager(Node):
    RATE = 50.0

    def __init__(self):
        super().__init__("gripper_manager")
        robot = load_robot()["robot"]
        if "gripper" not in robot:
            raise RuntimeError("robot.yaml has no robot.gripper section (see GRIPPER_DESIGN.md)")
        self.cfg = cfg_from_dict(robot["gripper"])
        self.slack = float(robot["gripper"]["jaws"].get("grip_slack", 0.0))
        self.state = gl.GripperState()
        self.cmd = None
        self.kind = gl.EARTH
        self.release_ok = False
        self.estop = False
        self.clear = False
        self.fb = (0.0, 0.0, 0.0)
        self.fb_time = None
        self.create_subscription(String, "/br/gripper/cmd", self._on_cmd, 5)
        self.create_subscription(Bool, "/br/gripper/release_ok", lambda m: setattr(self, "release_ok", bool(m.data)), 5)
        self.create_subscription(Bool, "/br/estop", self._on_estop, 5)
        self.create_subscription(Float32MultiArray, "/br/hw/gripper/feedback", self._on_fb, 10)
        self.pub_pos = self.create_publisher(Float32, "/br/hw/gripper/position_cmd", 10)
        self.pub_eff = self.create_publisher(Float32, "/br/hw/gripper/effort_limit", 10)
        self.pub_en = self.create_publisher(Bool, "/br/hw/gripper/motor_enable", 10)
        self.pub_state = self.create_publisher(String, "/br/gripper/state", 10)
        self.create_service(Trigger, "/br/gripper/clear_fault", self._on_clear)
        self.create_timer(1.0 / self.RATE, self._tick)
        self.get_logger().info("gripper_manager ready")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, m):
        v = m.data.strip().lower()
        verb, _, kind = v.partition(":")
        if verb == "open" or (verb == "close" and kind in gl.OBJ_SIZE):
            self.cmd = verb
            if kind:
                self.kind = kind
        else:
            self.get_logger().warn("unknown gripper cmd %r (use 'open' or 'close:<earth|sky|mustika>')" % m.data)

    def _on_estop(self, m):
        self.estop = bool(m.data)

    def _on_fb(self, m):
        if len(m.data) >= 3:
            self.fb = (float(m.data[0]), float(m.data[1]), float(m.data[2]))
            self.fb_time = self._now()

    def _on_clear(self, _req, res):
        self.clear = True
        res.success, res.message = True, "clear requested"
        return res

    def _tick(self):
        now = self._now()
        i = gl.GripperIn(now=now, position=self.fb[0], velocity=self.fb[1], effort=self.fb[2],
                         fb_time=self.fb_time, cmd=self.cmd, release_ok=self.release_ok,
                         estop=self.estop, clear_fault=self.clear)
        self.clear = False
        old = self.state.phase
        cfg = gl.cfg_for_kind(self.cfg, self.kind, self.slack)
        self.state, out = gl.step(self.state, i, cfg)
        if self.state.phase != old:
            self.get_logger().info("gripper %s -> %s %s" % (gl.PHASE_NAMES[old], gl.PHASE_NAMES[self.state.phase],
                                                           self.state.fault))
            # a request is consumed once it has been acted on, so it cannot fire again after a fault/clear
            if self.state.phase in (gl.HOLDING, gl.OPEN, gl.FAULT):
                self.cmd = None
        self.pub_en.publish(Bool(data=out.enable))
        self.pub_pos.publish(Float32(data=float(out.position_cmd)))
        self.pub_eff.publish(Float32(data=float(out.effort_limit)))
        self.pub_state.publish(String(data="%s|%s|box_held=%d" % (gl.PHASE_NAMES[self.state.phase],
                                                                 self.state.fault, int(out.box_held))))


def main(args=None):
    rclpy.init(args=args)
    node = GripperManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
