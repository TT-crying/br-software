"""Autostart: wait until the simulation is up, pause so you can watch the starting pose, then run something once.

  mode:=mission   call the service /br/mission/run_ramp (autonomous: start zone -> ramp -> L1)      needs br_nav
  mode:=climb     send the Climb action with `plan` (e.g. ramp_L1, step_300)

Parameters: mode, plan, speed (climb speed scale), delay (seconds to wait after the simulation is up).
It exits when the run has finished, so the launch keeps everything else running.
"""
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from br_interfaces.action import Climb
from br_interfaces.msg import BodyState


class Autostart(Node):
    def __init__(self):
        super().__init__("autostart")
        self.declare_parameter("mode", "climb")
        self.declare_parameter("plan", "step_300")
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("delay", 8.0)
        self.declare_parameter("wait_running", False)     # Gazebo: also wait until gz_hw_bridge has released the paused simulation
        self.up = False
        self.running = not self.get_parameter("wait_running").value
        self.create_subscription(BodyState, "/br/body_state", lambda m: setattr(self, "up", True), 5)
        self.create_subscription(Bool, "/br/gz/running", lambda m: setattr(self, "running", bool(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.done = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            mode = self.get_parameter("mode").value
            t0 = time.monotonic()
            while not (self.up and self.running):
                if time.monotonic() - t0 > 120:
                    raise RuntimeError("the simulation never published /br/body_state")
                time.sleep(0.2)
            delay = float(self.get_parameter("delay").value)
            self.get_logger().info("simulation is up; starting the %s in %.0f s ..." % (mode, delay))
            time.sleep(delay)
            if mode == "mission":
                cli = self.create_client(Trigger, "/br/mission/run_ramp")
                if not cli.wait_for_service(timeout_sec=60.0):
                    raise RuntimeError("/br/mission/run_ramp is not available (is br_nav running? use nav:=true)")
                fut = cli.call_async(Trigger.Request())
                while not fut.done():
                    time.sleep(0.05)
                self.get_logger().info("mission: %s" % fut.result().message)
            else:
                plan = self.get_parameter("plan").value
                ac = ActionClient(self, Climb, "/br/climb")
                if not ac.wait_for_server(timeout_sec=60.0):
                    raise RuntimeError("/br/climb is not available")
                self.get_logger().info("climb '%s'" % plan)
                f = ac.send_goal_async(Climb.Goal(plan=plan, speed_scale=float(self.get_parameter("speed").value)))
                while not f.done():
                    time.sleep(0.05)
                gh = f.result()
                if not gh.accepted:
                    raise RuntimeError("climb goal rejected")
                r = gh.get_result_async()
                while not r.done():
                    time.sleep(0.1)
                res = r.result().result
                self.get_logger().info("climb %s: %s (%.1f s)" % ("DONE" if res.success else "FAILED", res.message, res.duration))
        except Exception as e:
            self.get_logger().error("autostart failed: %s" % e)
        finally:
            self.done.set()


def main(args=None):
    rclpy.init(args=args)
    node = Autostart()
    try:
        while rclpy.ok() and not node.done.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
