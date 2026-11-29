"""Mission: drive from the start zone to the ramp, then climb it.

  srv  /br/mission/run_ramp     std_srvs/Trigger     start the mission
  pub  /br/mission/status       std_msgs/String      JSON {state, message, t}

Sequence: NavigateTo(ramp staging pose) -> handover -> Climb(ramp_L1)

HANDOVER (simulation only): br_sim's terrain is a 1-D profile along its own x axis, so the ground-plane navigation runs on
a flat world and, once the robot stands at the staging pose, br_sim is switched to the ramp scenario (it resets the robot to
the start of that profile, which IS the staging pose) and the odom origin is declared to be the staging pose. In Gazebo the
whole field is real, so no handover is needed: set `handover:=false`.
"""
import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from br_common.params import load_robot
from br_interfaces.action import Climb, NavigateTo


class Mission(Node):
    def __init__(self):
        super().__init__("mission")
        self.declare_parameter("handover", True)
        self.declare_parameter("climb_plan", "ramp_L1")
        self.declare_parameter("sim_scenario", "field_ramp")
        cfg = load_robot()
        self.staging = tuple(float(v) for v in cfg["nav"]["staging"]["ramp"])
        self.nav = ActionClient(self, NavigateTo, "/br/navigate_to")
        self.climb = ActionClient(self, Climb, "/br/climb")
        self.pub_status = self.create_publisher(String, "/br/mission/status", 5)
        self.pub_scen = self.create_publisher(String, "/br/sim/scenario", 5)
        self.pub_origin = self.create_publisher(PoseStamped, "/br/nav/origin", 5)
        self.create_service(Trigger, "/br/mission/run_ramp", self._on_run)
        self.state, self.message, self.busy = "IDLE", "", False
        self.create_timer(0.5, self._status)
        self.get_logger().info("mission ready: call /br/mission/run_ramp (ground -> ramp -> L1)")

    def _set(self, state, msg=""):
        self.state, self.message = state, msg
        self.get_logger().info("%s %s" % (state, msg))

    def _status(self):
        self.pub_status.publish(String(data=json.dumps({"state": self.state, "message": self.message, "t": time.time()})))

    def _on_run(self, _req, res):
        if self.busy:
            res.success, res.message = False, "a mission is already running"
            return res
        self.busy = True
        threading.Thread(target=self._run, daemon=True).start()
        res.success, res.message = True, "mission started"
        return res

    def _wait(self, fut, timeout):
        end = time.monotonic() + timeout
        while not fut.done():
            if time.monotonic() > end:
                raise TimeoutError("timeout")
            time.sleep(0.05)
        return fut.result()

    def _run(self):
        try:
            if not self.nav.wait_for_server(timeout_sec=5.0) or not self.climb.wait_for_server(timeout_sec=5.0):
                raise RuntimeError("navigator or climb_manager is not running")
            # ---- 1. drive to the ramp
            self._set("NAVIGATING", "to the ramp staging pose %s" % [round(v, 2) for v in self.staging])
            g = NavigateTo.Goal(x=self.staging[0], y=self.staging[1], yaw=self.staging[2], xy_tolerance=0.03, yaw_tolerance=0.04)
            gh = self._wait(self.nav.send_goal_async(g), 10.0)
            if not gh.accepted:
                raise RuntimeError("navigation goal rejected")
            r = self._wait(gh.get_result_async(), 150.0).result
            if not r.success:
                raise RuntimeError("navigation failed: %s" % r.message)
            self._set("ARRIVED", "%.0f mm / %.1f deg from the staging pose in %.1f s"
                      % (r.final_xy_error * 1e3, math.degrees(r.final_yaw_error), r.duration))
            time.sleep(0.5)
            # ---- 2. handover (simulation): the ramp terrain starts at the robot
            if self.get_parameter("handover").value:
                self._set("HANDOVER", "switching the simulator to the ramp terrain")
                self.pub_scen.publish(String(data=self.get_parameter("sim_scenario").value))
                time.sleep(1.0)
                o = PoseStamped()
                o.header.frame_id = "field"
                o.pose.position.x, o.pose.position.y = self.staging[0], self.staging[1]
                o.pose.orientation.z, o.pose.orientation.w = math.sin(self.staging[2] / 2), math.cos(self.staging[2] / 2)
                self.pub_origin.publish(o)
                time.sleep(1.0)
            # ---- 3. climb
            plan = self.get_parameter("climb_plan").value
            self._set("CLIMBING", "plan %s" % plan)
            gh = self._wait(self.climb.send_goal_async(Climb.Goal(plan=plan, speed_scale=1.0)), 10.0)
            if not gh.accepted:
                raise RuntimeError("climb goal rejected")
            r = self._wait(gh.get_result_async(), 150.0).result
            if not r.success:
                raise RuntimeError("climb failed: %s" % r.message)
            self._set("DONE", "arrived on L1; climb took %.1f s" % r.duration)
        except Exception as e:
            self._set("FAILED", str(e))
        finally:
            self.busy = False


def main(args=None):
    rclpy.init(args=args)
    node = Mission()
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
