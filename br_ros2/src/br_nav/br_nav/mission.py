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

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from br_common.params import load_robot
from br_interfaces.action import Climb, NavigateTo
from br_nav.field_model import FieldModel
from br_nav.step_align import l2_face_pose, ramp_face_pose


class Mission(Node):
    def __init__(self):
        super().__init__("mission")
        self.declare_parameter("handover", True)
        self.declare_parameter("climb_plan", "ramp_L1")
        self.declare_parameter("sim_scenario", "field_ramp")
        self.declare_parameter("chain", False)            # after the ramp: cross L1 and climb the L1 -> L2 step (Gazebo)
        self.declare_parameter("ramp_align", False)       # approach the ramp from behind and align on it with the lidar (Gazebo)
        cfg = load_robot()
        self.staging = tuple(float(v) for v in cfg["nav"]["staging"]["ramp"])
        self.nav = ActionClient(self, NavigateTo, "/br/navigate_to")
        self.climb = ActionClient(self, Climb, "/br/climb")
        self.pub_status = self.create_publisher(String, "/br/mission/status", 5)
        self.pub_scen = self.create_publisher(String, "/br/sim/scenario", 5)
        self.pub_origin = self.create_publisher(PoseStamped, "/br/nav/origin", 5)
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 5)
        self.pub_terrain = self.create_publisher(String, "/br/gz/terrain", 5)
        self.truth = None        # SIMULATION: true pose in the field frame (field_sensors). On the robot: odometry + IMU instead.
        self.create_subscription(PoseStamped, "/br/nav/truth", lambda m: setattr(self, "truth", m), 5)
        # the lidar scans used to locate the robot against the L2 face before the step climb
        self.scans = []
        self.create_subscription(LaserScan, "/scan", self._on_scan, 5)
        L = cfg["nav"]["lidar"]
        self.lidar_mount = (float(L["x"]), float(L["y"]), float(L.get("yaw", 0.0)))
        fm = FieldModel(cfg)
        l2 = fm.l2                                                # (xmin, ymin, xmax, ymax): the west face and the south end
        self.l2_face_x, self.l2_south_y = l2[0], l2[1]
        self.ramp_cut = fm.ramp_rect(float(L["z"]))               # the ramp above the scan plane, robot on the ground
        self.ramp_x, self.ramp_dir = fm.ramp_x, fm.ramp_dir
        self.approach = float(cfg["nav"]["staging"].get("approach", 0.0))
        self.chain_cfg = cfg["nav"]["chain"]
        self.step_spawn = cfg["gz"]["field_spawns"]["step"]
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

    def _on_scan(self, m):
        self.scans.append((np.asarray(m.ranges, dtype=float), m.angle_min, m.angle_increment))
        del self.scans[:-20]

    def _measure_l2(self, r, a0, da):
        e = l2_face_pose(r, a0, da, self.lidar_mount, self.l2_face_x, self.l2_south_y)
        return e if e is not None and e["y"] is not None else None

    def _measure_ramp(self, r, a0, da):
        return ramp_face_pose(r, a0, da, self.lidar_mount, self.ramp_cut, self.ramp_x, self.ramp_dir)

    def _align(self, goal, speed, measure, what, max_corr=0.6, rounds=3):
        """Fine-position against a face of the field with the lidar (robot at rest, facing the face).
        The navigation and the odometry-based moves leave a few cm (sometimes more) of error; the ramp is 1 m wide with ~23 cm
        to spare on each side, and the L2 step needs the robot well inside the L2 face. measure(ranges, angle_min, angle_inc)
        returns a field pose {"x", "y", "yaw"} or None. goal = (x, y, yaw) in the field.
        Raises if the face cannot be seen or the pose does not converge: the robot never climbs blind."""
        gx, gy, gyaw = goal
        for i in range(rounds + 1):                               # the last pass only measures: a correction must be verified
            self.scans = []
            t_end = time.monotonic() + 6.0
            while len(self.scans) < 8 and time.monotonic() < t_end:   # ~8 fresh scans, robot stationary (not a fixed wall time:
                time.sleep(0.05)                                      # the simulator can run slower than real time)
            ests = [e for e in (measure(r, a0, da) for r, a0, da in list(self.scans)) if e is not None]
            if len(ests) < 3:
                raise RuntimeError("lidar cannot see the %s (%d usable scans): not climbing blind" % (what, len(ests)))
            x = float(np.median([e["x"] for e in ests]))
            y = float(np.median([e["y"] for e in ests]))
            psi = float(np.median([e["yaw"] for e in ests]))
            dx, dy, dyaw = gx - x, gy - y, math.atan2(math.sin(gyaw - psi), math.cos(gyaw - psi))
            self.get_logger().info("%s seen: robot at x %.3f y %.3f yaw %.1f deg; error to goal %.0f mm / %.0f mm / %.1f deg"
                                   % (what, x, y, math.degrees(psi), dx * 1e3, dy * 1e3, math.degrees(dyaw)))
            # accept < 25 mm / 1.1 deg (the ramp leaves ~230 mm per side). The correction move below aims for 15 mm: its
            # tolerance MUST be tighter than this acceptance, or an 15-20 mm error is never corrected ("did not converge").
            if math.hypot(dx, dy) < 0.025 and abs(dyaw) < 0.02:
                return
            if i == rounds:
                break
            if math.hypot(dx, dy) > max_corr:
                raise RuntimeError("lidar says the robot is %.2f m from the goal at the %s: refusing to correct that much"
                                   % (math.hypot(dx, dy), what))
            m = self.truth
            if m is None:
                raise RuntimeError("no pose to correct from")
            yaw_now = 2.0 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)
            self._goto((m.pose.position.x + dx, m.pose.position.y + dy, yaw_now + dyaw), speed, tol=0.015, yaw_tol=0.015)
        raise RuntimeError("lidar alignment on the %s did not converge" % what)

    def _goto(self, wp, vmax, tol=0.03, yaw_tol=0.03, timeout=45.0):
        """Holonomic move to a field pose (x, y, yaw) on the flat platform, from the field-frame pose (/br/nav/truth).
        Body-frame velocity = P control on the error, rotated into the robot frame (the mecanum base strafes)."""
        x_t, y_t, yaw_t = wp
        t_end = time.monotonic() + timeout
        settled = 0
        x = y = 0.0
        while time.monotonic() < t_end:
            m = self.truth
            if m is None:
                time.sleep(0.05)
                continue
            age = (self.get_clock().now() - rclpy.time.Time.from_msg(m.header.stamp)).nanoseconds * 1e-9
            if age > 0.5:                                         # the pose source died: never keep driving on an old pose
                self.pub_vel.publish(Twist())
                raise RuntimeError("the pose (/br/nav/truth) is %.1f s old: stopped" % age)
            x, y = m.pose.position.x, m.pose.position.y
            yaw = 2.0 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)
            ex, ey = x_t - x, y_t - y
            eyaw = math.atan2(math.sin(yaw_t - yaw), math.cos(yaw_t - yaw))
            dist = math.hypot(ex, ey)
            if dist < tol and abs(eyaw) < yaw_tol:
                settled += 1
                if settled > 5:
                    self.pub_vel.publish(Twist())
                    return
            else:
                settled = 0
            v = min(vmax, max(0.05, 1.2 * dist)) if dist > tol else 0.0     # >= 0.05 m/s: wheels have a deadband
            ux, uy = (ex / dist, ey / dist) if dist > 1e-6 else (0.0, 0.0)
            c, s_ = math.cos(yaw), math.sin(yaw)
            tw = Twist()
            tw.linear.x = v * (c * ux + s_ * uy)
            tw.linear.y = v * (-s_ * ux + c * uy)
            tw.angular.z = max(-0.8, min(0.8, 1.5 * eyaw))
            self.pub_vel.publish(tw)
            time.sleep(0.05)
        self.pub_vel.publish(Twist())
        raise RuntimeError("could not reach %s: at (%.2f, %.2f)" % ([round(v, 2) for v in wp], x, y))

    def _run(self):
        try:
            if not self.nav.wait_for_server(timeout_sec=5.0) or not self.climb.wait_for_server(timeout_sec=5.0):
                raise RuntimeError("navigator or climb_manager is not running")
            # ---- 1. drive to the ramp
            align = self.get_parameter("ramp_align").value
            sx, sy, syaw = self.staging
            if align:      # a point BEHIND the staging pose: the path then never cuts past the ramp foot or the L1 wall beside it
                tgt = (sx - self.approach * math.cos(syaw), sy - self.approach * math.sin(syaw), syaw)
            else:
                tgt = self.staging
            self._set("NAVIGATING", "to %s %s" % ("the ramp approach pose" if align else "the ramp staging pose", [round(v, 2) for v in tgt]))
            g = NavigateTo.Goal(x=tgt[0], y=tgt[1], yaw=tgt[2], xy_tolerance=0.03, yaw_tolerance=0.04)
            gh = self._wait(self.nav.send_goal_async(g), 10.0)
            if not gh.accepted:
                raise RuntimeError("navigation goal rejected")
            r = self._wait(gh.get_result_async(), 150.0).result
            if not r.success:
                raise RuntimeError("navigation failed: %s" % r.message)
            self._set("ARRIVED", "%.0f mm / %.1f deg from the staging pose in %.1f s"
                      % (r.final_xy_error * 1e3, math.degrees(r.final_yaw_error), r.duration))
            time.sleep(0.5)
            if align:      # the navigation's own pose estimate is a few cm off: measure the ramp itself and move straight in
                self._set("ALIGNING", "on the ramp with the lidar")
                self._align(self.staging, 0.25, self._measure_ramp, "ramp", max_corr=self.approach + 0.3)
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
            if not self.get_parameter("chain").value:
                self._set("DONE", "arrived on L1; climb took %.1f s" % r.duration)
                return
            self._set("RAMP_DONE", "on the transfer area; climb took %.1f s" % r.duration)
            # ---- 4. cross Level 1 and stage in front of the L2 step
            c = self.chain_cfg
            sy, sx = float(c["transfer_y"]), float(c["l1_x"])
            tx = self.staging[0]                                      # the ramp / transfer area centre line
            px, py, pyaw = [float(v) for v in c["step_pose"]]
            for name, wp in (("centre on the transfer area", (tx, sy, -math.pi / 2)),
                             ("strafe east onto Level 1", (sx, sy, -math.pi / 2)),
                             ("turn to face Level 2", (sx, sy, pyaw)),
                             ("stage before the L2 edge", (px, py, pyaw))):
                self._set("CROSSING_L1", name)
                self._goto(wp, float(c["speed"]))
            self._set("CROSSING_L1", "align on the L2 face with the lidar")
            self._align((px, py, pyaw), float(c["speed"]), self._measure_l2, "L2 face")
            # ---- 5. the L1 -> L2 step: re-anchor the terrain model at the step and move the field origin
            sp = self.step_spawn
            yaw_s = math.radians(sp["yaw_deg"])
            self.pub_terrain.publish(String(data=json.dumps({"scenario": sp["terrain"], "spawn": [sp["x"], sp["y"], sp["floor_z"], yaw_s]})))
            time.sleep(0.5)
            o = PoseStamped()
            o.header.frame_id = "field"
            o.pose.position.x, o.pose.position.y = float(sp["x"]), float(sp["y"])
            o.pose.orientation.z, o.pose.orientation.w = math.sin(yaw_s / 2), math.cos(yaw_s / 2)
            self.pub_origin.publish(o)
            time.sleep(1.0)
            self._set("CLIMBING_L2", "plan %s" % sp["plan"])
            gh = self._wait(self.climb.send_goal_async(Climb.Goal(plan=sp["plan"], speed_scale=1.0)), 10.0)
            if not gh.accepted:
                raise RuntimeError("step climb goal rejected")
            r2 = self._wait(gh.get_result_async(), 150.0).result
            if not r2.success:
                raise RuntimeError("step climb failed: %s" % r2.message)
            self._set("DONE", "on Level 2; ramp %.1f s, step %.1f s" % (r.duration, r2.duration))
        except Exception as e:
            self._set("FAILED", str(e))
        finally:
            self.pub_vel.publish(Twist())                         # whatever happened, leave the robot stopped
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
