"""Navigator: plans with A* and drives to a field pose.

  action /br/navigate_to       br_interfaces/action/NavigateTo   {x, y, yaw} in the field frame
  sub    /br/pose              PoseWithCovarianceStamped         from the localiser
  sub    /scan                 LaserScan                         last-line safety check
  pub    /cmd_vel              geometry_msgs/Twist               (mecanum_drive takes it as teleop; the climb still wins)
  pub    /br/nav/path          nav_msgs/Path                     the planned route (dashboard / RViz)

The robot keeps facing the goal yaw the whole way (it is holonomic) so its forward ToF and camera look where they will need to.
Stops and fails on: no path, a stalled pose, an obstacle too close in the direction of travel, e-stop, no pose.
"""
import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from br_common.params import load_robot
from br_interfaces.action import NavigateTo
from br_nav.field_model import FieldModel
from br_nav.geometry import wrap, yaw_from_quat
from br_nav.planner import Follower, Grid, path_length, plan_path


class Navigator(Node):
    RATE = 20.0

    def __init__(self):
        super().__init__("navigator")
        cfg = load_robot()
        self.cfg = cfg
        field = FieldModel(cfg)
        P = cfg["nav"]["planner"]
        o, blk = field.planning_grid(P["resolution"], P["inflate"])
        self.grid = Grid(o, P["resolution"], blk)
        self.follower = Follower(cfg)
        self.pose = None
        self.pose_t = 0.0
        self.scan = None
        self.estop = False
        self._busy = threading.Lock()
        self.cb = ReentrantCallbackGroup()
        # subscriptions on their own single-threaded executor (see climb_manager: rclpy's multi-threaded executor burns a core)
        self.io = rclpy.create_node("navigator_io")
        self.io_ex = SingleThreadedExecutor()
        self.io_ex.add_node(self.io)
        threading.Thread(target=self.io_ex.spin, daemon=True).start()
        self.io.create_subscription(PoseWithCovarianceStamped, "/br/pose", self._on_pose, 10)
        self.io.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), 5)
        self.io.create_subscription(Bool, "/br/estop", lambda m: setattr(self, "estop", bool(m.data)), 5)
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_path = self.create_publisher(Path, "/br/nav/path", 5)
        self.server = ActionServer(self, NavigateTo, "/br/navigate_to", execute_callback=self._execute,
                                   goal_callback=self._on_goal, cancel_callback=lambda g: CancelResponse.ACCEPT,
                                   callback_group=self.cb)
        self.get_logger().info("navigator ready: action /br/navigate_to (grid %dx%d @ %.2f m, inflate %.2f m)"
                               % (self.grid.nx, self.grid.ny, P["resolution"], P["inflate"]))

    def _on_pose(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.pose_t = time.monotonic()

    def _on_goal(self, g):
        if not self._busy.acquire(blocking=False):
            return GoalResponse.REJECT
        self._busy.release()
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------
    def _front_clearance(self, vx, vy):
        """Nearest lidar return in the direction of travel (robot frame), or inf."""
        s = self.scan
        if s is None or math.hypot(vx, vy) < 0.05:
            return float("inf")
        L = self.cfg["nav"]["lidar"]
        ang = math.atan2(vy, vx)
        n = len(s.ranges)
        idx = np.arange(n)
        a = s.angle_min + s.angle_increment * idx - float(L.get("yaw", 0.0))
        r = np.asarray(s.ranges, dtype=float)
        sel = (np.abs(((a - ang) + math.pi) % (2 * math.pi) - math.pi) < math.radians(25)) & np.isfinite(r) & (r > s.range_min)
        return float(r[sel].min()) if sel.any() else float("inf")

    def _publish_path(self, path):
        m = Path()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), "field"
        for x, y in path:
            ps = PoseStamped()
            ps.header = m.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            m.poses.append(ps)
        self.pub_path.publish(m)

    def _stop(self):
        for _ in range(3):
            self.pub_vel.publish(Twist())
            time.sleep(0.02)

    def _execute(self, gh):
        self._busy.acquire()
        g = gh.request
        res = NavigateTo.Result()
        t0 = time.monotonic()
        F = self.cfg["nav"]["follower"]
        tol_xy = g.xy_tolerance if g.xy_tolerance > 0 else float(F["goal_tol"])
        tol_yaw = g.yaw_tolerance if g.yaw_tolerance > 0 else float(F["yaw_tol"])
        self.follower.tol_xy, self.follower.tol_yaw = tol_xy, tol_yaw
        msg, ok = "", False
        try:
            if self.pose is None or time.monotonic() - self.pose_t > 1.0:
                raise RuntimeError("no pose from the localiser (/br/pose)")
            path = plan_path(self.grid, self.pose[:2], (g.x, g.y))
            if not path:
                raise RuntimeError("no path from (%.2f, %.2f) to (%.2f, %.2f)" % (self.pose[0], self.pose[1], g.x, g.y))
            self._publish_path(path)
            self.get_logger().info("navigating to (%.2f, %.2f, %.0f deg): %d waypoints, %.2f m"
                                   % (g.x, g.y, math.degrees(g.yaw), len(path), path_length(path)))
            self.follower.set_path(path, g.yaw)
            best, t_prog = 1e9, time.monotonic()
            while True:
                if gh.is_cancel_requested:
                    raise InterruptedError("canceled")
                if self.estop:
                    raise RuntimeError("e-stop pressed")
                if time.monotonic() - self.pose_t > 1.0:
                    raise RuntimeError("lost the pose: /br/pose is stale")
                vx, vy, wz, done, info = self.follower.step(self.pose)
                if done:
                    ok, msg = True, "arrived"
                    break
                clear = self._front_clearance(vx, vy)
                if clear < 0.28:
                    raise RuntimeError("obstacle %.2f m ahead in the direction of travel" % clear)
                t = Twist()
                t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
                self.pub_vel.publish(t)
                if info["distance"] < best - 0.02:
                    best, t_prog = info["distance"], time.monotonic()
                elif time.monotonic() - t_prog > 4.0 and info["distance"] > tol_xy:
                    raise RuntimeError("no progress for 4 s (%.2f m to go)" % info["distance"])
                if time.monotonic() - t0 > 120.0:
                    raise RuntimeError("timeout")
                gh.publish_feedback(NavigateTo.Feedback(state="FOLLOWING" if info["distance"] > tol_xy else "ALIGNING",
                                                        distance_to_goal=float(info["distance"]),
                                                        yaw_error=float(info["yaw_error"]), speed=float(info["speed"])))
                time.sleep(1.0 / self.RATE)
        except InterruptedError:
            msg = "canceled"
        except Exception as e:                  # always leave the robot stopped and the goal finished
            msg = str(e)
            self.get_logger().error("navigation failed: %s" % msg)
        finally:
            self._stop()
            if self.pose is not None:
                res.final_xy_error = float(math.hypot(g.x - self.pose[0], g.y - self.pose[1]))
                res.final_yaw_error = float(abs(wrap(g.yaw - self.pose[2])))
            res.success, res.message, res.duration = ok, msg, float(time.monotonic() - t0)
            self._busy.release()
        if ok:
            gh.succeed()
        elif msg == "canceled":
            gh.canceled()
        else:
            gh.abort()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = Navigator()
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
