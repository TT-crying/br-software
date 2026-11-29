"""Web dashboard bridge: ROS 2 <-> browser, standard library only (no rosbridge needed).

  GET  /                 the dashboard (web/index.html, app.js, style.css)
  GET  /events           server-sent events, ~20 Hz JSON snapshots of the whole robot
  GET  /api/config       robot geometry, terrain scenarios, available plans
  GET  /api/plan/<name>  a climb plan
  POST /api/cmd          {"type": ...}  cmd_vel | leg | estop | reset | scenario | climb | cancel | clear_fault

It binds to 127.0.0.1 by default. The commands MOVE THE ROBOT and there is no login, so do not expose the port
on a network when this is connected to real hardware.
"""
import glob
import json
import mimetypes
import os
import queue
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from br_common.params import load_robot
from br_interfaces.action import Climb
from br_interfaces.msg import BodyState, ClimbStatus, DriveState, LegState

PHASES = ["IDLE", "HOLDING", "UNLATCHING", "MOVING", "LATCHING", "FAULT", "UNPOWERED"]


def share_dir(pkg):
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(pkg)
    except Exception:
        return None


class Bridge(Node):
    def __init__(self):
        super().__init__("web_bridge")
        self.declare_parameter("port", 8080)
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("scenario", "")      # the scenario the simulator is running (set by the launch file)
        self.cfg = load_robot()
        self.lock = threading.Lock()
        self.s = {"body": None, "legs": {}, "wheels": None, "odom": None, "climb": None, "tof": None,
                  "drive": None, "estop": False}
        self.counts = {}
        self.hz = {}
        self.logs = deque(maxlen=120)
        self.log_id = 0
        self.sse_clients = set()
        self.goal = None
        self._t_hz = time.monotonic()

        def sub(msg, topic, cb, qos=10):
            self.create_subscription(msg, topic, lambda m, t=topic: (self._tick(t), cb(m)), qos)

        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub(BodyState, "/br/body_state", lambda m: self.s.__setitem__("body", m))
        sub(DriveState, "/br/wheel_state", lambda m: self.s.__setitem__("wheels", m))
        sub(Odometry, "/odom", lambda m: self.s.__setitem__("odom", m))
        sub(ClimbStatus, "/br/climb_status", lambda m: self.s.__setitem__("climb", m))
        sub(Range, "/br/tof/front", lambda m: self.s.__setitem__("tof", m), be)
        sub(String, "/br/drive/status", lambda m: self.s.__setitem__("drive", json.loads(m.data)))
        sub(Bool, "/br/estop", lambda m: self.s.__setitem__("estop", bool(m.data)))
        for n in ("front", "rear"):
            sub(LegState, "/br/leg/%s/state" % n, lambda m, n=n: self.s["legs"].__setitem__(n, m))
        self.create_subscription(Log, "/rosout", self._on_log, 50)

        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 5)
        self.pub_target = {n: self.create_publisher(Float32, "/br/leg/%s/target" % n, 5) for n in ("front", "rear")}
        self.pub_estop = self.create_publisher(Bool, "/br/estop", 5)
        self.pub_scen = self.create_publisher(String, "/br/sim/scenario", 5)
        self.cli_reset = self.create_client(Trigger, "/br/sim/reset")
        self.cli_clear = self.create_client(Trigger, "/br/leg/clear_fault")
        self.ac = ActionClient(self, Climb, "/br/climb")

        self.create_timer(0.05, self._broadcast)
        host, port = self.get_parameter("host").value, int(self.get_parameter("port").value)
        web = os.path.join(share_dir("br_web") or os.path.join(os.path.dirname(__file__), ".."), "web")
        handler = self._make_handler(web)
        self.httpd = ThreadingHTTPServer((host, port), handler)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info("dashboard at http://%s:%d/  (static files from %s)" % (host, port, web))

    # ------------------------------------------------------------------ ROS side
    def _tick(self, topic):
        self.counts[topic] = self.counts.get(topic, 0) + 1

    def _on_log(self, m):
        if m.name.split(".")[0] not in ("br_sim", "leg_manager", "climb_manager", "mecanum_drive"):
            return
        with self.lock:
            self.log_id += 1
            lvl = {10: "debug", 20: "info", 30: "warn", 40: "error", 50: "fatal"}.get(int(m.level), "info")
            self.logs.append({"id": self.log_id, "t": m.stamp.sec + m.stamp.nanosec * 1e-9, "lvl": lvl,
                              "node": m.name, "msg": m.msg})

    def snapshot(self):
        s = self.s
        b = s["body"]
        out = {"t": time.time(), "estop": s["estop"], "drive": s["drive"]}
        if b:
            out["body"] = {"x": b.x, "y": b.y, "yaw": b.yaw, "h": b.height, "pitch": b.pitch, "terrain": b.terrain_height,
                           "loaded": [str(v) for v in b.loaded], "load_n": [float(v) for v in b.load_n], "com_x": b.com_x,
                           "mf": b.margin_front, "mr": b.margin_rear, "stable": b.stable,
                           "clear": b.clearance_min, "clear_part": b.clearance_part,
                           "blocked": b.blocked, "blocked_by": b.blocked_by}
        out["legs"] = {n: {"pos": l.position, "target": l.target, "vel": l.velocity, "torque": l.torque,
                           "rated": l.torque_rated, "phase": PHASES[l.phase], "latch": l.latch_engaged,
                           "slot": l.latch_slot, "motor": l.motor_enabled, "at_target": l.at_target,
                           "fault": l.fault} for n, l in s["legs"].items()}
        w = s["wheels"]
        if w:
            out["wheels"] = {"cmd": [float(v) for v in w.wheel_cmd], "vel": [float(v) for v in w.wheel_vel],
                             "loaded": [bool(v) for v in w.wheel_loaded]}
        o = s["odom"]
        if o:
            out["odom"] = {"x": o.pose.pose.position.x, "y": o.pose.pose.position.y,
                           "vx": o.twist.twist.linear.x, "vy": o.twist.twist.linear.y, "wz": o.twist.twist.angular.z}
        c = s["climb"]
        if c:
            out["climb"] = {"state": c.state, "plan": c.plan, "phase": c.phase, "step": c.step, "total": c.total,
                            "progress": c.progress, "elapsed": c.elapsed, "est": c.estimated_total,
                            "expected": [str(v) for v in c.expected_loaded], "message": c.message}
        t = s["tof"]
        if t:
            out["tof"] = None if t.range != t.range or t.range == float("inf") else t.range
        return out

    def _broadcast(self):
        now = time.monotonic()
        if now - self._t_hz >= 1.0:
            dt = now - self._t_hz
            self.hz = {k: round(v / dt, 1) for k, v in self.counts.items()}
            self.counts = {}
            self._t_hz = now
        snap = self.snapshot()
        with self.lock:
            snap["logs"] = list(self.logs)[-40:]
        snap["hz"] = self.hz
        data = ("data: %s\n\n" % json.dumps(snap)).encode()
        for q in list(self.sse_clients):
            try:
                q.put_nowait(data)
            except queue.Full:
                pass

    # ------------------------------------------------------------------ commands
    def command(self, c):
        t = c.get("type")
        if t == "cmd_vel":
            m = Twist()
            m.linear.x, m.linear.y, m.angular.z = float(c.get("vx", 0)), float(c.get("vy", 0)), float(c.get("wz", 0))
            self.pub_vel.publish(m)
        elif t == "leg":
            cl = self.s["climb"]
            if cl and cl.state == "RUNNING":
                return {"ok": False, "error": "a climb is running: cancel it before moving the legs by hand"}
            self.pub_target[c["name"]].publish(Float32(data=float(c["target"])))
        elif t == "estop":
            self.pub_estop.publish(Bool(data=bool(c["value"])))
        elif t == "reset":
            if self.cli_reset.service_is_ready():
                self.cli_reset.call_async(Trigger.Request())
            else:
                return {"ok": False, "error": "/br/sim/reset not available (hardware mode?)"}
        elif t == "clear_fault":
            self.cli_clear.call_async(Trigger.Request())
        elif t == "scenario":
            self.pub_scen.publish(String(data=str(c["name"])))
        elif t == "climb":
            if not self.ac.server_is_ready():
                return {"ok": False, "error": "climb action server not running"}
            g = Climb.Goal(plan=str(c.get("plan", "step_300")), speed_scale=float(c.get("speed", 1.0)))
            fut = self.ac.send_goal_async(g)
            fut.add_done_callback(lambda f: setattr(self, "goal", f.result() if f.result() and f.result().accepted else None))
        elif t == "cancel":
            if self.goal is not None:
                self.goal.cancel_goal_async()
        else:
            return {"ok": False, "error": "unknown command %r" % t}
        return {"ok": True}

    def config(self):
        pdir = os.path.join(share_dir("br_climb") or "", "plans")
        plans = sorted(os.path.splitext(os.path.basename(p))[0] for p in glob.glob(os.path.join(pdir, "*.yaml")))
        t = self.cfg["terrain"]
        return {"robot": self.cfg["robot"], "drive": self.cfg["drive"], "plans": plans,
                "scenarios": {k: {"description": v["description"], "risers": v["risers"], "profile": v.get("profile")}
                      for k, v in t["scenarios"].items()},
                "scenario": self.get_parameter("scenario").value or t["scenario"]}

    def plan(self, name):
        pdir = os.path.join(share_dir("br_climb") or "", "plans")
        p = os.path.join(pdir, os.path.basename(name) + ".yaml")
        with open(p, encoding="utf-8") as f:
            return yaml.safe_load(f)

    # ------------------------------------------------------------------ HTTP
    def _make_handler(self, web):
        bridge = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype="application/json"):
                if isinstance(body, (dict, list)):
                    body = json.dumps(body).encode()
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?")[0]
                if path == "/events":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    q = queue.Queue(maxsize=20)
                    bridge.sse_clients.add(q)
                    try:
                        while True:
                            try:
                                self.wfile.write(q.get(timeout=5))
                            except queue.Empty:
                                self.wfile.write(b": keep-alive\n\n")
                            self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    finally:
                        bridge.sse_clients.discard(q)
                    return
                if path == "/api/config":
                    return self._send(200, bridge.config())
                if path.startswith("/api/plan/"):
                    try:
                        return self._send(200, bridge.plan(path[len("/api/plan/"):]))
                    except Exception as e:
                        return self._send(404, {"error": str(e)})
                name = "index.html" if path in ("/", "") else os.path.basename(path)
                f = os.path.join(web, name)
                if os.path.isfile(f):
                    ctype = mimetypes.guess_type(f)[0] or "application/octet-stream"
                    with open(f, "rb") as fh:
                        return self._send(200, fh.read(), ctype + ("; charset=utf-8" if ctype.startswith("text") or "javascript" in ctype else ""))
                self._send(404, {"error": "not found"})

            def do_POST(self):
                if self.path != "/api/cmd":
                    return self._send(404, {"error": "not found"})
                # a custom header forces a CORS preflight, which we never answer: other web pages in the
                # same browser therefore cannot POST drive commands to localhost
                if self.headers.get("X-BR") != "1":
                    return self._send(403, {"ok": False, "error": "missing X-BR header"})
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    res = bridge.command(json.loads(self.rfile.read(n) or b"{}"))
                except Exception as e:
                    res = {"ok": False, "error": str(e)}
                self._send(200, res)

        return H


def main(args=None):
    rclpy.init(args=args)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
