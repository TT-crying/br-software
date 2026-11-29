#!/usr/bin/env python3
"""Prints one CSV row at 20 Hz while a climb runs: handy for tuning the sequencer.

    ros2 run ... or:  python3 tools/trace.py > trace.csv      (needs the ROS environment sourced)
Columns: t, op_step, x_true, x_odom, vx_odom, H, loaded, wheel_cmd_FL, wheel_vel_FL, wheel_vel_RL,
         leg_front, leg_rear, torque_front, torque_rear, phase_front, phase_rear, blocked
"""
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

from br_interfaces.msg import BodyState, ClimbStatus, DriveState, LegState


class Trace(Node):
    def __init__(self):
        super().__init__("trace")
        self.b = self.o = self.d = self.c = None
        self.cmd = None
        self.cv = 0.0
        self.l = {}
        self.create_subscription(BodyState, "/br/body_state", lambda m: setattr(self, "b", m), 10)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "o", m), 10)
        self.create_subscription(DriveState, "/br/wheel_state", lambda m: setattr(self, "d", m), 10)
        self.create_subscription(ClimbStatus, "/br/climb_status", lambda m: setattr(self, "c", m), 10)
        self.create_subscription(Float32MultiArray, "/br/wheel_cmd", lambda m: setattr(self, "cmd", m), 10)
        self.create_subscription(Twist, "/br/climb/cmd_vel", lambda m: setattr(self, "cv", m.linear.x), 10)
        for n in ("front", "rear"):
            self.create_subscription(LegState, "/br/leg/%s/state" % n, lambda m, n=n: self.l.__setitem__(n, m), 10)
        self.t0 = time.time()
        self.create_timer(0.05, self.row)
        print("t,step,x_true,x_odom,vx_odom,H,loaded,cmdFL,velFL,velRL,legF,legR,trqF,trqR,phF,phR,blocked,climb_vx")

    def row(self):
        if not (self.b and self.o and self.d and self.c and self.cmd and len(self.l) == 2):
            return
        f, r = self.l["front"], self.l["rear"]
        print("%.2f,%d,%.4f,%.4f,%.3f,%.4f,%s,%.2f,%.2f,%.2f,%.4f,%.4f,%.2f,%.2f,%d,%d,%d,%.3f" % (
            time.time() - self.t0, self.c.step, self.b.x, self.o.pose.pose.position.x,
            self.o.twist.twist.linear.x, self.b.height, "+".join(self.b.loaded), self.cmd.data[0],
            self.d.wheel_vel[0], self.d.wheel_vel[2], f.position, r.position, f.torque, r.torque,
            f.phase, r.phase, int(self.b.blocked), self.cv), flush=True)


def main():
    rclpy.init()
    n = Trace()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
