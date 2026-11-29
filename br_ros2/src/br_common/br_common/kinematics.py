"""Mecanum kinematics. Wheel order everywhere: FL, FR, RL, RR. Wheel speed in rad/s.

Standard "X" roller layout seen from above (rollers of FL and RR point one way, FR and RL the other):

    w_FL = (vx - vy - k*wz) / r        w_FR = (vx + vy + k*wz) / r
    w_RL = (vx + vy - k*wz) / r        w_RR = (vx - vy + k*wz) / r        k = lx + ly

If your wheels are the mirror layout, strafing will go the wrong way: swap the sign of vy here
(or swap the L/R wheels) after the first test on the real robot.
"""
import numpy as np


class Mecanum:
    def __init__(self, radius, lx, ly, sign=(1, 1, 1, 1)):
        self.r = float(radius)
        self.k = float(lx) + float(ly)
        self.sign = np.asarray(sign, dtype=float)
        k = self.k
        # rows: FL, FR, RL, RR ; columns: vx, vy, wz
        self.M = np.array([[1, -1, -k],
                           [1, 1, k],
                           [1, 1, -k],
                           [1, -1, k]], dtype=float)

    def inverse(self, vx, vy, wz):
        """Body twist -> 4 wheel speeds (rad/s), motor sign applied."""
        w = self.M @ np.array([vx, vy, wz]) / self.r
        return w * self.sign

    def forward(self, w, loaded=None):
        """4 wheel speeds (rad/s, motor sign applied) -> body twist (vx, vy, wz).

        `loaded` is an optional boolean mask: only wheels carrying weight can push the robot.
        With fewer than 3 independent loaded wheels the minimum-norm solution is returned
        (e.g. two loaded rear wheels give vx and wz but no strafing)."""
        w = np.asarray(w, dtype=float) * self.sign
        mask = np.ones(4, dtype=bool) if loaded is None else np.asarray(loaded, dtype=bool)
        if not mask.any():
            return 0.0, 0.0, 0.0
        sol, *_ = np.linalg.lstsq(self.M[mask], w[mask] * self.r, rcond=None)
        return float(sol[0]), float(sol[1]), float(sol[2])
