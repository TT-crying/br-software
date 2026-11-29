"""Synthetic 2-D lidar and IMU for the simulator, from the true pose and the field model."""
import math

import numpy as np

from br_nav.geometry import compose, wrap


class LidarModel:
    def __init__(self, cfg, field):
        L = cfg["nav"]["lidar"]
        self.field = field
        self.mount = (float(L["x"]), float(L["y"]), float(L["yaw"] if "yaw" in L else 0.0))
        self.z = float(L["z"])
        self.n = int(L["beams"])
        self.rmin, self.rmax = float(L["range_min"]), float(L["range_max"])
        self.sigma = float(L["noise_sigma"])
        self.angles = -math.pi + 2 * math.pi * np.arange(self.n) / self.n           # in the sensor frame
        self.angle_min = float(self.angles[0])
        self.angle_inc = 2 * math.pi / self.n

    def scan(self, pose, height: float = 0.0, rng=None):
        """Ranges (m) for a robot at `pose` in the field frame, datum `height` above the floor. inf = no return."""
        sx, sy, sth = compose(pose, self.mount)
        rects = self.field.obstacles(height + self.z)
        r = self.field.raycast((sx, sy), sth + self.angles, rects, self.rmax)
        if rng is not None:
            r = r + rng.normal(0.0, self.sigma, r.shape)
        r = np.where((r < self.rmin) | (r > self.rmax), np.inf, r)
        return r


class ImuModel:
    """Yaw-rate gyro with a constant bias, a slow random walk and white noise (BNO055-class)."""

    def __init__(self, cfg, rng):
        I = cfg["nav"]["imu"]
        self.rng = rng
        self.noise, self.walk = float(I["gyro_noise"]), float(I["bias_walk"])
        self.bias = float(I["gyro_bias"]) * (1.0 if rng.random() < 0.5 else -1.0)

    def sample(self, true_wz: float, dt: float) -> float:
        self.bias += self.rng.normal(0.0, self.walk * math.sqrt(max(dt, 1e-6)))
        return true_wz + self.bias + self.rng.normal(0.0, self.noise)
