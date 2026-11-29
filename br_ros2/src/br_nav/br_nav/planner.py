"""A* on the inflated planning grid, plus a holonomic (mecanum) path follower. Pure Python, no ROS."""
import heapq
import math
from typing import List, Optional, Tuple

import numpy as np

from br_nav.geometry import wrap

SQ2 = math.sqrt(2.0)
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


class Grid:
    def __init__(self, origin, res, blocked):
        self.ox, self.oy = origin
        self.res = res
        self.blocked = blocked
        self.ny, self.nx = blocked.shape

    def to_cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def to_xy(self, i, j):
        return self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res

    def inside(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny

    def free(self, i, j):
        return self.inside(i, j) and not self.blocked[j, i]

    def nearest_free(self, i, j, max_r=40):
        if self.free(i, j):
            return i, j
        for r in range(1, max_r):
            for di in range(-r, r + 1):
                for dj in (-r, r):
                    for a, b in ((i + di, j + dj), (i + dj, j + di)):
                        if self.free(a, b):
                            return a, b
        return None

    def line_free(self, a, b):
        """Every cell on the straight segment a -> b is free (supercover-ish sampling at half-cell spacing)."""
        (x0, y0), (x1, y1) = a, b
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / (self.res * 0.5)))
        for k in range(n + 1):
            t = k / n
            i, j = self.to_cell(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
            if not self.free(i, j):
                return False
        return True


def plan_path(grid: Grid, start_xy, goal_xy) -> Optional[List[Tuple[float, float]]]:
    s = grid.nearest_free(*grid.to_cell(*start_xy))
    g = grid.nearest_free(*grid.to_cell(*goal_xy))
    if s is None or g is None:
        return None
    openq = [(0.0, 0.0, s)]
    came = {}
    cost = {s: 0.0}
    while openq:
        _, c, cur = heapq.heappop(openq)
        if cur == g:
            break
        if c > cost.get(cur, 1e18) + 1e-9:
            continue
        for di, dj, w in NEIGHBOURS:
            nb = (cur[0] + di, cur[1] + dj)
            if not grid.free(*nb):
                continue
            if di and dj and not (grid.free(cur[0] + di, cur[1]) and grid.free(cur[0], cur[1] + dj)):
                continue                                         # no cutting corners
            nc = c + w
            if nc < cost.get(nb, 1e18):
                cost[nb] = nc
                came[nb] = cur
                h = math.hypot(g[0] - nb[0], g[1] - nb[1])
                heapq.heappush(openq, (nc + h, nc, nb))
    if g not in cost:
        return None
    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    cells.reverse()
    pts = [grid.to_xy(*c) for c in cells]
    pts[0], pts[-1] = tuple(start_xy), tuple(goal_xy) if grid.free(*grid.to_cell(*goal_xy)) else pts[-1]
    return smooth(grid, pts)


def smooth(grid: Grid, pts):
    """Greedy line-of-sight shortcutting: keep the fewest waypoints that stay in free space."""
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not grid.line_free(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def path_length(pts) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


class Follower:
    """Holonomic pure pursuit. The robot translates along the path while turning to the goal heading."""

    def __init__(self, cfg):
        F = cfg["nav"]["follower"]
        self.vmax, self.wmax, self.ld = float(F["v_max"]), float(F["w_max"]), float(F["lookahead"])
        self.decel, self.kp_goal, self.kp_yaw = float(F["decel"]), float(F["kp_goal"]), float(F["kp_yaw"])
        self.tol_xy, self.tol_yaw = float(F["goal_tol"]), float(F["yaw_tol"])
        self.path = []
        self.goal_yaw = 0.0
        self.seg = 0

    def set_path(self, path, goal_yaw):
        self.path, self.goal_yaw, self.seg = list(path), goal_yaw, 0

    def _closest(self, x, y):
        best, k = 1e18, self.seg
        for i in range(self.seg, len(self.path) - 1):
            (ax, ay), (bx, by) = self.path[i], self.path[i + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
            d = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
            if d < best:
                best, k = d, i
            elif d > best + 1.0:
                break
        self.seg = k
        return k

    def _target(self, x, y):
        """Point on the path `lookahead` ahead of the robot's projection."""
        k = self._closest(x, y)
        remaining = self.ld
        px, py = x, y
        for i in range(k, len(self.path) - 1):
            ax, ay = self.path[i]
            bx, by = self.path[i + 1]
            if i == k:                                  # start from the projection of the robot on this segment
                dx, dy = bx - ax, by - ay
                L2 = dx * dx + dy * dy
                t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
                ax, ay = ax + t * dx, ay + t * dy
            seg = math.hypot(bx - ax, by - ay)
            if seg >= remaining:
                f = remaining / seg if seg > 0 else 0.0
                return ax + (bx - ax) * f, ay + (by - ay) * f
            remaining -= seg
            px, py = bx, by
        return self.path[-1]

    def step(self, pose):
        """Returns (vx_body, vy_body, wz, done, info) for the current field-frame pose."""
        x, y, th = pose
        gx, gy = self.path[-1]
        dist = math.hypot(gx - x, gy - y)
        yaw_err = wrap(self.goal_yaw - th)
        tx, ty = self._target(x, y)
        ex, ey = tx - x, ty - y
        n = math.hypot(ex, ey)
        if dist < 1e-6 or n < 1e-6:
            speed = 0.0
            ux = uy = 0.0
        else:
            # cruise speed, braked so the robot can stop at the goal; proportional near the goal
            speed = min(self.vmax, math.sqrt(2.0 * self.decel * dist), self.kp_goal * dist)
            ux, uy = ex / n, ey / n
        vxf, vyf = ux * speed, uy * speed
        c, s = math.cos(th), math.sin(th)
        vx_b, vy_b = c * vxf + s * vyf, -s * vxf + c * vyf
        wz = max(-self.wmax, min(self.wmax, self.kp_yaw * yaw_err))
        done = dist < self.tol_xy and abs(yaw_err) < self.tol_yaw
        if dist < self.tol_xy:
            vx_b = vy_b = 0.0
        return vx_b, vy_b, wz, done, {"distance": dist, "yaw_error": yaw_err, "speed": speed}
