"""Planar (side-view) support model of the BR on stepped terrain.

This is the same geometry the climb plan was searched on (arm-study/stairs_2d/stairs_plan.py),
but run forwards: given where the chassis is along the terrain and how far each leg is extended,
find where the body comes to rest, which supports carry weight, how much, and whether anything
scrapes the terrain.

Coordinates: x along the terrain (robot drives toward +x), z up. The chassis datum height H is the
height of base_link above the START floor. With both legs at u = 0 on the floor, H = 0.

Supports:
  FW, RW  wheel pairs on the front / rear leg units. Wheel bottom z = H - u   (u = leg extension)
  FC, RC  passive casters, rigid on the chassis.     Caster bottom z = H + bottom_offset

The body is a rigid object that falls until it touches: H = max over supports and body parts of
the lowest height each one allows. Anything touching at that H is "loaded".
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

import numpy as np

G = 9.81
LOAD_TOL = 0.0015     # m: a support within 1.5 mm of the resting height is carrying weight
SUPPORT_NAMES = ("FW", "RW", "FC", "RC")


class Terrain:
    """1-D stepped terrain: height h0 for x < first riser, then `height` after each riser."""

    def __init__(self, risers: List[Tuple[float, float]], h0: float = 0.0):
        self.risers = sorted((float(x), float(h)) for x, h in risers)
        self.h0 = float(h0)

    def height(self, x: float) -> float:
        h = self.h0
        for xr, hr in self.risers:
            if x >= xr:
                h = hr
            else:
                break
        return h

    def max_height(self, x0: float, x1: float) -> float:
        m = max(self.height(x0), self.height(x1))
        for xr, hr in self.risers:
            if x0 <= xr <= x1:
                m = max(m, hr)
        return m

    def circle_center_min(self, xc: float, r: float) -> float:
        """Lowest centre height of a circle of radius r at x = xc that does not penetrate the terrain
        (resting on the flat under it, or on a riser's top edge)."""
        z = self.height(xc) + r
        prev = self.h0
        for xr, hr in self.risers:
            hu = max(prev, hr)
            dx = abs(xc - xr)
            if dx < r:
                z = max(z, hu + math.sqrt(r * r - dx * dx))
            prev = hr
        return z

    def on_flat(self, xc: float, margin: float = 0.010) -> bool:
        """True if the contact point is on a flat tread, not within `margin` of a riser edge."""
        g = self.height(xc)
        return self.height(xc - margin) == g and self.height(xc + margin) == g

    has_slope = False

    def slope_at(self, x: float) -> float:
        return 0.0

    def ray_forward(self, xw: float, zw: float) -> float:
        """Distance a horizontal ray from (xw, zw) travels before it hits the terrain (inf if it never does)."""
        dist, prev = float("inf"), self.h0
        for xr, hr in self.risers:
            if xr > xw and min(prev, hr) <= zw <= max(prev, hr):
                dist = min(dist, xr - xw)
            prev = hr
        return dist


class ProfileTerrain(Terrain):
    """Terrain as a polyline of (x, z) points: sloped segments (a ramp) and vertical jumps (equal x) both work.
    Beyond the first / last point the terrain continues flat at that point's height."""

    has_slope = True

    def __init__(self, pts):
        self.pts = [(float(x), float(z)) for x, z in pts]
        self.risers = []
        self.h0 = self.pts[0][1]

    def _segs(self):
        return zip(self.pts[:-1], self.pts[1:])

    def height(self, x: float) -> float:
        if x <= self.pts[0][0]:
            return max(z for px, z in self.pts if px == self.pts[0][0])
        if x >= self.pts[-1][0]:
            return max(z for px, z in self.pts if px == self.pts[-1][0])
        h = -1e9
        for (xa, za), (xb, zb) in self._segs():
            if xa <= x <= xb:
                h = max(h, max(za, zb) if xb == xa else za + (zb - za) * (x - xa) / (xb - xa))
        return h

    def max_height(self, x0: float, x1: float) -> float:
        m = max(self.height(x0), self.height(x1))
        for px, pz in self.pts:
            if x0 <= px <= x1:
                m = max(m, pz)
        return m

    def slope_at(self, x: float) -> float:
        for (xa, za), (xb, zb) in self._segs():
            if xb > xa and xa <= x <= xb:
                return (zb - za) / (xb - xa)
        return 0.0

    def circle_center_min(self, xc: float, r: float) -> float:
        z = -1e9
        for (xa, za), (xb, zb) in self._segs():
            if xb - xa < 1e-9:
                continue                                    # vertical faces: their corners are handled below
            m = (zb - za) / (xb - xa)
            sq = math.sqrt(1.0 + m * m)
            fx = xc + r * m / sq                             # where the circle would touch the line
            if xa <= fx <= xb:
                z = max(z, za + m * (fx - xa) + r / sq)
        for px, pz in self.pts:
            dx = abs(xc - px)
            if dx < r:
                z = max(z, pz + math.sqrt(r * r - dx * dx))
        if z < -1e8:                                         # far from every segment: flat continuation
            z = self.height(xc) + r
        return max(z, self.height(xc) + 0.0)

    def on_flat(self, xc: float, margin: float = 0.010) -> bool:
        g = self.height(xc)
        return abs(self.height(xc - margin) - g) < 1e-9 and abs(self.height(xc + margin) - g) < 1e-9

    def ray_forward(self, xw: float, zw: float) -> float:
        dist = float("inf")
        for (xa, za), (xb, zb) in self._segs():
            lo, hi = min(za, zb), max(za, zb)
            if not (lo <= zw <= hi):
                continue
            if xb == xa:
                xh = xa
            elif zb == za:
                continue
            else:
                xh = xa + (zw - za) * (xb - xa) / (zb - za)
            if xh >= xw:
                dist = min(dist, xh - xw)
        return dist


@dataclass
class Support:
    name: str
    x: float              # robot frame
    r: float
    wheel: bool
    leg: str = ""         # "front" | "rear" for wheels
    bottom_offset: float = 0.0   # casters: bottom z = H + offset


@dataclass
class Part:
    name: str
    x0: float
    x1: float
    z: float              # underside height above the chassis datum


@dataclass
class Settle:
    height: float                       # H
    loaded: List[str]
    bounds: Dict[str, float]            # lowest H each support / "part:<name>" allows
    load_n: Dict[str, float]            # N per support (0 if not loaded)
    com_x: float
    margin_front: float                 # front-most loaded support x - COM
    margin_rear: float                  # COM - rear-most loaded support x
    stable: bool
    clearance: Dict[str, float]         # per part: H + z - terrain max
    clearance_min: float
    clearance_part: str
    resting_on_part: str                # non-empty if the body is sitting on a chassis part
    terrain_under: float
    pitch: float = 0.0                  # rad, nose up positive (only non-zero on sloped terrain)
    valid: bool = True                  # False: no rest pose exists (the body is wedged into the terrain)


class BodyModel:
    def __init__(self, cfg: dict, terrain: Terrain):
        rb = cfg["robot"]
        w = rb["wheels"]
        c = rb["casters"]
        self.mass = float(rb["mass_kg"])
        self.com_x = float(rb["com_x"])
        self.com_z = float(rb.get("com_z_base", 0.24))
        self.stroke = tuple(rb["legs"]["stroke"])
        self.terrain = terrain
        self.supports: List[Support] = [
            Support("FW", w["x_front"], w["radius"], True, "front"),
            Support("RW", w["x_rear"], w["radius"], True, "rear"),
            Support("FC", c["front"]["x"], c["front"]["radius"], False, "", c["front"]["bottom_offset"]),
            Support("RC", c["rear"]["x"], c["rear"]["radius"], False, "", c["rear"]["bottom_offset"]),
        ]
        self.parts: List[Part] = [Part(p["name"], p["x0"], p["x1"], p["z"]) for p in rb["body_parts"]]

    # ------------------------------------------------------------------ rest height
    def support_bound(self, s: Support, D: float, u: Dict[str, float]) -> float:
        bmin = self.terrain.circle_center_min(D + s.x, s.r) - s.r        # lowest allowed bottom z
        return bmin + u[s.leg] if s.wheel else bmin - s.bottom_offset

    def rest_height(self, D: float, u: Dict[str, float]) -> Tuple[float, str]:
        """(H, name of the constraint that holds the body up)."""
        best, who = -1e9, ""
        for s in self.supports:
            b = self.support_bound(s, D, u)
            if b > best:
                best, who = b, s.name
        for p in self.parts:
            b = self.terrain.max_height(D + p.x0, D + p.x1) - p.z
            if b > best:
                best, who = b, "part:" + p.name
        return best, who

    def settle(self, D: float, u: Dict[str, float], tol: float = LOAD_TOL) -> Settle:
        if self.terrain.has_slope:
            return self.settle_pitch(D, u, tol)
        bounds: Dict[str, float] = {}
        for s in self.supports:
            bounds[s.name] = self.support_bound(s, D, u)
        for p in self.parts:
            bounds["part:" + p.name] = self.terrain.max_height(D + p.x0, D + p.x1) - p.z
        H = max(bounds.values())

        loaded = [s.name for s in self.supports if bounds[s.name] >= H - tol]
        resting = [k[5:] for k, v in bounds.items() if k.startswith("part:") and v >= H - tol]

        # statics: weight is shared by every loaded support so that sum(w) = m g and sum(w x) = m g x_com
        com = D + self.com_x
        xs = {s.name: D + s.x for s in self.supports}
        w = self._distribute([xs[n] for n in loaded], com, self.mass * G)
        load_n = {s.name: 0.0 for s in self.supports}
        for n, wi in zip(loaded, w):
            load_n[n] = wi

        lx = [xs[n] for n in loaded] or [com]
        margin_front = max(lx) - com
        margin_rear = com - min(lx)
        stable = margin_front > 0.0 and margin_rear > 0.0

        clearance = {p.name: H + p.z - self.terrain.max_height(D + p.x0, D + p.x1) for p in self.parts}
        cp = min(clearance, key=clearance.get)
        return Settle(
            height=H, loaded=loaded, bounds=bounds, load_n=load_n, com_x=com,
            margin_front=margin_front, margin_rear=margin_rear, stable=stable,
            clearance=clearance, clearance_min=clearance[cp], clearance_part=cp,
            resting_on_part=resting[0] if resting else "", terrain_under=self.terrain.height(D),
        )

    @staticmethod
    def _distribute(xs: List[float], com: float, weight: float) -> List[float]:
        """Non-negative minimum-norm load sharing along one axis."""
        n = len(xs)
        if n == 0:
            return []
        if n == 1:
            return [weight]
        idx = list(range(n))
        w = np.zeros(n)
        while idx:
            A = np.array([[1.0] * len(idx), [xs[i] for i in idx]])
            b = np.array([weight, weight * com])
            if len(idx) == 1:
                w[:] = 0.0
                w[idx[0]] = weight
                break
            sol = A.T @ np.linalg.solve(A @ A.T, b)
            if np.all(sol >= -1e-9):
                w[:] = 0.0
                for i, v in zip(idx, sol):
                    w[i] = max(0.0, float(v))
                break
            worst = idx[int(np.argmin(sol))]
            idx.remove(worst)
        return [float(v) for v in w]

    # ------------------------------------------------------------------ rest pose with pitch (sloped terrain)
    def _elements(self, u):
        out = []
        for s in self.supports:
            z = (s.r - u[s.leg]) if s.wheel else (s.bottom_offset + s.r)
            out.append((s.name, s.x, z, s.r))
        return out

    def settle_pitch(self, D: float, u: Dict[str, float], tol: float = LOAD_TOL) -> Settle:
        """Rigid body in the x-z plane on polyline terrain: find height Z and pitch th (nose up positive) of the
        chassis datum. The body rests on two supports (a pair, tried in turn): both touch, the others must not
        penetrate, and the COM must lie between them. Of all such poses the lowest COM wins."""
        T = self.terrain
        els = self._elements(u)

        def zreq(el, th):
            _, x, z, r = el
            c, sn = math.cos(th), math.sin(th)
            return T.circle_center_min(D + x * c - z * sn, r) - (x * sn + z * c)

        best = None
        n = len(els)
        grid = [-0.45 + 0.9 * k / 30 for k in range(31)]
        for i in range(n):
            for j in range(i + 1, n):
                f = lambda th: zreq(els[i], th) - zreq(els[j], th)
                fv = [f(t) for t in grid]
                roots = []
                for k in range(len(grid) - 1):
                    if fv[k] == 0.0:
                        roots.append(grid[k])
                    elif fv[k] * fv[k + 1] < 0:
                        a, b, fa = grid[k], grid[k + 1], fv[k]
                        for _ in range(24):
                            mid = 0.5 * (a + b)
                            fm = f(mid)
                            if fa * fm <= 0:
                                b = mid
                            else:
                                a, fa = mid, fm
                        roots.append(0.5 * (a + b))
                for th in roots:
                    Z = zreq(els[i], th)
                    if any(zreq(e, th) > Z + 1e-6 for e in els):
                        continue                                     # something else would penetrate
                    c, sn = math.cos(th), math.sin(th)
                    xi = D + els[i][1] * c - els[i][2] * sn
                    xj = D + els[j][1] * c - els[j][2] * sn
                    comx = D + self.com_x * c - self.com_z * sn
                    stable = min(xi, xj) <= comx <= max(xi, xj)
                    comz = Z + self.com_x * sn + self.com_z * c
                    key = (0 if stable else 1, comz)
                    if best is None or key < best[0]:
                        best = (key, th, Z, stable)
        if best is None:                                              # wedged: no pose exists
            return Settle(height=1e3, loaded=[], bounds={}, load_n={s.name: 0.0 for s in self.supports},
                          com_x=D + self.com_x, margin_front=0.0, margin_rear=0.0, stable=False, clearance={},
                          clearance_min=-1.0, clearance_part="", resting_on_part="", terrain_under=T.height(D),
                          pitch=0.0, valid=False)
        _, th, Z, stable = best
        c, sn = math.cos(th), math.sin(th)
        loaded = [e[0] for e in els if zreq(e, th) >= Z - tol]
        xs = {e[0]: D + e[1] * c - e[2] * sn for e in els}
        comx = D + self.com_x * c - self.com_z * sn
        w = self._distribute([xs[k] for k in loaded], comx, self.mass * G)
        load_n = {s.name: 0.0 for s in self.supports}
        for k, wi in zip(loaded, w):
            load_n[k] = wi
        lx = [xs[k] for k in loaded] or [comx]
        # chassis parts: clearance of the underside (sampled along its length) over the terrain
        clearance = {}
        for p in self.parts:
            m = 1e9
            for k in range(7):
                px = p.x0 + (p.x1 - p.x0) * k / 6.0
                wx = D + px * c - p.z * sn
                wz = Z + px * sn + p.z * c
                m = min(m, wz - T.height(wx))
            clearance[p.name] = m
        cp = min(clearance, key=clearance.get)
        resting = [k for k, v in clearance.items() if v < tol]
        return Settle(height=Z, loaded=loaded, bounds={}, load_n=load_n, com_x=comx,
                      margin_front=max(lx) - comx, margin_rear=comx - min(lx), stable=stable and max(lx) - comx > 0
                      and comx - min(lx) > 0, clearance=clearance, clearance_min=clearance[cp], clearance_part=cp,
                      resting_on_part=resting[0] if resting else "", terrain_under=T.height(D), pitch=th, valid=True)

    # ------------------------------------------------------------------ helpers
    def leg_load(self, st: Settle) -> Dict[str, float]:
        """Force carried by each leg (N): the weight on its wheel pair."""
        return {"front": st.load_n["FW"], "rear": st.load_n["RW"]}


def make_terrain(cfg: dict, scenario: str = None) -> Terrain:
    """Terrain for a robot.yaml scenario: a polyline `profile` (ramps) if it has one, else the riser list."""
    from br_common.params import terrain_profile, terrain_risers
    prof = terrain_profile(cfg, scenario)
    return ProfileTerrain(prof) if prof else Terrain(terrain_risers(cfg, scenario))
