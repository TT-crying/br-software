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


class BodyModel:
    def __init__(self, cfg: dict, terrain: Terrain):
        rb = cfg["robot"]
        w = rb["wheels"]
        c = rb["casters"]
        self.mass = float(rb["mass_kg"])
        self.com_x = float(rb["com_x"])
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

    def settle(self, D: float, u: Dict[str, float]) -> Settle:
        bounds: Dict[str, float] = {}
        for s in self.supports:
            bounds[s.name] = self.support_bound(s, D, u)
        for p in self.parts:
            bounds["part:" + p.name] = self.terrain.max_height(D + p.x0, D + p.x1) - p.z
        H = max(bounds.values())

        loaded = [s.name for s in self.supports if bounds[s.name] >= H - LOAD_TOL]
        resting = [k[5:] for k, v in bounds.items() if k.startswith("part:") and v >= H - LOAD_TOL]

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

    # ------------------------------------------------------------------ helpers
    def leg_load(self, st: Settle) -> Dict[str, float]:
        """Force carried by each leg (N): the weight on its wheel pair."""
        return {"front": st.load_n["FW"], "rear": st.load_n["RW"]}
