"""Offline climb planner.

Ported from br-robot/arm-study/stairs_2d/stairs_plan.py (the 2-D study that proved the sequence), with
the geometry now read from br_common/config/robot.yaml and the result exported as a machine-readable
plan (plans/<name>.yaml) that the climb_manager executes.

Search: Dijkstra over (chassis x D, body height H, set of loaded supports, kind of the last move), 10 mm grid.
  moves  drive +-10 mm      needs a loaded driven wheel
         body  +-10 mm      raise / lower on the legs; only while no caster is loaded
         load / unload one support
A state is valid only if (same rules as the study):
  - statically stable: a loaded support >= 30 mm ahead of the COM and one >= 30 mm behind it
  - every loaded support is flat on a tread, >= nose margin from the riser edge
  - leg extension inside its stroke
  - every unloaded wheel / caster and every chassis part clears the terrain by >= 5 mm
Extra over the study:
  - wheels and casters are planned with `inflate` extra radius, the nose margin is larger and chassis parts get a
    horizontal `part_margin`, so a few millimetres of drive error on the real robot cannot cause a collision
  - changing the kind of move (drive <-> legs) costs `t_switch` seconds (settle + verify), so the plan prefers
    fewer, longer moves
  - runs of load/unload steps are merged into one step where the physics model says every intermediate leg
    position is safe; the logical "caster just touches" steps become pre-checks

    python -m br_climb.planner --scenario step_300 --out plans/step_300.yaml
"""
import argparse
import heapq
import os
import sys
from typing import Dict, List, Optional, Tuple

import yaml

from br_common.params import load_robot, terrain_risers
from br_common.physics import BodyModel, Terrain

NAMES = ("FW", "RW", "FC", "RC")
BIT = {n: 1 << i for i, n in enumerate(NAMES)}
SUPPORT_LABEL = {"FW": "front wheels", "RW": "rear wheels", "FC": "front casters", "RC": "rear casters"}


def bits_to_names(m: int) -> List[str]:
    return [n for n in NAMES if m & BIT[n]]


class Planner:
    def __init__(self, cfg: dict, risers, v_drive=0.4, v_leg=None, t_load=0.25, clear_margin=0.005,
                 stability_margin=0.030, nose=0.020, inflate=0.008, part_margin=0.020, grid_mm=10, t_switch=0.35):
        self.cfg = cfg
        self.terr = Terrain(risers)
        self.model = BodyModel(cfg, self.terr)
        self.sup = {s.name: s for s in self.model.supports}
        self.com_x = self.model.com_x
        self.lo, self.hi = self.model.stroke
        self.v_drive = v_drive
        self.v_leg = v_leg or cfg["robot"]["legs"]["max_speed"]
        self.t_load = t_load
        self.M = clear_margin
        self.stab = stability_margin
        self.nose = nose
        self.inflate = inflate
        self.part_margin = part_margin
        self.t_switch = t_switch
        self.grid = grid_mm
        self._cache: Dict[Tuple[int, int, int], Optional[dict]] = {}

    # --------------------------------------------------------------- geometry
    def clear(self, xc: float, zb: float, r: float) -> bool:
        """A circle of radius r with its lowest point at height zb does not penetrate the terrain."""
        return zb >= self.terr.circle_center_min(xc, r) - r - 1e-6

    def feasible(self, D: int, H: int, S: int) -> Optional[dict]:
        key = (D, H, S)
        if key not in self._cache:
            self._cache[key] = self._feasible(D, H, S)
        return self._cache[key]

    def _feasible(self, D: int, H: int, S: int) -> Optional[dict]:
        Dm, Hm = D / 1000.0, H / 1000.0
        com = Dm + self.com_x
        xs = [Dm + self.sup[n].x for n in bits_to_names(S)]
        if not xs:
            return None
        if not (any(x > com + self.stab for x in xs) and any(x < com - self.stab for x in xs)):
            return None
        for p in self.model.parts:
            if Hm + p.z < self.terr.max_height(Dm + p.x0 - self.part_margin, Dm + p.x1 + self.part_margin) + self.M:
                return None
        u: Dict[str, Optional[float]] = {}
        for n in NAMES:
            s = self.sup[n]
            xc = Dm + s.x
            re = s.r + self.inflate
            if S & BIT[n]:
                g = self.terr.height(xc)
                if not self.terr.on_flat(xc, self.nose):
                    return None
                if s.wheel:
                    uu = Hm - g
                    if not (self.lo - 1e-9 <= uu <= self.hi + 1e-9):
                        return None
                    if not self.clear(xc, g, re):
                        return None
                    u[s.leg] = round(uu, 6)
                else:
                    if abs(Hm + s.bottom_offset - g) > 1e-6:
                        return None
                    if not self.clear(xc, g, re):
                        return None
            else:
                if s.wheel:      # parked at full retraction, must still clear the terrain
                    zb = Hm - self.lo
                    if not self.clear(xc, zb - self.M, re):
                        return None
                    u[s.leg] = None
                else:            # may touch without carrying load
                    if not self.clear(xc, Hm + s.bottom_offset, re):
                        return None
        return u

    # --------------------------------------------------------------- search
    def plan(self, D0: int = 0):
        g = self.grid
        last_x = self.terr.risers[-1][0] if self.terr.risers else 0.0
        goal_D = int(round((last_x + 0.330) * 1000 / g)) * g
        goal_H = int(round(self.terr.risers[-1][1] * 1000)) if self.terr.risers else 0
        start3 = (D0, 0, BIT["FW"] | BIT["RW"])
        if self.feasible(*start3) is None:
            raise RuntimeError("start state is not feasible: check the start pose / robot.yaml")
        start = start3 + (0,)             # 4th element: kind of the last move (0 none, 1 drive, 2 body, 3 load/unload)
        dist = {start: 0.0}
        prev = {}
        pq = [(0.0, start)]
        n = 0
        while pq:
            c, st = heapq.heappop(pq)
            if dist.get(st, 1e18) < c - 1e-12:
                continue
            D, H, S, k = st
            n += 1
            if D >= goal_D and S == (BIT["FW"] | BIT["RW"]) and H == goal_H:
                return self._export(start, st, prev, dist, n)
            nb = []
            if S & (BIT["FW"] | BIT["RW"]):
                for dD in (g, -g):
                    nb.append(((D + dD, H, S, 1), g / 1000.0 / self.v_drive, "drive", 1))
            if not (S & (BIT["FC"] | BIT["RC"])):
                for dH in (g, -g):
                    nb.append(((D, H + dH, S, 2), g / 1000.0 / self.v_leg, "body", 2))
            for name in NAMES:
                nb.append(((D, H, S ^ BIT[name], 3), self.t_load,
                           ("unload " if S & BIT[name] else "load ") + name, 3))
            for nst, w, what, kind in nb:
                if not (D0 - 100 <= nst[0] <= goal_D + 20 and -30 <= nst[1] <= 1000):
                    continue
                if self.feasible(nst[0], nst[1], nst[2]) is None:
                    continue
                switch = self.t_switch if (k in (1, 2) and kind in (1, 2) and k != kind) else 0.0
                nc = c + w + switch
                if nc < dist.get(nst, 1e18) - 1e-12:
                    dist[nst] = nc
                    prev[nst] = (st, what)
                    heapq.heappush(pq, (nc, nst))
        return None

    def _legs(self, st) -> Dict[str, float]:
        u = self.feasible(*st[:3])
        return {"front": u["front"] if u["front"] is not None else self.lo,
                "rear": u["rear"] if u["rear"] is not None else self.lo}

    def _fields(self, kind, st, what):
        D, H, S, _k = st
        f = {"D": round(D / 1000.0, 4), "H": round(H / 1000.0, 4),
             "loaded": bits_to_names(S), "legs": {k: round(v, 4) for k, v in self._legs(st).items()}}
        if kind in ("load", "unload"):
            f["support"] = what.split()[1]
        return f

    def _export(self, start, goal, prev, dist, expanded):
        path = [goal]
        acts = []
        while path[-1] in prev:
            p, what = prev[path[-1]]
            acts.append(what)
            path.append(p)
        path.reverse()
        acts.reverse()
        ops: List[dict] = []
        for st, what in zip(path[1:], acts):
            kind = what.split()[0]
            if kind in ("drive", "body") and ops and ops[-1]["op"] == kind:
                ops[-1].update(self._fields(kind, st, what))
                continue
            ops.append(dict(op=kind, **self._fields(kind, st, what)))
        raw = len(ops)
        ops = self._merge(ops, self._legs(start))
        for o in ops:
            o["note"] = self._note(o)
            o.pop("parts", None)
        return {
            "name": None,
            "est_time_s": round(dist[goal], 2),
            "start_D": start[0] / 1000.0,
            "planner": {"expanded_states": expanded, "inflate_m": self.inflate, "nose_m": self.nose,
                        "part_margin_m": self.part_margin, "t_switch_s": self.t_switch,
                        "v_drive": self.v_drive, "v_leg": self.v_leg, "raw_ops": raw, "merged_ops": len(ops)},
            "ops": ops,
        }

    # --------------------------------------------------------------- merging leg-only steps
    def _safe_leg_path(self, D: float, u0: Dict[str, float], u1: Dict[str, float]) -> bool:
        """Both legs move together from u0 to u1 with the chassis standing still at D. Is every intermediate
        state physically safe? Checked with the same support model the simulator uses."""
        for i in range(0, 101):
            t = i / 100.0
            u = {k: u0[k] + t * (u1[k] - u0[k]) for k in u0}
            st = self.model.settle(D, u)
            if not st.stable or st.clearance_min < 0.003 or st.resting_on_part:
                return False
        return True

    def _merge(self, ops: List[dict], start_legs: Dict[str, float]) -> List[dict]:
        """Join runs of load/unload steps into one 'legs' step. A logical step (a caster just touching, no leg
        moves) becomes a pre-check; leg moves that do not depend on each other then run at the same time."""
        out: List[dict] = []
        before: List[Dict[str, float]] = []     # legs before each element of `out`
        for o in ops:
            o = dict(o)
            lab = self._label(o)
            if out and out[-1]["op"] in ("load", "unload", "legs") and o["op"] in ("load", "unload"):
                cur = out[-1]
                if abs(cur["D"] - o["D"]) < 1e-9 and abs(cur["H"] - o["H"]) < 1e-9 \
                        and self._safe_leg_path(o["D"], before[-1], o["legs"]):
                    merged = dict(o)
                    merged["op"] = "legs"
                    merged.pop("support", None)
                    if "precheck" in cur:
                        merged["precheck"] = cur["precheck"]
                    elif cur["legs"] == before[-1]:        # the first step moved no leg: its loaded set is a pre-check
                        merged["precheck"] = cur["loaded"]
                    merged["parts"] = cur["parts"] + [lab]
                    out[-1] = merged
                    continue
            o["parts"] = [lab]
            before.append(dict(out[-1]["legs"]) if out else dict(start_legs))
            out.append(o)
        return out

    @staticmethod
    def _label(o):
        if o["op"] == "load":
            return "%s take weight" % SUPPORT_LABEL[o["support"]]
        if o["op"] == "unload":
            return "lift %s" % SUPPORT_LABEL[o["support"]]
        return o["op"]

    @staticmethod
    def _note(o):
        if o["op"] == "drive":
            return "drive to x = %.3f m" % o["D"]
        if o["op"] == "body":
            return "legs set body height to %.0f mm" % (o["H"] * 1000)
        return " + ".join(o["parts"])


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", default="step_300")
    ap.add_argument("--out", default="")
    ap.add_argument("--inflate", type=float, default=0.008)
    ap.add_argument("--nose", type=float, default=0.020)
    ap.add_argument("--v-drive", type=float, default=0.0, help="m/s; default from robot.yaml drive.plan_speed")
    ap.add_argument("--v-leg", type=float, default=0.0, help="m/s; default from robot.yaml legs.max_speed")
    ap.add_argument("--t-switch", type=float, default=0.35)
    ap.add_argument("--config", default="")
    a = ap.parse_args(argv)
    cfg = load_robot(a.config or None)
    v_drive = a.v_drive or cfg["drive"].get("plan_speed", 0.4)
    pl = Planner(cfg, terrain_risers(cfg, a.scenario), v_drive=v_drive, v_leg=a.v_leg or None,
                 inflate=a.inflate, nose=a.nose, t_switch=a.t_switch)
    res = pl.plan()
    if res is None:
        print("%s: NO SOLUTION (the mechanism cannot do this terrain)" % a.scenario)
        return 2
    res["name"] = a.scenario
    res["description"] = cfg["terrain"]["scenarios"][a.scenario]["description"]
    res["terrain"] = [[x, h] for x, h in terrain_risers(cfg, a.scenario)]
    p = res["planner"]
    print("%s: %d steps (%d before merging), planner estimate %.1f s (drive %.2f m/s, legs %.2f m/s)"
          % (a.scenario, p["merged_ops"], p["raw_ops"], res["est_time_s"], p["v_drive"], p["v_leg"]))
    for i, o in enumerate(res["ops"]):
        print("  %2d  %-6s H=%.3f D=%.3f  legs F %+.3f R %+.3f  loaded %-12s %s"
              % (i + 1, o["op"], o["H"], o["D"], o["legs"]["front"], o["legs"]["rear"], "+".join(o["loaded"]), o["note"]))
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w", encoding="utf-8", newline="\n") as f:
            f.write("# Generated by br_climb.planner from robot.yaml. Do not edit by hand: re-run the planner.\n")
            yaml.safe_dump(res, f, sort_keys=False, default_flow_style=None)
        print("wrote", a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
