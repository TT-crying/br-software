import os

import pytest

from br_climb.planner import Planner
from br_common.params import load_robot, terrain_risers


@pytest.fixture(scope="module")
def cfg():
    return load_robot()


def test_step_300_has_a_plan(cfg):
    res = Planner(cfg, terrain_risers(cfg, "step_300")).plan()
    assert res is not None
    ops = res["ops"]
    assert ops[-1]["H"] == pytest.approx(0.30)
    assert ops[-1]["legs"] == {"front": 0.0, "rear": 0.0}
    assert set(ops[-1]["loaded"]) == {"FW", "RW"}
    assert res["est_time_s"] < 10


def test_every_leg_target_is_inside_the_stroke(cfg):
    lo, hi = cfg["robot"]["legs"]["stroke"]
    res = Planner(cfg, terrain_risers(cfg, "step_300")).plan()
    for o in res["ops"]:
        for v in o["legs"].values():
            assert lo - 1e-9 <= v <= hi + 1e-9


def test_current_design_cannot_climb_the_4_stairs(cfg):
    """Matches the 2-D study (2026-11-05): with rigid casters the BR cannot climb ground -> L1 stairs."""
    assert Planner(cfg, terrain_risers(cfg, "stairs_4x150")).plan() is None


def test_flat_terrain_needs_no_plan(cfg):
    # no risers -> nothing to climb; the planner reports the trivial case without crashing
    pl = Planner(cfg, [])
    assert pl.feasible(0, 0, 0b0011) is not None
