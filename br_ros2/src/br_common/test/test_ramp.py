import math

import pytest

from br_common.params import load_robot
from br_common.physics import BodyModel, G, ProfileTerrain, Terrain, make_terrain

SLOPE = math.atan(0.6 / 3.45)          # the rulebook ramp, about 9.87 degrees


@pytest.fixture(scope="module")
def cfg():
    return load_robot()


@pytest.fixture(scope="module")
def ramp(cfg):
    return BodyModel(cfg, make_terrain(cfg, "ramp_L1"))


STAND = {"front": 0.0, "rear": 0.0}


def test_make_terrain_picks_the_profile_for_ramp_scenarios(cfg):
    assert isinstance(make_terrain(cfg, "ramp_L1"), ProfileTerrain)
    assert type(make_terrain(cfg, "step_300")) is Terrain


def test_profile_terrain_height_and_slope():
    t = ProfileTerrain([(-1, 0), (0, 0), (1, 0.5), (2, 0.5)])
    assert t.height(-5) == 0 and t.height(0.5) == pytest.approx(0.25) and t.height(9) == 0.5
    assert t.slope_at(0.5) == pytest.approx(0.5) and t.slope_at(1.5) == 0.0


def test_a_circle_on_a_slope_sits_r_over_cos_above_the_line():
    t = ProfileTerrain([(-5, 0), (0, 0), (4, 1.0), (9, 1.0)])
    m = 0.25
    r = 0.05
    z = t.circle_center_min(2.0, r)
    assert z == pytest.approx(0.5 + r * math.sqrt(1 + m * m), abs=1e-6)


def test_ray_hits_the_ramp_surface():
    t = ProfileTerrain([(-5, 0), (0.5, 0), (3.95, 0.6), (6, 0.6)])
    # a horizontal ray at 0.3 m height crosses the slope half way up
    assert t.ray_forward(0.0, 0.3) == pytest.approx(0.5 + 3.45 / 2, abs=1e-6)
    assert t.ray_forward(0.0, 0.9) == float("inf")


def test_flat_ground_matches_the_level_model(cfg, ramp):
    st = ramp.settle(0.0, STAND)
    assert st.valid and st.pitch == pytest.approx(0.0, abs=1e-6)
    assert st.height == pytest.approx(0.0, abs=1e-6)
    assert set(st.loaded) == {"FW", "RW"}
    assert sum(st.load_n.values()) == pytest.approx(cfg["robot"]["mass_kg"] * G, rel=1e-6)


def test_robot_pitches_to_the_ramp_slope(ramp):
    st = ramp.settle(2.2, STAND)                 # well inside the ramp: both wheel pairs on the slope
    assert st.valid and st.stable
    assert st.pitch == pytest.approx(SLOPE, abs=0.01)
    assert set(st.loaded) >= {"FW", "RW"}


def test_chassis_clears_the_ramp_everywhere(ramp):
    worst = 1e9
    x = 0.0
    while x < 4.6:
        st = ramp.settle(x, {"front": 0.025, "rear": 0.025})     # the study: keep the legs ~25 mm extended on the ramp
        assert st.valid and st.stable
        worst = min(worst, st.clearance_min)
        x += 0.05
    assert worst > 0.02


def test_the_front_wheels_cannot_drive_into_a_riser_like_wall():
    t = ProfileTerrain([(-3, 0), (0.5, 0), (0.5, 0.3), (3, 0.3)])
    cfg = load_robot()
    m = BodyModel(cfg, t)
    st = m.settle(0.5 - 0.25, STAND)             # front wheel centre at the wall: the body would have to climb
    assert (not st.valid) or st.height > 0.2


def test_ends_up_standing_on_l1(ramp):
    st = ramp.settle(4.6, STAND)
    assert st.valid and st.pitch == pytest.approx(0.0, abs=0.01)
    assert st.height == pytest.approx(0.6, abs=0.01)


def test_drive_torque_and_grip_needed_on_the_ramp(cfg):
    """Your 2-D study: mu >= 0.17 and 3.6 N.m in total (at 42.6 kg). With the CAD v9 mass:"""
    m, r = cfg["robot"]["mass_kg"], cfg["robot"]["wheels"]["radius"]
    f = m * G * math.sin(SLOPE)
    assert math.tan(SLOPE) == pytest.approx(0.174, abs=0.005)
    assert f * r < 3.6                            # total wheel torque is lower than the study's figure
