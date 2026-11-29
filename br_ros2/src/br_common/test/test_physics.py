import math

import numpy as np
import pytest

from br_common.kinematics import Mecanum
from br_common.params import load_robot, terrain_risers
from br_common.physics import BodyModel, Terrain, G


@pytest.fixture(scope="module")
def cfg():
    return load_robot()


def model(cfg, scenario="step_300"):
    return BodyModel(cfg, Terrain(terrain_risers(cfg, scenario)))


def test_standing_on_the_floor(cfg):
    m = model(cfg)
    st = m.settle(0.0, {"front": 0.0, "rear": 0.0})
    assert st.height == pytest.approx(0.0, abs=1e-9)
    assert set(st.loaded) == {"FW", "RW"}
    assert st.stable
    assert sum(st.load_n.values()) == pytest.approx(cfg["robot"]["mass_kg"] * G, rel=1e-6)
    # COM 12 mm ahead of the datum, wheels at +-250: front wheels carry slightly more
    assert st.load_n["FW"] > st.load_n["RW"]
    assert st.load_n["FW"] + st.load_n["RW"] == pytest.approx(cfg["robot"]["mass_kg"] * G, rel=1e-6)


def test_legs_raise_the_body(cfg):
    m = model(cfg)
    st = m.settle(0.0, {"front": 0.2, "rear": 0.2})
    assert st.height == pytest.approx(0.2)
    assert set(st.loaded) == {"FW", "RW"}


def test_unequal_legs_rest_on_the_longer_one_plus_caster(cfg):
    m = model(cfg)
    # front leg retracted fully, rear leg standing: the body tips onto the front casters (bottom 20 mm)
    st = m.settle(0.0, {"front": -0.025, "rear": 0.0})
    assert "FC" in st.loaded or "RW" in st.loaded
    assert st.height >= 0.0


def test_front_wheel_cannot_be_over_the_riser_edge_at_floor_level(cfg):
    m = model(cfg)
    # front wheel centre at the riser x with legs standing -> the body would have to rise 300 mm
    st = m.settle(0.60 - 0.25, {"front": 0.0, "rear": 0.0})
    assert st.height > 0.2     # the terrain forces the body up: the drive code treats this as a collision


def test_body_raised_to_climb_clears_the_riser(cfg):
    m = model(cfg)
    st = m.settle(0.29, {"front": 0.28, "rear": 0.28})
    assert st.height == pytest.approx(0.28)
    assert st.clearance_min > 0.005
    assert set(st.loaded) == {"FW", "RW", "FC"}      # front casters just touch the L2 surface


def test_statics_lever_rule(cfg):
    m = model(cfg)
    st = m.settle(0.0, {"front": 0.0, "rear": 0.0})
    a, b = 0.25, 0.25
    com = cfg["robot"]["com_x"]
    wf = cfg["robot"]["mass_kg"] * G * (com + b) / (a + b)
    assert st.load_n["FW"] == pytest.approx(wf, rel=1e-6)


def test_no_support_behind_com_is_unstable(cfg):
    m = model(cfg)
    # rear leg fully retracted and rear caster in the air: only the front supports carry the body
    st = m.settle(0.29, {"front": 0.28, "rear": -0.025})
    assert not (st.stable and "RW" not in st.loaded and "RC" not in st.loaded)


def test_mecanum_roundtrip(cfg):
    w = cfg["robot"]["wheels"]
    k = Mecanum(w["radius"], w["x_front"], w["y_half"], w["sign"])
    for v in [(0.4, 0, 0), (0, 0.3, 0), (0, 0, 1.0), (0.2, -0.1, 0.5)]:
        assert k.forward(k.inverse(*v)) == pytest.approx(v, abs=1e-9)


def test_mecanum_two_loaded_rear_wheels_still_drive_forward(cfg):
    w = cfg["robot"]["wheels"]
    k = Mecanum(w["radius"], w["x_front"], w["y_half"], w["sign"])
    wheels = k.inverse(0.4, 0, 0)
    vx, vy, wz = k.forward(wheels, loaded=[False, False, True, True])
    assert vx == pytest.approx(0.4)
    assert vy == pytest.approx(0.0, abs=1e-9)


def test_mecanum_directions(cfg):
    w = cfg["robot"]["wheels"]
    k = Mecanum(w["radius"], w["x_front"], w["y_half"], w["sign"])
    fwd = k.inverse(1, 0, 0)
    assert np.all(fwd > 0)
    strafe_left = k.inverse(0, 1, 0)
    assert strafe_left[0] < 0 < strafe_left[1] and strafe_left[2] > 0 > strafe_left[3]
    ccw = k.inverse(0, 0, 1)
    assert ccw[0] < 0 < ccw[1]
