"""Locating the robot against the Level 2 face from one synthetic lidar scan (br_nav.step_align)."""
import copy
import math

import numpy as np
import pytest

from br_common.params import load_robot
from br_nav.field_model import FieldModel
from br_nav.lidar_model import LidarModel
from br_nav.step_align import l2_face_pose, ramp_face_pose

L1_TOP = 0.6                                         # the robot stands on Level 1: the scan datum is 0.6 m up


@pytest.fixture(scope="module")
def cfg():
    return load_robot()


@pytest.fixture(scope="module")
def field(cfg):
    return FieldModel(cfg)


def _estimate(cfg, field, pose, seed=3):
    lid = LidarModel(cfg, field)
    r = lid.scan(pose, L1_TOP, np.random.default_rng(seed))
    return l2_face_pose(r, lid.angle_min, lid.angle_inc, lid.mount, face_x=field.l2[0], south_y=field.l2[1])


@pytest.mark.parametrize("pose", [(-2.1, -0.8, 0.0), (-2.1, -0.45, 0.0), (-2.25, -1.05, 0.0),
                                  (-2.0, -0.8, 0.05), (-2.2, -0.6, -0.04)])
def test_the_pose_is_recovered_from_a_single_scan(cfg, field, pose):
    e = _estimate(cfg, field, pose)
    assert e is not None and e["y"] is not None
    assert e["x"] == pytest.approx(pose[0], abs=0.02)
    assert e["y"] == pytest.approx(pose[1], abs=0.04)
    assert e["yaw"] == pytest.approx(pose[2], abs=0.015)


def test_the_scan_plane_must_be_below_the_l2_top(cfg, field):
    high = copy.deepcopy(cfg)
    high["nav"]["lidar"]["z"] = 0.40                 # plane at 1.0 m, above the L2 top (0.9): the face is invisible. (The old 0.30 put the
                                                     # plane at 0.9 +- float rounding: a knife edge, sometimes seeing L2, sometimes not.)
    assert _estimate(high, field, (-2.1, -0.8, 0.0)) is None
    assert _estimate(cfg, field, (-2.1, -0.8, 0.0)) is not None


def _ramp_estimate(cfg, field, pose, seed=5):
    lid = LidarModel(cfg, field)
    r = lid.scan(pose, 0.0, np.random.default_rng(seed))          # on the ground
    return ramp_face_pose(r, lid.angle_min, lid.angle_inc, lid.mount, field.ramp_rect(lid.z), field.ramp_x, field.ramp_dir)


# x tolerance: at the staging pose (face 1.25 m away) the ends of the face are located to ~1-2 cm; from the pre-staging pose
# (face ~2.2 m away, one beam step = 4 cm there) only to ~4-5 cm. That is enough: the mission measures again after moving
# to the staging pose, and only the measurement taken there decides where the robot starts the climb.
# (the same holds for yaw: the face is only 1 m wide, so its slope is less certain from 2.2 m away)
@pytest.mark.parametrize("pose,xtol,yawtol", [((-3.50, 3.2033, -math.pi / 2), 0.03, 0.015),        # the staging pose
                                              ((-3.57, 3.20, -math.pi / 2), 0.03, 0.015),           # 7 cm west: what the navigation left
                                              ((-3.42, 3.30, -math.pi / 2 + 0.04), 0.03, 0.015),
                                              ((-3.60, 3.80, -math.pi / 2 - 0.05), 0.05, 0.03),     # the pre-staging pose, 0.6 m back
                                              ((-3.35, 3.60, -math.pi / 2), 0.04, 0.02)])
def test_the_pose_is_recovered_in_front_of_the_ramp(cfg, field, pose, xtol, yawtol):
    e = _ramp_estimate(cfg, field, pose)
    assert e is not None and e["ends"] == 2                       # both side edges of the ramp are in view
    assert e["x"] == pytest.approx(pose[0], abs=xtol)              # sideways: what keeps the wheels on the ramp
    assert e["y"] == pytest.approx(pose[1], abs=0.02)
    assert e["yaw"] == pytest.approx(pose[2], abs=yawtol)


def test_no_face_in_view_gives_none():
    assert l2_face_pose(np.full(360, np.inf), -math.pi, 2 * math.pi / 360) is None
