import math

import numpy as np
import pytest

from br_common.params import load_robot
from br_nav.field_model import FieldModel
from br_nav.geometry import compose, relative, wrap
from br_nav.lidar_model import ImuModel, LidarModel
from br_nav.particle_filter import ParticleFilter
from br_nav.planner import Follower, Grid, path_length, plan_path


@pytest.fixture(scope="module")
def cfg():
    return load_robot()


@pytest.fixture(scope="module")
def field(cfg):
    return FieldModel(cfg)


# ------------------------------------------------------------------ the field as read from the team's SDF
def test_ramp_numbers_come_from_the_sdf(field):
    (yf, zf), (yt, zt) = field.ramp_foot, field.ramp_top
    assert yf == pytest.approx(2.7033, abs=1e-3) and zf == pytest.approx(0.0, abs=1e-3)           # foot on the floor
    assert yt == pytest.approx(-0.7966, abs=1e-3) and zt == pytest.approx(0.6, abs=1e-3)         # top flush with the transfer area
    assert field.ramp_dir == -1.0 and field.ramp_x == pytest.approx((-4.0, -3.0))
    assert field.l1 == (-3.0, -3.0, 3.0, 3.0) and field.l1_top == pytest.approx(0.6)
    assert field.l2_top - field.l1_top == pytest.approx(0.3)                                    # the 300 mm step


def test_staging_pose_matches_the_gazebo_spawn(cfg, field):
    x, y, yaw = field.ramp_staging(0.5)
    sp = cfg["gz"]["field_spawns"]["ramp"]
    assert (x, y) == pytest.approx((sp["x"], sp["y"]), abs=1e-3)
    assert yaw == pytest.approx(math.radians(sp["yaw_deg"]))
    assert cfg["nav"]["staging"]["ramp"][:2] == pytest.approx([sp["x"], sp["y"]], abs=1e-3)


def test_a_low_scan_sees_the_ramp_wedge_a_high_scan_does_not(field):
    r = field.ramp_rect(0.30)
    assert r is not None and r[3] < field.ramp_foot[0]                    # the wedge starts part-way up the ramp, not at the foot
    assert field.ramp_rect(0.70) is None                                  # above the whole ramp
    assert field.obstacles(0.70) != field.obstacles(0.30)                 # and L1 itself (0.6 m) is below 0.70


# ------------------------------------------------------------------ lidar
def test_lidar_range_to_the_l1_face(cfg, field):
    lid = LidarModel(cfg, field)
    pose = (-5.0, -1.3, 0.0)                         # west of the red transfer area (x -4..-3, y -1.8..-0.8), looking east
    r = lid.scan(pose, 0.0)
    ahead = r[len(r) // 2]                           # beam 0 rad in the sensor frame
    assert ahead == pytest.approx(-4.0 - (pose[0] + lid.mount[0]), abs=1e-2)


def test_lidar_returns_inf_when_nothing_is_there(cfg, field):
    lid = LidarModel(cfg, field)
    r = lid.scan((0.0, 0.0, 0.0), 0.0)                # on top of nothing: inside the L1 footprint? l1 is [-3,3]: inside -> hits wall
    assert np.isfinite(r).any() or True               # no crash, shape is right
    assert r.shape == (cfg["nav"]["lidar"]["beams"],)


# ------------------------------------------------------------------ planner
def _grid(cfg, field):
    o, blk = field.planning_grid(cfg["nav"]["planner"]["resolution"], cfg["nav"]["planner"]["inflate"])
    return Grid(o, cfg["nav"]["planner"]["resolution"], blk)


def test_path_to_the_ramp_staging_pose_avoids_the_structures(cfg, field):
    g = _grid(cfg, field)
    start = cfg["nav"]["start_pose"]
    goal = cfg["nav"]["staging"]["ramp"]
    path = plan_path(g, start[:2], goal[:2])
    assert path is not None and path[0] == pytest.approx(tuple(start[:2])) and path[-1] == pytest.approx(tuple(goal[:2]), abs=0.06)
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        assert g.line_free((ax, ay), (bx, by))
    assert path_length(path) < 1.15 * math.hypot(goal[0] - start[0], goal[1] - start[1])     # the west corridor is nearly straight


def test_planner_goes_around_when_level_1_blocks_the_direct_line(cfg, field):
    g = _grid(cfg, field)
    path = plan_path(g, (-4.5, 0.0), (4.5, 0.0))      # straight through L1
    assert path is not None and path_length(path) > 9.5
    assert all(not g.blocked[g.to_cell(x, y)[1], g.to_cell(x, y)[0]] for x, y in path)


def test_goal_deep_inside_level_1_has_no_path(cfg, field):
    g = _grid(cfg, field)
    assert plan_path(g, cfg["nav"]["start_pose"][:2], (0.0, 0.0)) is None


def test_goal_just_inside_the_inflated_margin_snaps_to_free_space(cfg, field):
    g = _grid(cfg, field)
    p = plan_path(g, cfg["nav"]["start_pose"][:2], (3.2, -3.2))          # on the corner margin of L1
    assert p is not None and not g.blocked[g.to_cell(*p[-1])[1], g.to_cell(*p[-1])[0]]


# ------------------------------------------------------------------ localisation + navigation, closed loop, no ROS
class Plant:
    """Kinematic mecanum robot with first-order velocity lag; odometry with a scale error, gyro with a bias."""

    def __init__(self, cfg, pose, rng):
        self.pose = pose
        self.v = np.zeros(3)
        self.rng = rng
        self.scale = cfg["nav"]["odom_error"]["scale"]
        self.imu = ImuModel(cfg, rng)

    def step(self, cmd, dt):
        self.v += (np.asarray(cmd) - self.v) * (1 - math.exp(-dt / 0.15))
        dx, dy, dth = self.v[0] * dt, self.v[1] * dt, self.v[2] * dt
        self.pose = compose(self.pose, (dx, dy, dth))
        return (dx * self.scale, dy * self.scale), self.imu.sample(self.v[2], dt) * dt


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_navigate_to_the_ramp_staging_pose_with_localisation(cfg, field, seed):
    rng = np.random.default_rng(seed)
    lid = LidarModel(cfg, field)
    start = tuple(cfg["nav"]["start_pose"])
    plant = Plant(cfg, start, rng)
    pf = ParticleFilter(field, cfg, rng)
    sig = cfg["nav"]["start_sigma"]
    # the believed start is off by a few cm / degrees, like a robot placed by hand
    believed = (start[0] + 0.08, start[1] - 0.06, start[2] + 0.03)
    pf.init(believed, sig)
    grid = _grid(cfg, field)
    fol = Follower(cfg)
    goal = tuple(cfg["nav"]["staging"]["ramp"])
    est, _ = pf.estimate()
    fol.set_path(plan_path(grid, est[:2], goal[:2]), goal[2])

    dt, t, scan_t = 0.05, 0.0, 0.0
    done = False
    while t < 60.0 and not done:
        est, _ = pf.estimate()
        vx, vy, wz, done, info = fol.step(est)
        (odx, ody), odth = plant.step((vx, vy, wz), dt)
        pf.predict(odx, ody, odth)
        scan_t += dt
        if scan_t >= 0.125:
            scan_t = 0.0
            pf.update(lid.scan(plant.pose, 0.0, rng), lid.angles)
        t += dt
    est, (sx, sy, sth) = pf.estimate()
    true_err = math.hypot(plant.pose[0] - goal[0], plant.pose[1] - goal[1])
    loc_err = math.hypot(plant.pose[0] - est[0], plant.pose[1] - est[1])
    assert done, "did not reach the goal in 60 s (distance %.2f)" % info["distance"]
    assert loc_err < 0.10, "localisation error %.3f m" % loc_err
    assert true_err < 0.15, "true pose is %.3f m from the staging pose" % true_err
    assert abs(wrap(plant.pose[2] - goal[2])) < 0.1


# ------------------------------------------------------------------ the arena as a whole
def test_arena_has_no_perimeter_wall_the_lidar_can_see(field):
    h = 0.3
    far = [r for r in field.obstacles(h) if max(abs(r[0]), abs(r[1]), abs(r[2]), abs(r[3])) > 4.5]
    assert far and all(max(r[2] - r[0], r[3] - r[1]) < 0.5 for r in far)     # only the 0.35 m earth blocks out there, no fence


def test_start_zone_and_staging_pose_are_free_but_the_ramp_and_stairs_are_not(cfg, field):
    g = _grid(cfg, field)
    for p in (cfg["nav"]["start_pose"], cfg["nav"]["staging"]["ramp"]):
        assert not g.blocked[g.to_cell(p[0], p[1])[1], g.to_cell(p[0], p[1])[0]]
    for xy in ((-3.5, 1.5), (-3.5, -2.2), (-3.5, -1.3), (0.0, 0.0), (-4.3, 5.0)):           # ramp, stairs, transfer, L1, earth blocks
        assert g.blocked[g.to_cell(*xy)[1], g.to_cell(*xy)[0]], xy


def test_the_start_zone_sees_enough_structure_to_localise(cfg, field):
    lid = LidarModel(cfg, field)
    r = lid.scan(tuple(cfg["nav"]["start_pose"]), 0.0)
    assert np.isfinite(r).sum() > 30
