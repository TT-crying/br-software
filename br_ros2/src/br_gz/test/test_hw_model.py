import pytest

from br_common.params import load_robot
from br_gz.hw_model import LegHwModel

G = 9.81


@pytest.fixture(scope="module")
def cfg():
    return load_robot()


class Leg1D:
    """One leg carrying `load_kg` of the robot: m a = F - m g (positive = extend / body up)."""

    def __init__(self, cfg, load_kg=16.0, u=0.0):
        self.m = load_kg + cfg["robot"]["legs"]["unit_mass"]
        self.lo, self.hi = cfg["robot"]["legs"]["stroke"]
        self.u, self.v, self.t = u, 0.0, 0.0
        self.hw = LegHwModel(cfg["robot"]["legs"], cfg["gz"])
        self.load = load_kg * G

    def run(self, secs, sp, enable, latch, powered=True, dt=0.002):
        out = None
        for _ in range(int(secs / dt)):
            out = self.hw.step(self.u, self.v, dt, sp, enable, latch, powered)
            a = (out.force - self.m * G) / self.m
            self.v += a * dt
            self.u += self.v * dt
            if self.u < self.lo:
                self.u, self.v = self.lo, max(0.0, self.v)
            if self.u > self.hi:
                self.u, self.v = self.hi, min(0.0, self.v)
            self.t += dt
        return out


def test_pin_holds_the_standing_leg_with_the_motor_off(cfg):
    leg = Leg1D(cfg)
    out = leg.run(1.0, sp=0.0, enable=False, latch=True)
    assert out.engaged and abs(leg.u) < 0.003 and out.torque == 0.0


def test_motor_takes_the_load_then_pin_releases_without_jamming(cfg):
    leg = Leg1D(cfg)
    leg.run(0.3, sp=0.0, enable=True, latch=True)            # HOLDING: motor on, pin still in
    out = leg.run(0.4, sp=0.0, enable=True, latch=False)     # UNLATCHING
    assert not out.engaged and not out.jammed
    assert abs(leg.u) < 0.004                                # did not sag while the load changed hands
    assert out.torque * cfg["robot"]["legs"]["efficiency"] / cfg["robot"]["legs"]["pinion_radius"] > 100   # motor now carries ~180 N


def test_releasing_a_loaded_pin_without_the_motor_jams(cfg):
    leg = Leg1D(cfg)
    out = leg.run(0.6, sp=0.0, enable=False, latch=False)
    assert out.engaged and out.jammed                        # review C5: the solenoid cannot pull a loaded pin


def test_leg_moves_to_a_target_and_the_pin_drops_into_the_hole(cfg):
    leg = Leg1D(cfg)
    leg.run(0.3, sp=0.0, enable=True, latch=True)
    leg.run(0.3, sp=0.0, enable=True, latch=False)
    for i in range(1, 11):                                   # ramp the setpoint to 200 mm like leg_manager does
        leg.run(0.05, sp=0.02 * i, enable=True, latch=False)
    leg.run(0.5, sp=0.2, enable=True, latch=False)
    assert abs(leg.u - 0.2) < 0.002
    out = leg.run(0.4, sp=0.2, enable=True, latch=True)
    assert out.engaged and abs(leg.u - 0.2) < 0.003


def test_unpinned_and_unpowered_leg_collapses(cfg):
    leg = Leg1D(cfg, u=0.15)
    out = leg.run(0.5, sp=0.15, enable=False, latch=False, powered=False)
    assert leg.u < 0.14 or out.engaged                        # falls, unless the spring pin caught a hole


def test_motor_force_is_limited_to_the_torque_limit(cfg):
    leg = Leg1D(cfg, load_kg=60.0)                            # far more than one leg can lift
    leg.run(0.3, sp=0.0, enable=True, latch=True)
    leg.run(0.2, sp=0.0, enable=True, latch=False)
    out = leg.run(0.5, sp=0.0, enable=True, latch=False)
    lp = cfg["robot"]["legs"]
    assert out.torque <= lp["torque_fault"] + 1e-6
