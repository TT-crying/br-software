"""Leg motor + latch pin model for the Gazebo port (pure Python, no ROS: unit-tested).

Gazebo simulates the rigid bodies and contacts. It has no motor driver and no solenoid, so this models them and
returns the FORCE to apply on the prismatic leg joint (positive = leg extends = body rises).

  motor    PI + damping position loop, force limited to what the M3508 can give (torque_fault * eta / pinion_r).
           When it is disabled (or the robot is e-stopped) it gives no force: an unpinned leg collapses under load,
           exactly like the real leg (design review B9).
  pin      spring-loaded JF-1039B. When engaged it is a stiff spring-damper to the hole position. It drops in only if
           the leg is within latch_tol of a hole. The solenoid cannot pull a loaded pin (review C5): releasing while the
           pin carries load and the motor is not holding the leg jams.
  handover while the pin is in and the motor is enabled, the motor's integrator follows the pin force, so when the pin
           lets go the motor already carries the load (that is what leg_manager's HOLDING phase is for).
"""
from dataclasses import dataclass


@dataclass
class LegOut:
    force: float           # N on the joint
    torque: float          # N.m at the M3508 output (what the C620 would report)
    engaged: bool
    jammed: bool
    motor_enabled: bool


class LegHwModel:
    def __init__(self, lp: dict, gz: dict):
        self.slots = list(lp["latch_slots"])
        self.tol = float(lp["latch_tol"])
        self.travel = float(lp["latch_travel_s"])
        self.r = float(lp["pinion_radius"])
        self.eta = float(lp["efficiency"])
        self.f_max = float(lp["torque_fault"]) * self.eta / self.r      # N the motor can give
        self.lo, self.hi = lp["stroke"]
        self.kp, self.ki, self.kd = gz["motor_kp"], gz["motor_ki"], gz["motor_kd"]
        self.pkp, self.pkd, self.pmax = gz["pin_kp"], gz["pin_kd"], gz["pin_max_force"]
        self.pki = gz.get("pin_ki", 2.0e6)
        self.pin_i = 0.0
        self.engaged = True
        self.slot = 0.0
        self.jammed = False
        self.latch_cmd = True
        self.pending = None
        self.timer = 0.0
        self.integ = 0.0
        self.f_pin = 0.0
        self.started = False

    def nearest_slot(self, u):
        return min(self.slots, key=lambda s: abs(s - u))

    def step(self, u, v, dt, sp, enable, latch_cmd, powered=True) -> LegOut:
        if not self.started:             # power-up: the spring pin is in a hole only if the leg happens to be on one
            self.started = True
            s0 = self.nearest_slot(u)
            # The leg sags a few mm under the robot's weight before this loop takes over (the physics runs while ROS and the GUI are
            # still starting), so power-up uses a wider catch range than the normal latching tolerance: the spring pin is chamfered
            # and pulls the leg into the hole.
            self.engaged, self.slot = abs(u - s0) <= self.tol, s0
        enable = enable and powered
        if not powered:
            latch_cmd = True                                  # the spring pushes the pin in whenever it is over a hole
        # --- solenoid: only edges of the command start it
        if latch_cmd != self.latch_cmd:
            self.latch_cmd, self.pending, self.timer = latch_cmd, ("engage" if latch_cmd else "release"), self.travel
        if self.pending:
            self.timer -= dt
            if self.timer <= 0:
                if self.pending == "engage":
                    s = self.nearest_slot(u)
                    if abs(u - s) <= self.tol:
                        self.engaged, self.slot = True, s
                    self.pending = None
                else:
                    holding = enable and abs(sp - u) < 0.0015
                    if self.engaged and abs(self.f_pin) > 15.0 and not holding:
                        self.jammed, self.timer = True, 0.05      # loaded pin: the solenoid keeps trying
                    else:
                        self.engaged = self.jammed = False
                        self.pending = None
        # --- pin
        f_pin = 0.0
        if self.engaged:
            if abs(self.slot - u) < 0.004:                  # anti-windup: only integrate once the leg is at the hole
                self.pin_i = max(-self.pmax, min(self.pmax, self.pin_i + self.pki * (self.slot - u) * dt))
            f_pin = self.pkp * (self.slot - u) + self.pin_i - self.pkd * v      # P + I + D: a rigid pin has no sag
            f_pin = max(-self.pmax, min(self.pmax, f_pin))
        else:
            self.pin_i = 0.0
        self.f_pin = f_pin
        # --- motor
        f_motor = 0.0
        if enable:
            if self.engaged:
                self.integ = f_pin                              # bumpless handover: follow what the pin carries
                # While the command is the hole the pin holds, the motor adds nothing, even if the leg sags a few mm into the pin
                # (that happens for a moment after power-up, while the pin's integrator loads up). Only a command AWAY from the hole
                # is a jam: the motor fights its own pin.
                f_motor = 0.0 if abs(sp - self.slot) < 0.003 else self.kp * (sp - u)
            else:
                err = sp - u
                at_stop = (u <= self.lo + 2e-4 and err < 0) or (u >= self.hi - 2e-4 and err > 0)
                if at_stop:
                    self.integ *= max(0.0, 1.0 - 10.0 * dt)      # anti-windup: the stop is carrying it, let the integrator unwind
                else:
                    self.integ += self.ki * err * dt
                self.integ = max(-self.f_max, min(self.f_max, self.integ))
                f_motor = self.kp * err + self.integ - self.kd * v
                f_motor = max(-self.f_max, min(self.f_max, f_motor))
        else:
            self.integ = 0.0
        # while the pin carries the load the motor adds nothing; once it is out the motor does
        force = f_pin + (f_motor if not self.engaged else max(-self.f_max, min(self.f_max, f_motor)))
        torque = abs(f_motor if not self.engaged else (f_motor if abs(sp - self.slot) >= 0.003 else 0.0)) * self.r / self.eta
        return LegOut(force=force, torque=torque, engaged=self.engaged, jammed=self.jammed, motor_enabled=enable)
