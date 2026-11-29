"""Pure gripper state machine (no ROS imports, so pytest runs it anywhere).

One gripper channel (the jaws). States: OPEN -> CLOSING -> HOLDING -> RELEASING -> OPEN, FAULT from anywhere.
The box is picked at ONE fixed place (the transport area), so there is no search state. HOLDING is also the
"carry" state: the box stays gripped while the robot drives and climbs.

step() is a pure function: (state, inputs, cfg) -> (new state, outputs). Every dimensioned number comes from
GripperCfg (robot.yaml `robot.gripper`); nothing is defaulted here because the real values are not known yet.
"""
from dataclasses import dataclass, replace
from typing import Optional

OPEN, CLOSING, HOLDING, RELEASING, FAULT = range(5)
PHASE_NAMES = ["OPEN", "CLOSING", "HOLDING", "RELEASING", "FAULT"]


@dataclass(frozen=True)
class GripperCfg:
    open_pos: float          # jaw position when fully open (unit set by the hardware contract)
    closed_pos: float        # command used while closing/holding (beyond the box: the effort limit does the gripping)
    open_tol: float          # |pos - open_pos| below this counts as open
    min_grip: float          # accepted grip narrower than this = closed on nothing (missed the box)
    max_grip: float          # accepted grip wider than this = wrong object / not gripped
    grip_effort: float       # effort limit while closing
    hold_effort: float       # effort limit while holding
    stall_effort: float      # effort at/above this while barely moving = contact
    stall_vel: float         # |velocity| below this = barely moving
    stall_time: float        # s contact must persist before the grip is accepted
    slip_tol: float          # HOLDING: jaw moved this far from the accepted grip = box slipping/lost
    close_timeout: float     # s
    release_timeout: float   # s
    fb_timeout: float        # s without feedback = fault
    hold_on_fault: bool = True   # keep squeezing if a fault happens while holding (do not drop the box)


@dataclass(frozen=True)
class GripperState:
    phase: int = OPEN
    t_phase: float = 0.0              # time the phase was entered
    t_stall: Optional[float] = None   # time contact was first seen while closing
    grip_pos: Optional[float] = None  # accepted grip (jaw position)
    fault: str = ""
    was_holding: bool = False         # the fault happened while holding


@dataclass(frozen=True)
class GripperIn:
    now: float
    position: float = 0.0
    velocity: float = 0.0
    effort: float = 0.0
    fb_time: Optional[float] = None   # time of the newest feedback (None = never received)
    cmd: Optional[str] = None         # "close" | "open" | None (latest request, level-style)
    release_ok: bool = True           # interlock: arm is at the drop pose (False while driving/climbing)
    estop: bool = False
    clear_fault: bool = False         # one-shot request


@dataclass(frozen=True)
class GripperOut:
    enable: bool
    position_cmd: float
    effort_limit: float
    box_held: bool                    # True only in HOLDING (or a fault that kept the grip)


def _go(s, phase, now, **kw):
    return replace(s, phase=phase, t_phase=now, **kw)


def _fault(s, now, why):
    held = s.phase == HOLDING or (s.phase == FAULT and s.was_holding)
    return _go(s, FAULT, now, fault=why, was_holding=held, t_stall=None)


def _out(s, c):
    if s.phase == OPEN:
        return GripperOut(True, c.open_pos, c.grip_effort, False)
    if s.phase == CLOSING:
        return GripperOut(True, c.closed_pos, c.grip_effort, False)
    if s.phase == HOLDING:
        return GripperOut(True, c.closed_pos, c.hold_effort, True)
    if s.phase == RELEASING:
        return GripperOut(True, c.open_pos, c.grip_effort, False)
    if s.was_holding and c.hold_on_fault:
        return GripperOut(True, c.closed_pos, c.hold_effort, True)
    return GripperOut(False, c.open_pos, 0.0, False)


def step(s, i, c):
    """Advance one tick. Returns (new_state, GripperOut)."""
    fb_ok = i.fb_time is not None and (i.now - i.fb_time) <= c.fb_timeout

    if s.phase == FAULT:
        if i.clear_fault and not i.estop and fb_ok:
            # Clearing never drops a held box: if the jaws are not open, only re-open when release is allowed,
            # otherwise go back to HOLDING on the current grip.
            if abs(i.position - c.open_pos) <= c.open_tol:
                s = _go(s, OPEN, i.now, fault="", was_holding=False, grip_pos=None)
            elif i.release_ok:
                s = _go(s, RELEASING, i.now, fault="", was_holding=False, grip_pos=None)
            else:
                s = _go(s, HOLDING, i.now, fault="", was_holding=False, grip_pos=i.position)
        return s, _out(s, c)

    if i.estop:
        s = _fault(s, i.now, "estop")
        return s, _out(s, c)
    if not fb_ok and s.phase != OPEN:
        s = _fault(s, i.now, "no gripper feedback")
        return s, _out(s, c)

    if s.phase == OPEN:
        if i.cmd == "close" and fb_ok:
            s = _go(s, CLOSING, i.now, t_stall=None)

    elif s.phase == CLOSING:
        if i.cmd == "open":
            s = _go(s, RELEASING, i.now, t_stall=None)
        else:
            touching = i.effort >= c.stall_effort and abs(i.velocity) <= c.stall_vel
            if touching:
                t0 = i.now if s.t_stall is None else s.t_stall
                s = replace(s, t_stall=t0)
                if i.now - t0 >= c.stall_time:
                    if i.position < c.min_grip:
                        s = _fault(s, i.now, "closed on nothing (grip %.4f < min %.4f)" % (i.position, c.min_grip))
                    elif i.position > c.max_grip:
                        s = _fault(s, i.now, "grip too wide (%.4f > max %.4f)" % (i.position, c.max_grip))
                    else:
                        s = _go(s, HOLDING, i.now, grip_pos=i.position, t_stall=None)
            else:
                s = replace(s, t_stall=None)
                if i.now - s.t_phase > c.close_timeout:
                    s = _fault(s, i.now, "close timeout")

    elif s.phase == HOLDING:
        if abs(i.position - s.grip_pos) > c.slip_tol:
            s = _fault(s, i.now, "box slipping or lost (jaw moved %.4f)" % (i.position - s.grip_pos))
        elif i.cmd == "open" and i.release_ok:
            s = _go(s, RELEASING, i.now)
        # cmd == "open" with release_ok False is ignored on purpose: never drop the box while driving/climbing.

    elif s.phase == RELEASING:
        if abs(i.position - c.open_pos) <= c.open_tol:
            s = _go(s, OPEN, i.now, grip_pos=None)
        elif i.now - s.t_phase > c.release_timeout:
            s = _fault(s, i.now, "release timeout")

    return s, _out(s, c)


# ----------------------------------------------------------------------------- pick / carry sequence
# Arm poses are NAMED; joint values live in robot.yaml (robot.gripper.poses) once measured.
# Pick-up is always at the transport area, so the pick sequence is fixed. The drop-off pose is NOT defined
# yet (where the box is carried to is unknown).
PICK_SEQUENCE = [
    ("pose", "pre_pick"),    # arm over the transport area, jaws clear of the box
    ("jaws", "open"),
    ("pose", "pick"),        # box between the jaws
    ("jaws", "close"),       # wait for HOLDING
    ("pose", "carry"),       # posture for driving and climbing
]


def next_step(seq, index, jaw_phase, arm_at_pose):
    """Return (new_index, action). action is the (kind, name) step to be running now, or None when finished.

    A step is complete when: pose -> arm_at_pose; jaws open -> OPEN; jaws close -> HOLDING.
    """
    if index >= len(seq):
        return index, None
    kind, name = seq[index]
    if kind == "pose":
        done = arm_at_pose
    else:
        done = jaw_phase == (OPEN if name == "open" else HOLDING)
    if not done:
        return index, seq[index]
    index += 1
    return index, (seq[index] if index < len(seq) else None)


def drive_interlock(box_held, arm_in_carry_pose, moving):
    """True when it is safe to drive/climb: no box held, or box held with the arm in the carry pose."""
    if not moving:
        return True
    return (not box_held) or arm_in_carry_pose


# ----------------------------------------------------------------------------- game objects (rulebook V1.1 facts)
EARTH, SKY, MUSTIKA = "earth", "sky", "mustika"
OBJ_SIZE = {EARTH: 0.350, SKY: 0.200, MUSTIKA: 0.210}   # m: cube edge / sphere diameter (Rulebook s2, Appendix s2)
OBJ_TOL = {EARTH: 0.05, SKY: 0.05, MUSTIKA: 0.0}        # +-5% on the cubes; Mustika is only "approximately 210 mm"
BR_MAX_BLOCKS = 2                                      # Rulebook 3.4.4 / 4.4.2
BUILDING_SPOT = 0.500                                  # m, green square (tolerance already built in)
TRANSFER_AREA = {"x": (-4.0, -3.0), "y": (-1.8, -0.8), "z": 0.6}   # red side, field frame (arena SDF)


def grip_window(kind, slack=0.0):
    """(min, max) accepted jaw spacing for a gripped object, from the rule tolerance plus a slack for the pads."""
    s, t = OBJ_SIZE[kind], OBJ_TOL[kind]
    return s * (1.0 - t) - slack, s * (1.0 + t) + slack


def cfg_for_kind(cfg, kind, slack=0.0):
    """Copy of the jaw config with min_grip/max_grip set for the object being picked (jaw spacing = object width)."""
    lo, hi = grip_window(kind, slack)
    return replace(cfg, min_grip=lo, max_grip=hi)


@dataclass(frozen=True)
class Payload:
    kind: Optional[str] = None   # None = empty
    blocks: int = 0              # Earth/Sky blocks carried (a gripped pre-stacked pair = 2); Mustika counts 0


def payload_height(kind, blocks):
    """Height of what is gripped. A pre-stacked pair of Earth Blocks is 2 x 0.350 = 0.700 m."""
    if kind == MUSTIKA:
        return OBJ_SIZE[MUSTIKA]
    return OBJ_SIZE[kind] * blocks if kind else 0.0


def can_accept(p, kind, n=1):
    """May BR add n objects of this kind? Max 2 blocks, and the Mustika excludes any block (3.4.4, 3.4.6)."""
    if kind == MUSTIKA:
        return p.kind is None and p.blocks == 0 and n == 1
    if p.kind == MUSTIKA:
        return False
    return p.blocks + n <= BR_MAX_BLOCKS


def placement_margin(dx, dy, yaw, size, spot=BUILDING_SPOT):
    """Clearance (m) of a square footprint of edge `size`, centred (dx, dy) from the spot centre and rotated by yaw,
    inside a square spot of edge `spot`. >= 0 means fully inside. A 0.35 block aligned with the square allows +-0.075 m."""
    import math
    h = 0.5 * size * (abs(math.cos(yaw)) + abs(math.sin(yaw)))
    return 0.5 * spot - max(abs(dx), abs(dy)) - h


def place_release_ok(margin, lowered):
    """Release a block only when it sits inside the square AND has been lowered to contact (never drop an Earth Block:
    touching the floor outside a Building Spot is a Failure even while held)."""
    return lowered and margin >= 0.0


def sky_place_allowed(spot_level, robot_level):
    """A Sky Block on a tower in the L2 Shared Area needs BR physically on L2 (3.5.4)."""
    return spot_level != 2 or robot_level == 2


# Top-grip sequences. Poses are named; values (robot.yaml gripper.poses) come from the arm CAD.
# PICK: hover over the Transfer Area (only touch objects inside it, airspace included), open wider than the object,
# descend over the block, close on its sides, lift to the carry posture. place: carry -> over the green square ->
# lower to contact -> release -> retreat up.
PLACE_SEQUENCE = [
    ("pose", "over_spot"),
    ("pose", "lower_to_spot"),   # until block bottom touches the floor/lower block; then place_release_ok
    ("jaws", "open"),
    ("pose", "retreat_up"),
    ("pose", "carry_empty"),
]
