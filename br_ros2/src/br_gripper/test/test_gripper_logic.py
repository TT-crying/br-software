"""Gripper state-machine tests. Plain python: no ROS. All numbers below are TEST VALUES, not robot facts."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from br_gripper import gripper_logic as gl  # noqa: E402

CFG = gl.GripperCfg(open_pos=0.10, closed_pos=0.0, open_tol=0.005, min_grip=0.02, max_grip=0.08,
                    grip_effort=2.0, hold_effort=1.0, stall_effort=1.5, stall_vel=0.005, stall_time=0.1,
                    slip_tol=0.01, close_timeout=3.0, release_timeout=3.0, fb_timeout=0.2)


def fb(t, pos, vel=0.0, eff=0.0, **kw):
    return gl.GripperIn(now=t, position=pos, velocity=vel, effort=eff, fb_time=t, **kw)


def run_to_holding(width=0.05):
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    assert s.phase == gl.CLOSING
    s, _ = gl.step(s, fb(0.05, width, eff=2.0), CFG)       # contact seen
    assert s.phase == gl.CLOSING
    s, out = gl.step(s, fb(0.2, width, eff=2.0), CFG)      # contact persisted
    assert s.phase == gl.HOLDING and s.grip_pos == width
    return s, out


def test_close_reaches_holding_and_reports_box():
    s, out = run_to_holding()
    assert out.box_held and out.effort_limit == CFG.hold_effort and out.position_cmd == CFG.closed_pos


def test_closing_uses_grip_effort_and_closed_target():
    s = gl.GripperState()
    s, out = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    assert out.position_cmd == CFG.closed_pos and out.effort_limit == CFG.grip_effort and not out.box_held


def test_contact_must_persist():
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    s, _ = gl.step(s, fb(0.05, 0.05, eff=2.0), CFG)
    s, _ = gl.step(s, fb(0.08, 0.05, eff=0.0), CFG)        # effort blip gone
    assert s.phase == gl.CLOSING and s.t_stall is None


def test_closed_on_nothing_faults():
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    s, _ = gl.step(s, fb(0.05, 0.01, eff=2.0), CFG)
    s, out = gl.step(s, fb(0.2, 0.01, eff=2.0), CFG)
    assert s.phase == gl.FAULT and "nothing" in s.fault and not out.enable


def test_grip_too_wide_faults():
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    s, _ = gl.step(s, fb(0.05, 0.09, eff=2.0), CFG)
    s, _ = gl.step(s, fb(0.2, 0.09, eff=2.0), CFG)
    assert s.phase == gl.FAULT and "wide" in s.fault


def test_close_timeout():
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    s, _ = gl.step(s, fb(3.5, 0.10), CFG)
    assert s.phase == gl.FAULT and "timeout" in s.fault


def test_open_request_during_closing_goes_to_releasing():
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    s, _ = gl.step(s, fb(0.05, 0.09, cmd="open"), CFG)
    assert s.phase == gl.RELEASING


def test_open_refused_while_holding_if_not_release_ok():
    s, _ = run_to_holding()
    s, out = gl.step(s, fb(1.0, 0.05, eff=1.0, cmd="open", release_ok=False), CFG)
    assert s.phase == gl.HOLDING and out.box_held


def test_release_when_allowed_then_open():
    s, _ = run_to_holding()
    s, out = gl.step(s, fb(1.0, 0.05, eff=1.0, cmd="open", release_ok=True), CFG)
    assert s.phase == gl.RELEASING and out.position_cmd == CFG.open_pos and not out.box_held
    s, _ = gl.step(s, fb(1.2, 0.07), CFG)
    assert s.phase == gl.RELEASING
    s, _ = gl.step(s, fb(1.4, 0.10), CFG)
    assert s.phase == gl.OPEN and s.grip_pos is None


def test_release_timeout():
    s, _ = run_to_holding()
    s, _ = gl.step(s, fb(1.0, 0.05, cmd="open"), CFG)
    s, _ = gl.step(s, fb(5.0, 0.05), CFG)
    assert s.phase == gl.FAULT and "release" in s.fault


def test_slip_while_holding_faults_but_keeps_squeezing():
    s, _ = run_to_holding(0.05)
    s, out = gl.step(s, fb(1.0, 0.03, eff=1.0), CFG)
    assert s.phase == gl.FAULT and s.was_holding
    assert out.enable and out.box_held and out.effort_limit == CFG.hold_effort


def test_hold_on_fault_can_be_disabled():
    cfg = gl.GripperCfg(**{**CFG.__dict__, "hold_on_fault": False})
    s, _ = run_to_holding()
    s, out = gl.step(s, fb(1.0, 0.03), cfg)
    assert s.phase == gl.FAULT and not out.enable


def test_feedback_loss_while_holding_faults():
    s, _ = run_to_holding()
    s, _ = gl.step(s, gl.GripperIn(now=2.0, position=0.05, fb_time=0.2), CFG)
    assert s.phase == gl.FAULT and "feedback" in s.fault


def test_no_feedback_blocks_close_from_open():
    s, _ = gl.step(gl.GripperState(), gl.GripperIn(now=0.0, cmd="close", fb_time=None), CFG)
    assert s.phase == gl.OPEN


def test_estop_faults_and_keeps_grip():
    s, _ = run_to_holding()
    s, out = gl.step(s, fb(1.0, 0.05, estop=True), CFG)
    assert s.phase == gl.FAULT and s.fault == "estop" and out.box_held


def test_clear_fault_refused_during_estop_then_accepted():
    s, _ = run_to_holding()
    s, _ = gl.step(s, fb(1.0, 0.05, estop=True), CFG)
    s, _ = gl.step(s, fb(1.1, 0.05, estop=True, clear_fault=True), CFG)
    assert s.phase == gl.FAULT
    s, _ = gl.step(s, fb(1.2, 0.05, clear_fault=True, release_ok=False), CFG)
    assert s.phase == gl.HOLDING and s.grip_pos == 0.05 and s.fault == ""


def test_clear_fault_releases_only_when_allowed():
    s, _ = run_to_holding()
    s, _ = gl.step(s, fb(1.0, 0.03), CFG)                       # slip fault
    s, _ = gl.step(s, fb(1.1, 0.03, clear_fault=True, release_ok=True), CFG)
    assert s.phase == gl.RELEASING


def test_clear_fault_when_open_returns_open():
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.10, cmd="close"), CFG)
    s, _ = gl.step(s, fb(3.5, 0.10), CFG)                        # close timeout
    s, _ = gl.step(s, fb(3.6, 0.10, clear_fault=True), CFG)
    assert s.phase == gl.OPEN


def test_pick_sequence_progresses_in_order():
    seq = gl.PICK_SEQUENCE
    idx, act = gl.next_step(seq, 0, gl.OPEN, arm_at_pose=False)
    assert (idx, act) == (0, ("pose", "pre_pick"))
    idx, act = gl.next_step(seq, 0, gl.OPEN, arm_at_pose=True)
    assert (idx, act) == (1, ("jaws", "open"))
    idx, act = gl.next_step(seq, 1, gl.OPEN, arm_at_pose=False)
    assert (idx, act) == (2, ("pose", "pick"))
    idx, act = gl.next_step(seq, 3, gl.CLOSING, arm_at_pose=True)
    assert (idx, act) == (3, ("jaws", "close"))
    idx, act = gl.next_step(seq, 3, gl.HOLDING, arm_at_pose=False)
    assert (idx, act) == (4, ("pose", "carry"))
    idx, act = gl.next_step(seq, 4, gl.HOLDING, arm_at_pose=True)
    assert (idx, act) == (5, None)


def test_drive_interlock():
    assert gl.drive_interlock(box_held=False, arm_in_carry_pose=False, moving=True)
    assert gl.drive_interlock(box_held=True, arm_in_carry_pose=True, moving=True)
    assert not gl.drive_interlock(box_held=True, arm_in_carry_pose=False, moving=True)
    assert gl.drive_interlock(box_held=True, arm_in_carry_pose=False, moving=False)


def test_grip_windows_from_rulebook():
    lo, hi = gl.grip_window(gl.EARTH)
    assert abs(lo - 0.3325) < 1e-9 and abs(hi - 0.3675) < 1e-9
    lo, hi = gl.grip_window(gl.SKY, slack=0.005)
    assert abs(lo - 0.185) < 1e-9 and abs(hi - 0.215) < 1e-9


def test_cfg_for_kind_accepts_earth_and_rejects_sky_width():
    cfg = gl.cfg_for_kind(CFG, gl.EARTH)
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.40, cmd="close"), cfg)
    s, _ = gl.step(s, fb(0.05, 0.35, eff=2.0), cfg)
    s, _ = gl.step(s, fb(0.2, 0.35, eff=2.0), cfg)
    assert s.phase == gl.HOLDING
    s = gl.GripperState()
    s, _ = gl.step(s, fb(0.0, 0.40, cmd="close"), cfg)
    s, _ = gl.step(s, fb(0.05, 0.20, eff=2.0), cfg)          # a Sky-width grip while expecting an Earth Block
    s, _ = gl.step(s, fb(0.2, 0.20, eff=2.0), cfg)
    assert s.phase == gl.FAULT


def test_payload_capacity_and_mustika_exclusion():
    empty = gl.Payload()
    assert gl.can_accept(empty, gl.EARTH, 2)                 # pre-stacked pair
    assert not gl.can_accept(gl.Payload(gl.EARTH, 2), gl.SKY)
    assert gl.can_accept(gl.Payload(gl.EARTH, 1), gl.SKY)
    assert gl.can_accept(empty, gl.MUSTIKA)
    assert not gl.can_accept(gl.Payload(gl.EARTH, 1), gl.MUSTIKA)
    assert not gl.can_accept(gl.Payload(gl.MUSTIKA, 0), gl.EARTH)


def test_stack_height():
    assert abs(gl.payload_height(gl.EARTH, 2) - 0.700) < 1e-9
    assert gl.payload_height(None, 0) == 0.0


def test_placement_margin():
    assert abs(gl.placement_margin(0, 0, 0, 0.35) - 0.075) < 1e-9
    assert gl.placement_margin(0.08, 0, 0, 0.35) < 0
    m45 = gl.placement_margin(0, 0, 0.7854, 0.35)            # rotated 45 deg: only ~2.5 mm of margin left
    assert 0.0 < m45 < 0.005


def test_place_release_gate():
    assert not gl.place_release_ok(0.01, lowered=False)
    assert not gl.place_release_ok(-0.01, lowered=True)
    assert gl.place_release_ok(0.0, lowered=True)


def test_sky_on_l2_needs_robot_on_l2():
    assert not gl.sky_place_allowed(2, 1)
    assert gl.sky_place_allowed(2, 2)
    assert gl.sky_place_allowed(1, 1)


def test_place_sequence_ends_with_empty_carry():
    seq = gl.PLACE_SEQUENCE
    idx, act = gl.next_step(seq, 2, gl.OPEN, arm_at_pose=False)
    assert idx == 3 and act == ("pose", "retreat_up")
