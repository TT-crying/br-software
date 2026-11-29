"""Rules-checked BR match plan (br_nav.strategy). Runs with pytest or plain `python test_strategy.py`."""
import importlib.util
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("strategy", os.path.join(_HERE, "..", "br_nav", "strategy.py"))
S = importlib.util.module_from_spec(_spec)
sys.modules["strategy"] = S          # dataclasses need the module registered
_spec.loader.exec_module(S)


def codes(state, action):
    return [v.code for v in S.check(state, action)]


def st(**kw):
    s = S.State()
    for k, val in kw.items():
        setattr(s, k, val)
    return s


# ---- plans ---------------------------------------------------------------------------------------------------------

def test_opening_plan_is_legal_and_ends_enshrined():
    final, report = S.run(S.opening_plan())
    assert all(not viol for _, _, viol in report)
    assert len(report) == len(S.opening_plan())
    assert final.mustika == "central_pillar" and final.mandate_done
    assert final.towers == {"l1_red_south": ("E", "E", "S"), "l2_sw": ("E", "E", "S")}      # the second tower is on Level 2 (team decision)
    assert final.carried == [] and final.br_level == 2


def test_opening_plan_l1_second_spot_is_legal():
    final, report = S.run(S.opening_plan(second_spot_on_l2=False))
    assert all(not viol for _, _, viol in report) and len(report) == len(S.opening_plan(second_spot_on_l2=False))
    assert "l1_shared_south" in final.towers and final.mustika == "central_pillar"


def test_opening_follows_team_order():
    kinds = [str(a) for a in S.opening_plan()]
    assert kinds[:3] == ["TR_DELIVER 1xearth_pair", "TR_DELIVER 1xearth_pair", "TR_DELIVER 2xsky"]
    assert kinds[3] == "PICK 1xearth_pair" and kinds[4].startswith("PLACE stack")
    assert kinds[-3:] == ["RECEIVE_MUSTIKA", "CLIMB_L2", "ENSHRINE"]


def test_first_tower_is_nearest_spot():
    first = S.opening_plan()[4].spot
    assert first == min(S.usable_spots(S.State()), key=S.distance_from_transfer)


def test_later_plan_legal_and_prefers_l2():
    start = S.run(S.opening_plan())[0]
    plan = S.later_plan(start, n_towers=3)
    final, report = S.run(plan, start)
    assert all(not viol for _, _, viol in report) and len(report) == len(plan)
    new = [s for s in final.towers if s not in start.towers]
    assert len(new) == 3 and all(S.SPOTS[s].level == 2 for s in new)
    assert all(final.towers[s] == ("E", "E", "S") for s in new)
    assert all(len(a.items) and sum(S._UNIT_BLOCKS[w] * n for w, n in a.items) == 3
               for a in plan if a.kind == "TR_DELIVER")
    assert all(final.carried == [] for _ in [0])


def test_later_plan_falls_back_to_l1_after_l2_is_full():
    start = S.run(S.opening_plan())[0]
    plan = S.later_plan(start, n_towers=5)
    final, _ = S.run(plan, start)
    levels = sorted(S.SPOTS[s].level for s in final.towers if s not in start.towers)
    assert levels == [1, 1, 2, 2, 2]                 # the opening used one of the 4 L2 spots, so 3 are left and 2 towers fall back to L1
    assert not any(S.SPOTS[s].owner == "blue" for s in final.towers)


def test_score_of_opening():
    final = S.run(S.opening_plan())[0]
    sc = S.score(final)
    assert sc["blocks"] == 70 + 140 and sc["mustika"] == 250 and sc["transfer"] == 5 * 6      # one L1 tower (70) + one L2 tower (140)


# ---- one test per rule ---------------------------------------------------------------------------------------------

def test_rule_carry_limit_pick_third_block():
    s = st(carried=["E", "E"], transfer_sky=1)
    assert "CARRY_LIMIT" in codes(s, S.PICK("sky"))
    assert "CARRY_LIMIT" in codes(st(carried=["S"], transfer_pairs=1), S.PICK("earth_pair"))
    assert codes(st(carried=["S"], transfer_sky=1), S.PICK("sky")) == []


def test_rule_tr_carry_limit():
    assert "TR_CARRY_LIMIT" in codes(S.State(), S.TR_DELIVER(("earth_pair", 1), ("sky", 2)))
    assert codes(S.State(), S.TR_DELIVER(("earth", 2), ("sky", 1))) == []


def test_rule_mustika_means_no_blocks():
    assert "MUSTIKA_NO_BLOCKS" in codes(st(mustika="br", transfer_sky=1), S.PICK("sky"))
    assert "MUSTIKA_NO_BLOCKS" in codes(st(mustika="br", carried=["S"], br_level=1), S.PLACE("sky", "l1_red_south"))
    done = {"l1_red_north": ("E", "E", "S"), "l1_shared_south": ("E", "E", "S")}
    assert "MUSTIKA_NO_BLOCKS" in codes(st(towers=done, carried=["E"]), S.RECEIVE_MUSTIKA)


def test_rule_tower_order():
    s = st(carried=["S"], transfer_sky=0)
    assert "TOWER_ORDER" in codes(s, S.PLACE("sky", "l1_red_south"))                       # Sky on empty spot
    s = st(carried=["S"], towers={"l1_red_south": ("E",)})
    assert "TOWER_ORDER" in codes(s, S.PLACE("sky", "l1_red_south"))                       # Sky on 1 Earth
    s = st(carried=["E"], towers={"l1_red_south": ("E", "E")})
    assert "TOWER_ORDER" in codes(s, S.PLACE("earth", "l1_red_south"))                     # third Earth
    s = st(carried=["E"], towers={"l1_red_south": ("E", "E", "S")})
    assert "TOWER_ORDER" in codes(s, S.PLACE("earth", "l1_red_south"))                     # Earth on a Sky
    s = st(carried=["E", "E"], carried_stack=True, towers={"l1_red_south": ("E",)})
    assert "TOWER_ORDER" in codes(s, S.PLACE("stack", "l1_red_south"))                     # stack on 1 Earth = 3 Earth
    assert codes(st(carried=["E"], towers={"l1_red_south": ("E",)}), S.PLACE("earth", "l1_red_south")) == []
    assert codes(st(carried=["S"], towers={"l1_red_south": ("E", "E")}), S.PLACE("sky", "l1_red_south")) == []


def test_rule_sky_on_l2_needs_br_on_l2():
    tower = {"l2_sw": ("E", "E")}
    assert "SKY_NEEDS_L2" in codes(st(carried=["S"], towers=tower, br_level=1), S.PLACE("sky", "l2_sw"))
    assert codes(st(carried=["S"], towers=tower, br_level=2), S.PLACE("sky", "l2_sw")) == []


def test_rule_blocks_must_not_touch_the_floor():
    s = st(carried=["E"])
    assert "FLOOR" in codes(s, S.PLACE("earth", ""))
    assert "FLOOR" in codes(s, S.PLACE("earth", "floor"))
    assert "FLOOR" in codes(s, S.PLACE("earth", "l1_nowhere"))


def test_rule_mustika_only_after_sanctuary_mandate():
    assert "MANDATE_REQUIRED" in codes(S.State(), S.RECEIVE_MUSTIKA)
    one = st(towers={"l1_shared_south": ("E", "E", "S")})
    assert "MANDATE_REQUIRED" in codes(one, S.RECEIVE_MUSTIKA)                             # only 1 complete tower
    own_only = st(towers={"l1_red_south": ("E", "E", "S"), "l1_red_north": ("E", "E", "S")})
    assert "MANDATE_REQUIRED" in codes(own_only, S.RECEIVE_MUSTIKA)                        # none in a Shared Area
    unfinished = st(towers={"l1_red_south": ("E", "E", "S"), "l1_shared_south": ("E", "E")})
    assert "MANDATE_REQUIRED" in codes(unfinished, S.RECEIVE_MUSTIKA)
    ok = st(towers={"l1_red_south": ("E", "E", "S"), "l2_sw": ("E", "E", "S")})
    assert codes(ok, S.RECEIVE_MUSTIKA) == []
    assert "MANDATE_REQUIRED" in codes(st(mustika="br", br_level=2), S.ENSHRINE)


def test_mandate_is_permanent():
    s = st(mandate_done=True)
    assert codes(s, S.RECEIVE_MUSTIKA) == []


def test_rule_enshrine_needs_l2_and_the_ball():
    s = st(mustika="br", mandate_done=True, br_level=1)
    assert "WRONG_LEVEL" in codes(s, S.ENSHRINE)
    assert "MUSTIKA_STATE" in codes(st(mandate_done=True, br_level=2), S.ENSHRINE)
    assert codes(st(mustika="br", mandate_done=True, br_level=2), S.ENSHRINE) == []


def test_rule_only_first_enshrined_mustika_counts():
    s = st(mustika="central_pillar", mandate_done=True)
    assert "MUSTIKA_STATE" in codes(s, S.RECEIVE_MUSTIKA)


def test_rule_one_mustika_at_a_time():
    assert "MUSTIKA_STATE" in codes(st(mustika="br", mandate_done=True), S.RECEIVE_MUSTIKA)


def test_rule_opponent_spot_forbidden():
    assert "OPPONENT_AREA" in codes(st(carried=["E"]), S.PLACE("earth", "l1_blue_south"))


def test_rule_levels():
    assert "WRONG_LEVEL" in codes(st(carried=["E"], br_level=1), S.PLACE("earth", "l2_sw"))
    assert "WRONG_LEVEL" in codes(st(carried=["E"], br_level=2), S.PLACE("earth", "l1_red_south"))
    assert "WRONG_LEVEL" in codes(st(br_level=2, transfer_sky=1), S.PICK("sky"))
    assert "WRONG_LEVEL" in codes(st(br_level=2), S.CLIMB_L2)
    assert "WRONG_LEVEL" in codes(st(br_level=1), S.DESCEND_L1)


def test_pick_needs_stock_and_apply_raises():
    assert "NOT_AVAILABLE" in codes(S.State(), S.PICK("sky"))
    try:
        S.apply(S.State(), S.PICK("sky"))
    except S.IllegalAction as e:
        assert e.violations
    else:
        raise AssertionError("apply must raise on an illegal action")


def test_apply_does_not_mutate_input():
    s = S.State()
    S.apply(s, S.TR_DELIVER(("earth_pair", 1)))
    assert s.transfer_pairs == 0 and s.delivered == 0


def test_pair_is_placed_as_stack_only():
    s = st(carried=["E", "E"], carried_stack=True)
    assert "PAIR_NOT_SEPARABLE" in codes(s, S.PLACE("earth", "l1_red_south"))


def test_climb_with_load_is_allowed():
    assert codes(st(carried=["E", "E"]), S.CLIMB_L2) == []


def test_spot_table_matches_sdf():
    sdf = os.path.join(_HERE, "..", "..", "br_gz", "worlds", "robocon_2027_arena.sdf")
    if not os.path.exists(sdf):
        return
    import re
    txt = open(sdf, encoding="utf-8").read()
    for name, sp in S.SPOTS.items():
        m = re.search(r'<link name="building_spot_%s">\s*<pose>([-\d. ]+)</pose>' % name.replace("l1_", "l1_", 1), txt)
        assert m, name
        x, y, z = (float(t) for t in m.group(1).split()[:3])
        assert (x, y, z) == (sp.x, sp.y, sp.z), name


if __name__ == "__main__":
    failed = 0
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    for n, f in tests:
        try:
            f()
            print("ok   ", n)
        except Exception as e:                       # noqa: BLE001
            failed += 1
            print("FAIL ", n, "->", repr(e))
    print(f"{len(tests) - failed}/{len(tests)} passed")
    sys.exit(1 if failed else 0)
