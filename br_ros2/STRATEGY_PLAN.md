# BR match plan, checked against the rulebook

Code: `src/br_nav/br_nav/strategy.py` (pure Python, no ROS). Tests: `src/br_nav/test/test_strategy.py`
(`python src/br_nav/test/test_strategy.py` runs all 25 without pytest). Rule numbers are from the
ABU Robocon 2027 rulebook V1.1. Print both plans with `python src/br_nav/br_nav/strategy.py`.

## The model

State: loose Earth / pre-stacked Earth pairs / Sky in the Transfer Area, blocks BR carries (and whether they are a
pre-stacked pair), towers by building spot (bottom to top), BR level (L1 or L2), Mustika location
(`mustika_pillar`, `br`, `central_pillar`), Sanctuary Mandate flag (latched once reached, 3.6.2).

Actions: `TR_DELIVER`, `PICK` (from the Transfer Area), `PLACE earth|sky|stack @ spot`, `CLIMB_L2`,
`RECEIVE_MUSTIKA`, `ENSHRINE`, plus `DESCEND_L1` (added: the BR must be back on L1 to pick, and the later plan
goes up and down). `check(state, action)` returns the violations, `apply` returns the new state or raises.

## Rules and where they are enforced

| Rule | Code | Rulebook |
|---|---|---|
| BR carries at most 2 blocks | `CARRY_LIMIT` | 3.4.4, 4.4.2, 6.4 |
| TR carries at most 3 blocks per delivery | `TR_CARRY_LIMIT` | 3.4.3 |
| Mustika in hand means no block (no pick, no place, no receive with a block) | `MUSTIKA_NO_BLOCKS` | 3.4.6, 3.6.7 |
| Tower is exactly Earth, Earth, Sky in that order | `TOWER_ORDER` | 3.5.2, 8.6.2 |
| Sky on an L2 tower needs BR on L2 | `SKY_NEEDS_L2` | 3.5.4 |
| A block rests only in Storage, Transfer Area or a Building Spot | `FLOOR` | 2 (Failure), 3.5.3, 4.4.1 |
| Mustika only after the Sanctuary Mandate (2 Complete Towers at once, 1 in a Shared Area) | `MANDATE_REQUIRED` | 3.6.1, 3.6.7, 4.5.1 |
| One Mustika at a time; only the first enshrined counts | `MUSTIKA_STATE` | 3.6.7, 3.6.8 |
| Enshrine on the Central Pillar on L2 | `WRONG_LEVEL` | 3.6.4 |
| BR builds only on its own side or shared spots | `OPPONENT_AREA` | 6.1.2 |
| Pick needs BR on L1 and stock in the area; spot level must match BR level | `WRONG_LEVEL`, `NOT_AVAILABLE` | 4.3.2, 4.4.3 |

Shared spots: both L1 shared spots and all four L2 spots. Points (8.1 to 8.5) are in `score()`:
Earth 10 / 20 on L1, 20 / 40 on L2, Sky 40 (L1) or 80 (L2), Mustika 250, 5 per block TR delivers.

## Spot coordinates

Building spots are modelled in the arena SDF, so the coordinates are copied from it (a test compares them with the
file): L1 spots at (+-2.72, +-2.72) plus the shared ones at (0, +-2.72), z 0.605; L2 spots at (+-1.25, +-1.25),
z 0.903; Central Pillar (0, 0); Mustika Pillar (0, 4.25); red Transfer Area (-3.5, -1.3). The BR is assumed to be the
red robot (the repo's `GRIPPER_DESIGN.md` uses the red transfer area).

## Opening plan (13 steps, `opening_plan()`)

| # | Step | Satisfies |
|---|---|---|
| 1-2 | TR delivers two pre-stacked Earth pairs (2 blocks per trip) | 3.4.3 (README: 2 for speed) |
| 3 | TR delivers 2 Sky | 3.4.3 |
| 4-5 | BR picks pair 1, places it on `l1_red_south` (the spot nearest the Transfer Area, 1.6 m) | 3.4.4 (2 blocks), 3.5.2 |
| 6-7 | BR picks pair 2, places it on `l2_sw` (Level 2, team decision) | 3.5.2 |
| 8-10 | BR picks 2 Sky, places one on each stack. The second Sky completes tower 2 and latches the mandate | 3.5.2, 3.6.1, 3.6.2 |
| 11 | TR hands over the Mustika (needs the mandate, BR empty-handed, on L1) | 3.6.1, 3.6.3, 3.6.7, 3.4.6 |
| 12-13 | BR climbs to L2 with the Mustika and enshrines it on the Central Pillar | 3.6.4, 3.6.8 |

Tally after the opening: 6 blocks delivered (30) + one L1 tower (70) + one L2 tower (140) + Mustika (250) = 490 points (420 with both towers on L1).

## Later plan (`later_plan(state, n_towers)`)

TR delivers 3 blocks at a time (2 Earth + 1 Sky = one tower's worth). Targets: free L2 spots first (nearest the
Transfer Area first: `l2_sw`, `l2_nw`, `l2_se`, `l2_ne`), then L1 spots. The BR trips run over the stream E E S E E S,
2 blocks per trip, so one climb carries for example the Sky of tower A and the first Earth of tower B. Each placement
is validated with `apply`, so the generated plan is legal by construction (a test replays it). Three towers (9 blocks) take
5 BR trips instead of 6 with Earth pair then Sky for each tower.

## Assumptions and open questions

1. **Second opening tower.** The README says "nearest tower, need not be on L2". The Mandate also needs one tower in a
   Shared Area. The nearest shared spot in a straight line is `l2_sw` (2.25 m), but the nearest L1 shared spot is
   `l1_shared_south` (3.8 m). DECIDED by the team: the second tower goes on Level 2 (`l2_sw`), the default;
   `opening_plan(second_spot_on_l2=False)` builds on the L1 shared spot instead.
2. Distances are straight lines in the world frame, not driving distances over the ramp.
3. A shared L1 spot can be contested by the opponent (flipping the Sky, stealing the tower, 3.5.8, 8.3.2). The model
   does not simulate the opponent. A tower the opponent flips would drop us below the Mandate before the Mustika;
   after reaching it the Mandate is permanent (3.6.2).
4. TR actions are modelled only as deliveries. The Mustika pickup from the Mustika Pillar and the handover are
   collapsed into `RECEIVE_MUSTIKA`; the handover must not touch the floor (3.4.5) and the model cannot see that.
5. A pre-stacked pair stays a pair: it is placed as `stack`, never split (my modelling choice, to match the gripper
   holding a 700 mm stack; `GRIPPER_DESIGN.md` open question 3).
6. Not modelled: time (3 min match, no durations measured), Transfer Area capacity, blocks dropped (6.3), retries,
   release before the buzzer (8.6.1: nothing may be held at the end), Sky colour/orientation (own colour assumed).
7. The BR may carry blocks while climbing (needed for the simulation priority); the gripper carry pose must hold on
   the ramp and the L1 to L2 step.
8. Whether the BR may cross L1 to L2 at any point (2 Terms: no stairs, "from any position on Level 1") is assumed
   true, so `CLIMB_L2` has no position precondition.
