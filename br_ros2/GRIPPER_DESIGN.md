# Gripper / arm: software design (draft, nothing here is applied yet)

Status: new files only (`src/br_gripper/`, this doc). No existing file edited, nothing built or run in Gazebo.
Fusion MCP was unavailable, so joint ranges and dimensions are NOT read from the live CAD; CAD facts below come from
`src/br_gz/meshes/cad_v9/manifest.json` (part names, bounding boxes, masses, stowed pose) and are marked UNVERIFIED.
Tests: 28 pure-python tests in `src/br_gripper/test/` (run with a plain script; pytest is not installed on the Windows Python).

## 1. What the robot must handle (Rulebook V1.1 + Appendix V1.1, Section 3-4)

| Object | Size | Mass | Notes |
|---|---|---|---|
| Earth Block | cube 350 mm (+-5%) | ~600 g (+-20%) | 3-layer corrugated cardboard, original colour (red or blue per team) |
| Sky Block | cube 200 mm (+-5%) | ~220 g (+-20%) | same material, red one side / blue the other |
| Mustika | sphere ~210 mm | 260-280 g | volleyball; handed TR -> BR directly, never on the floor |

The Appendix only gives photos and purchase links for the blocks: **no handle holes, wall thickness or flute type are
specified in the text** (photos could not be viewed here: no PDF page renderer). Treat the blocks as plain closed cartons.

Rules that shape the software:
- BR carries at most **2 blocks** (3.4.4); with the Mustika it carries **no block** (3.4.6 / 4.4.2).
- Tower = 2 Earth Blocks + 1 Sky Block on a Building Spot (green 500 x 500 mm, tolerance built in) on L1 or L2 (3.5).
- Blocks must be lifted/carried, never dragged or pushed (3.5.3 / 4.4.1).
- An Earth Block touching the floor outside the Storage Area / Transfer Area / Building Spot is a Failure, **even while held** (5.1.4): drive and place with the block above floor level, lower it only over the square.
- Sky Block on an L2 Shared Area tower: BR must be physically on L2 (3.5.4).
- While picking in the Transfer Area BR may touch only objects inside it, airspace included (4.4.3). The robot may stand partly outside; the gripper and contact points may not.
- Anything still gripped when the buzzer sounds does not score (4.6.3): release at the end, not after it.

## 2. Task flow (user strategy)
1. TR places blocks in the Transfer Area (red side: x -4..-3, y -1.8..-0.8, top z 0.6). Opening: 2 pre-stacked Earth Blocks (twice), then 2 Sky Blocks; later 3 blocks at a time.
2. BR picks **from the top**, carries across the ramp/stairs, and places on the green Building Spot (arena SDF: L1 red spots at (-2.72, +-2.72), z 0.605; L2 spots at (+-1.25, +-1.25), z 0.903). Simulation priority: **L2**, so the robot is seen climbing the stairs with a load.
3. Mustika later: TR -> BR hand-over at the Transfer Area, BR carries to L2 and enshrines it in the Central Pillar receptacle (180 mm dia, 100 mm deep, pillar 800 mm high). Separate mode.

## 3. Mechanism as far as the CAD shows (UNVERIFIED, from part names/bboxes, arm stowed)
| CAD part | Probable function |
|---|---|
| Lower_Carriage, Lower_Lift_Frame, Lift_Pinion | lower carriage lift (robot.yaml already has `lower_lift_m`) |
| Lower_Gripper, Lower_Jaw_Left/Right, Lower_Jaw_Pinion, Ext_Pinion | lower jaw set, y ~ +205..+420 mm, i.e. beside the body, not over the Transfer Area |
| Mast, Arm_Upper, Arm_Fore | arm links |
| Wrist, Wrist_Pitch_Sleeve, Pitch_Worm | wrist with a worm-driven pitch (self-locking) |
| Hand, Hand_Jaw_Pinion, Jaw_Left/Right | upper hand, jaws each ~228 mm tall (bbox z 334-562 / 358-586) |

Jaw opening, arm reach, DOF and axes are unknown. A top grip of a 350 mm cube needs the jaws to open to **> 367.5 mm
(350 +5%) plus clearance**: not confirmed for any jaw set. Software is written for one jaw channel (`gripper`) plus named arm poses.

## 4. Grasp concept (assumption, to be confirmed with the mechanical team)
"Top grip" is read as: the hand descends vertically over the block and the jaws close on two opposite **side faces**
(a top-down pinch). The block is never clamped on its top face. Consequences:
- Jaw spacing while gripping = object width, so the grip window is derived from the rulebook: Earth 332.5-367.5 mm, Sky 190-210 mm (+ optional pad slack). Closing on the wrong width faults (`cfg_for_kind`).
- **Pre-stacked pair of Earth Blocks = one gripped unit, 2 x 350 = 700 mm tall, 2 blocks of the 2-block capacity.** The grip width is the same 350 mm, so the software cannot tell 1 from 2 blocks by width: the caller says `blocks=2` (`Payload`). It only works if the pad spans the joint between the two blocks (the CAD jaws are ~228 mm tall, enough if centred on the interface, UNVERIFIED), or the stack is otherwise held together. A pinch on only the top block would leave the lower one unsupported. If this fails, fall back to picking blocks one at a time (still within the 2-block limit only if the hand can hold one while the other waits: probably not, so one block per trip).
- Carried 700 mm stack raises COM and mass (1.2 kg): `physics.py` / climb plans need re-checking.
- Mustika: a 210 mm sphere does not suit a flat-pad pinch; handle as a **separate mode** (basket/tray/curved pads; the rules allow any mechanism). Mode exclusion is in `can_accept`.

## 5. Layering and hardware contract (same pattern as the legs)
```
 gripper_manager (br_gripper)   state machine, interlocks   <- pure logic in gripper_logic.py
        |  hardware contract topics
 gz_hw_bridge (sim)  |  CAN/STM32 node (real robot)
```
| Topic | Type now (stand-in) | Target |
|---|---|---|
| `/br/hw/gripper/position_cmd`, `effort_limit`, `motor_enable` | Float32, Float32, Bool | same |
| `/br/hw/gripper/feedback` | Float32MultiArray [position, velocity, effort] | new `br_interfaces/GripperHw` (like `LegHw`) |
| `/br/gripper/cmd` | String `open` / `close:earth` / `close:sky` / `close:mustika` | replaced by pick/place actions |
| `/br/gripper/release_ok` | Bool, False while driving/climbing | published by mission/climb |
| `/br/gripper/state` | String `PHASE\|fault\|box_held` | new `GripperState.msg` (+ kind, blocks) |
| `/br/gripper/clear_fault` | Trigger | same |
Arm joints (to write): `/br/hw/arm/<joint>/{position_cmd,motor_enable,feedback}` like the leg topics.

## 6. State machine (`gripper_logic.step`, pure)
```
OPEN --close:<kind>--> CLOSING --contact persists, width in window--> HOLDING --open AND release_ok--> RELEASING --open reached--> OPEN
 any --> FAULT (estop, no feedback, close/release timeout, closed on nothing, wrong width, slip/lost while holding)
FAULT --clear--> OPEN | RELEASING (release_ok) | HOLDING (jaws closed, not release_ok)
```
HOLDING is the carry state. `open` is ignored while `release_ok` is False. A fault while holding keeps squeezing (`hold_on_fault`).

Sequences (named poses, executor not written yet):
- **PICK** (over the Transfer Area): `pre_pick` (hover above the block, inside the area's airspace) -> jaws open -> `pick` (descend over the block) -> `close:<kind>` -> `carry`.
- **CARRY**: HOLDING + arm in `carry` pose; `drive_interlock` refuses to drive/climb with a block held unless the arm is in the carry pose.
- **PLACE** (`PLACE_SEQUENCE`): `over_spot` -> `lower_to_spot` -> release -> `retreat_up` -> `carry_empty`. Release only if `place_release_ok(margin, lowered)`: the block footprint must be inside the green square (`placement_margin`; an aligned 350 mm block tolerates +-75 mm per axis, rotated 45 deg only ~2.5 mm) and lowered to contact. Whether the 500 mm square must contain the whole footprint is an interpretation of 5.1.4; confirm with the rule-keeper. Sky on L2 requires `sky_place_allowed(2, robot_level)`.
- **MUSTIKA mode**: `close:mustika` (or tray mode); hand-over needs a "ready to receive" state (TR releases only when BR supports it): NOT designed yet, depends on the mechanism.

## 7. `robot.yaml` keys to add (measure; code defaults none)
```yaml
robot:
  gripper:
    jaws: {open_pos, closed_pos, open_tol, grip_effort, hold_effort, stall_effort, stall_vel, stall_time,
           slip_tol, close_timeout, release_timeout, fb_timeout, grip_slack, hold_on_fault: true}
    poses: {pre_pick, pick, carry, over_spot, lower_to_spot, retreat_up, carry_empty}   # joint values from the CAD
    pickup_area: {x: [-4.0, -3.0], y: [-1.8, -0.8], z: 0.6}
    objects: {earth: {size: 0.350, mass: 0.6}, sky: {size: 0.200, mass: 0.22}, mustika: {size: 0.210, mass: 0.27}}
```
(`min_grip`/`max_grip` are derived from the object sizes, not configured.)

## 8. To-do list to apply later
1. Fusion: arm joint list/types/limits/axes, jaw opening range, pad height, motors; confirm the top-pinch idea and the 700 mm stack hold.
2. `tools/scaffold.py`: add `br_gripper` (entry `gripper_manager`; deps br_common, std_msgs, std_srvs) and regenerate.
3. `br_interfaces`: `GripperHw`, `GripperState`, `PickBlock.action`, `PlaceBlock.action`.
4. `robot.yaml`: section above.
5. `br_gz/gz_urdf.py`: split the jaw/arm parts (all fixed to `base_link` today) into links with joints; add block models (350 and 200 mm cartons, 600/220 g, friction).
6. `br_gz/hw_model.py`: gripper motor model (PI + effort saturation) so a closed gripper stalls on the block.
7. `br_gz/gz_hw_bridge.py`: the `/br/hw/gripper/*` and arm topics; grasp friction tuning (or detachable-joint grasp as a first approximation).
8. `br_gz/world_gen.py` / launch: spawn blocks in the Transfer Area; start `gripper_manager`.
9. `br_nav/mission.py`: stage at the Transfer Area, pick, `release_ok=False` while driving, climb to L2, place on a spot (`br_nav` field model already knows the spots' geometry in the SDF). `br_climb`: extra mass/COM for the load.
10. Arm sequence executor + action servers (use `next_step`, `PICK_SEQUENCE`, `PLACE_SEQUENCE`).
11. `br.ps1 test`: add `br_gripper`.

## 9. Still unknown
1. Arm reach, DOF, joint ranges and which jaw set grips (CAD unread). Can the hand reach from the robot's staging pose to the block while only the hand is inside the Transfer Area?
2. Jaw opening (must exceed ~368 mm + clearance), pad height, grip force needed (600 g cube, 1.2 kg stack, friction on cardboard; crush limit of corrugated board).
3. How to hold a 2-block, 700 mm stack from the top (one pinch across the joint?) and whether a stack changes balance on the ramp.
4. Block photo details (handles, openings, wall thickness): only in the Appendix photos.
5. Mustika mechanism (tray/basket vs jaws) and hand-over timing.
6. How many blocks BR picks per trip (2 stacked vs 1), and the order for the first tower on L2.
7. Placement accuracy needed for the second Earth Block and Sky Block (stacking on the lower block, not the square).
8. Real force/current feedback on the jaw motor.
