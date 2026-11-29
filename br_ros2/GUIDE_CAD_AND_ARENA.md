# Guide: how the CAD model and the real arena got into Gazebo (and how to redo / run it yourself)

Written for learning. Every step says **what**, **why**, **how**, and **how to check it**.
Status at the end of this session is in section 9 (what is verified, what is not).

Paths are relative to `br_ros2/`. Commands are PowerShell, run from `br_ros2/`.

---

## 0. The big picture

```
Fusion 360 model (v9)                 GitHub arena (team repo)
      |  export STL + transforms            |  worlds/*.sdf  (1:1 map)
      v                                     v
 tools/bake_cad_meshes.py            src/br_gz/worlds/robocon_2027_arena.sdf
      |                                     |
      v                                     v
 src/br_gz/meshes/cad_v9/*.stl       br_nav/field_model.py  (reads the SDF -> rectangles for lidar + planner)
      |                              br_gz/world_gen.py     (loads the SDF, adds OUR robot + physics)
      v                                     |
 br_gz/gz_urdf.py  (mesh VISUALS)           |
      \_____________ robot model __________/
                         v
                    Gazebo (gz sim)  <->  ROS 2 nodes (legs, climb, drive, estimator, navigation)
```

Key design rule: **the CAD meshes are only what you SEE. What the physics uses
(collision shapes, masses, joints) stays the simple verified model.** That is why
all the earlier climb verification is still valid, and why the simulation stays fast.

---

## 1. Concepts you need (short)

| Term | Meaning here |
|---|---|
| **URDF** | XML description of the robot: links (parts), joints, visuals, collisions, masses. `gz_urdf.py` generates it. |
| **SDF** | Gazebo's world/model format. `gz sdf -p robot.urdf` converts URDF -> SDF. |
| **Visual vs collision** | Visual = what is drawn. Collision = what physically touches. They can differ. |
| **STL** | Triangle mesh file. Ours are binary STL in millimetres. |
| **Frame** | A coordinate system. Robot frame: x forward, y left, z up, z=0 floor. Arena ("field") frame: x east, y north; red team is x < 0. |
| **Static support model** | `br_common/physics.py` computes which wheels/casters carry weight on a terrain profile. The estimator uses it. |
| **ROS_DOMAIN_ID** | Separates ROS networks on one PC. Useful to run tests without disturbing another session. |

---

## 2. Part A - Getting the Fusion model into Gazebo

### A1. Export the parts from Fusion
Done through the Fusion MCP (`fusion_mcp_execute`) with a Python script that, for each
component occurrence, did:
- export an STL (Fusion exports in **mm**),
- record its bounding box, mass, centre of mass, colour,
- record the occurrence **transform** (`transform2.getAsCoordinateSystem()` returns
  origin, x, y, z axes; origin in **cm**),
- assign it to a robot **link** (`base_link`, `leg_front`, `leg_rear`, `wheel_fl/fr/rl/rr`).

Result: `src/br_gz/meshes/cad_v9/*.stl` (34 files, ~35 MB) + `manifest.json`.

**Gotcha I hit:** Fusion's STL export writes a part in *its own* coordinates. Parts placed
by a joint (arm, wrist, hand, jaws) came out displaced or rotated. That is why the
transform is recorded.

### A2. Bake the placement into the meshes
```powershell
python tools/bake_cad_meshes.py src/br_gz/meshes/cad_v9
```
Math: for every vertex `v`, new `v' = v @ R + origin*10` (R = rows are the part axes in the
robot frame, `*10` converts cm -> mm). It marks `"baked": true` in the manifest so running
it twice does not transform twice (idempotent). It prints the bounding-box error versus
Fusion; anything above ~4 mm is flagged `<-- still off`.

### A3. Independent check: centre of mass
```powershell
python tools/check_cad_meshes.py src/br_gz/meshes/cad_v9
```
It computes each mesh's volume centroid and compares it with Fusion's centre of mass
(after applying the part transform, because Fusion reports COM in *component*
coordinates). A bounding box is a weak check for rotated parts; the COM check is
sensitive to any wrong placement.

### A4. Use the meshes as visuals
`src/br_gz/br_gz/gz_urdf.py`:
- `cad_dir()` finds the meshes (installed share dir, or the source tree).
- `apply_cad_visuals(urdf, cfg)` removes every old box/cylinder `<visual>` and adds one
  `<visual>` per mesh, **shifted back by the link origin** (a URDF visual lives in its
  link's frame; our meshes are in the robot frame at standing height):
  - legs shifted by their x position,
  - each wheel by its hub position `(x, +-y_half, radius)`.
- `scale="0.001 0.001 0.001"` converts mm -> m.
- `generate(cfg, visual=None)` calls it when `gz.visual == "cad"`.

Switch in `src/br_common/config/robot.yaml`:
```yaml
gz:
  visual: cad      # cad | simple
```

### A5. Check it
```powershell
.\br.ps1 test            # includes tests: 34 visuals, files exist, collisions/masses/joints unchanged
```
Manual SDF validation (in WSL): `gz sdf -p robot.urdf > robot.sdf` then `gz sdf -k robot.sdf`
(should print `Valid.`). This passed.

---

## 3. Part B - Getting the real arena into Gazebo

### B1. Where the map came from
The team repo (`jiean2306/robocon2027-br-navigation`), file
`packages/br_nav_sandbox/worlds/robocon_2027_l1_sandbox.sdf`. I copied it **unchanged** to
`src/br_gz/worlds/robocon_2027_arena.sdf`. It is one model with 97 collision boxes.

Facts read from it (field frame):
- Ground 11 x 11. Level 1 (L1): 6 x 6, top z = 0.6. Level 2 (L2): 3 x 3, top z = 0.9.
- Red side is x < 0. Red **ramp**: box 1.0 x 3.551 x 0.04 rolled -0.1698 rad;
  top surface from the floor at **y = 2.703** up to **z = 0.6 at y = -0.797**.
- Red **transfer area**: 1 x 1, top 0.6, at x -4..-3, y -1.8..-0.8 (the ramp arrives on it).
- Red stairs (3 steps) south of the transfer area.
- Red start zone: (-4.35, -5.15). Earth blocks along y ~ 4.8-5.2.
- **There is no perimeter wall.** The field boundary is a 5 cm floor line, invisible to a lidar.

### B2. Loading it with our robot - `br_gz/world_gen.py::generate_field`
In memory it: renames the world to `br_world`, replaces physics with ours (DART, 2 ms),
**removes their placeholder `br_robot` model** and their `Sensors` plugin, then appends
our robot model at the spawn pose from `gz.field_spawns` in `robot.yaml`.

### B3. Teaching navigation about it - `br_nav/field_model.py`
Rewritten to parse **all** collisions. For a lidar scan at height `h` every solid becomes
an axis-aligned rectangle (its cross-section at that height). The ramp (a rolled box)
is handled by slicing its tilted outline: the part higher than the scan plane is a rectangle.
- `obstacles(h)`: what the lidar sees.
- `planning_grid(res, inflate)`: what the planner must avoid = anything taller than 0.12 m
  that starts near the floor (stairs, ramp, transfer area, L1, blocks), inflated by
  the robot radius (`inflate: 0.42`), plus a 0.30 m margin inside the field line.
- `ramp_staging(standoff)`: point 0.5 m in front of the ramp foot, facing it.

### B4. Config that had to change (`robot.yaml`)
- `gz.field_world: robocon_2027_arena.sdf`
- `gz.field_spawns.ramp`: `x -3.5, y 3.2033, yaw -90` (0.5 m before the foot)
- `gz.field_spawns.ramp_start`: the red start zone, facing north
- `terrain.scenarios.field_ramp.profile: [[-3,0],[0.5,0],[4.0,0.6],[6,0.6]]`
  (this is the ramp in the *robot's* frame, x = distance from the spawn; no lip now)
- `nav.start_pose`, `nav.staging.ramp`, `nav.bounds`, `nav.planner.inflate`

### B5. Tests I rewrote for the arena
`br_nav/test/test_nav_core.py` (ramp numbers from the SDF, staging pose, lidar range,
planner path, "no perimeter wall", start/staging are free but stairs/ramp/L1 are blocked,
closed-loop localisation) and `br_gz/test/test_gz_model.py` (97 collisions kept, ramp
profile equals the ramp surface, ramp top flush with the transfer area).

---

## 4. The leg-torque false fault (found from your logs)

Symptom in your terminal: `front leg FAULT: motor torque 51.7 N.m over the 5.0 N.m limit`
a second after Gazebo starts, then every climb fails at step 0.

Cause: `br_gz/hw_model.py` treats "pin engaged AND commanded position differs from the
*leg's* position by >= 3 mm" as the motor fighting its own pin and reports
`kp*err` **unclamped**. Right after spawn the leg sags a few mm into the pin while the
pin's integrator loads up, so the model saw a "jam".

Fix: compare the command with the **hole position** (`self.slot`) instead. Holding at the
hole = motor adds nothing. Only a command *away* from the hole is a jam.
This passes all 65 unit tests, but see section 9: the Gazebo re-run that would prove it
was interrupted.

---

## 5. How to run (step by step)

1. Open PowerShell: `cd C:\Users\Matthew\OneDrive\Desktop\Projects\Roboccon\br_ros2`
2. Tests (also syncs to WSL): `.\br.ps1 test`   -> expect `65 passed`
3. Build + run the **ramp climb** on the real arena (plain wheels, with GUI):
   ```powershell
   .\br.ps1 gz field:=ramp autostart:=true
   ```
   Wait ~8 s after "simulation is up". Expected: `climb 'ramp_L1' DONE in ~11.5 s`.
4. **Step climb** L1 -> L2 (300 mm): `.\br.ps1 gz field:=step autostart:=true`
5. **Full mission** (drive from start zone to ramp, then climb; mecanum wheels):
   ```powershell
   .\br.ps1 gz nav:=true wheels:=mecanum autostart:=true gui:=false
   ```
6. Stop with Ctrl+C. **Run only one simulation at a time** (see 7).

Useful options: `gui:=false` (no window), `web:=false`, `visual` is in `robot.yaml`.
Dashboard: http://localhost:8080/ (the web UI).

---

## 6. Why the window looked shaky, and what to try

I decoded your screen recording: 30 fps video, but **348 of 527 frames were identical**,
so Gazebo's window was drawing only ~10 new frames/s (uneven = "shaky"). Not physics.
Suspects: WSLg software rendering, 97 solids + 34 CAD meshes, shadows.
Try in order: set `visual: simple` and compare; switch shadows off in the Gazebo
scene panel; run `gui:=false` and watch the dashboard; `wsl --update` and update the GPU
driver. Check "Real Time Factor" at the bottom of the Gazebo window (should be ~100%).

---

## 7. Debugging lessons (these cost me hours; learn them)

- **Gazebo topics are shared between simulations on the same machine** (ROS_DOMAIN_ID
  does *not* isolate gz-transport). A leftover `gz_hw_bridge` from an old run kept
  sending commands into my new run and made climbs fail randomly. Kill leftovers:
  in WSL `pgrep -fa "gz_hw_bridge|gz sim|climb_manager"` then `kill`.
- Windows+WSL: use `MSYS_NO_PATHCONV=1 wsl.exe ...` from Git-Bash, and put multi-line
  shell in script files, not inline.
- When something fails, **measure before theorising**: I sampled `/br/body_state` and
  `/br/nav/truth` during the climb and saw the robot's true y-position run past the
  transfer area.
- A passing unit test suite does not prove the simulation works. Re-run the sim.

---

## 8. Mecanum overshoot (open problem) and why

On the arena the transfer area is only **1 m long**; the robot is nearly that long.
Ramp plan `ramp_L1` drives to `D = 4.55 m`, which leaves ~5 cm to spare. With plain wheels
the robot stopped at x = 4.49 (correct). With mecanum wheels in the full mission it drove
past, off the end and down the stairs, and once failed with a leg fault at start.
Hypotheses (not tested): roller slip on the slope makes wheel odometry (which
`_drive_to` uses) disagree with true position; or the lateral drift/heading hold. Next
step is logging odometry `D` against true `D` on the ramp, then stopping on a position
measurement that does not slip (estimator/ToF), and finishing the ramp by **strafing
east** (mecanum) onto L1 through the gap at y -1.8..-0.8 rather than turning.

---

## 9. Honest status

| Item | State |
|---|---|
| CAD visuals in Gazebo | Done, 34 meshes, SDF valid, step climb 11.4 s with CAD |
| Arena loaded, nav reads it | Done, nav tests pass, robot reached staging within ~20-30 mm |
| Ramp climb, plain wheels, arena | Worked (stopped at x = 4.49 m, z = 0.6) before the hw_model change |
| `hw_model.py` startup-fault fix | **Unit tests pass; NOT re-verified in Gazebo** (background run was interrupted) |
| Mecanum ramp climb in arena | **Fails / unreliable** (overshoot, section 8) |
| Gazebo GUI crash in mecanum nav (`Another item already exists with name: br::wheel_fr`) | Not investigated |
| Chain ramp -> L1 -> L2 | Not started |
| README update | Not done |

First thing to do next session: `.\br.ps1 test`, then `.\br.ps1 gz field:=ramp autostart:=true`
and confirm there is no FAULT line. If it faults again, the fix in section 4 was not
enough and the transient needs a closer look (log `LegHw.torque` for the first 10 s).

---

## 10. Update: the startup problem is NOT solved (measured, not guessed)

Your run (`gz field:=ramp autostart:=true`) showed `leg FAULT: motor torque ... over the 5.0 N.m limit`
a few seconds after Gazebo opened, and the robot "glitching" in place. I recorded `/br/hw/leg/*/feedback`
(script idea: an rclpy node subscribing to `br_interfaces/LegHw` and printing position / torque / latch) and found:

1. Gazebo starts the physics immediately, but the ROS leg controller only starts once the first joint state
   arrives. In that gap the leg sags ~5 mm under the robot's weight.
2. The simulated leg then looks "not in its hole", so the motor must hold the robot, saturates at the
   5 N.m limit and bounces. That is the glitching, and the leg manager raises a fault.
3. Changes tried today (all in `hw_model.py` / `leg_manager.py`):
   - compare the motor command with the hole position instead of the sagging leg position (kept: removes the 50 N.m false reading),
   - a wider power-up catch range for the pin (removed again),
   - treating a pinned leg as "at its hole" in the leg manager (not needed; code left in, harmless).
4. Result after those changes, headless, ramp climb: roughly **1 pass in 2 runs**. When it fails it is the first
   step ("extend both legs 25 mm"): the unpinned leg motor saturates at ~5 N.m near 3 mm and never reaches 25 mm.
   The same step passed every time earlier in the session, so it is timing dependent.

**Proper fix (not done yet):** remove the race. Start Gazebo *paused*, wait until `gz_hw_bridge` and `leg_manager`
are running, then unpause (`gz service -s /world/br_world/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 2000 --req 'pause: false'`).
Then measure the pin load when the leg unlatches, to see whether 5 N.m can really carry it.

**Workaround today:** if you see `FAULT` or `timeout waiting for legs`, press Ctrl+C and start again; it is a coin flip.

---

## 11. Update: paused start implemented (this fixes section 10)

- `gz.launch.py` now starts `gz sim` **paused** (no `-r`); `gz_hw_bridge` has `unpause:=true`. It waits for the first joint
  state (Gazebo publishes joint states while paused), then calls the world-control service (`pause: false`) and
  publishes a latched `/br/gz/running` (Bool).
- `autostart` has `wait_running:=true` in Gazebo: it waits for `/br/gz/running`, so the climb never starts in the middle of the
  startup transient.
- Recorded leg feedback now shows position 0.00 mm from t = 0.5 s, no sag, no fault.
- Headless results: see the chat summary. Rule for next time: if a run still fails, record `/br/hw/leg/*/feedback` first, do not guess.

---

## 12. Update: mecanum mission fixed

Section 8's hypothesis (odometry slip) was wrong; see `ENGINEER_HANDBOOK.md` section 10. The cause was the heading: the plan's distance
was measured along odom x, but the robot faces the opposite way at the ramp. `climb_manager.py` now measures along the heading at plan start.
Verified headless: `.r.ps1 gz nav:=true wheels:=mecanum autostart:=true` ends with `DONE arrived on L1` and the robot on the transfer area.

---

## 13. Chained mission: ground -> ramp -> cross L1 -> climb L2

`.r.ps1 gz nav:=true wheels:=mecanum autostart:=true` now runs the whole route (the launch passes `chain:=true` to the mission node):

1. `NAVIGATING` to the ramp staging pose, `CLIMBING plan ramp_L1`, `RAMP_DONE on the transfer area`
2. `CROSSING_L1` in four moves (`mission._goto`, a P controller on the true pose `/br/nav/truth`, body-frame velocities so the mecanum base strafes):
   centre on the transfer area (y = -1.30) -> strafe east to x = -2.30 -> turn to face east -> stage at (-2.1, -0.8), 0.6 m before the L2 edge.
   The numbers are in `robot.yaml` under `nav.chain`.
3. The mission publishes `/br/gz/terrain` (`body_estimator` swaps its terrain model to `step_300` and re-anchors it at the step) and `/br/nav/origin`,
   then sends the Climb action `step_300`. End state: `DONE on Level 2`.

**Bug found while chaining (intermittent, about 1 run in 3):** the robot drove up the ramp, then slid sideways off the ramp's west edge and the mission
failed with `could not reach [-3.5, -1.3, -1.57]`. How it was found, because the method is the lesson:

- The failure was NOT in the new code. Recording `/br/nav/truth`, `/cmd_vel`, `/br/wheel_cmd` and `/odom` together showed the wheels turning forward
  (odometry said "driving south") while the chassis really moved north-west: the wheels were slipping.
- The cause was earlier: `climb_manager` measured the ramp distance from WHEEL odometry. On the ramp the wheels slip, so odometry over-reads and the
  climb reported DONE with the robot only 4.18 m up (plan: 4.55 m), straddling the ramp/platform seam, where it then slid back down.
- Fix: `climb_manager` now measures distance from the chassis position in `/br/body_state` (parameter `use_body_pose`, default true; in the simulator
  that is Gazebo's real pose, on the robot it is odometry corrected by the ToF sensor). Wheel odometry is only the fallback.
- Result: 4 of 4 full chained runs ended with `DONE on Level 2`.

Lesson: never trust wheel odometry for "have I arrived"; use a second, independent measurement of position wherever the wheels can slip.
