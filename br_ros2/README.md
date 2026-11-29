# BR ROS 2 workspace: drive system + stair-climbing legs (simulation first)

ABU Robocon 2027 Builder Robot. ROS 2 Jazzy on Ubuntu 24.04 in WSL2. Source lives here (Windows); `tools/wsl_sync.sh`
mirrors it to `~/br_ws` in WSL because building on `/mnt/c` is slow.

```powershell
.\br.ps1 build       # sync to WSL + colcon build
.\br.ps1 test        # sync to WSL + 65 unit tests (expect "65 passed")
.\br.ps1 sim         # build + run; open http://localhost:8080
.\br.ps1 sim scenario:=stairs_4x150 rviz:=true
```

## Match strategy (as told by the team; the software is built to follow it)

Two robots: the **TR** (transfer robot, not built yet) fetches blocks and puts them in the **transfer area**; the **BR** (builder robot,
this workspace) only takes them from there and builds. The BR never goes to the block storage itself.

Opening sequence:

1. The TR carries 3 blocks at a time, but for speed in the opening it carries only **2**. It takes 2 **Earth** blocks, already
   pre-stacked, and puts them in the transfer area, so the BR does not have to stack them again. It repeats this once for the second tower.
2. The TR then fetches 2 **Sky** blocks and puts them in the transfer area.
3. The BR takes the first Earth stack and puts it on one tower, takes the second stack and puts it on the other tower (the tower
   nearest to it; it does not have to be on Level 2), then takes the Sky blocks and completes the first 2 towers.
4. The TR hands over the **Mustika ball** and the BR places it on the Mustika tower.
5. Later the TR takes **3 blocks at once** (Earth and Sky) and the BR places them.

Simulation priority: place the later blocks on **Level 2**, so the run exercises the ramp, crossing L1 and the L1 -> L2 step with a load,
going up and down.

What this means for the software (gripper design in `GRIPPER_DESIGN.md`): one fixed pick-up pose at the transfer area, a "holding"
state while driving and climbing, and a place action at a tower. Open questions (not decided, no numbers invented): block size and
weight, the grasp type, the tower positions, and what "Mustika tower" placement needs (height, tolerance).

## What is in it

| Package | Role |
|---|---|
| `br_interfaces` | Messages (`LegHw`, `LegState`, `DriveState`, `BodyState`, `ClimbStatus`) and the `Climb` action |
| `br_common` | `config/robot.yaml` (ALL numbers, with sources), mecanum kinematics, terrain/support physics |
| `br_description` | URDF generated from `robot.yaml`, RViz config |
| `br_drive` | `mecanum_drive`: `/cmd_vel` -> wheel speeds, accel limits, speed cap while raised, odometry |
| `br_climb` | `leg_manager` (latch sequencing), `climb_manager` (plan executor), `planner` (offline) |
| `br_sim` | Stand-in for the STM32, motor drivers, ToF and the field |
| `br_gz` | Gazebo Harmonic port: URDF + world generators, leg-motor/latch model, state estimator, `gz.launch.py` |
| `br_web` | Dashboard (HTTP + server-sent events, standard library only) |
| `br_bringup` | `sim.launch.py` |

## The hardware contract (what a real CAN / STM32 bridge must provide)

`br_sim` is the only thing that fakes hardware. Replace it with a node using the same topics:

```
sub /br/wheel_cmd                       Float32MultiArray  rad/s   FL FR RL RR
sub /br/hw/leg/{front,rear}/position_cmd Float32           m (leg extension setpoint)
sub /br/hw/leg/{front,rear}/motor_enable Bool
sub /br/hw/leg/{front,rear}/latch_cmd    Bool              true = pin may engage, false = pull it out
pub /br/wheel_state                     DriveState
pub /br/hw/leg/{front,rear}/feedback     LegHw             position, velocity, torque, latch_engaged, latch_jammed
pub /br/tof/front                       sensor_msgs/Range
pub /br/body_state                      BodyState          (needs an estimator on the real robot)
```

## Climb sequence (from your own 2-D study)

`planner.py` is your `stairs_plan.py` (Dijkstra over chassis x, body height and which supports are loaded) ported to
read `robot.yaml` and export `plans/step_300.yaml`. `climb_manager` runs it and, after every step, checks that the
supports the plan expects to carry weight really do (`BodyState.loaded`). It aborts on: e-stop, terrain contact,
instability, a leg fault, a missing estimator. A failed climb never retracts the legs.

`leg_manager` enforces the latch rules from the design review (C5): motor takes the load first, then the solenoid
releases; the pin only drops at holes 0 / 200 / 305 mm; the motor relaxes once the pin carries the weight;
overtorque faults.

## Findings so far (simulation)

* Plan `step_300` (L1 -> L2, 300 mm): works, 6 runs out of 6. 12 steps, ends on L2 at H = 300 mm within 3 mm of target.
  Simulated run **10.6 s** (was ~19 s). The planner's own estimate is 4.8 s; the gap is per-step settle/verify time, the
  latch hold/release and leg acceleration. The design goal (under 4 s) needs overlapping drive with leg motion and legs
  faster than ~0.5 m/s, which the motors cannot do (see the torque finding).
* Leg torque: with the CAD v9 mass (30.9 kg) the front leg holds ~165 N = 2.7 N.m, just under the 3 N.m rating. During the
  climb the simulated peak is ~3.5 N.m (front) / 3.2 N.m (rear): ~15% over the rating for a fraction of a second.
  The 5.0 N.m fault limit is assumed: check the M3508 P19 + C620 limits.
* `stairs_4x150` (ground -> L1): **no solution** with rigid casters, matching your 2-D study. Use the ramp.
* Most plan heights (70, 130, 220, 280 mm) are not latch holes, so the leg motors hold the load continuously in those phases.

## Things marked ASSUMED in `robot.yaml` (please confirm)

Wheel max speed, motor/efficiency numbers, torque fault limit (5 N.m), latch timing, ToF mounting, mecanum roller handedness
(first real test must confirm strafe direction; flip `wheels.sign` if needed).
Geometry from Fusion v9: wheel y = +-226 mm, width 87 mm, caster positions, mass 30.9 kg, COM x 13.6 mm (arm stowed).

## Dashboard safety

`/api/cmd` moves the robot and has no login. It binds to 127.0.0.1 and rejects cross-site requests. Do not expose the
port on a network when connected to real hardware.

## Gazebo (Harmonic)

Verified: the 300 mm L1 -> L2 climb completes in Gazebo's physics, 3 runs out of 3, **~11.5 s**, ending on L2 at H = 299.9 mm
with both legs back at 0 (WSL2 Ubuntu 24.04, gz-harmonic 8.15, DART, headless).

```powershell
.\br.ps1 gz                  # Gazebo window (WSLg) + dashboard at http://localhost:8080
.\br.ps1 gz gui:=false       # headless
```

`ros_gz` is NOT needed. `gz_hw_bridge` talks to gz-transport through its Python bindings, and the robot is embedded in the
world file (URDF -> SDF with `gz sdf -p`). Gazebo replaces `br_sim`; the drive controller, leg manager, climb sequencer and
dashboard are unchanged.

| Piece | Role |
|---|---|
| `gz_urdf.py` | URDF with collisions, masses (CAD v9: 30.9 kg, units and wheels as their own links), gz plugins; injects friction into the SDF |
| `world_gen.py` | SDF world from a `robot.yaml` terrain scenario |
| `hw_model.py` | Leg motor PI loop + latch pin (jams when released under load, collapses when unpowered, anti-windup) |
| `gz_hw_bridge.py` | Runs the leg force loop inside Gazebo's joint-state callback (once per physics step, sim time), publishes `/br/hw/...` |
| `body_estimator.py` | `BodyState` from measured pose + leg joints (what the real robot needs too). ToF is synthetic |

### What the Gazebo run taught us (not visible in the static model)

1. **A planned "loaded" wheel next to a loaded rigid caster has no traction.** The plan puts a wheel exactly on the surface; if the
   caster at the same end touches too, the caster takes all the weight and the wheel spins. `climb_manager` now presses such wheels
   down by `gz.wheel_preload` (3 mm) in drive steps. On the real robot the leg heights will not be mm-exact either: build in preload.
2. **Caster friction matters.** The casters are fixed spheres in the model; with default friction (mu 1) they drag like skids. URDF drops
   `<surface><friction>`, so `to_sdf_model` injects it. On the real robot the casters must roll freely.
3. **Leg torque hits the assumed 5 N.m limit** at the start of the body raise and during the front / rear wheel retractions (the moves
   where the legs accelerate under load). The climb still completes (the limit only slows the leg) but confirm the real M3508 + C620
   limit, or lower `legs.max_accel`.
4. **Leg position loop and startup order.** A stiff pin spring needs the force loop at the physics rate with no latency, and the ROS
   side must be running before Gazebo starts, or the legs sag onto the casters first (`gz.launch.py` does this).

**Known limits:** with the default `wheels:=plain` the wheels are high-friction cylinders, so forward/backward driving (the climb)
works but strafing and rotation do not; use `wheels:=mecanum` (roller-level model, below) for those. The ToF is a model, not a Gazebo sensor. Gains and friction values in the
`gz:` section of `robot.yaml` are tuned for this model, not measured.

## Ramp (ground -> L1)

```powershell
.\br.ps1 sim scenario:=ramp_L1      # then pick plan 'ramp_L1' in the dashboard and press Start climb
```

* Terrain can now be a polyline (`profile` in `robot.yaml`), so slopes work; the support model solves the chassis **pitch** as
  well as its height (`BodyModel.settle_pitch`). `BodyState.pitch` is published and the dashboard draws the robot tilted.
* `plans/ramp_L1.yaml` is hand-written: extend both legs 25 mm (your 2-D study), drive up the 3.5 m ramp, retract the legs.
* Simulated result: succeeds in ~11 s, pitch 9.9 deg on the slope, chassis clearance never below ~90 mm, leg torque peak ~3.0 N.m.
* The Gazebo estimator (`br_gz/body_estimator.py`) also handles the ramp now (terrain `field_ramp`, see the Gazebo sections below).

### The team's real arena and the CAD visuals (Gazebo, current default)

`gz.field_world` in `robot.yaml` is now **`robocon_2027_arena.sdf`**, the team's exact arena 1:1 (from
github.com/jiean2306/robocon2027-br-navigation, `robocon_2027_l1_sandbox.sdf`; the robot, physics and sensor plugin are replaced when it
is loaded): ground 11 x 11 m, L1 6 x 6 (top 0.6), L2 3 x 3 centred on L1 (top 0.9), per team 3 stairs plus a 1 x 1 m transfer area (top
0.6), a 3.551 m ramp (3.5 m long, 0.6 m rise) arriving on the transfer area, earth blocks and a central pillar. `gz.field_spawns`
(`ramp`, `step`, `ramp_start`) place the robot in it; the estimator's ramp terrain is `field_ramp`. The older schematic is kept below
as `robocon_2027_schematic.sdf`.

`gz.visual: cad` (default) shows the Fusion v9 meshes (`src/br_gz/meshes/cad_v9`) as the robot's visuals; collisions and masses stay
the verified simple shapes. `visual: simple` gives boxes / cylinders (lighter for WSLg). Full story: `GUIDE_CAD_AND_ARENA.md`.

**Paused start.** `gz.launch.py` starts `gz sim` paused; `gz_hw_bridge` (`unpause:=true`) waits for the first joint state, then
unpauses and publishes a latched `/br/gz/running`. This removed the startup race that sagged the legs and raised a false torque fault.
`autostart` waits for `/br/gz/running` (`wait_running`) before it starts the run.

### The older schematic field (Gazebo)

`worlds/robocon_2027_schematic.sdf` is from github.com/jiean2306/robocon2027-br-navigation (unchanged; the launch file
alters it only in memory: world name, physics element, and a ground slab under the ramp foot). It holds the whole field, so one
world covers both climbs:

```powershell
.\br.ps1 gz field:=ramp      # ground -> L1 by the ramp (plan ramp_L1), ~11.5 s
.\br.ps1 gz field:=step      # on L1, up onto L2 (plan step_300): L2 - L1 = 0.9 - 0.6 = 300 mm, ~11.4 s
```

Both verified headless in Gazebo (the launch file now loads the arena named by `gz.field_world`; the findings below describe the
older schematic). The estimator's terrain for the ramp (`field_ramp` in `robot.yaml`) is the surface of the ramp box in the robot's
frame; `test_gz_model.py` checks they agree to 2 mm.

**Findings about the schematic field itself** (so the team can fix the model):
* The ramp is a tilted box: its foot has a **35.5 mm vertical lip** (the box end sticks out above the floor) and its top end is
  **43 mm above L1**, overhanging L1 by 67 mm. The 25 mm leg extension in the ramp plan clears the lip (rigid casters are only 20 mm
  radius); without it they would catch on it.
* The 11 m ground box ends 0.9 m before the foot of its own ramp (y = -5.5 vs the foot at y = -6.38).
* The README of that repo says the ramp and L2 position are schematic until the official drawing is checked.

## Autonomous driving (`br_nav`): start zone -> ramp -> L1 (-> L2 in Gazebo, see "Full chained mission")

```powershell
.\br.ps1 nav                                         # simulator + sensors + localiser + planner + mission
# in another terminal (same WSL):  ros2 service call /br/mission/run_ramp std_srvs/srv/Trigger
```

Verified end to end headless: navigate 3.7 m from the start pose to the ramp staging pose (arrived 23 mm / 0 deg off in 8 s),
hand over, climb the ramp (11 s), `DONE`.

| Node | Role |
|---|---|
| `field_sensors` | SIM ONLY: synthetic 2-D lidar (`/scan`, 360 beams, 10 Hz) and IMU gyro (`/imu/data`) from the true pose and the team's field model |
| `localizer` | particle filter (400 particles): wheel odometry for translation, IMU gyro for rotation, lidar likelihood field. Publishes `/br/pose` in the field frame and TF `field -> odom` |
| `navigator` | action `/br/navigate_to`: A* on an inflated grid, holonomic follower (the robot strafes and keeps facing the goal heading) |
| `mission` | service `/br/mission/run_ramp`: navigate -> handover -> climb |

Pure-Python core (`field_model`, `lidar_model`, `particle_filter`, `planner`) has no ROS dependency and is covered by
`src/br_nav/test` including a closed-loop test (plant with a 3% odometry scale error and a gyro bias, three random seeds).

### Measured (offline, same plant): why the lidar matters
| | true error at the staging pose | yaw |
|---|---|---|
| odometry + gyro only | 20-26 cm | up to 3.3 deg |
| + lidar localisation | 1.4-2.2 cm | 0.1 deg |
| + lidar, but **no perimeter walls** (only the L1 face and the ramp as features) | ~12 cm (worst 12.5) | |

### Sensor recommendations
* **2-D lidar (you have it).** Mount it where the casters, the mast and the arm are out of its plane, and where it sees the
  L1 face from the ground (robot.yaml `nav.lidar`: x 0.30, z 0.30 are ASSUMED). From the ground at that height it sees the
  L1 face and the ramp wedge starting ~1.4 m up the slope.
* **IMU (add it, a BNO055/BNO085 is on the BOM).** Wheel odometry on mecanum wheels slips when turning, so the filter takes
  rotation from the gyro instead. The gyro has its own bias (3 deg of open-loop yaw error over the 3.7 m approach with the
  assumed 0.003 rad/s), which the lidar removes. The simulated wheel odometry has a 0.01 rad/s yaw error while driving.
* **Forward ToF (VL53L1X, already assumed).** Keep it: the climb uses it to locate the L2 riser to a few mm.
* **Distinctive map features.** The lidar pins down distance to the L1 face but not position along it. Without the perimeter
  fence (the team's schematic has none) the lateral error is ~12 cm. If the real field has no walls, add a second lidar-visible
  feature on the ground (a post or the start-zone boards) or localise laterally with the camera.
* **Camera (you have it): not needed for this slice.** It is needed for finding blocks and the Mustika, and could give
  lateral position from field markings. It will be added with the block pick-up work.

### Limits of this slice
* Navigation runs on the flat-floor simulator and is **handed over** at the ramp foot (br_sim's terrain is 1-D along x). In Gazebo
  the whole field is real, but Gazebo's wheels cannot strafe yet, so navigation there needs the mecanum roller model first.
* Perimeter walls (`nav.walls`), lidar and IMU mounting and noise values are ASSUMED; measure them.
* Navigation is on the ground floor only. Localising on L1 / L2 (a different map and a pitched robot) is not done.

### Mecanum wheels in Gazebo (roller level)

```powershell
.\br.ps1 gz wheels:=mecanum                 # strafing and rotation work
.\br.ps1 gz nav:=true wheels:=mecanum       # the autonomous mission on the team's field, in Gazebo physics
```

Each wheel is a hub plus a ring of 16 free-spinning spheres (`gz.rollers`), hinged at 45 deg to the axle. A roller rolls freely
perpendicular to its hinge and grips along it, so contact physics alone produces mecanum motion; the real-time factor stays 1.0.
`test_gz_model.py` checks the hinge geometry and that the handedness matches `br_common.kinematics.Mecanum` (this caught a
sign error: the first version strafed the wrong way).

Measured in Gazebo (flat floor, 3 s commands at 0.3 m/s):

| command | result | ideal |
|---|---|---|
| forward | 0.907 / 0.913 m | 0.90 |
| strafe left / right | +0.894 / -0.900 m | +-0.90 |
| rotate 0.6 rad/s | 102.1 deg | 103 |
| diagonal (0.2, 0.2) | (0.595, 0.599) m | (0.60, 0.60) |

Both climbs still work with the rollers: ramp 11.4 s, 300 mm step 11.5 s.

**Autonomous mission in Gazebo** (start zone -> staging pose -> ramp -> L1, `nav:=true`): 6 of 6 isolated runs reach the ramp
top / L1, arrival at the staging pose 25 mm / 0 deg, no simulator handover (the whole field is real). What the roller model
exposed, which the idealised wheels hid:
* **Open-loop mecanum drifts.** Over the 4.5 m ramp the heading drifted +-4 deg and the robot slid sideways up to 0.24 m (the ramp
  is 1.0 m wide, the robot's wheels reach 0.31 m from its centre line, so ~0.19 m is the limit). `mecanum_drive` now holds the
  gyro-integrated heading during CLIMB drive commands (`heading_hold`): yaw drift fell to <= 1.1 deg.
* **Lateral slip remains** (0.00-0.18 m over six runs, worst one 1 cm inside the limit). Wheel odometry and the gyro cannot see it,
  and a 2-D lidar is unreliable while the chassis is pitched 10 deg on the ramp (its plane hits the slope ~1.6 m ahead). It needs
  a lateral sensor (side ToF on ramp rails if the real ramp has them, or the camera on the ramp edges). Until then start the
  climb centred; the staging pose is accurate to ~2.5 cm.
* **The ramp plan ends open-loop.** Wheel slip makes odometry overestimate, so some runs stop at the ramp's upper end (z 0.58-0.62)
  rather than clearly on L1. It should verify its end pose (height from the legs / IMU pitch back to level).

*Update:* the overshoot seen later on the arena was not odometry slip but the climb distance being measured along the wrong axis;
`climb_manager` now measures it along the plan's start heading, and (next section) from `/br/body_state` instead of wheel odometry.

**Testing lesson:** nodes of a finished trial can outlive `ros2 launch` (non-daemon threads) and join the next trial's graph: duplicate
navigators and localizers produced "more than one action server" warnings and impossible poses. Give every trial its own
`ROS_DOMAIN_ID` and kill leftovers by domain.

### Full chained mission: ground -> ramp -> cross L1 -> Level 2

```powershell
.\br.ps1 gz nav:=true wheels:=mecanum autostart:=true       # add gui:=false for headless
```

With `nav:=true` the launch passes `chain:=true` to `mission` (and `handover:=false`; the whole arena is real). The robot spawns in the
red start zone and runs, in order:

1. `NAVIGATING` to the ramp staging pose, `CLIMBING plan ramp_L1`, `RAMP_DONE` on the transfer area.
2. `CROSSING_L1` in four moves (`mission._goto`, a P controller on the true pose `/br/nav/truth`, body-frame velocities so the mecanum
   base strafes): centre on the transfer area -> strafe east -> turn to face east -> stage 0.6 m before the L2 edge. The numbers are
   `nav.chain` in `robot.yaml` (`transfer_y -1.30`, `l1_x -2.30`, `step_pose [-2.1, -0.8, 0]`, `speed 0.30`).
3. The mission publishes `/br/gz/terrain` (`body_estimator` swaps its terrain model to `step_300`) and `/br/nav/origin`, then sends the
   Climb action `step_300`. End state: `DONE on Level 2`.

**Climb distance from the body pose.** `climb_manager` now measures how far it has driven from the chassis position in
`/br/body_state` (parameter `use_body_pose`, default true; in Gazebo that is the real pose, on the robot it must be odometry
corrected by the ToF), with wheel odometry only as the fallback. Wheels slip on the ramp, so odometry over-read and the climb ended
about 0.4 m short and the robot slid back down (about 1 run in 3). With the fix, 4 of 4 full chained runs ended on Level 2.
Details and how the bug was found: `GUIDE_CAD_AND_ARENA.md` sections 12-13.

### Autostart (no website, no terminal command)

Add `autostart:=true` and the run starts by itself once the simulation is up: it first waits for `/br/gz/running` (the paused-start
unpause, `wait_running`) and then for `autostart_delay` seconds (default 8, so you can look at the start pose in the Gazebo window).
The node exits when the run is finished; everything else keeps running.

```powershell
.\br.ps1 gz field:=step autostart:=true                       # climb L1 -> L2 (300 mm)
.\br.ps1 gz field:=ramp autostart:=true                       # climb the ramp
.\br.ps1 gz nav:=true wheels:=mecanum autostart:=true         # the whole chained mission in Gazebo (ramp, cross L1, step to L2)
.\br.ps1 nav autostart:=true                                  # the same on the lightweight simulator
```

Without `autostart` the Gazebo window shows the robot standing still: Gazebo only simulates physics, the climb and mission are ROS
nodes. Start them from the dashboard (http://localhost:8080), or `ros2 service call /br/mission/run_ramp std_srvs/srv/Trigger`, or
`ros2 action send_goal /br/climb br_interfaces/action/Climb "{plan: ramp_L1, speed_scale: 1.0}"`.
