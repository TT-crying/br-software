# BR ROS 2 workspace: drive system + stair-climbing legs (simulation first)

ABU Robocon 2027 Builder Robot. ROS 2 Jazzy on Ubuntu 24.04 in WSL2. Source lives here (Windows); `tools/wsl_sync.sh`
mirrors it to `~/br_ws` in WSL because building on `/mnt/c` is slow.

```powershell
.\br.ps1 test        # 14 unit tests
.\br.ps1 sim         # build + run; open http://localhost:8080
.\br.ps1 sim scenario:=stairs_4x150 rviz:=true
```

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

```bash
sudo apt install ros-jazzy-ros-gz        # one-off, in WSL Ubuntu-24.04 (needs your password)
```
```powershell
.r.ps1 gz                  # Gazebo window (WSLg) + dashboard at http://localhost:8080
.r.ps1 gz gui:=false       # headless
```

Gazebo replaces `br_sim`; the drive controller, leg manager, climb sequencer and dashboard are unchanged.

| Piece | Role |
|---|---|
| `gz_urdf.py` | URDF with collisions, masses (CAD v9: 30.9 kg, units and wheels as their own links) and gz plugins |
| `world_gen.py` | SDF world from a `robot.yaml` terrain scenario |
| `hw_model.py` | Leg motor PI loop + latch pin (spring-damper, jams when released under load, collapses when unpowered) |
| `gz_hw_bridge.py` | Sends the leg forces / wheel speeds to Gazebo, publishes the `/br/hw/...` feedback |
| `body_estimator.py` | `BodyState` from measured pose + leg joints (what the real robot needs too). ToF is synthetic |

**Not yet verified against the Gazebo binary** (it was not installed when this was written): everything that does not
need it is tested (`pytest`: URDF/world validity, mass and COM budget, motor/latch behaviour). Expect to tune on first run:
`gz.motor_*` gains, wheel/terrain friction, and the 200 Hz force loop over the ROS bridge.

**Known limits:** wheels are plain high-friction cylinders, so forward/backward driving (the climb) works but mecanum
strafing and rotation do not; that needs a roller-level wheel model. The ToF is a model, not a Gazebo sensor.
