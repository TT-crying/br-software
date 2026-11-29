# Engineer's handbook: how to read, change and extend this stack yourself

**Goal:** after working through this, you can open any file here, say why it exists, change it, test it, and write a new node
without asking anyone. You do not need ROS experience to start. Each section opens with a plain-language part, and the parts marked
**In depth** explain the reasoning and the maths. Read the plain parts first; come back for the in-depth parts when you change that code.

Companion documents:
- `README.md`: how to install and run things, and the match strategy.
- `GUIDE_CAD_AND_ARENA.md`: the history (what was built, in what order, and why).
- `GRIPPER_DESIGN.md`, `STRATEGY_PLAN.md`: the arm and the game plan.

This handbook explains **how to work in the code**. Everything was checked against the actual files unless marked **(unverified)**.
Paths are relative to `br_ros2/`. Commands are PowerShell, run from `br_ros2/`, unless a block says `bash` (then they run inside WSL).

---

## 0. Words you will see everywhere (glossary)

| Word | Meaning in plain language |
|---|---|
| **ROS 2** | A framework that lets many small programs ("nodes") run at once and pass messages to each other. We use version *Jazzy*. |
| **Node** | One running program with one job, e.g. `leg_manager` (runs the legs) or `mission` (decides what to do next). |
| **Topic** | A named channel such as `/cmd_vel`. One node *publishes* messages on it, any number of nodes *subscribe* and receive them. Like a radio station. |
| **Message** | The data sent on a topic, with a fixed layout defined in a `.msg` file (e.g. `LegHw.msg`: position, torque, latch state...). |
| **Service** | A one-off request with a reply ("run the mission", "clear the fault"). |
| **Action** | A long task with progress updates and the option to cancel ("climb this plan", "drive to this pose"). |
| **Parameter** | A setting a node reads at start-up, usually set from a launch file. |
| **Launch file** | A Python file that starts many nodes together with the right parameters (`gz.launch.py`). |
| **Gazebo** | The physics simulator (version *Harmonic*). It moves the robot's links, wheels and legs and computes contacts and friction. |
| **WSL** | Windows Subsystem for Linux. ROS and Gazebo run in Ubuntu 24.04 inside it. |
| **Frame** | A coordinate system. The **robot frame** is x forward, y left, z up. The **field frame** is x east, y north. |
| **Pose** | Position plus heading: `(x, y, yaw)`. Yaw is the angle in radians, counter-clockwise from +x. |
| **Odometry** | Working out how far you moved by counting wheel turns. Cheap, but wrong when wheels slip. |
| **Ground truth** | The real position. Only the simulator knows it exactly; a real robot never does. |
| **Lidar** | A sensor that spins a laser and measures the distance in each direction (here 360 beams in one horizontal plane). |
| **Tolerance** | How close is "close enough", e.g. "stop within 15 mm of the target". |
| **Margin** | How far the normal result is from the point where things fail. Small margin = works sometimes, fails sometimes. |

---

## 1. The mental model (learn this first)

**Plain version:** the software is a stack of layers. Each layer only talks to its neighbours through ROS topics, so one
layer can be swapped for another without touching the rest. The most important swap: in simulation the bottom layer is Gazebo,
on the real robot it will be the motor controllers. Everything above stays the same.

```
 ARENA / WORLD         worlds/robocon_2027_arena.sdf      (Gazebo loads it; br_nav/field_model.py reads the same file)
        |
 PHYSICS               Gazebo (DART engine)               robot links, joints, contacts, friction
        |   gz-transport (Python bindings)
 HARDWARE CONTRACT     br_gz/gz_hw_bridge.py              the ONLY node that knows Gazebo exists
        |   ROS topics:  /br/wheel_cmd   /br/hw/leg/<front|rear>/{position_cmd,motor_enable,latch_cmd,feedback}
        |                /joint_states   /br/gz/odometry   /br/wheel_state
 ESTIMATION            br_gz/body_estimator.py            true pose -> /br/body_state (x,y,yaw,height,pitch,supports...)
        |
 CONTROLLERS           br_drive/mecanum_drive.py          /cmd_vel -> /br/wheel_cmd, odometry
                       br_climb/leg_manager.py            leg state machine (hold, unlatch, move, latch, faults)
                       br_climb/climb_manager.py          executes a PLAN (action /br/climb)
        |
 PLANNING / NAV        br_climb/planner.py                makes plans (Dijkstra over support states)
                       br_nav/*                           lidar, localizer (particle filter), A*, follower, mission
        |
 USER                  br_web (dashboard :8080), br_bringup (launch files, autostart)
```

**Why this matters to you:** on the real robot you replace `gz_hw_bridge.py` with a node that talks to the CAN bus / STM32 and
publishes the *same* topics. Nothing above it changes. That is the whole point of the "hardware contract"
(`br_interfaces/msg/LegHw.msg` and friends): it is a promise about what the hardware layer sends and accepts.

**Frames:** robot frame = x forward, y left, z up (z = 0 is the floor). Field frame = x east, y north (red side is x < 0).
`/br/body_state` is measured from the spawn/staging pose, **not** from the field origin. `field_sensors` composes the two
(origin + body) into `/br/nav/truth`, the field-frame pose.

> **In depth: why a simulated robot needs a "body estimator".** Gazebo knows the pose of every link, but a real robot does not.
> `body_estimator.py` turns Gazebo's chassis pose into the same `BodyState` message a real estimator (IMU + ToF + encoders) would
> produce: height above the terrain, pitch, which wheels/casters carry weight. The code above it cannot tell the difference. In
> simulation that message is the *physical truth*; that is why climbs now measure distance from it (section 5).

---

## 2. Workspace anatomy

| Package | What is in it (files you will actually open) |
|---|---|
| `br_common` | `config/robot.yaml` (**every number**), `params.py` (loader), `physics.py` (terrain + support model + `BodyModel.settle`) |
| `br_interfaces` | `.msg` / `.action` definitions: `LegHw`, `LegState`, `BodyState`, `DriveState`, `ClimbStatus`, `Climb.action`, `NavigateTo.action` |
| `br_description` | URDF for the display model |
| `br_drive` | `mecanum_drive.py` |
| `br_climb` | `leg_manager.py`, `climb_manager.py`, `planner.py`, `plans/*.yaml` |
| `br_gz` | `gz_urdf.py` (URDF + CAD visuals), `world_gen.py` (loads the arena), `gz_hw_bridge.py`, `hw_model.py` (motor + latch-pin model), `body_estimator.py`, `launch/gz.launch.py` |
| `br_nav` | `field_model.py`, `lidar_model.py`, `field_sensors.py`, `particle_filter.py`, `localizer.py`, `planner.py`, `navigator.py`, `mission.py`, `step_align.py` (lidar face fitting), `strategy.py` (match plan) |
| `br_gripper` | `gripper_logic.py` (pure rules: grip windows, 2-block cap, place gating), `gripper_manager.py` (node) |
| `br_sim` | the lightweight (non-Gazebo) simulator |
| `br_web` | dashboard |
| `br_bringup` | `launch/sim.launch.py`, `launch/nav.launch.py`, `autostart.py` |
| `tools/` | `scaffold.py`, `wsl_*.sh`, `bake_cad_meshes.py`, `check_cad_meshes.py`, `trace*.py` |

### Where the code actually runs
You edit on **Windows** (`C:\...\br_ros2`). ROS runs in **WSL Ubuntu-24.04** in `~/br_ws`.
`.\br.ps1 <cmd>` calls `tools/wsl_sync.sh` (copies the Windows sources into `~/br_ws/src`), then `colcon build`, then runs.
So: **edit on Windows, never edit inside `~/br_ws`** (the next sync overwrites it).

### br.ps1 commands
| Command | Does |
|---|---|
| `.\br.ps1 build` | sync + `colcon build` |
| `.\br.ps1 test` | sync + pytest for the packages (use this, not bare `pytest`: it sets the Python paths) |
| `.\br.ps1 plan <scenario>` | regenerate `plans/<scenario>.yaml` with `br_climb.planner` |
| `.\br.ps1 sim [args]` | lightweight simulator + dashboard |
| `.\br.ps1 gz [args]` | Gazebo version (`field:=ramp|step`, `nav:=true`, `wheels:=mecanum`, `autostart:=true`, `gui:=false`, `web:=false`) |
| `.\br.ps1 nav [args]` | navigation on the lightweight simulator |

The full chained mission (ground -> ramp -> L1 -> L2): `.\br.ps1 gz nav:=true autostart:=true` (add `gui:=false` for headless).

### Adding a node or package: `tools/scaffold.py`
`setup.py` and `package.xml` are **generated** from the `PKGS` dict in `tools/scaffold.py`
(entry points, data files, dependencies). To add a node:
1. write `src/<pkg>/<pkg>/my_node.py` with a `main()`;
2. add `"my_node = <pkg>.my_node:main"` to that package's entry-point list in `PKGS`;
3. `python tools/scaffold.py`, then `.\br.ps1 build`.

Do **not** hand-edit `setup.py`: it is regenerated. (Data files such as meshes and worlds are listed there too.)

> **Shell gotchas (these cost real time):** PowerShell expands `$` inside a string you pass to `wsl ... bash -c "..."`, so
> `$HOME` becomes empty. For anything longer than one line, write a `.sh` file and run `wsl -d Ubuntu-24.04 -- bash /mnt/c/.../file.sh`.
> Git Bash rewrites `/mnt/...` paths, so call `wsl` from PowerShell, not Git Bash.

---

## 3. The ROS 2 patterns used here (with a real example)

Everything is plain `rclpy` (ROS 2 for Python). The smallest real example is `br_nav/field_sensors.py`. Its skeleton:

```python
class FieldSensors(Node):
    def __init__(self):
        super().__init__("field_sensors")                           # the node's name in `ros2 node list`
        self.declare_parameter("origin_pose", [...])               # ROS parameter, set from the launch file
        cfg = load_robot()                                          # robot.yaml as a dict
        self.pub_scan = self.create_publisher(LaserScan, "/scan", 5)            # 5 = queue length
        self.create_subscription(BodyState, "/br/body_state", self._on_body, 10)
        self.create_timer(1.0 / rate_hz, self._scan)                # call self._scan rate_hz times a second
    def _on_body(self, b): self.body = b                            # callbacks only STORE data
    def _scan(self): ...                                            # timers do the work and publish
def main(args=None):
    rclpy.init(args=args); node = FieldSensors(); rclpy.spin(node)  # spin = keep running callbacks forever
```

Rules this codebase follows (copy them):
1. **Callbacks store, timers compute.** A subscription callback only saves the latest message. A timer does the work at a fixed
   rate. This keeps timing predictable, and one slow topic cannot stall everything.
2. **Numbers live in `robot.yaml`**, not in code. Mark guesses `ASSUMED` so they can be found and measured later.
3. **Pure maths goes in plain classes or functions** (`LidarModel`, `FieldModel`, `ParticleFilter`, `BodyModel`, `step_align.fit_face`,
   `gripper_logic`) with no ROS imports, so pytest can test them in milliseconds. The Node is a thin wrapper around them.
4. **Heavy subscriber nodes use a separate executor thread** (see `climb_manager.py`: an io node + `SingleThreadedExecutor`),
   because a `MultiThreadedExecutor` with many subscriptions burned a whole CPU core.
5. **Actions** (`/br/climb`, `/br/navigate_to`) for long tasks with progress and cancel; **services** for one-shot requests
   (`/br/mission/run_ramp`, `/br/leg/clear_fault`).
6. **Fail loudly and stop the wheels.** `mission.py` raises a `RuntimeError` with a readable reason ("lidar cannot see the ramp:
   not climbing blind") and its `finally:` block always publishes a zero velocity. A robot that stops with a clear message is far
   easier to fix than one that tries anyway.

Useful inspection commands:
```bash
source /opt/ros/jazzy/setup.bash; source ~/br_ws/install/setup.bash
ros2 node list;  ros2 topic list;  ros2 topic hz /scan       # hz = how many messages per second
ros2 topic echo /br/body_state --once
ros2 interface show br_interfaces/msg/LegHw
ros2 param get /body_estimator spawn
```

---

## 4. Config first: `src/br_common/config/robot.yaml`

Top-level sections: `robot` (mass, centre of mass, wheels, legs, casters), `gz` (Gazebo model, field spawns), `terrain`, `drive`, `nav`.
The keys you will tune most:

| Key | Effect |
|---|---|
| `gz.visual` | `cad` or `simple` robot visuals |
| `gz.wheel_model` | `plain` (forward/back only) or `mecanum` (rollers, strafing) |
| `gz.field_spawns.*` | where the robot is placed per scenario (x, y, yaw_deg, terrain, plan) |
| `terrain.scenarios.field_ramp.profile` | `[[x, height], ...]` ramp surface in the **robot** frame (x = distance from spawn) |
| `drive.max_linear`, `raised_limits` | speed limits (lower while the body is raised) |
| `nav.start_pose`, `nav.staging.ramp` | field-frame poses; staging = where the robot stands before the ramp climb |
| `nav.staging.approach` | how far behind the staging pose the navigator stops first (0.6 m), so the lidar can see the whole ramp |
| `nav.chain.*` | the L1 crossing: `transfer_y`, `l1_x`, `step_pose` (where to stand before the L2 step), `speed` |
| `nav.planner.inflate` | obstacle inflation (about the robot circumscribed radius 0.41 m + margin) |
| `nav.lidar.*`, `nav.imu.*` | synthetic sensor parameters (`ASSUMED`; `lidar.z` = 0.18 m, to be measured on the real robot) |

Workflow for any change: edit the yaml -> `.\br.ps1 test` -> run the sim. Tests check facts like "mass adds up to 30.9 kg" and
"the ramp profile equals the SDF ramp", so a bad number usually fails a test before you ever open Gazebo.

---

## 5. How a climb plan works (read this to change robot behaviour)

**Plain version:** a climb is a script of steps: "set the legs to this height", "drive forward to this distance", "set the legs
again". `climb_manager` reads the script and executes one step at a time.

A plan is a YAML list of operations (`src/br_climb/plans/ramp_L1.yaml`):

```yaml
ops:
- op: legs          # move legs
  D: 0.0            # chassis position along the terrain at this point (m)
  H: 0.025          # body height
  legs: {front: 0.025, rear: 0.025}
- op: drive         # drive the chassis to absolute position D
  D: 4.55
- op: legs
  D: 4.55
  H: 0.6
  legs: {front: 0.0, rear: 0.0}
```
- `climb_manager.py` walks the ops. `legs` ops publish setpoints to `leg_manager`; `drive` ops call `_drive_to(D_target)`.
- Generated plans (step climbs) come from `br_climb/planner.py` (Dijkstra over which supports carry the weight);
  `ramp_L1.yaml` is hand-written.

> **In depth: how far have we driven? (`D()`)** `_drive_to` computes `err = D_target - D()` with
> `D() = start_D + (travelled - x0)`. What `travelled` means depends on the parameter `use_body_pose` (default `True`):
> - **`True` (simulation):** the distance from `/br/body_state`, projected onto the heading the robot had when the plan started
>   (`body_x = (x - x_ref)cos(yaw_ref) + (y - y_ref)sin(yaw_ref)`). That is the real chassis position.
> - **`False` or body pose older than 0.5 s:** wheel odometry, projected the same way.
>
> Why: on the ramp the mecanum rollers slip, so odometry *over*-reads. The robot believed it had arrived while it was really
> 0.37 m short, stopped on the slope and slid back down. Using the body pose fixed it (4/4 runs). On the real robot there is no
> ground truth, so this needs a real measurement (ToF to the transfer area face, lidar, or a line sensor). See section 12.
>
> **Speed command:** `v = min(vmax, sqrt(2*a*|e|), Kp*|e|)`, with a lead term `e = err - T*v_measured`. `sqrt(2*a*|e|)` is the
> fastest speed from which you can still brake to zero within the remaining distance at deceleration `a`. The lead term predicts
> where the robot will be after the wheel speed loop's ~0.1 s lag, so it does not overshoot.

**Exercise 1 (safe, 10 minutes): change where the ramp drive stops**
1. Open `plans/ramp_L1.yaml` and change the drive `D: 4.55` and the following legs `D: 4.55` to `4.45`.
2. `.\br.ps1 gz field:=ramp autostart:=true gui:=false`
3. Watch the log for `DONE`. Then make it `4.8` and see what happens at the 5.0 m edge of the transfer area. (This is how you learn the margin.)

---

## 6. The mission, end to end (`br_nav/mission.py`)

**Plain version:** `mission` is the "boss" node. It does not move anything itself; it asks other nodes to do things in order and
checks each result before going on. You can follow it in the log through its states.

With `chain: true, ramp_align: true` (set in `gz.launch.py`) the states are:

| State in the log | What happens | Who does the work |
|---|---|---|
| `NAVIGATING` | drive from the start zone to the **ramp approach pose**: 0.6 m behind the staging pose, facing the ramp | `navigator` (A* path + follower) |
| `ARRIVED` | prints how far from the target it stopped (typically 8-11 cm off: normal for navigation) | |
| `ALIGNING` | measure the ramp with the lidar, correct, measure again, until within 25 mm and 0.02 rad of the staging pose | `mission._align` + `step_align.ramp_face_pose` |
| `CLIMBING` | run plan `ramp_L1` | `climb_manager` |
| `RAMP_DONE` | the robot is on L1, on the transfer area | |
| `CROSSING_L1` | 4 waypoints: centre on the transfer area, strafe east, turn to face L2, go to `step_pose`; then lidar-align on the L2 face | `mission._goto`, `_align` + `l2_face_pose` |
| `CLIMBING_L2` | tell `body_estimator` the new terrain (`/br/gz/terrain`), then run plan `step_300` | `climb_manager` |
| `DONE` | "on Level 2; ramp N s, step N s" | |
| `FAILED` | any step raised an error; the reason is the text after it | |

### Why the approach pose is 0.6 m back
The ramp is 1 m wide (x = -4.0 to -3.0). The robot's wheels reach 0.27 m either side of its centre, so standing exactly in the
middle leaves **23 cm** per side. The L1 west wall sits right at the ramp's east edge (x = -3.0). Two failures were seen before the change:
1. the robot stopped too close, then strafed sideways into the ramp's corner;
2. it stopped 8-11 cm off-centre and climbed with one side of the wheels hanging over the edge.

Stopping 0.6 m back gives room to strafe without touching anything, and the lidar can see **both** side edges of the ramp from
there. The alignment then moves the robot forward and sideways onto the exact staging pose, measured against the ramp itself.

> **In depth: `_goto` and `_align`.**
> `_goto(wp, vmax, tol, yaw_tol)` is a simple proportional controller. Every 50 ms it reads the pose, computes the error, and
> commands `v = min(vmax, max(0.05, 1.2*dist))` toward the target (0 inside `tol`), plus a turn rate for yaw. It **stops and raises**
> if the pose is older than 0.5 s: driving on a stale pose is driving blind.
>
> `_align(goal, speed, measure, what, max_corr, rounds=3)`:
> 1. wait for 8 fresh lidar scans and turn each into a pose estimate with `measure` (fewer than 3 good ones -> error "cannot see");
> 2. take the **median** of x, y and yaw (a median ignores one bad scan, an average does not);
> 3. if within 25 mm and 0.02 rad -> done;
> 4. if the error is larger than `max_corr` -> refuse ("refusing to correct that much"): a huge error means a wrong measurement, not a wrong robot;
> 5. otherwise `_goto` by the measured error, with a **tighter** tolerance (15 mm), and repeat. After 3 corrections -> "did not converge".
>
> **The rule in step 5 matters.** The first version accepted 15 mm but let `_goto` stop anywhere within 20 mm. If it stopped at
> 18 mm, the check failed, it moved again, stopped at 18 mm again... and gave up after 3 rounds. It failed only in the runs where it
> happened to stop between 15 and 20 mm. **A step that checks a result must accept everything the step before it can produce.**

---

## 7. Lidar face alignment in depth (`br_nav/step_align.py`)

**Plain version:** when the robot faces a flat wall, the lidar returns form a straight line. From that line you can read three things:
- **how far** the wall is -> the robot's position along its heading;
- **how tilted** the line is -> the robot's yaw;
- **where the line ends** -> the robot's sideways position (the ends are the corners of the wall, whose field positions we know).

This measures the robot against the field itself, independent of wheel slip and of the particle filter. It is the most precise
pose we have, and precision is what keeps the wheels on a 1 m ramp.

Two faces are used:
| Face | Where the robot is | Why the lidar sees a line |
|---|---|---|
| **L2 west face** (x = -1.5, y -1.5..1.5, top 0.9 m) | on L1, facing east | the scan plane is 0.6 + 0.18 = 0.78 m high, below the L2 top, so the 300 mm face crosses it |
| **Ramp** (x -4..-3) | on the ground, facing up the ramp (south) | the 0.18 m plane cuts the ramp where it is higher than 0.18 m; the near edge of that cut is a 1 m line whose ends are the ramp's side edges |

> **In depth: the fit (`fit_face`).**
> 1. Convert each beam (range r, angle a) to a point in the robot frame: `X = r cos a + mount_x`, `Y = r sin a + mount_y`.
> 2. **Seed** the line distance `d` with the median X of the beams within +-12 deg straight ahead. (Earlier it used the nearest
>    points, but next to the ramp the L1 west wall is *nearer* than the ramp face, so the fit locked onto the wrong wall.)
> 3. Fit the line `X = d + k*Y` to the points within 5 cm of it (the "inliers"), refit 4 times. Points on other walls fall
>    outside the 5 cm band and are ignored: a simple form of RANSAC (fitting only to the points that agree).
> 4. Reject the fit if fewer than `min_points` inliers or the RMS residual is over 3 cm (it was not a flat face).
> 5. `psi = atan(k)` is the yaw relative to square-on; the perpendicular distance is `d*cos(psi)`.
> 6. The ends: the outermost inliers, pushed out by half a beam spacing (`0.5 * r * angle_inc`), because the true corner lies
>    between the last beam that hit and the first that missed. An end at the edge of the usable field of view is not trusted (`None`).
>
> `l2_face_pose` and `ramp_face_pose` then convert distance, yaw and end positions into a field-frame pose using the known face
> geometry (`FieldModel`). For the ramp, x is the **average of both ends**, because the ramp's centre line is what matters.
>
> **Accuracy (from `test_step_align.py`):** at the staging pose, x +-3 cm, y +-2 cm, yaw +-0.015 rad from a single scan. From
> 0.6 m further back, x is only +-5 cm: one beam step is 4 cm wide at 2.2 m. That is acceptable because the final measurement is
> taken close up, after the first correction.
>
> **The scan plane height is a design parameter.** With `lidar.z = 0.30` the plane on L1 sat at 0.6 + 0.3 = 0.9 m, *exactly* the
> L2 top. Floating-point rounding decided whether the face was visible, so some runs saw it and some did not. The test
> `test_the_scan_plane_must_be_below_the_l2_top` now guards this. On the real robot the lidar height must leave a clear margin
> under every face you want to see.

---

## 8. Writing your own node: an odometry-vs-truth monitor

This is a useful first node: it **measures** the wheel slip instead of guessing it. Gazebo's odometry (`/br/gz/odometry`,
published by `gz_hw_bridge`) is ground truth; the drive node's wheel odometry is what the robot believes.

**Check the topic names first (unverified: confirm in your running system):**
```bash
ros2 topic list | grep -i odom
```
The climb manager subscribes to a `nav_msgs/Odometry` in `_on_odom`; find the exact name with
`grep -n "Odometry" src/br_climb/br_climb/climb_manager.py`.

`src/br_drive/br_drive/odom_check.py`:
```python
"""Log wheel odometry against Gazebo's true odometry (distance travelled along x)."""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class OdomCheck(Node):
    def __init__(self):
        super().__init__("odom_check")
        self.declare_parameter("wheel_topic", "/odom")          # CHANGE to the real name you found
        self.declare_parameter("truth_topic", "/br/gz/odometry")
        self.w0 = self.t0 = None
        self.w = self.t = 0.0
        self.create_subscription(Odometry, self.get_parameter("wheel_topic").value, self._on_wheel, 20)
        self.create_subscription(Odometry, self.get_parameter("truth_topic").value, self._on_truth, 20)
        self.create_timer(1.0, self._report)

    def _on_wheel(self, m):
        x = m.pose.pose.position.x
        self.w0 = x if self.w0 is None else self.w0
        self.w = x - self.w0

    def _on_truth(self, m):
        x = m.pose.pose.position.x
        self.t0 = x if self.t0 is None else self.t0
        self.t = x - self.t0                                      # NOTE: world x, not the robot's forward axis (see below)

    def _report(self):
        if self.w0 is None or self.t0 is None:
            return
        self.get_logger().info("wheel %.3f m   truth %.3f m   error %.1f mm" % (self.w, self.t, (self.w - self.t) * 1000))


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(OdomCheck())
```
Caveats you must handle (good engineering exercise):
- Gazebo odometry is in the **world** frame. In the arena the robot faces -y on the ramp, so use the distance travelled
  `hypot(dx, dy)` from the start, not `x`. Fix `_on_truth` accordingly.
- Wheel odometry is in the robot's odom frame (forward = +x).
- Add it to `scaffold.py` (section 2), build, and run `ros2 run br_drive odom_check` during a ramp climb.

What to look for: the error growing steadily while going **up** the ramp = the rollers are slipping. Expect odometry to read
**more** than the truth (section 12, lesson 2).

---

## 9. Testing, debugging, and why runs differ

### Unit tests (fast, no ROS needed)
- They live in `src/<pkg>/test/`. Run all with `.\br.ps1 test` (about 100 tests, under a minute).
- Pattern: build the pure-Python class with `load_robot()` and assert a physical fact. Examples: "the lidar range to the transfer
  area face equals `-4.0 - (pose_x + mount_x)`" (`test_nav_core.py`); "a synthetic scan taken at a known pose gives that pose
  back to 2 cm" (`test_step_align.py`).
- **A passing unit test does not prove the simulation works.** Tests check the maths; only a run checks the physics and the timing.

### Simulation runs
- Headless, one at a time: `.\br.ps1 gz field:=ramp autostart:=true gui:=false`.
- **Never run two simulations at once.** Gazebo topics are shared by every sim on the machine (`ROS_DOMAIN_ID` does not separate
  them). A leftover server sends old data into the new run and causes random faults, and probably the GUI crash
  `br::wheel_fr already exists`. Check first:
  ```bash
  pgrep -fa "gz sim|gz_hw_bridge|climb_manager"
  ```
  To stop everything, run `wsl --terminate Ubuntu-24.04` in PowerShell.
- Log lines to know: `leg FAULT: ...` (leg manager), `climb 'x' DONE in ... s`, `climb FAILED: ...`,
  `Gazebo unpaused (joint states received)` (start-up), and the mission states from section 6.

### Why the same code sometimes works and sometimes doesn't
A Gazebo + ROS simulation is **not** repeatable run to run, even with identical code and start pose:
1. **Timing:** Gazebo and each node are separate programs talking over messages on the computer's clock. When a message arrives
   depends on what else Windows and WSL are doing, so commands land a few milliseconds earlier or later each run.
2. **Contacts amplify small differences:** wheel slip on the ramp and the leg pressing on a step are contact calculations. 1 ms or
   1 mm early on can become several centimetres later.
3. **Sensor noise is added on purpose:** the synthetic lidar adds random error to every beam, like a real one.

These small differences only change the *outcome* when a limit in the code sits right where the robot normally ends up. Every
intermittent failure found so far was such a limit: the 15 vs 20 mm tolerance (section 6), the scan plane exactly at the L2 top
(section 7), the climb stopping short by a slip-dependent amount (section 5).

**So:** do not make the simulation artificially repeatable to hide this. The real robot will vary even more (floor grip,
battery voltage, sensor noise). Instead:
- **run every change 5 times**, not once. One success proves little; 5/5 shows the margin is real;
- when a run fails, find **which limit** it crossed, and how far the normal result is from that limit;
- give every check a margin larger than the spread you measured.

### Recording data instead of guessing
The most valuable debugging technique on this project: **record a topic and read the numbers.** Template (`rec.py`, run in WSL after sourcing):
```python
import rclpy, time
from rclpy.node import Node
from br_interfaces.msg import LegHw
rclpy.init(); n = Node("rec")
def cb(m): print("pos=%.2f mm  torque=%.2f  latch=%d jam=%d" % (m.position*1000, m.torque, m.latch_engaged, m.latch_jammed))
n.create_subscription(LegHw, "/br/hw/leg/front/feedback", cb, 50)
end = time.time() + 20
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
```
Method: (1) state the hypothesis, (2) pick the signal that would prove or disprove it, (3) record it, (4) only then change code.
That is how the start-up leg sag was found (position -5 mm, torque saturated at 5.0 N.m), and how the "slip" hypothesis was
proven wrong (section 12, lesson 1).

---

## 10. The control and estimation ideas, mapped to files

| Idea | Where | What to understand |
|---|---|---|
| Wheel-odometry dead reckoning | `mecanum_drive.py` | mecanum kinematics `v = r*(...)`; the error from slip grows without limit (drift) |
| Position loop with lead term | `climb_manager._drive_to` | the lead term compensates the ~0.1 s speed-loop lag |
| PI + damping motor model | `hw_model.py` `step()` | `f = kp*err + integ - kd*v`, integrator anti-windup at the stops, saturation at `f_max` |
| Latch pin as spring-damper + integrator | `hw_model.py` | the pin carries the load; the integrator removes sag; "jam" if released while loaded (section 11) |
| Static support model | `physics.py` `BodyModel.settle` | which wheels/casters carry the weight at a given position/height |
| Dijkstra over support states | `br_climb/planner.py` | plan = sequence of (position, height, loaded supports) with switch costs |
| Likelihood-field particle filter | `br_nav/particle_filter.py` | predict with odometry, weight particles by how well scan endpoints lie on obstacle surfaces |
| A* + inflation | `br_nav/planner.py`, `field_model.planning_grid` | obstacles grown by the robot radius so a point-robot planner is safe |
| Holonomic pure pursuit | `br_nav/planner.py` `Follower` | lookahead point on the path, separate yaw control (mecanum can strafe) |
| Robust line fit (RANSAC-like) | `br_nav/step_align.py` | fit only the points that agree; reject by residual; ends give the sideways position |
| Measure-correct loop | `mission._align` | median of several measurements, bounded correction, acceptance wider than the move tolerance |

Reading order that works: `robot.yaml` -> `physics.py` (the contract of "what carries the weight") -> `hw_model.py` -> `leg_manager.py`
-> `climb_manager.py` -> a plan YAML -> `gz_hw_bridge.py`. Then the nav stack: `field_model.py` -> `lidar_model.py` ->
`particle_filter.py` -> `planner.py` -> `step_align.py` -> `mission.py`.

---

## 11. The leg latch pin (read before touching `leg_manager.py` or `hw_model.py`)

**Plain version:** each leg is held by a spring-loaded pin in a hole. A solenoid pulls the pin out. A solenoid is weak: it cannot
pull a pin that is carrying the robot's weight. So, to move a leg, the motor must first take the load, *then* the pin is pulled.

`leg_manager` runs each leg through phases: hold -> `UNLATCHING` -> `MOVING` -> latch. In `UNLATCHING` the motor is on and the pin
is told to release. If the pin is still in after 1.0 s, the leg goes to `FAULT` with
`latch pin did not release` (plus `(jammed: pin is loaded)` if the model says the pin was loaded).

> **In depth: when does the model jam?** In `hw_model.py`, a release attempt jams when the pin is engaged, carries more than
> **15 N**, and the motor is *not* already holding the leg at the hole (motor enabled and setpoint within 1.5 mm of the
> position). While jammed the solenoid keeps retrying every 50 ms. The unit tests `test_motor_takes_the_load_then_pin_releases_without_jamming`
> and `test_releasing_a_loaded_pin_without_the_motor_jams` pin both behaviours down.
>
> **Open problem:** this fault shows up in some Gazebo runs and not others (once at the start of `step_300`, once during
> navigation). By the reasoning in section 9 this points to a value sitting near a limit: likely the pin load near 15 N, or the
> 1.5 mm "holding" window, during the hand-over from pin to motor. **(unverified: being investigated.)** Record `latch_jammed`,
> `position` and `torque` with the `rec.py` template around the fault before changing anything.

---

## 12. Lessons learnt (each one cost hours; read them so you don't repeat them)

1. **Measure before you fix.** The mecanum ramp "overshoot" was assumed to be roller slip. Measuring showed odometry *over*-read
   and the real cause was elsewhere: `climb_manager` measured distance as the change in odom **x**, but in the arena the robot
   starts facing north and reaches the ramp facing south, so driving forward made x *decrease* and the target was never reached.
   Fix: distance along the heading the robot had when the plan started.
2. **Odometry lies under slip, and it lies in the dangerous direction.** On the ramp the wheels turned more than the robot moved.
   The robot thought it had arrived, stopped 0.37 m short on the slope and slid back. Fix: use the body pose (section 5). The real
   robot needs an independent distance measurement here.
3. **A check must accept what the step before it can produce** (alignment 15 mm vs move 20 mm, section 6).
4. **Never put a limit exactly at a geometric boundary** (scan plane at the L2 top, section 7).
5. **The nearest thing is not always the thing you want** (the ramp fit locking onto the L1 wall, section 7).
6. **One simulator at a time** (section 9).
7. **Intermittent = near a limit.** Ask "which limit, and how close are we normally?" instead of "what random thing happened?" (section 9).

---

## 13. Exercises (do them in this order)

1. **Read-only:** run a headless ramp climb. In a second WSL shell run `ros2 topic echo /br/body_state` and watch `height` and
   `pitch` change. Explain why the pitch reaches about 0.17 rad (hint: ramp rise / run).
2. **Change a number:** lower `drive.plan_speed`, run `.\br.ps1 test`, then the sim. Does the climb time change by the amount you expect?
3. **Plan edit:** Exercise 1 in section 5.
4. **Follow the mission:** run `.\br.ps1 gz nav:=true autostart:=true gui:=false` and write down every mission state with its
   time. How many correction rounds did each `ALIGNING` need, and how big was each correction?
5. **Write a node:** the odometry monitor in section 8; run it during a mecanum ramp climb and record how much odometry over-reads.
6. **Test first:** in `src/br_nav/test/test_step_align.py`, add a ramp pose 10 cm east of the staging pose and check the estimate
   is within 3 cm. Then try 25 cm east: why does it fail? (Hint: which end of the ramp is still in view?)
7. **Find a margin:** in `mission._align`, temporarily set the acceptance back to 15 mm and run the mission 5 times. Count the
   "did not converge" failures, then restore it. You have now seen section 9 for yourself.
8. **Real-robot thinking:** `mission._goto` drives on `/br/nav/truth`, which only exists in simulation. Write down which real
   sensors (odometry, IMU, lidar face fits, particle filter) you would combine to replace it, and how you would test that in the sim.

---

## 14. Honest status of what you are working with

**Works (verified in Gazebo):** CAD visuals; the team's arena; paused start (no leg sag); plain-wheel and mecanum ramp climbs;
step climb; ramp climb measured on the body pose (4/4); lidar alignment on the L2 face; ramp approach + lidar alignment
(corrects 8-11 cm of navigation error to about 1 cm; the wheels stayed on the ramp in every climbing run).

**The full chain ground -> ramp -> L1 -> L2: 5/5 headless runs reached Level 2** after the alignment tolerance fix (before it: 2/5).
Ramp alignment ended within 7 mm in every run; the wheels kept at least 0.20 m from the ramp sides; no leg faults. The L2
alignment passes with less margin (final y error up to 21 mm against the 25 mm acceptance): the next thing to tighten.

**Open:**
- the intermittent latch-pin fault (section 11);
- the Gazebo GUI crash `br::wheel_fr already exists` (likely a leftover second server; a per-launch `GZ_PARTITION` would isolate runs);
- the mission drives on simulator truth; the real robot needs odometry + IMU + lidar instead (exercise 8);
- the lidar height (0.18 m) is assumed: measure it on the robot;
- gripper open questions (see `GRIPPER_DESIGN.md` section 8).

**Simulated sensors:** lidar / IMU / ToF are Python nodes (not Gazebo sensors). The wheel and leg motion is real Gazebo physics.
