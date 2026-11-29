# Engineer's handbook: how to read, change and extend this stack yourself

Goal: you should be able to open any file here, know why it exists, change it, test it, and write a new node without asking
anyone. Companion to `GUIDE_CAD_AND_ARENA.md` (which explains *what was done today*). This one explains *how to work in the code*.

Everything below was checked against the actual files unless marked **(unverified)**.
Paths are relative to `br_ros2/`. All commands: PowerShell from `br_ros2/`.

---

## 1. The mental model (learn this first)

The software is built in **layers that only talk through ROS 2 topics**. Each layer can be replaced without touching the others.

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

**Why this matters to you:** on the real robot you replace `gz_hw_bridge.py` with a node that talks CAN/STM32 and publishes the
*same* topics. Nothing above it changes. That is the whole point of the "hardware contract" (`br_interfaces/msg/LegHw.msg` etc.).

Key frames: robot frame = x forward, y left, z up (z=0 floor). Arena ("field") frame = x east, y north (red side x<0).
`/br/body_state` is expressed relative to the spawn/staging pose, not the arena origin.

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
| `br_nav` | `field_model.py`, `lidar_model.py`, `field_sensors.py`, `particle_filter.py`, `localizer.py`, `planner.py`, `navigator.py`, `mission.py` |
| `br_sim` | the lightweight (non-Gazebo) simulator |
| `br_web` | dashboard |
| `br_bringup` | `launch/sim.launch.py`, `launch/nav.launch.py`, `autostart.py` |
| `tools/` | `scaffold.py`, `wsl_*.sh`, `bake_cad_meshes.py`, `check_cad_meshes.py`, `trace*.py` |

### Where the code actually runs
You edit on **Windows** (`C:\...\br_ros2`). ROS runs in **WSL Ubuntu-24.04** in `~/br_ws`.
`.\br.ps1 <cmd>` calls `tools/wsl_sync.sh` (copies Windows sources into `~/br_ws/src`), then `colcon build`, then runs.
So: **edit on Windows, never edit inside `~/br_ws`** (it is overwritten by the sync).

### br.ps1 commands
| Command | Does |
|---|---|
| `.\br.ps1 build` | sync + `colcon build` |
| `.\br.ps1 test` | sync + pytest for `br_common br_climb br_gz br_nav` |
| `.\br.ps1 plan <scenario>` | regenerate `plans/<scenario>.yaml` with `br_climb.planner` |
| `.\br.ps1 sim [args]` | lightweight simulator + dashboard |
| `.\br.ps1 gz [args]` | Gazebo version (`field:=ramp|step`, `nav:=true`, `wheels:=mecanum`, `autostart:=true`, `gui:=false`, `web:=false`) |
| `.\br.ps1 nav [args]` | navigation on the lightweight simulator |

### Adding a node or package: `tools/scaffold.py`
`setup.py` and `package.xml` files are **generated** from the `PKGS` dict in `tools/scaffold.py`
(entry points, data files, dependencies). To add a node:
1. write `src/<pkg>/<pkg>/my_node.py` with a `main()`;
2. add `"my_node = <pkg>.my_node:main"` to that package's entry-point list in `PKGS`;
3. `python tools/scaffold.py` then `.\br.ps1 build`.
Do **not** hand-edit `setup.py`; it will be regenerated. (Data files such as meshes and worlds are listed there too.)

---

## 3. The ROS 2 patterns used here (with a real example)

Everything is plain `rclpy`. The smallest real example in the repo is `br_nav/field_sensors.py`. Its skeleton:

```python
class FieldSensors(Node):
    def __init__(self):
        super().__init__("field_sensors")
        self.declare_parameter("origin_pose", [...])               # ROS parameter, set from the launch file
        cfg = load_robot()                                          # robot.yaml
        self.pub_scan = self.create_publisher(LaserScan, "/scan", 5)
        self.create_subscription(BodyState, "/br/body_state", self._on_body, 10)
        self.create_timer(1.0 / rate_hz, self._scan)                # periodic work
    def _on_body(self, b): self.body = b                            # callbacks only STORE data
    def _scan(self): ...                                            # timers do the work and publish
def main(args=None):
    rclpy.init(args=args); node = FieldSensors(); rclpy.spin(node)
```

Rules this codebase follows (copy them):
1. **Callbacks store, timers compute.** Keeps latency predictable.
2. **Numbers live in `robot.yaml`**, not in code. Tag guesses `ASSUMED` so they are findable.
3. **Pure maths goes in plain classes** (`LidarModel`, `FieldModel`, `ParticleFilter`, `BodyModel`) with no ROS imports,
   so pytest can test them without ROS. The Node is a thin wrapper.
4. **Heavy subscriber nodes use a separate executor thread** (see `climb_manager.py`: an io node + `SingleThreadedExecutor`),
   because a `MultiThreadedExecutor` with many subscriptions burned a whole core.
5. **Actions** (`/br/climb`, `/br/navigate_to`) for long tasks with progress and cancel; **services** for one-shot (`/br/mission/run_ramp`, `/br/leg/clear_fault`).

Useful inspection commands (run inside WSL, or via `wsl.exe -d Ubuntu-24.04 -- bash -lc "..."` ):
```bash
source /opt/ros/jazzy/setup.bash; source ~/br_ws/install/setup.bash
ros2 node list;  ros2 topic list;  ros2 topic hz /scan
ros2 topic echo /br/body_state --once
ros2 interface show br_interfaces/msg/LegHw
ros2 param get /body_estimator spawn
```

---

## 4. Config first: `src/br_common/config/robot.yaml`

Top-level sections: `robot` (mass, COM, wheels, legs, casters), `gz` (Gazebo model, field spawns), `terrain`, `drive`, `nav`.
Things you will tune most:

| Key | Effect |
|---|---|
| `gz.visual` | `cad` or `simple` robot visuals |
| `gz.wheel_model` | `plain` (forward/back only) or `mecanum` (rollers, strafing) |
| `gz.field_spawns.*` | where the robot is placed per scenario (x, y, yaw_deg, terrain, plan) |
| `terrain.scenarios.field_ramp.profile` | `[[x, height], ...]` ramp surface in the **robot** frame (x = distance from spawn) |
| `drive.max_linear`, `raised_limits` | speed limits (lower while the body is raised) |
| `nav.start_pose`, `nav.staging.ramp` | field-frame poses |
| `nav.planner.inflate` | obstacle inflation (about the robot circumscribed radius 0.41 + margin) |
| `nav.lidar.*`, `nav.imu.*` | synthetic sensor parameters (`ASSUMED`, measure on the real robot) |

Workflow for any change: edit yaml -> `.\br.ps1 test` -> run the sim. Tests check things like "mass adds to 30.9 kg" and
"ramp profile equals the SDF ramp", so a bad number usually fails a test before you ever open Gazebo.

---

## 5. How a climb plan works (read this to change robot behaviour)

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
- `_drive_to` computes `err = D_target - D()` where `D() = start_D + (odom_x - x0)`: **it uses wheel odometry**.
  Speed is `v = min(vmax, sqrt(2*a*|e|), Kp*|e|)` with a lead term `e = err - T*v_measured` to avoid overshoot from the wheel-speed lag.
- Generated plans (step climbs) come from `br_climb/planner.py` (Dijkstra over which supports carry the weight);
  `ramp_L1.yaml` is hand-written.

**Exercise 1 (safe, 10 minutes): change where the ramp drive stops**
1. Open `plans/ramp_L1.yaml`, change the drive `D: 4.55` and the following legs `D: 4.55` to `4.45`.
2. `.\br.ps1 gz field:=ramp autostart:=true gui:=false`
3. Watch the log for `DONE`. Then make it `4.8` and see what happens at the 5.0 m edge of the transfer area. (This is how you learn the margin.)

---

## 6. Writing your own node: an odometry-vs-truth monitor

This is directly useful: it measures the mecanum slip problem instead of guessing. Gazebo's own odometry (`/br/gz/odometry`,
published by `gz_hw_bridge`) is ground truth; the drive node's wheel odometry is what `_drive_to` believes.

**Check the topic names first (unverified: confirm in your running system):**
```bash
ros2 topic list | grep -i odom
```
The climb manager subscribes to an `nav_msgs/Odometry` called "odom" in `_on_odom`; find the exact name with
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
- Gazebo odometry is in the **world** frame. In the arena the robot faces -y, so use distance travelled
  `hypot(dx, dy)` from the start, not `x`. Fix `_on_truth` accordingly.
- Wheel odometry is in the robot's odom frame (forward = +x).
- Run it while the ramp climb is happening, after `ros2 run br_drive odom_check` (after adding it to `scaffold.py`, section 2).

What to look for: error growing steadily while going **up** the ramp = rollers slipping = the stopping point is wrong by that amount.
That would confirm the overshoot hypothesis, and tells you how much margin the stop needs.

---

## 7. Testing and debugging workflow

### Unit tests (fast, no ROS needed)
- Live in `src/<pkg>/test/`. Run all: `.\br.ps1 test`.
- Pattern: build the pure-Python class with `load_robot()`, assert a physical fact. Example from `test_nav_core.py`:
  the lidar range to the transfer area face equals `-4.0 - (pose_x + mount_x)`.
- **A passing unit test does not prove the simulation works.** Always re-run the sim (headless is fine).

### Simulation runs
- Headless, one at a time: `.\br.ps1 gz field:=ramp autostart:=true gui:=false`.
- **Never run two simulations at once:** Gazebo topics are shared between sims on the same machine, `ROS_DOMAIN_ID` does not separate them.
  Leftovers cause random faults. Check in WSL: `pgrep -fa "gz sim|gz_hw_bridge|climb_manager"` and `kill` them.
- Log lines to know: `leg FAULT: motor torque ...` (leg manager), `climb 'x' DONE in ... s` (success),
  `climb FAILED: ...` (reason in text), `Gazebo unpaused (joint states received)` (startup).

### Recording data instead of guessing
The most valuable debugging technique today was **recording a topic and reading numbers**. Template (`rec.py`, run in WSL after sourcing):
```python
import rclpy, time
from rclpy.node import Node
from br_interfaces.msg import LegHw
rclpy.init(); n = Node("rec")
def cb(m): print("pos=%.2f mm  torque=%.2f  latch=%d" % (m.position*1000, m.torque, m.latch_engaged))
n.create_subscription(LegHw, "/br/hw/leg/front/feedback", cb, 50)
end = time.time() + 20
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
```
Method: (1) state the hypothesis, (2) pick the signal that would prove it, (3) record it, (4) only then change code.
That is how the startup leg sag was found (position -5 mm, torque saturated at 5.0 N.m).

---

## 8. The control and estimation ideas, mapped to files

| Idea | Where | What to understand |
|---|---|---|
| Wheel-odometry dead reckoning | `mecanum_drive.py` | `v = r*(...)` mecanum kinematics; error from slip is unbounded, it drifts |
| Position loop with lead term | `climb_manager._drive_to` | the lead term compensates the ~0.1 s speed-loop lag |
| PI + damping motor model | `hw_model.py` `step()` | `f = kp*err + integ - kd*v`, integrator anti-windup at the stops, saturation at `f_max` |
| Latch pin as spring-damper + integrator | `hw_model.py` | pin carries load; integrator removes sag; "jam" if motor fights its own pin |
| Static support model | `physics.py` `BodyModel.settle` | which wheels/casters carry weight at a given position/height |
| Dijkstra over support states | `br_climb/planner.py` | plan = sequence of (position, height, loaded supports) with switch costs |
| Likelihood-field particle filter | `br_nav/particle_filter.py` | predict with odometry, weight particles by how well scan endpoints lie on obstacle surfaces |
| A* + inflation | `br_nav/planner.py`, `field_model.planning_grid` | obstacles grown by robot radius so the point-robot planner is safe |
| Holonomic pure pursuit | `br_nav/planner.py` `Follower` | lookahead point on the path, separate yaw control (mecanum can strafe) |

Reading order that works: `robot.yaml` -> `physics.py` (the contract of "what carries the weight") -> `hw_model.py` -> `leg_manager.py`
-> `climb_manager.py` -> a plan YAML -> `gz_hw_bridge.py`. Then the nav stack: `field_model.py` -> `lidar_model.py` -> `particle_filter.py` -> `planner.py` -> `mission.py`.

---

## 9. Exercises (do them in this order)

1. **Read-only:** run a headless ramp climb, in a second WSL shell run `ros2 topic echo /br/body_state` and watch `height` and `pitch` change as the robot climbs. Explain why pitch goes to about 0.17 rad.
2. **Change a number:** set `drive.plan_speed` lower, re-run `.\br.ps1 test`, then the sim. Does the climb time change?
3. **Plan edit:** Exercise 1 in section 5.
4. **Write a node:** the odometry monitor in section 6; add it to `scaffold.py`, build, run it during a mecanum ramp climb.
5. **Test first:** write a pytest in `src/br_nav/test/` that asserts the staging pose is 0.5 m from the ramp foot using `FieldModel`.
6. **Fix a real problem:** use the numbers from exercise 4 to make the ramp stop on a measurement that does not slip (e.g. stop using `/br/body_state` position in simulation, then think about what the real robot would use: ToF, IMU integration, or a limit switch / line sensor).

---

## 10. Honest status of what you are working with

Works: CAD visuals; arena world and nav model; paused startup (no leg sag); plain-wheel and mecanum ramp climbs; step climb;
**the full mission (start zone -> ramp -> transfer area), verified once headless: stops at true (-3.53, -1.13)**.
Open: Gazebo GUI crash with mecanum (`br::wheel_fr`), ramp -> L1 -> L2 chaining, README.
Simulated sensors: lidar / IMU / ToF are Python nodes (not Gazebo sensors); wheel and leg motion is real Gazebo physics.

### The mecanum "overshoot" was NOT slip (a lesson in measuring first)
My hypothesis was roller slip making odometry read short. Measuring true position against `/odom` on the ramp showed the opposite
(odometry over-reads by ~85 mm, so the robot stops ~88 mm SHORT: safe). The real cause: `climb_manager` measured distance as the change
in odom **x**, but in the arena the robot starts facing north and reaches the ramp facing south (180 degrees), so driving forward made
odom x DECREASE and the target was never reached. Fix: `odom_x` is now the distance along the heading the robot had when the plan started.
