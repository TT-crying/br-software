# ABU Robocon 2027 — Builder Robot (BR) Autonomous Navigation & Simulation Workspace

ROS 2 **Jazzy** + Gazebo **Harmonic** (`gz sim 8.x`) simulation, LiDAR mapping, traversability costmap, A\* pathfinding, and full **ABU Robocon 2027 Rulebook V1.1-1 & Appendix V1.1-1** match gameplay workspace for **"The Pursuit of Mustika Nusantara"**.

> **Branches:**  
> - `main` and `feature/br-nav-sandbox` are synced as the clean competition arena & navigation baseline (`br_nav_sandbox`).  
> - `br-ros2-drive-stairs` is the active drive & climbing integration branch.

---

## 1. Key Features

- **Exact Rulebook V1.1-1 & Appendix V1.1-1 Arena (146 3D Primitives):** Full `11 m × 11 m` Ground Area, `6 m × 6 m` Level 1 Area (`+0.60 m`, `5940 × 5940 mm` inner floor inside `30 mm` `L1 Perimeter Barrier`), `3 m × 3 m` Level 2 Area (`+0.90 m`, no L2 stairs), `3.5 m` Ramps, L1 Stairs, Transfer Areas, Building Spots, 40 Earth Blocks, Mustika Pillar + Mustika Sphere, Central Pillar, and 12 Figure 4 mirror-symmetric Sky Blocks—all using exact Section 14 RGB colors and official Rulebook names.
- **Standardized Semantic Label Catalog (`/br_arena_semantics` & `get_arena_semantic_catalog()`):** Exposes exact semantic class IDs (`traversable_floor`, `transfer_area`, `goal_target_structure`, `game_piece`, `static_barrier`, `teammate_robot`, `opponent_robot`) for camera/vision perception and traversability labeling.
- **Fusion 360 BR v7 CAD Mesh (`0.7025 × 0.6965 × 0.6960 m`):** Scaled STL mesh in `packages/br_nav_sandbox/meshes/br_robot_v7.stl` with portable relative Gazebo URIs (`../meshes/br_robot_v7.stl`).
- **3-Floor Isolated LiDAR Occupancy Mapping & Dynamic Diff:** Bayesian log-odds + Bresenham raycasting across independent `ground`, `level_1`, and `level_2` grids (`0.05 m/cell`, `228 × 228`), plus Static-vs-Dynamic obstacle isolation (`/br_dynamic_obstacles`).
- **Vectorized EDT Traversability Costmap (`~3–6 ms`):** Enforces Rulebook boundaries, cliffs, opponent Team Area restrictions, and `r_inscribed = 0.35 m` + exponential decay halo (`0.80 m`), rendered as a clean non-obscuring overlay in **both RViz2 (`/br_traversability_viz`) and Gazebo Sim (`/marker_array`)**.
- **Cost-Aware A\* + Line-of-Sight Smoothing + Standoff Projection:** Automatically projects Building Spot goals next to barriers to collision-free chassis poses, replans around moving robots (`OUR TR`, `ENEMY BR`, `ENEMY TR`), and pairs with a decoupled holonomic mecanum follower and directional forward-cone LiDAR safety shield.
- **3-Stage Wheel-Lift Step Climber:** Simulates climbing `Ground ↔ Level 1 (+0.60 m) ↔ Level 2 (+0.90 m)` with synchronized Gazebo pose updates.
- **Full End-to-End Match Gameplay Demo:** Simulates BR + TR logistics (TR restricted to Ground Area + Ramp + Transfer Area), Tower #1 (Red L1) + Tower #2 (L1 Shared) → Sanctuary Mandate → Direct Mustika Handover → Level 2 Climb → Central Pillar Enshrinement (`420 pts`).

---

## 2. Repository Map

```text
robocon2027-br-navigation/
├── README.md                                  # Project overview, setup, and usage guide
├── docs/
│   ├── architecture.md                        # High-level interfaces & ROS 2 pipeline
│   └── field_dimensions.md                    # Rulebook V1.1-1 dimensions, Section 14 RGB & semantics
└── packages/
    └── br_nav_sandbox/                        # Official V1.1-1 arena, simulation & navigation stack
        ├── SOFTWARE_TEAM_PLAYBOOK.md          # Rulebook constraints, architecture & deployment guide
        ├── LEARNING_NOTES.md                  # Mathematical derivations (kinematics, Bayes, EDT, A*)
        ├── package.xml & setup.py             # ROS 2 ament_python package manifest & entry points
        ├── config/
        │   ├── br_nav_sandbox_params.yaml     # Tunable LiDAR, costmap, A* & robot parameters
        │   └── ros_gz_bridge.yaml             # ROS 2 <-> Gazebo Harmonic topic bridge config
        ├── launch/
        │   └── br_nav_sandbox.launch.py       # Main unified launcher
        ├── br_nav_sandbox/
        │   ├── arena_geometry.py              # Single-source-of-truth 146 primitives, semantics & SDF builder
        │   ├── l1_sim_bridge.py               # Mecanum kinematics, wheel-lift climber, TF, 2D LiDAR & semantics
        │   ├── occupancy_mapper.py            # 3-floor Bayesian log-odds mapper + dynamic obstacle diff
        │   ├── traversability_costmap.py      # Vectorized SciPy EDT costmap + /br_traversability_viz
        │   ├── astar_pathfinder.py            # Cost-aware 8-connected A*, LOS smoothing & standoff projection
        │   ├── match_scenario_director.py     # Rulebook V1.1-1 full match gameplay state machine
        │   ├── gz_overlay_bridge.py           # Streams traversability, A*, dynamic obstacles & towers into Gazebo
        │   ├── teleop_gui.py                  # Compact Tkinter Joystick + WASD/Arrows + Match Demo GUI
        │   └── teleop_keyboard.py             # Terminal keyboard teleop alternative
        ├── meshes/br_robot_v7.stl             # Fusion 360 BR v7 CAD mesh (meters)
        ├── urdf/br_robot.urdf                 # Robot URDF (base_link -> lidar_link)
        ├── worlds/robocon_2027_l1_sandbox.sdf # Generated Rulebook V1.1-1 Gazebo Harmonic world
        ├── rviz/
        │   ├── br_unified_view.rviz           # Default single RViz window (2D Mapping + 3D Orbit presets)
        │   ├── br_simulation_view.rviz        # Optional separate 3D Simulation view (dual_views:=true)
        │   └── br_lidar_mapping_view.rviz     # Optional separate 2D Mapping view (dual_views:=true)
        └── test/                              # Automated pytest verification suite
```

---

## 3. Prerequisites & One-Command Install (Ubuntu 24.04 / WSL2)

Install **ROS 2 Jazzy**, **Gazebo Harmonic (`ros-jazzy-ros-gz`)**, build tools, and the required Python libraries (`numpy`, `scipy`, `tkinter`, `pytest`):

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  python3-colcon-common-extensions \
  python3-numpy \
  python3-scipy \
  python3-tk \
  python3-pytest
```

Verify Gazebo is installed:

```bash
source /opt/ros/jazzy/setup.bash
gz sim --version
```

---

## 4. Quick Start: Clone, Build & Run

### Step 1 — Clone & build

```bash
mkdir -p ~/robocon_ws/src && cd ~/robocon_ws/src
git clone https://github.com/jiean2306/br-software.git robocon2027-br-navigation
cd ~/robocon_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y || true
colcon build --symlink-install
source install/setup.bash
```

*(Repository moved on GitHub to `https://github.com/jiean2306/br-software.git`; cloning into `robocon2027-br-navigation` keeps the existing local folder name, or clone directly without the second argument.)*

*(If `colcon` is installed via `pip --user` instead of `apt`, run `export PATH="$HOME/.local/bin:$PATH"` before `colcon build`.)*

### Step 2 — Run the Automated Test Suite

```bash
cd ~/robocon_ws
export PATH="$HOME/.local/bin:$PATH"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
pytest -v src/robocon2027-br-navigation/packages/br_nav_sandbox/test
```

### Step 3 — Launch Modes (Clean Minimal Window Layouts)

> Press **`Ctrl + C`** in the launch terminal to stop a running session before launching another mode.

1. **2-Window Match Demo (Unified 2D+3D RViz + Controller, lightweight):**
   ```bash
   cd ~/robocon_ws
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch br_nav_sandbox br_nav_sandbox.launch.py use_gazebo:=false auto_start_mission:=true
   ```

2. **Full 3D Physics Simulation (Gazebo Sim + Unified RViz Mapping View + Controller):**
   ```bash
   cd ~/robocon_ws
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch br_nav_sandbox br_nav_sandbox.launch.py auto_start_mission:=true
   ```

3. **Gazebo-Only 2-Window Mode (Traversability, A\*, Towers & Mustika streamed directly into Gazebo Sim + Controller):**
   ```bash
   cd ~/robocon_ws
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch br_nav_sandbox br_nav_sandbox.launch.py use_rviz:=false auto_start_mission:=true
   ```

4. **Interactive Manual Exploration Mode (press `G` anytime to start the Match Demo):**
   ```bash
   cd ~/robocon_ws
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch br_nav_sandbox br_nav_sandbox.launch.py use_gazebo:=false
   ```

*(Useful launch arguments: `team_side:=red|blue`, `dual_views:=true|false`, `inflation_radius:=0.80`, `cost_scaling_factor:=5.0`, `use_teleop_gui:=false` with `ros2 run br_nav_sandbox teleop_keyboard`.)*

---

## 5. Controls, Camera Views & Map Color Legend

### Controller GUI & Keyboard Shortcuts (when Controller window is focused)

| Input | Action |
| :--- | :--- |
| **Virtual Joystick** / **`W A S D`** / **Arrow Keys** | Holonomic mecanum drive (`+vx`, `-vx`, `+vy`, `-vy`) |
| **`Q` / `E`** | Rotate Counter-Clockwise (`+wz`) / Clockwise (`-wz`) |
| **`Space`** | Immediate full wheel stop |
| **`L` / `K`** | Trigger 3-Stage Wheel-Lift Climb **UP** (`Ground -> L1 -> L2`) / **DOWN** |
| **`0` / `1` / `2` / `R`** | Transition to Start/Retry Zone (`0`), Level 1 (`1`), Level 2 (`2`), L1 Retry Zone (`R`) |
| **`M`** | Toggle Manual mode <-> Autonomous **2D Goal Pose** A\* follower |
| **`G`** | Start / Stop the **Full Match Gameplay Demo** |
| **`O` / `P`** | Toggle / Pause Match Robots (`OUR TR`, `ENEMY BR`, `ENEMY TR`) |

### RViz2 Saved Camera Views (Unified Window)

In the left **Views** panel of `br_unified_view.rviz`, double-click either preset:
- **`2D Top-Down Mapping (North-Up)`** — Crisp overhead view of `/br_occupancy_grid`, `/br_traversability_viz`, `/scan`, and A\* planning.
- **`3D Arena + Traversability Orbit`** — Perspective 3D view of the arena, BR v7 mesh, stacked towers, Mustika, and match robots.
- *(Tip: Use RViz's toolbar **`2D Goal Pose`** tool to click any destination for BR to plan & drive to autonomously.)*

### Occupancy & Traversability Color Legend

| Color | Layer & Meaning |
| :--- | :--- |
| **Black / White / Grey Grid** | Bayesian Occupancy Grid (`/br_occupancy_grid`: occupied / free / unknown) |
| **Crimson 1-Cell Rim** | Lethal obstacle border (`cost = 254`: walls, cliffs, opponent Team Area, built towers) |
| **Bright Cyan Halo** | Inscribed collision ring (`cost = 253`, `0 < d <= 0.35 m` — BR center must never enter) |
| **Red -> Orange -> Yellow** | Exponential cost decay buffer (`0.35 m < d <= 0.80 m` — A\* centers along low cost) |
| **Glowing Magenta** | Live LiDAR Dynamic Obstacles (`/br_dynamic_obstacles`: diff vs pre-made static map) |
| **Bright Green Path** | Cost-aware A\* + Line-of-Sight smoothed trajectory (`/br_planned_path`) |

---

## 6. ROS 2 Pipeline & Topic Architecture

```text
  [/scan + /odom]
        │
        ▼
  occupancy_mapper (/br_occupancy_grid, /br_dynamic_obstacles)
        │
        ▼
  traversability_costmap (/br_traversability_costmap, /br_traversability_viz, /br_footprint_polygon)
        │
        ▼
  astar_pathfinder <-- /goal_pose --> (/br_planned_path, /br_explored_nodes)
        │
        ▼
  l1_sim_bridge (/br_arena_markers, /br_arena_semantics, /br_enemy_markers) + match_scenario_director + gz_overlay_bridge
```

| Topic | Type | Publisher | Purpose |
| :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | `l1_sim_bridge` | Level-aware 360° 2D LiDAR scan including Earth/Sky blocks & match robots |
| `/odom` | `nav_msgs/Odometry` | `l1_sim_bridge` | Robot pose + floor elevation (`z`) used for automatic Ground/L1/L2 switching |
| `/br_arena_markers` | `visualization_msgs/MarkerArray` | `l1_sim_bridge` | Exact 146-primitive Rulebook V1.1-1 3D arena markers |
| `/br_arena_semantics` | `std_msgs/String` (JSON, latched) | `l1_sim_bridge` | Semantic class IDs & Rulebook catalog (`get_arena_semantic_catalog()`) for vision/traversability |
| `/br_occupancy_grid` | `nav_msgs/OccupancyGrid` | `occupancy_mapper` | Active-floor Bayesian log-odds occupancy map |
| `/br_dynamic_obstacles` | `visualization_msgs/MarkerArray` | `occupancy_mapper` | Moving obstacles isolated from static arena walls |
| `/br_traversability_viz` | `visualization_msgs/MarkerArray` | `traversability_costmap` | Clean non-pink cyan + red-to-yellow safety halo overlay |
| `/br_traversability_costmap` | `nav_msgs/OccupancyGrid` | `traversability_costmap` | Canonical inflated costmap (`0..254` mapped to `-1..100`) |
| `/br_planned_path` | `nav_msgs/Path` | `astar_pathfinder` | LOS-smoothed cost-aware A\* path (`[]` triggers safety stop) |
| `/br_mission_objects` | `visualization_msgs/MarkerArray` | `match_scenario_director` | Live carried/stacked Earth Blocks, Sky Blocks, Mustika & scoreboard banner |

---

## 7. Color Accuracy & Verification (sRGB vs. Gazebo Linear RGB)

- **Exact Rulebook `0–255` Table:** `RULEBOOK_RGB` in `packages/br_nav_sandbox/br_nav_sandbox/arena_geometry.py` stores the exact `0–255` sRGB integers from **Rulebook V1.1-1 Section 14 (pages 30–31)** (used directly via `rgb_norm()` for RViz2 markers).
- **Gazebo Harmonic (`ogre2`) Linear Conversion:** Ogre2 PBR materials treat SDF `<ambient>` / `<diffuse>` values as **linear RGB** rather than sRGB. `write_exact_arena_sdf()` and `gz_overlay_bridge.py` convert every color using IEC 61966-2-1 sRGB → linear RGB (`rgb_linear()`) so `50-0-255` Blue (`Start/Retry Zone`, `L1 Retry Zone`), `40-100-50` Green (`Building Spot`), `100-62-0` Brown (`Pillars`, `Fences`), and `245-170-60` Orange (`Transfer Area`) render true to the Rulebook swatches without purple-shifting or wash-out in both the viewport and Gazebo cameras.
- **Regenerate the SDF after any color/geometry edit:**
  ```bash
  python3 -m br_nav_sandbox.arena_geometry packages/br_nav_sandbox/worlds/robocon_2027_l1_sandbox.sdf
  ```

---

## 8. Where to Continue Next

Read [`packages/br_nav_sandbox/SOFTWARE_TEAM_PLAYBOOK.md`](packages/br_nav_sandbox/SOFTWARE_TEAM_PLAYBOOK.md) for the complete Rulebook V1.1-1 breakdown and engineering roadmap. Priority next tasks for the team:

1. **Semantic & Camera Integration:** Subscribe to `/br_arena_semantics` (or import `get_arena_semantic_catalog` / `SEMANTIC_CLASS_IDS` from `br_nav_sandbox.arena_geometry`) for camera labeling and traversability classification of `opponent_robot`, `transfer_area`, `game_piece`, and `goal_target_structure`.
2. **Dynamic Contingency Spots:** If `ENEMY BR` blocks the North L1 Shared Spot, fall back to South L1 Shared or an L2 corner Building Spot, and stamp finished towers as permanent lethal obstacles (Rule 6.6).
3. **Rule 11.11 Transfer Area Sensor Trigger:** Detect *empty vs Earth Block vs Sky Block vs TR-holding-Mustika* via a LiDAR/ToF/camera ROI box inside the Red Transfer Area (zero TR↔BR radio communication).
4. **Real Hardware Integration:** Swap `l1_sim_bridge` for your STM32/Teensy mecanum + wheel-lift driver (`/cmd_vel` ↔ `/odom`), Class 1 2D LiDAR (`/scan`), and static-map scan-matching/AMCL localization.
