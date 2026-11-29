# BR Navigation Architecture (`br_nav_sandbox`)

```text
Match Scenario Director (/goal_pose, /br_climb_command)
          │
          ▼
  l1_sim_bridge (Ground / L1 / L2 kinematics, wheel-lift climber, /scan, /odom, TF, /br_arena_semantics)
          │
          ▼
  occupancy_mapper (3-floor Bayesian log-odds /br_occupancy_grid + /br_dynamic_obstacles)
          │
          ▼
  traversability_costmap (Vectorized EDT /br_traversability_costmap + /br_traversability_viz)
          │
          ▼
  astar_pathfinder (Cost-aware 8-connected A* + LOS smoothing + standoff projection -> /br_planned_path)
          │
          ▼
  Holonomic Mecanum Follower + Directional LiDAR Safety Brake (/cmd_vel)
```

## ROS 2 Interfaces

| Topic | Type | Purpose |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | Level-aware 360° 2D LiDAR scan (`lidar_link` at `z = +0.25 m` above `base_link`) |
| `/odom` | `nav_msgs/Odometry` | Robot pose + floor elevation `z` (`ground`: `0.00 m`, `level_1`: `0.60 m`, `level_2`: `0.90 m`) |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Requested navigation goal (`map` frame) |
| `/br_occupancy_grid` | `nav_msgs/OccupancyGrid` | Active-floor Bayesian log-odds occupancy grid (`228 × 228`, `0.05 m/cell`, origin `(-5.7, -5.7)`) |
| `/br_dynamic_obstacles` | `visualization_msgs/MarkerArray` | Live moving detections isolated from static arena walls |
| `/br_traversability_costmap` | `nav_msgs/OccupancyGrid` | Canonical `0..254` EDT costmap mapped to `-1..100` |
| `/br_traversability_viz` | `visualization_msgs/MarkerArray` | Semi-transparent RViz2/Gazebo costmap halo overlay |
| `/br_planned_path` | `nav_msgs/Path` | LOS-smoothed cost-aware A\* trajectory (`[]` triggers emergency stop) |
| `/br_arena_markers` | `visualization_msgs/MarkerArray` | Exact 146-primitive Rulebook V1.1-1 arena markers |
| `/br_arena_semantics` | `std_msgs/String` | Latched JSON semantic class catalog for vision/traversability labeling |
| `/cmd_vel` | `geometry_msgs/Twist` | Body-frame holonomic velocity command (`vx`, `vy`, `wz`) |

## Arena Coordinate Convention

- `map` origin `(0, 0, 0)` is at the geometric center of the `11,000 × 11,000 mm` Ground Area floor (`+X` East / Blue side, `-X` West / Red side, `+Y` North toward Storage Areas & Mustika Pillar, `-Y` South toward Start/Retry Zones & Sky Block Ground Shared Area, `+Z` Up).
- Separate `occupancy_mapper` and `traversability_costmap` grids are maintained for `ground` (`z = 0.00 m`), `level_1` (`z = 0.60 m`), and `level_2` (`z = 0.90 m`) so LiDAR beams on one elevation never overwrite walls or blocks on another elevation.
