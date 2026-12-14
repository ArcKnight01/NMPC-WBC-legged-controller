# Analysis: rosbags and plots

- `data/`: rosbags recorded by the traversability repository's launch files when bag recording is on. They are not
  committed; see `data/README.md`.
- `scripts/`: offline analysis, run with Python after sourcing the workspace.
- `figures/`: script output (created on demand).

## Recording

Every traversability launch file can record a bag (off by default):

| Launch | Switch |
| --- | --- |
| `go2_rough_square_test.launch.py` (square, terrain-course paths) | `record_bag: true` in its params file |
| `go2_sim.launch.py`, `go2_sensors.launch.py`, `go2_planner.launch.py`, `go2_elevation_mapping.launch.py` | `record_bag:=true` |

The bag is `data/<launch or params file>_<stack>_<YYYYmmdd_HHMMSS>/`, recorded as mcap on sim time. Its topics are listed
in the traversability repo's `config/bag_topics.yaml`.

With bag recording on, `trajectory_recorder` (package `trajectory_follower`) also runs. It publishes the trajectory the
robot followed, which is not the planner's `/path`, plus the commanded one, as `nav_msgs/Path`:

| Topic | What it is |
| --- | --- |
| `/trajectory/followed` | `/odom`, the controller's estimate, which the follower steers by |
| `/trajectory/followed_ground_truth` | simulator ground truth, shifted by the spawn into the odom frame (evaluation only) |
| `/trajectory/commanded` | `cmd_vel` integrated open loop from the start pose |

The waypoints themselves are `/path`.

To compare against the Legubiao baseline, record the same params file twice: once with `stack: hybrid` and once with
`stack: legubiao`. Then overlay the two bags.

## Ground truth in use (evaluation only)

These are simulator-only, so none of them exist on hardware. None feeds estimation or control: the follower and the
controller use `/odom`.

- **`/ground_truth/odom`:** published by the `ground_truth_node` of `state_estimation` (started by its launch,
  `publish_ground_truth`), from the Gazebo world pose of the base.
  - The test driver uses it for its fall check and for the "ground-truth distance" it logs at each waypoint.
  - `trajectory_recorder` uses it for `/trajectory/followed_ground_truth`.
  - These scripts use it for cross-track error, drift, velocity tracking and attitude.
- **`worlds/meshes/<world>_heights.npz`:** the exact terrain height grid saved by the world generator.
  - The test driver's fall check reads it as base height above the ground.
  - `path_markers` uses it to place the waypoint disks on the ground.

No elevation map runs in the rough-square / terrain-course launch, so `foothold_planner` gets no terrain input there.

## Scripts

`read_bags.py` reads bags. It follows eece5554 LAB4's reader (`rosbag2_py` + `deserialize_message`) but is generic:
each topic's type comes from the bag, and known types are flattened into DataFrame columns:
- Odometry: x y z roll pitch yaw vx vy vz wx wy wz
- Twist: vx vy wz
- JointState: `<joint>_position/_velocity/_effort`
- Imu
- `control_input_msgs/Inputs`

Each `nav_msgs/Path` topic keeps its last message, in `.paths`. Times are in `bag_time_ns` and `header_time_ns`, plus
`t` in seconds from the first message. Custom types need the workspace sourced; otherwise the reader skips them with a
note.

```bash
python3 scripts/read_bags.py go2_terrain_course_loop_hybrid_<time>     # topics, counts, durations
```

`trajectory_analysis.py` overlays one or more runs and writes `figures/<first bag>/`:
- `trajectory_xy.png`: waypoints (the commanded path), estimate, ground truth; `--show-commanded` adds the cmd_vel integral, which diverges open loop
- `tracking_error.png`: cross-track error to the waypoint path; odometry drift
- `velocity_tracking.png`: cmd_vel vs ground-truth body velocity
- `attitude_height.png`: roll, pitch, base z
- `summary.csv`: duration, path length, cross-track RMS/max, drift final/max, velocity RMS errors

```bash
python3 scripts/trajectory_analysis.py <hybrid bag> <legubiao bag> --labels hybrid legubiao
```

`goal_trajectory_analysis.py` puts goal-pose runs side by side (one panel per bag, shared axes) and writes `figures/goals_<first bag>/`:
- `goal_trajectories.png`: the exact ground truth height of the world as contours, the goal poses (`/goal_pose`, numbered arrows), the last planned path (`/path`), the estimate and the ground truth
- `goals.csv`: per run and goal, the time sent, the pose, the closest ground-truth approach d_i = min over t_i <= t < t_(i+1) of |p(t) - g_i|, and whether d_i < `--tolerance` (0.5 m)

```bash
python3 scripts/goal_trajectory_analysis.py <baseline bag> <our bag> --labels "Legubiao baseline (CuPy)" "our MPC-WBC (CuPy)"
```

Goals come from traversability `launch/send_goal_poses.py` (typed, a list, or the `mound` circuit) or RViz's 2D Goal Pose. `/goal_pose` is in `config/bag_topics.yaml` from 2026-12-07; older bags plot without goals.

`plotting.py` is eece5554 LAB4's plotting module, copied unchanged.

### Why a script, not a node

The analysis is offline and runs on recorded bags. That makes it repeatable without a sim, lets one plot overlay any
number of runs (ours vs Legubiao, before vs after a change), and keeps the runs themselves free of plotting load.

A node is worth it only for live views. `trajectory_recorder` already covers that: open its `nav_msgs/Path` topics in
RViz.

## Suggested bags

| Bag | How | Why |
| --- | --- | --- |
| loop, hybrid and legubiao | `config/go2_terrain_course_loop.yaml` with `record_bag: true`, `stack:` each | ours vs baseline on the graded course: the main comparison |
| stairs, hybrid and legubiao | `config/go2_terrain_course_stairs.yaml` | the riser height each stack fails at |
| cone_probe | `config/go2_terrain_course_cone_probe.yaml` | a known failure: tests fall detection and failure plots |
| flat square, both stacks | `config/go2_rough_square_test.yaml` with a flat world | baseline tracking and drift with no terrain effect |
| planner runs | `go2_planner.launch.py record_bag:=true` (add the elevation map topic to `bag_topics.yaml`) | planned vs followed path, replanning |
| repeats | three runs per configuration | spread: the live estimator drifts differently each run |

## Suggested plots (beyond `trajectory_analysis.py`)

- **Foothold accuracy:** commanded footholds (`/foothold_planner/footholds`) vs actual touchdown positions (from foot
  contact and `/tf`), as error per leg.
- **Swing tracking:** `/swing_leg_controller/joint_positions` vs `/joint_states` during swing.
- **Joint torque use:** |effort| / limit per joint over time, plus a histogram of how close each run came to the 23.7 /
  35.55 N m limits.
- **Estimator comparison:** `/odom` (Legubiao KF) vs `/state_estimation/odom` (ours) vs ground truth: xy, z and yaw
  error over time.
- **Terrain-indexed error:** cross-track error, roll/pitch and speed plotted against position along the loop, with
  the course features (mesa, ditch, basin, humps) shaded, so failures line up with terrain.
- **Gait timing:** the gait schedule vs contact, giving duty factor and phase lag.
- **Success table:** completed / fell / timeout over the repeats, per stack and path.

### Goal-run maps and time series (2026-12-13)

- `goal_trajectory_analysis.py <bag> [<bag> ...]`: ground-truth terrain contours, goal poses, the last planned path, and
  the estimated and ground-truth odometry; per-goal closest approach by ground truth (`goals.csv`).
- `map_analysis.py <bag>`: the last elevation map and costmap in the bag (`final_maps.png`): elevation, exact ground
  truth height, elevation error (median offset removed), variance where the elevation is known, footprint cost and the
  worst terrain class over headings; `map_stats.csv`.
- `time_series_analysis.py <bag>`: true, estimated and commanded body velocity with a 1 s shaking measure
  (`velocity.png`), estimate error in the true body frame and heading error (`estimate_error.png`), roll, pitch and height
  (`attitude_height.png`), invalid or unknown footholds and the highest swing apex (`footholds.png`); `time_stats.csv`.

Ground truth in all three is for evaluation only.
