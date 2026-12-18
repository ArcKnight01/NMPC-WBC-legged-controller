<h1 align="center">locomotion_reference</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://en.cppreference.com/w/cpp/17"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="docs/"><img src="https://img.shields.io/badge/docs-view-brightgreen" alt="Documentation" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Locomotion references for the Unitree Go2: the trot contact schedule, terrain-aware footholds placed on the elevation map, and swing-leg joint angle references from Pinocchio inverse kinematics.

**Key Dependencies:** [Eigen](https://eigen.tuxfamily.org/), [Pinocchio](https://github.com/stack-of-tasks/pinocchio), [grid_map](https://github.com/ANYbotics/grid_map), [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control) (`go2_description`)

**Documentation:** [docs/](docs/) (component documents), [pseudocode/](pseudocode/) (per-source-file companions), [`include/locomotion_reference/design.md`](include/locomotion_reference/design.md) (API reference)

## Table of Contents

- [Nodes](#nodes)
- [Installation](#installation)
- [Build](#build)
- [Usage](#usage)
- [Configuration](#configuration)
- [Launch Files](#launch-files)
- [Dependencies](#dependencies)
- [File Structure](#file-structure)
- [Key Files](#key-files)
- [References](#references)
- [Authors and Contributors](#authors-and-contributors)
- [License](#license)
- [Notes](#notes)

## Nodes

Each node is a composable component (`locomotion_reference::GaitScheduler`, `locomotion_reference::FootholdPlanner`, `locomotion_reference::SwingLegControllerNode`) with a standalone executable of the same name as the node. Topics are relative, so a `namespace` moves all of them; the defaults below are without one. Every topic is reliable with depth 1 unless noted.

### `gait_scheduler`

Publishes the trot's contact masks over one gait period from now, at `publish_period`.

**Executable:** `gait_scheduler`

**Publishers:**

- `/gait_scheduler/gait_schedule` (`traversability_aware_legged_interfaces/msg/GaitSchedule`): Event times and contact masks (bit 3 FL to bit 0 RR, 1 = stance); `gait_schedule_topic`, default `~/gait_schedule`.

**Subscribers:**

- None

### `foothold_planner`

Plans each leg's next touchdown point: the Raibert foothold in the level heading frame, moved to the cheapest nearby cell of the elevation map, with the terrain surface normal there.

**Executable:** `foothold_planner`

**Publishers:**

- `/foothold_planner/footholds` (`std_msgs/msg/Float64MultiArray`): $[x, y, z]$ per leg, FL FR RL RR, odom frame, m.
- `/foothold_planner/foothold_plan` (`traversability_aware_legged_interfaces/msg/FootholdPlan`): Per leg, FL FR RL RR: touchdown position (m), unit terrain surface normal and `is_valid` (false when the flat-ground fallback was used, normal $+z$), odom frame; stamped when computed; `foothold_plan_topic`, default `~/foothold_plan`.

**Subscribers:**

- `/gait_scheduler/gait_schedule` (`traversability_aware_legged_interfaces/msg/GaitSchedule`): Which legs are in stance and the stance duration.
- `/state_estimation/odom` (`nav_msgs/msg/Odometry`): Base pose in the odom frame, twist in the base frame.
- `/cmd_vel` (`geometry_msgs/msg/Twist`): Commanded base velocity, body frame; depth 10.
- `/elevation_mapping_node/elevation_map_raw` (`grid_map_msgs/msg/GridMap`): `elevation`, and optionally `variance` and `traversability`, odom frame.

### `swing_leg_controller`

Turns the footholds into 12 joint angle references: a swing curve for each swing leg and the planted foot for each stance leg, through Pinocchio inverse kinematics.

**Executable:** `swing_leg_controller`

**Publishers:**

- `/swing_leg_controller/joint_positions` (`std_msgs/msg/Float64MultiArray`): 12 angles, rad, in the `joint_names` order (the order of `/effort_controller/commands`).

**Subscribers:**

- `/gait_scheduler/gait_schedule` (`traversability_aware_legged_interfaces/msg/GaitSchedule`): Which legs swing, and until when.
- `/foothold_planner/footholds` (`std_msgs/msg/Float64MultiArray`): Swing targets, odom frame.
- `/state_estimation/odom` (`nav_msgs/msg/Odometry`): Base pose, odom frame.
- `/joint_states` (`sensor_msgs/msg/JointState`): Measured angles, matched by name; depth 10.

A node publishes nothing while an input it cannot do without is older than `input_timeout`, so the nodes after it stop too. The footholds and the elevation map must be in the frame of `state_estimation/odom`.

## Installation

### Requirements

- Ubuntu 24.04
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [colcon](https://colcon.readthedocs.io/) and [rosdep](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html) (initialized before use)
- A colcon workspace that also builds `go2_description` from [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control) (the [traversability](https://gitlab.com/eece5554_rsn_project/traversability) workspace does)

### Clone Repository

The package is part of [NMPC-WBC-legged-controller](https://github.com/ArcKnight01/NMPC-WBC-legged-controller), together with `traversability_aware_legged_interfaces`. In the traversability workspace it arrives with `vcs import`; otherwise clone it into a workspace that contains `quadruped_ros2_control`:

```bash
cd ~/ros2_ws/src
git clone git@github.com:ArcKnight01/NMPC-WBC-legged-controller.git
```

### Install Dependencies

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
```

Pinocchio comes from apt (`ros-jazzy-pinocchio`) and grid_map from apt (`ros-jazzy-grid-map-*`), both through rosdep.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to locomotion_reference
source install/setup.bash
```

Run the tests (seven gtest suites on the ROS-free cores, plus the linters):

```bash
colcon test --packages-select locomotion_reference
colcon test-result --verbose
```

## Usage

Launch each node in its own component container:

```bash
ros2 launch locomotion_reference gait_scheduler.launch.py
```

```bash
ros2 launch locomotion_reference foothold_planner.launch.py
```

```bash
ros2 launch locomotion_reference swing_leg_controller.launch.py
```

Or run a standalone executable with its parameters:

```bash
ros2 run locomotion_reference gait_scheduler --ros-args --params-file $(ros2 pkg prefix locomotion_reference)/share/locomotion_reference/config/gait.yaml
```

Every launch file takes `use_sim_time` (default `true`), `namespace` (default empty) and `parameters_file`; the foothold and swing launch files also take `geometry_file`.

## Configuration

- [`config/gait.yaml`](config/gait.yaml): `gait.period` (0.5 s), `gait.duty_factor` and `gait.phi` (any valid gait: $0 < \beta \le 1$, four offsets in $[0, 1)$), `gait.preset` (`stand`, `walk`, `trot`, `pace` or `bound`, overriding the duty factor and offsets; empty uses them; settable at run time with `ros2 param set /gait_scheduler gait.preset walk`, which raises the schedule revision), `publish_period` (0.01 s).
- [`config/footholds.yaml`](config/footholds.yaml): `planning_period`, the input timeouts, `raibert.nominal_height` and `raibert.velocity_filter_time`, the `selector.*` cost weights, `swing_apex.minimum_height` / `maximum_height` / `clearance` (the per-foothold swing apex height in `Foothold.swing_apex_height`, alg:locomotion-select-swing-apex-height), and the topics.
- `selector.missing_traversability_score` (1.0) and `selector.missing_variance` (0.01 m², in `config/core/core_param.yaml`, read-only): what a candidate with no traversability or no variance is charged, so missing data never lowers the foothold cost. `FootholdResult.isProvisional` marks a foothold whose cell lacked either value, or the fallback; it is not yet carried in the foothold message or read by the MPC.
- Confidence-aware selection and outer candidate ring (opt-in, read-only, all off by default so the existing selection is unchanged; Diagrams 08.02 `eq:locomotion-variance-admission`, `eq:locomotion-support-class`, `eq:locomotion-preferred-candidate`, `eq:locomotion-outer-ring`): `selector.enable_variance_bound` (false) with `selector.maximum_variance` (0.01 m²) excludes candidates whose support variance is missing or above the bound; `selector.prefer_measured_support` (false) chooses a candidate with inferred support only when no measured candidate is admitted, by the same cost within each class (needs `inferred_layer`; unknown provenance is ranked with measured); `selector.outer_radius_extension` (0.0 m) and `selector.maximum_reach` (0.0 m) search the ring `search_radius < |c - nominal| <= min( search_radius + extension, reach )` only when the search disc has no admissible candidate, else the existing fallback.
- Stance-foot ground prior (opt-in, read-only, off by default so the received map is used unchanged; Diagrams 08.02 `alg:lr-foot-ground-prior`, companion `pseudocode/GroundPrior.md`): `ground_prior.enabled` (false) fits a plane through the feet in contact (joint-encoder forward kinematics with the odometry pose, minus `foot_radius` 0.022 m), rejects it when the RMS residual exceeds `maximum_residual` (0.01 m), and fuses it into the planner's copy of the map within `radius` (0.5 m) of the base with variance `prior_std`² + `gradient_variance` d² (0.01 m, 0.01); fused or filled cells are marked inferred. `contact_source`: `latest_touchdown` (default; each foot's latest stance position, at most `contact_timeout` 2.0 s old) or `stance_only` (needs 3 feet in stance). When enabled the node also reads `urdf_path`/`robot_pkg`, `joints` (required), `feet` and subscribes to `subscribers.joint_states.topic_name` (default `joint_states`).
- `TerrainMap::queryTerrainEstimate` (item 10, 08.02 `alg:locomotion-query-terrain-estimate`): height, variance and traversability from one support (the bilinear 2 x 2 block, else the nearest valid cell), with a provenance (`interpolated`, `nearest_cell`, `none`). Variance is the weighted mean of the support, traversability the worst supporting cell. `computeElevation` returns its height (unchanged values); the foothold selector's permissive path reads all three from it, so a foothold next to a lethal or noisy cell is no longer scored by its containing cell alone. The strict path (`require_traversability`) keeps the containing raw cell.
- [`config/swing.yaml`](config/swing.yaml): `control_period` (0.005 s), `swing_time_fraction`, `swing.height`, `input_timeout`, `urdf_path` (empty: go2_description's `urdf/robot.urdf`), `foot_frames`, the `ik.*` settings, and the topics.
- [`config/geometry.yaml`](config/geometry.yaml): The Go2's nominal foot offsets, leg links and `joint_names`, under `/**` so every node that loads it shares them.

Set `publishers.query_counts.topic_name` to `foothold_planner/query_counts` to publish per-tick candidate counts. The default empty topic disables publication. Set `inferred_layer` to the mask matching the height product, such as `inferred` for `filled_elevation` or `plane_inferred` for `plane_elevation`. The default empty mask reports unknown support. See the [topic contract](../docs/notes/ros_topics.md).

## Launch Files

- [`launch/gait_scheduler.launch.py`](launch/gait_scheduler.launch.py): `gait_scheduler` in `gait_scheduler_container`, with `gait.yaml`.
- [`launch/foothold_planner.launch.py`](launch/foothold_planner.launch.py): `foothold_planner` in `foothold_planner_container`, with `geometry.yaml` and `footholds.yaml`.
- [`launch/swing_leg_controller.launch.py`](launch/swing_leg_controller.launch.py): `swing_leg_controller` in `swing_leg_controller_container`, with `geometry.yaml` and `swing.yaml`. Its `overlay_parameters_file` argument (empty by default) is loaded last; go2_bringup's hybrid run uses it to point the controller at the same odometry as the foothold planner (Legubiao's `/odom`).

## Dependencies

- [rclcpp](https://github.com/ros2/rclcpp) and [rclcpp_components](https://github.com/ros2/rclcpp/tree/rolling/rclcpp_components): The nodes and their component registration.
- `traversability_aware_legged_interfaces` ([`../interfaces`](../interfaces/traversability_aware_legged_interfaces)): `GaitSchedule`, `FootholdPlan`.
- [common_interfaces](https://github.com/ros2/common_interfaces): `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`; plus `builtin_interfaces` and `rcl_interfaces`.
- [grid_map](https://github.com/ANYbotics/grid_map): `grid_map_msgs`, `grid_map_ros`, `grid_map_core`, for the elevation map.
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio): URDF model, forward kinematics and Jacobians.
- [Eigen](https://eigen.tuxfamily.org/): Linear algebra in every core.
- [ament_index_cpp](https://github.com/ament/ament_index): Finds `go2_description`'s URDF.
- `go2_description` ([quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)): The Go2 URDF, at run time.
- [launch](https://github.com/ros2/launch), [launch_ros](https://github.com/ros2/launch_ros) and [ament_index_python](https://github.com/ament/ament_index): The launch files, at run time.
- Tests: `ament_cmake_gtest`, `ament_lint_auto`, `ament_lint_common`.

## File Structure

```text
locomotion_reference/
├── config/
│   ├── footholds.yaml
│   ├── gait.yaml
│   ├── geometry.yaml
│   └── swing.yaml
├── docs/
│   ├── README.md
│   ├── code_vs_design_review.md
│   ├── foothold_height_test.md
│   ├── foothold_planner.md
│   ├── gait_scheduler.md
│   ├── known_issue_odom_height.md
│   ├── rough_terrain_proposals.md
│   └── swing_leg_controller.md
├── include/
│   └── locomotion_reference/
│       ├── design.md
│       ├── Constants.hpp
│       ├── FrameTransforms.hpp
│       ├── GaitScheduleLookup.hpp
│       ├── Types.hpp
│       ├── foothold_planner/
│       ├── gait_scheduler/
│       ├── nodes/
│       └── swing_leg_controller/
├── launch/
│   ├── foothold_planner.launch.py
│   ├── gait_scheduler.launch.py
│   └── swing_leg_controller.launch.py
├── pseudocode/
├── src/
│   ├── design.md
│   ├── FrameTransforms.cpp
│   ├── GaitScheduleLookup.cpp
│   ├── foothold_planner/
│   ├── gait_scheduler/
│   ├── nodes/
│   └── swing_leg_controller/
├── test/
│   ├── TestGaitSchedule.cpp
│   ├── foothold_planner/
│   └── swing_leg_controller/
├── CMakeLists.txt
├── flake8.ini
├── package.xml
└── README.md
```

## Key Files

- [`src/gait_scheduler/TrotGait.cpp`](src/gait_scheduler/TrotGait.cpp): The trot schedule from the time alone (kept as the reference the general schedule is tested against).
- [`src/gait_scheduler/GaitSchedule.cpp`](src/gait_scheduler/GaitSchedule.cpp): The general schedule of any gait with one duty factor and per-leg offsets, and the stand, walk and trot presets (08.01; companion [`pseudocode/GaitSchedule.md`](pseudocode/GaitSchedule.md)); live in `gait_scheduler`.
- [`src/GaitScheduleLookup.cpp`](src/GaitScheduleLookup.cpp): The schedule queries both consumers share.
- [`src/foothold_planner/RaibertHeuristics.cpp`](src/foothold_planner/RaibertHeuristics.cpp): Nominal footholds and the velocity filter.
- [`src/foothold_planner/FootholdSelector.cpp`](src/foothold_planner/FootholdSelector.cpp): Terrain-aware foothold selection and the swing apex height.
- [`src/foothold_planner/TerrainMap.cpp`](src/foothold_planner/TerrainMap.cpp): The ROS-free height map.
- [`src/swing_leg_controller/SwingTrajectory.cpp`](src/swing_leg_controller/SwingTrajectory.cpp): The swing curve and its timing.
- [`src/swing_leg_controller/RobotKinematics.cpp`](src/swing_leg_controller/RobotKinematics.cpp): Pinocchio forward and inverse kinematics.
- [`src/nodes/`](src/nodes/): The three nodes and the message conversions.
- [`CMakeLists.txt`](CMakeLists.txt): Build configuration: the ROS-free core libraries, the three node components and the gtest suites.
- [`package.xml`](package.xml): Package manifest and dependencies.

## References

- *Legged Robots That Balance* — M. H. Raibert (1986), MIT Press: the nominal foothold heuristic.
- [Perceptive Locomotion in Rough Terrain: Online Foothold Optimization — F. Jenelten et al. (2020)](https://doi.org/10.1109/LRA.2020.3012462): terrain-aware foothold selection.
- [Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization — P. Fankhauser et al. (2018)](https://doi.org/10.1109/LRA.2018.2849506): the elevation map's height and variance layers.
- Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares Methods — S. R. Buss (2004): the damped least squares step.
- [OCS2](https://github.com/leggedrobotics/ocs2) legged robot example: the gait period, swing height and swing time fraction defaults.

## Authors and Contributors

- Matt Geisel (`geisel-m`, `mgeisel`): Original author and maintainer.
- Aidan Carrier: Contributor.

## License

This package is licensed under the [MIT License](../LICENSE) of the NMPC-WBC-legged-controller repository.

## Notes

- [Odometry height on slopes and stairs](docs/known_issue_odom_height.md): Open, not being fixed. The sim's OCS2 odometry assumes stance feet at z = 0, so the odom height, the elevation map and the foothold heights are wrong by the height climbed.
- `gait_scheduler` builds stand, walk and trot (and any valid duty factor and offsets). The walk is the lateral-sequence walk RL, FL, RR, FR with $\beta = 0.75$.
- The schedule is open loop: touchdown is decided by time, not measured contact.
- `computeSwingApexHeight`, `LegKinematics`, `buildJointReference` and the swing leg controllers are implemented and tested but not used by the nodes.
- [`flake8.ini`](flake8.ini): uncrustify and cpplint are disabled in the tests because they reject the package's layout (spaces inside parentheses, aligned columns, two blank lines inside a function body); flake8 ignores only those style rules.
