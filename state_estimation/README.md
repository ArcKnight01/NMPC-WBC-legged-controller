<h1 align="center">state_estimation</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://docs.python.org/3.12/"><img src="https://img.shields.io/badge/Python-3.12-3776AB" alt="Python 3.12" /></a>
  <a href="docs/"><img src="https://img.shields.io/badge/docs-view-brightgreen" alt="Documentation" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Contact-aided extended Kalman filter for the Unitree Go2: fuses the IMU with Pinocchio leg kinematics and foot contact to estimate the base pose and velocity, published as `nav_msgs/Odometry` for the OCS2 / NMPC controller.

**Key Dependencies:** [Pinocchio](https://github.com/stack-of-tasks/pinocchio), [NumPy](https://numpy.org/), [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control) (`go2_description`, Gazebo simulation), [ros_gz](https://github.com/gazebosim/ros_gz)

**Documentation:** [docs/](docs/README.md)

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

### `state_estimation`

Propagates the contact-aided EKF with every IMU sample, corrects it at stamp-based ticks (every `imu_decimation` IMU periods) with the leg kinematics (optionally only the slip-tested stance feet) and an optional external odometry or localization source, and publishes the base estimate.

**Executable:** `state_estimation_node`

**Publishers:**

- `/state_estimation/odom` (`nav_msgs/msg/Odometry`): Base pose in `odom` and twist in `base` (or in the world frame with `twist_frame: world`); the topic is set by `output_topic` (`/odom` to feed the OCS2 controller).
- `/state_estimation/innovation` (`std_msgs/msg/Float64MultiArray`): One `[t, NIS_kin, dof_kin, NIS_odo, dof_odo]` per correction tick: the normalized innovation squared of the kinematic update and of the external odometry update, with their dimensions (`nan`, `0` when that update did not run). A consistent filter gives NIS/dof near 1. With `publishers.innovation.include_odometry_rejection_count:=true`, a sixth field reports cumulative sequential external-odometry increment-gate rejections since start or node-clock rewind.
- `/state_estimation/measured_contact` (`traversability_aware_legged_interfaces/msg/MeasuredFootContact`): Per-foot measured contact and touchdown stamp, for the WBC; reliable, depth 10.

**Subscribers:**

- `/imu_sensor_broadcaster/imu` (`sensor_msgs/msg/Imu`): IMU at about 1 kHz; best effort, depth `sensor_qos_depth` (1).
- `/joint_states` (`sensor_msgs/msg/JointState`): Joint angles and rates, matched by name; best effort, depth `sensor_qos_depth` (1).
- `/foot_force/FL`, `/foot_force/FR`, `/foot_force/RL`, `/foot_force/RR` (`geometry_msgs/msg/WrenchStamped`): Foot forces; stance when the magnitude exceeds `foot_force_threshold`. A repeated or older stamp is dropped before any other work.
- `external_odometry_topic` (`nav_msgs/msg/Odometry`, off when empty): FAST-LIO, a VIO or a localizer.

**TF:**

- Published: `odom` → `base`: The estimated pose, only with `publish_tf: true`.
- Published (`/tf_static`): `odom` → the external odometry's frame (`camera_init` for FAST-LIO): the anchor $\mathbf T_{WO}$, each time it is set, with `publish_odometry_anchor_tf: true` (default) and an external odometry topic. FAST-LIO's own `camera_init` → `body` then joins the TF tree.

### `ground_truth`

Republishes the Gazebo base pose with a finite-difference twist, for evaluation in simulation only.

**Executable:** `ground_truth_node`

**Publishers:**

- `/ground_truth/odom` (`nav_msgs/msg/Odometry`): Simulator truth in the Gazebo world frame; never on TF.

**Subscribers:**

- Gazebo topic `/world/<world_name>/dynamic_pose/info` (`gz.msgs.Pose_V`, through gz-transport, not ROS).

### `drive_robot`

Test tool: walks the `unitree_guide_controller` state machine and plays a stand, straight, square or box schedule on sim time.

**Executable:** `drive_robot`

The Go2 OCS2 forward stick uses a full-stick scale of 0.5 m/s, matching `reference.info`.

**Publishers:**

- `/control_input` (`control_input_msgs/msg/Inputs`): Controller commands.
- `/drive_robot/segment` (`std_msgs/msg/String`): Name of the active schedule segment.

**Subscribers:**

- `/joint_states` (`sensor_msgs/msg/JointState`): Confirms the controller has started moving the legs.

### `waypoint_follower`

Test tool: walks a 2 m square of waypoints with proportional velocity commands on an odometry feedback topic.

**Executable:** `waypoint_follower`

**Publishers:**

- `/control_input` (`control_input_msgs/msg/Inputs`): Velocity commands to the controller.
- `/waypoint_follower/events` (`std_msgs/msg/String`): JSON events (start, waypoint reached, done).

**Subscribers:**

- `/state_estimation/odom` (`nav_msgs/msg/Odometry`): Feedback; set by `feedback_topic`.

## Installation

### Requirements

- Ubuntu 24.04
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) with [Gazebo Harmonic](https://gazebosim.org/home) for simulation
- [colcon](https://colcon.readthedocs.io/) and [rosdep](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html) (initialized before use)
- A colcon workspace that also builds `go2_description` from [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control) (the [traversability](https://gitlab.com/eece5554_rsn_project/traversability) workspace does)

### Clone Repository

The package is part of [NMPC-WBC-legged-controller](https://github.com/ArcKnight01/NMPC-WBC-legged-controller). In the traversability workspace it arrives with `vcs import`; otherwise clone it into a workspace that contains `quadruped_ros2_control`:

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

Pinocchio comes from apt (`ros-jazzy-pinocchio`) through rosdep; do not also install the pip package `pin`.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to state_estimation
source install/setup.bash
```

`--packages-up-to` also builds `go2_description` and `control_input_msgs`; in the traversability workspace use `--packages-select state_estimation` once the OCS2 group is built.

## Usage

Run the estimator next to a running Go2 simulation (foot forces bridged by this launch, ground truth on):

```bash
ros2 launch state_estimation state_estimation.launch.py
```

Feed the OCS2 controller through its `FromOdomTopic` estimator: set the controller's `estimator_type` to a value other than `ground_truth` or `linear_kalman` (for example `"odom"`), and publish world-frame twist on `/odom` (pass `output_topic:=/odom`; the default `/state_estimation/odom` does not reach the controller). [`config/ocs2_from_odom.yaml`](config/ocs2_from_odom.yaml) sets it through the spawner's `--param-file`, so no controller config is edited:

```bash
ros2 launch state_estimation go2_ocs2_headless.launch.py controller_params_file:=$(ros2 pkg prefix state_estimation)/share/state_estimation/config/ocs2_from_odom.yaml
ros2 launch state_estimation state_estimation.launch.py output_topic:=/odom twist_frame:=world imu_decimation:=2
```

Scripted, recorded OCS2 runs and the shadow-mode comparison are in [docs/team_integration.md](docs/team_integration.md#scripted-runs-and-shadow-mode).

Tests run without a ROS graph (`test_robot_model.py` needs Pinocchio and `go2_description`, and skips without them):

```bash
cd <workspace>/src/NMPC-WBC-legged-controller/state_estimation
python3 -m pytest test/
```

The full integration procedure, frames and open questions are in [docs/team_integration.md](docs/team_integration.md); the method, results and evaluation workflow are in [docs/overview.md](docs/overview.md).

## Configuration

- [`config/state_estimation.yaml`](config/state_estimation.yaml): Topics, contact threshold, `imu_decimation`, queue depths, `twist_frame`, `max_dt`, `gravity`, `rolling_foot_radius`, `no_contact_hold_time`, `orientation_source` and the tuned noise parameters. Loaded by `state_estimation.launch.py` (`config_file`).
- [`config/foot_force_bridge.yaml`](config/foot_force_bridge.yaml): `ros_gz_bridge` mapping of the four Gazebo foot force sensors to `/foot_force/*`.
- [`config/drive_robot.yaml`](config/drive_robot.yaml): Schedule and timing parameters of the `drive_robot` test tool (`publish_period_s`, `discovery_margin_s`, `joint_motion_rad`, `first_command_timeout_s`, `command_hold_s`).
- [`config/waypoint_follower.yaml`](config/waypoint_follower.yaml): Gains, limits and timing of the `waypoint_follower` test tool (`publish_period_s`, `event_subscriber_wait_s`).

The test tools are started with `ros2 run` by the scripts in `scripts/`, not by a launch file; their YAML values equal the defaults in code, and a file is loaded with `--ros-args --params-file $(ros2 pkg prefix state_estimation)/share/state_estimation/config/<node>.yaml` (`-p` overrides still take precedence).

Essential parameters:

- `output_topic` (`/state_estimation/odom`): Odometry topic; `/odom` (with `twist_frame: world`) to feed `FromOdomTopic`.
- `twist_frame` (`base`): `base` (REP 105) or `world` (what `FromOdomTopic` expects).
- `imu_decimation` (`2`): Correction tick every N IMU periods; at `1` the Python node cannot keep up with the 1 kHz IMU. With `imu_propagation: every_sample` it lowers only the correction rate; every IMU sample still propagates the state.
- `imu_decimation_mode` (`stamp`): `stamp` selects ticks N `imu_period`s apart in sensor time, so dropped samples do not change which samples are kept; `count` takes every Nth received message (before 2026-12-09).
- `imu_propagation` (`every_sample`): `every_sample` integrates every received IMU sample (03.01 "Per-sample propagation and correction ticks"); `at_tick` propagates once per tick over the whole interval (before 2026-12-09).
- `kinematic_update` (`all`): `all` measures every foot with constant noise `noise.kinematics_noise` (with `every_sample`, only the corrections run at the tick). `stance` (opt-in) measures only the measured-contact feet that pass the slip test, re-anchors a foot explicitly at touchdown and propagates the joint noise through the leg Jacobian, R_KF = `noise.kinematics_noise`² I + `joint_position_noise`² J Jᵀ (03.02 "Stance and slip conditioning"); In Gazebo on 2026-12-09 the slip test rejected every foot at trot onset; the estimate then integrated the IMU alone and the robot fell, so `stance` stays opt-in until the slip gate is revised. Slip test: `joint_velocity_noise` (0.05 rad/s), `slip_velocity_noise` (0.15 m/s), `slip_gate` (7.81, χ²₃ at p = 0.05); `joint_position_noise` (0.01 rad).
- `rolling_foot_radius` (`0.02`): Go2 foot sphere radius for the rolling-foot term, m; `0` turns it off.
- `no_contact_hold_time` (`0.5`): With no stance foot for longer than this, s, the state is rebuilt every sample from the IMU orientation and the kinematics instead of integrating the IMU alone (the robot lying before it stands up); `0` turns it off.
- `external_odometry_topic` (empty: off): a `nav_msgs/Odometry` from any odometry or localization source (FAST-LIO `/Odometry`, a VIO, a map localizer), fused at the correction tick (03.03 "Source-agnostic external odometry"). `external_odometry_update`: `sequential` (default) compares the sample with the filter's own pose at the sample's stamp, interpolated from the pose history (delay compensation, up to `external_odometry_max_delay` 0.2 s), reorders its covariance by `external_odometry_covariance_layout` (`nav_msgs`: position first, fixed-axis rotation; `fast_lio`: rotation first, body-axis rotation), scales it by `external_odometry_covariance_scale` κ (1.0; raise it for the shared IMU and time-correlated drift), fuses at most once per `external_odometry_min_interval` (0 s: every sample), and fuses only the components `external_odometry_dof` selects (`position_yaw`, default: position and world yaw, roll and pitch stay with gravity; `pose`; `planar_yaw`), with the error reset after the update. The first sample anchors the odometry frame to the filter's pose at its stamp (`compute_odometry_anchor_transform`). The sequential update is applied when the odometry's motion since its previous sample matches the filter's within `external_odometry_increment_position_max` / `_rotation_max` (node defaults 0.05 m, 0.05 rad; `config/state_estimation.yaml` sets 0.10 m, 0.15 rad, because the trotting yaw mismatch reached the old limit and each rejection re-anchored at a momentarily wrong pose; a jump or divergence of the odometry keeps the unfused estimate). The filter half of that comparison is the pose after the previous sample's correction (eq:se-odometry-post-update-pose), and a rejected sample re-anchors the odometry frame at the filter's pose at its stamp, so a persistent jump is absorbed by the anchor and never fused one sample later (eq:se-odometry-increment-reference); a simulator clock reset also clears the anchor; `covariance_intersection` is the earlier form with `external_odometry_criterion` (determinant) and the chi^2_6 gate `external_odometry_gate` (22.46). Covariance intersection and the chi^2 gate both trust the filter's position and yaw covariance, which is overconfident (those states are unobservable from the IMU and legs), so they gave FAST-LIO no weight or locked it out (offline replay, `pseudocode/odometry_fusion.md` blocks 12a-12c). `external_odometry_position_std` / `_rotation_std` (node defaults 0.05 m, 0.02 rad, the YAML sets 0.2 m, 0.01 rad because FAST-LIO's position drifted about 1 cm/s in simulation while its yaw held: added to the message covariance, or used alone when it is not positive definite) and `external_odometry_body_to_base` (identity for the Go2) complete it.
- `orientation_source` (`imu_tilt`): `filter` uses the IMU orientation only at start-up; `imu_tilt` adds the IMU's roll and pitch as a measurement update, `imu_full` its full orientation (noise `noise.orientation_noise`, 0.01 rad). With `filter`, the feet sliding during the stand-up tilted the estimate 9-19 deg in roll and pitch and the tilt stayed while standing; the tilted `odom -> base` tilted the elevation map (flat ground marked lethal). In Gazebo the IMU orientation is the true orientation with `imu_noise:=legacy` (VN-100 drift with `imu_noise:=vn100`), so simulated results with `imu_*` are optimistic; on the Go2 it is the IMU's onboard filter output.
- `sensor_qos_depth` (`1`): Queue depth of the sensor subscriptions. A small depth drops stale samples instead of queueing them: `2` cut the `/odom` latency from 30–57 ms to 3–4 ms (p50) in the OCS2 loop, and with the MPC/WBC stack (2026-12-06) depth `1` with `imu_decimation: 2` cut it from 52 ms to 2 ms, and the measured-contact latency from 49 ms to 1 ms.
- `measured_contact_period` (`0.005` in the config, `0` in code): A foot's measured contact is published when its flag or touchdown stamp changes, otherwise at most once per period, s. Publishing every 1 kHz force sample of four feet starved the IMU callback, and the height drifted 13–21 cm up while trotting (2026-12-06). `0` publishes every sample.
- `noise.accel_noise` (`0.2`) and `noise.kinematics_noise` (`0.005`): re-tuned 2026-12-06 on bags of the custom MPC + WBC stack trotting (offline replay of four runs). The earlier values (0.00625 and 0.02, tuned on runs of the OCS2 controller) trusted the accelerometer through foot impacts: the height drifted 4–10 cm RMS, and up to 80 cm in a run that then fell. The new values give 0.3–0.8 cm RMS with the same XY error.
- `foot_force_threshold` (`15.0`): Contact-flag threshold on the foot force magnitude, N; measured in simulation, swing feet read 0.5–8 N and stance feet 33–100 N.
- `max_dt` (`0.1`): Largest IMU time step propagated, s; a larger gap resets the time reference and skips that sample.
- `gravity` (`9.81`): Gravity magnitude in the IMU prediction, m/s². Gazebo's default is 9.8 (the worlds set no `<gravity>`); the accelerometer bias absorbs the difference.
- `odometry_qos_depth` (`10`): Queue depth of the reliable odometry publisher.
- `executor` (`single_threaded`): The rclpy executor. `single_threaded` keeps memory bounded: with `sensor_qos_depth: 1` DDS holds only the newest sample per topic, so samples the node cannot serve in time are overwritten. `events` (rclpy's `EventsExecutor`, `rclpy.experimental`) has about a third of the per-message overhead, but it queues one event per arriving message in an unbounded native queue; while the node is CPU-bound that queue grows (42–57 MB/min in the MPC + WBC simulation, 2026-12-08) and the samples it serves grow stale. Bag replay (`go2_sim_test_hybrid_custom_planner_20261208_133600`, about 10 kHz of sensor messages): at 1x both give the same odometry rate (about 310 Hz; about 180 vs 215 Hz on a clocked-down CPU); at 8x `events` grew 114 → 200 MB and never returned, `single_threaded` stayed at 117 MB. The 272 Hz figure that once motivated `events` was measured with a deeper sensor queue (`sensor_qos_depth: 50`).
- `joint_state_matching: at_or_before` keeps at most 512 joint states after its 0.1 s span trim, so repeated or frozen source stamps cannot grow the history.
- `publish_tf` (`false`): Broadcast `odom` → `base`.
- `publish_odometry_anchor_tf` (`true`): Broadcast the external odometry anchor `odom` → `camera_init` on `/tf_static` (contract:se-odometry-anchor-transform-message).

## Launch Files

- [`launch/state_estimation.launch.py`](launch/state_estimation.launch.py): The EKF node with the Go2 URDF, the foot-force bridge and ground truth. Arguments: `output_topic`, `twist_frame`, `imu_decimation`, `rolling_foot_radius`, `orientation_source`, `sensor_qos_depth`, `publish_tf`, `config_file`, `bridge_foot_forces`, `publish_ground_truth`, `world_name`, `run_estimator`, `urdf_path`, `use_sim_time`, `external_odometry_topic`.
- [`launch/sim_headless.launch.py`](launch/sim_headless.launch.py): The `unitree_guide_controller` Gazebo simulation without GUI or RViz, for the evaluation scripts.
- [`launch/go2_ocs2_headless.launch.py`](launch/go2_ocs2_headless.launch.py): The Go2 with `ocs2_quadruped_controller` in Gazebo, server only and without RViz (the chain of the workspace's `go2_sim.launch.py`). Arguments: `controller_params_file` (extra controller parameters, for example `estimator_type`), `spawner_timeout` (default 1800 s; the first start compiles CppAD), `world`, `height`, `external_sensors`, `gz_verbosity`, `pkg_description`.

## Dependencies

- [Pinocchio](https://github.com/stack-of-tasks/pinocchio): URDF loading and leg forward kinematics.
- [NumPy](https://numpy.org/): The filter, replay and evaluation.
- [`rclpy`](https://docs.ros.org/en/jazzy/p/rclpy/), `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `tf2_ros`, `tf2_msgs`, `rcl_interfaces`, `builtin_interfaces`: The nodes.
- `launch`, `launch_ros`, `ament_index_python`: The launch files.
- [`go2_description`](https://github.com/legubiao/quadruped_ros2_control): The Go2 URDF.
- `control_input_msgs` ([quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)): Commands for the test tools `drive_robot` and `waypoint_follower`.
- [`ros_gz_bridge`](https://github.com/gazebosim/ros_gz) and the Gazebo Python bindings (`gz.transport13`, `gz.msgs10`): Foot-force bridge and ground truth.
- `rosbag2_py`, `rosidl_runtime_py`, PyYAML, Matplotlib: The offline replay, evaluation and tuning tools.
- `pytest` and `ament_flake8`: The unit tests and the style check (`test/test_flake8.py`).
- `gz_quadruped_playground` ([quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)), [`ros_gz_sim`](https://github.com/gazebosim/ros_gz), `robot_state_publisher`, `controller_manager`, `xacro`: The headless simulation launch files. The controllers they spawn (`unitree_guide_controller`, `ocs2_quadruped_controller`) and `trajectory_follower` (waypoint runs) are needed only for those runs and are not declared.

## File Structure

```text
state_estimation/
├── config/
│   ├── drive_robot.yaml
│   ├── foot_force_bridge.yaml
│   ├── ocs2_from_odom.yaml
│   ├── state_estimation.yaml
│   └── waypoint_follower.yaml
├── docs/
│   ├── README.md
│   ├── inertial_prediction.md
│   ├── contact_and_kinematic_correction.md
│   ├── odometry_fusion_and_output.md
│   ├── code_vs_design_review.md
│   ├── proposed_stubs.md
│   ├── overview.md
│   └── team_integration.md
├── launch/
│   ├── design.md
│   ├── go2_ocs2_headless.launch.py
│   ├── sim_headless.launch.py
│   └── state_estimation.launch.py
├── pseudocode/
│   ├── ekf_core.md
│   └── ...
├── resource/
├── results/
├── scripts/
├── state_estimation/
│   ├── robot_model/
│   │   ├── design.md
│   │   ├── forward_kinematics.py
│   │   ├── go2_constants.py
│   │   ├── inverse_kinematics.py
│   │   ├── rolling_contact.py
│   │   └── urdf_model.py
│   ├── design.md
│   ├── ekf_core.py
│   ├── replay.py
│   ├── state_estimation_node.py
│   └── ...
├── test/
│   ├── design.md
│   └── test_*.py
├── tools/
│   ├── design.md
│   └── *.py
├── worlds/
├── .gitignore
├── ekf_synthetic_results.png
├── LICENSE
├── package.xml
├── README.md
├── REPORT.md
├── setup.cfg
└── setup.py
```

## Key Files

Robot model ([`state_estimation/robot_model/`](state_estimation/robot_model/design.md)); nothing here imports ROS or the filter:

- [`go2_constants.py`](state_estimation/robot_model/go2_constants.py): Leg, joint and frame names, leg dimensions, joint limits, foot radius, and where the URDF lives.
- [`urdf_model.py`](state_estimation/robot_model/urdf_model.py): Loads the URDF into a fixed-base Pinocchio model.
- [`forward_kinematics.py`](state_estimation/robot_model/forward_kinematics.py): Joint angles to foot positions, joint rates to foot angular velocities, in the base frame.
- [`inverse_kinematics.py`](state_estimation/robot_model/inverse_kinematics.py): Analytic leg inverse kinematics: a base-frame foot position to hip, thigh and calf angles within the URDF joint limits (NumPy only).
- [`rolling_contact.py`](state_estimation/robot_model/rolling_contact.py): Pure-rolling velocity of the foot-sphere centres.

Filter and nodes ([`state_estimation/`](state_estimation/design.md)):

- [`ekf_core.py`](state_estimation/ekf_core.py): The error-state EKF (prediction, rolling-foot adjustment, kinematics correction, optional IMU orientation correction); NumPy only.
- [`state_estimation_node.py`](state_estimation/state_estimation_node.py): The ROS 2 node.
- [`odometry_fusion.py`](state_estimation/odometry_fusion.py): Proposed stubs (needs review) for covariance-intersection fusion of an external odometry; not called by the node ([docs/proposed_stubs.md](docs/proposed_stubs.md)).
- [`ros_conversions.py`](state_estimation/ros_conversions.py): Message conversions for the nodes.
- [`replay.py`](state_estimation/replay.py), [`bag_reader.py`](state_estimation/bag_reader.py), [`evaluation.py`](state_estimation/evaluation.py): Offline replay and scoring against ground truth.
- [`config/ocs2_from_odom.yaml`](config/ocs2_from_odom.yaml): `estimator_type: "odom"` for `ocs2_quadruped_controller`, loaded by its spawner.
- [`tools/`](tools/), [`scripts/`](scripts/): Evaluation, replay, tuning and scripted simulation runs (`scripts/run_ocs2_experiment.sh`, `tools/evaluate_ocs2_waypoints.py`, and for shadow mode `tools/evaluate_shadow_run.py` and `tools/summarize_level2.py`).
- [`results/level2/`](results/level2/): The Level 2 shadow-mode comparison (tables and plots).
- [`pseudocode/`](pseudocode/ekf_core.md): One companion per module: each function's equation, variables and full definition.
- [`package.xml`](package.xml), [`setup.py`](setup.py), [`setup.cfg`](setup.cfg): Package manifest, build configuration and the flake8 configuration of `test/test_flake8.py`.

## References

- [State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU — Bloesch et al. (RSS 2012)](https://www.roboticsproceedings.org/rss08/p03.pdf)
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio)
- [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)

## Authors and Contributors

- Andrew Schwebel: Author and maintainer.

## License

This package is licensed under the [MIT License](LICENSE).

## Notes

- The node is Python: at full IMU rate it holds one core and has p95 latency of about 45 ms; use `imu_decimation: 2` (about 480 Hz out, p95 2–4 ms). See [REPORT.md](REPORT.md), Task D.
- Yaw and horizontal position are unobservable and drift by a few degrees and centimetres per minute; on slippery ground distance is under-read by 8–10 %.
- In Gazebo the gyro z channel chatters at 250–500 Hz (about ±2 rad/s, also when standing), because Legubiao's `gazebo.xacro` keeps `imu_link` as a separate, soft-welded body (`disableFixedJointLumping`). The simulation is kept as is. Every IMU sample is integrated (`imu_propagation: every_sample`), which removes the aliasing caused by decimation, but dropped samples still alias the chatter into a false yaw rate. Heading from the estimator is therefore unreliable in this simulation when the chatter is strong. The real Go2 IMU filters internally. Check a bag with `analysis/scripts/check_gyro_chatter.py`. See [docs/heading_drift_review_2026-12-09.md](docs/heading_drift_review_2026-12-09.md) §9.
- `FromOdomTopic` uses the latest `/odom` message with no staleness check; if this node stops, the controller keeps the last state.
- Proposed stubs (needs review) for the unimplemented parts of the design (slip test and contact confidence, stance-only update, error reset, touchdown and flight handling, odometry fusion in `odometry_fusion.py`, rigid-body state and contact output) are indexed in [docs/proposed_stubs.md](docs/proposed_stubs.md). Since 2026-12-06 they are implemented as direct transcriptions of their equations, but not wired: the node does not call them.
