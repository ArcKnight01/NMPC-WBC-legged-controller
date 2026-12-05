# Running state_estimation in the team workspace

How to run this package next to the team's Gazebo Harmonic + OCS2 stack, and
the two ways to feed its estimate to `ocs2_quadruped_controller`.

**How to read the labels.**
- *[verified here]*: checked by running or reading code in this VM. That
  covers the `quadruped_ros2_control` checkout at 5434c58 (the same commit the
  team reports) and the `unitree_guide_controller` simulation.
- *[from team docs]*: taken from the team workspace's documentation; not
  checked here.
- *[verified in the team workspace]*: run with the team's OCS2 build in
  this VM (`src/NMPC-WBC-legged-controller` workspace, REPORT.md Phases 3
  and 4).
- *[untested]*: reasoned from source code but never run.

## 1. Install

The package is `state_estimation/` in the NMPC-WBC-legged-controller
repository, so it is already in the team workspace's `src/`:

```bash
cd <workspace> && rosdep install --from-paths src/NMPC-WBC-legged-controller/state_estimation --ignore-src -y
colcon build --symlink-install --packages-up-to state_estimation
```

- `package.xml` declares `<depend>pinocchio</depend>`, the same form the team
  uses, so rosdep installs the apt package `ros-jazzy-pinocchio`. In this VM
  the node imports Pinocchio 4.1.0 from `/opt/ros/jazzy` *[verified here]*.
  Do not also `pip install pin`: two Pinocchio builds on one `PYTHONPATH` is
  asking for trouble *[untested]*.
- All exec dependencies resolve with `rosdep resolve` on Jazzy *[verified
  here]*. That includes `tf2_ros` (for `publish_tf`), `rosbag2_py`,
  `python3-yaml` and `python3-matplotlib` (the offline tools).
- `ground_truth_node` needs the Gazebo Python bindings (`gz.transport13`,
  `gz.msgs10`). They ship inside the `gz_transport_vendor` / `gz_sim_vendor`
  packages that ros_gz pulls in *[verified here]*. Without Gazebo, launch with
  `publish_ground_truth:=false`.

## 2. Topics

**Consumed** (the topic names and the 1 kHz rates match the team docs
*[from team docs]*; also checked here in the `unitree_guide` simulation
*[verified here]*):

| Topic | Type | Notes |
|---|---|---|
| `/imu_sensor_broadcaster/imu` | `sensor_msgs/Imu` | about 1000 Hz. The IMU orientation initializes the filter; with `orientation_source:=imu_tilt` or `imu_full` it is also a measurement |
| `/joint_states` | `sensor_msgs/JointState` | about 1000 Hz, joints matched by name |
| `/foot_force/FL`, `/FR`, `/RL`, `/RR` | `geometry_msgs/WrenchStamped` | only the force magnitude is used; stance when > `foot_force_threshold` (15 N) |

**Published:**

| Topic | Type | Notes |
|---|---|---|
| `output_topic` (default `/state_estimation/odom`) | `nav_msgs/Odometry` | `frame_id: odom`, `child_frame_id: base`; twist frame set by `twist_frame` |
| `/tf` `odom → base` | `tf2_msgs/TFMessage` | only with `publish_tf:=true`; same stamp and pose as the odometry |
| `/ground_truth/odom` | `nav_msgs/Odometry` | simulation only; Gazebo world frame; never on TF |
| `/foot_force/*` | `geometry_msgs/WrenchStamped` | only if this package's bridge runs (`bridge_foot_forces:=true`) |

## 3. Launch arguments to use in the team workspace

```bash
ros2 launch state_estimation state_estimation.launch.py \
    bridge_foot_forces:=false   `# the team's sensors-only launch already bridges /foot_force/*` \
    publish_ground_truth:=true  `# optional, for evaluation; false off-simulation` \
    output_topic:=/odom twist_frame:=world publish_tf:=true   `# option A below`
```

| Argument | Default | In the team workspace |
|---|---|---|
| `bridge_foot_forces` | `true` | **`false` with the team's sensors-only launch**, which already bridges `/foot_force/*` with the same names and type *[from team docs]*. Two bridges for one topic would publish every message twice. **`true` with the walking launch**, which does not bridge foot forces *[from team docs]*. Without forces the filter waits and logs a warning every 5 s (`assume_stance_without_force: false`). |
| `use_sim_time` | `true` | `true` in Gazebo |
| `output_topic` | `/state_estimation/odom` | **`/odom` to feed `FromOdomTopic` (option A)**; the default `/state_estimation/odom` to run alongside the controller's own estimator for comparison |
| `twist_frame` | `base` | `world` for `FromOdomTopic` (see option A) |
| `publish_tf` | `false` | `true` if this node should provide `odom → base` to the planner (see 4.3) |
| `publish_ground_truth` | `true` | evaluation only |
| `world_name` | `empty` | must match the team's world name, or ground truth finds no poses |
| `run_estimator` | `true` | `false` records sensors only, for offline replay |
| `urdf_path` | `go2_description/urdf/robot.urdf` | the foot frames must be named `FL_foot` … `RR_foot` |

The bridge's Gazebo-side topics are `/FL_foot_force` … `/RR_foot_force`,
type `gz.msgs.Wrench`. They are created by the `force_torque` sensors in
`gz_quadruped_hardware/xacro/foot_force_sensor.xacro` *[verified here]*. The
team's launch presumably bridges the same topics *[from team docs]*.

## 4. Feeding the OCS2 controller

### How the controller picks an estimator *[verified here, by reading source at 5434c58]*

`CtrlComponent::setupStateEstimate` reads the controller parameter
`estimator_type`:
- `ground_truth` → `GroundTruth`
- `linear_kalman` → `KalmanFilterEstimate`
- anything else → `FromOdomTopic`

These are compiled-in classes created with `std::make_unique`. **They are not
pluginlib plugins**, so a new estimator means a code change in the controller
(option B).

### Option A: `FromOdomTopic` with `twist_frame:=world` *[verified in the team workspace, REPORT.md Phase 4]*

`FromOdomTopic` subscribes to `/odom` (absolute name). Each control cycle it
copies:
- the pose quaternion → ZYX Euler angles → `rbd_state` angles
- `twist.angular` → `rbd_state` angular velocity, with no rotation
- `pose.position` → `rbd_state` position
- `twist.linear` → `rbd_state` linear velocity, with no rotation

In `StateEstimateBase::updateImu` the same angular-velocity slot holds the
**global (world-frame)** angular velocity, and the linear slot holds world
velocity. So `FromOdomTopic` needs both linear and angular twist in the world
frame. That is exactly what `twist_frame:=world` publishes: v_world and R·ω_body
*[verified here: unit test, plus a live check against ground truth with a
45° heading change; linear twist error 0.043 m/s against world-frame truth]*.

Steps:
1. Controller config: `estimator_type: "odom"` (any value other than the
   two above) under `ocs2_quadruped_controller: ros__parameters:` in
   go2_description's `config/gazebo.yaml`, or without editing that file through
   the spawner's `--param-file` with [`config/ocs2_from_odom.yaml`](../config/ocs2_from_odom.yaml)
   (`launch/go2_ocs2_headless.launch.py controller_params_file:=...`)
   *[verified in the team workspace: the controller logs "Using Odom Topic
   Based Estimator"]*.
2. Launch this node with `output_topic:=/odom twist_frame:=world` (the
   default `/state_estimation/odom` does not reach the controller).
3. If the planner needs `odom → base`, add `publish_tf:=true` (4.3).

*[verified in the team workspace, REPORT.md Phase 4 and Level 2]*: with the
default settings the robot stands and walks straight at 0.2 m/s, but falls on
the waypoint square. The best setting found, `orientation_source:=imu_full
imu_decimation:=2 sensor_qos_depth:=2`, completed 2 of 6 squares (the
built-in estimator completes them); read REPORT.md Level 2 Phase 2 before
switching. In Gazebo `imu_full` uses the true orientation.

Caveats (the first is *[untested]*):
- `FromOdomTopic` takes the **latest message** with no stamp or staleness
  check. If this node stops publishing, the controller keeps using the last
  state.
- Measured in this VM (REPORT.md, Task D) *[verified here]*: the Python node
  receives 95–99 % of the 1 kHz IMU stream but runs the filter on about 75 %
  of it, because about 23 % of IMU messages repeat the previous stamp
  (dt = 0) and are skipped. `/odom` arrives at about 710–750 Hz and holds one
  core at about 92 %, with stamp-to-publish latency p95 of about 45–48 ms.
  With `imu_decimation: 2`, latency p95 drops to 2–4 ms, but `/odom` falls to
  about 480 Hz, just under a 500 Hz controller loop *[from team docs: 500 Hz]*.
  Latency into the controller itself has not been measured.
- **Latency.** With the default 50-message sensor queues, `/odom` reaches the
  controller 30–57 ms after the IMU stamp (p50). `sensor_qos_depth:=2` drops
  stale samples instead and cuts it to 3–4 ms (p95 8 ms) *[verified in the
  team workspace, REPORT.md Level 2]*.
- **Mismatch inside the team stack.** The controller's own
  `KalmanFilterEstimate` publishes `/odom` with the twist in the **base**
  frame (REP 105, per the comment in `LinearKalmanFilter.cpp`). Something that
  republished that output into `FromOdomTopic` would feed it the wrong frame.
  With `estimator_type: linear_kalman` the controller publishes `/odom`
  itself, so do not also run this node on `/odom` then: two publishers would
  share one topic. Keep the default `output_topic` `/state_estimation/odom` for comparisons ("shadow mode",
`ESTIMATOR=shadow scripts/run_ocs2_experiment.sh`). On a 4-core machine pin
the simulation and this package to different cores (`SIM_CPUS=0-2
AUX_CPUS=3`): unpinned, the extra load made the controller stall and fall
in 4 of 4 waypoint runs even though it did not use this estimate *[verified
in the team workspace, REPORT.md Level 2 Phase 1]*.
- The filter's `odom` origin is under the base at start-up, with z = standing
  height above the feet. OCS2 receives that position directly.

### Scripted runs and shadow mode

Read the OCS2 results in [overview.md](overview.md#results-with-the-ocs2-controller) before relying on the closed loop of Option A. One scripted, recorded run with either estimator, scored against ground truth:

```bash
ESTIMATOR=builtin scripts/run_ocs2_experiment.sh waypoints ocs2_builtin_wp   # or ESTIMATOR=mine; scenarios stand, straight, waypoints
python3 tools/evaluate_run.py ~/state_estimation_runs/ocs2_builtin_wp ocs2_builtin_wp results --estimate-topic /odom --twist-frame base
python3 tools/evaluate_ocs2_waypoints.py ~/state_estimation_runs/ocs2_builtin_wp ocs2_builtin_wp results
```

Run alongside the controller's own estimator for comparison ("shadow mode": the controller keeps `linear_kalman`, this node publishes only `/state_estimation/odom`, no TF). On a 4-core machine pin the simulation and this package to separate cores, or the extra load destabilizes the controller ([REPORT.md](../REPORT.md), Level 2 Phase 1):

```bash
ESTIMATOR=shadow DECIMATION=1 SIM_CPUS=0-2 AUX_CPUS=3 scripts/run_ocs2_experiment.sh waypoints shadow_wp_1
python3 tools/evaluate_shadow_run.py ~/state_estimation_runs/shadow_wp_1 shadow_wp_1 results/level2 --replay-config config/state_estimation.yaml
```

### Option B: port the filter into the controller as a `StateEstimateBase` subclass *[untested, design only]*

What it would take, from reading `StateEstimateBase.h`:
- A C++ class, e.g. `ContactEkfEstimate : public StateEstimateBase`, that
  implements `vector_t update(const rclcpp::Time&, const rclcpp::Duration&)`.
- Inputs come from the base class: `updateJointStates()`, `updateImu()`
  (quaternion, local angular velocity and linear acceleration from the
  ros2_control IMU interfaces) and `updateContact()`. `updateContact()` uses
  the controller's `feet_force_threshold` parameter (4.0 N in `gazebo.yaml`,
  20.0 N in `robot_control.yaml` *[verified here]*; this package measured
  15 N as a good simulation threshold).
- Foot kinematics: the controller already has
  `PinocchioEndEffectorKinematics` (`ee_kinematics_`), which replaces
  `robot_model/forward_kinematics.py`.
- The math is `ekf_core.py`: a 27-state error-state EKF with dense 27×27
  matrices. It ports to Eigen almost line by line; the ROS-independent split
  makes that straightforward.
- Output: `updateAngular(zyx, ω_world)` and `updateLinear(p, v_world)`. Call
  `initPublishers()` and `publishMsgs()` to keep publishing `/odom` for
  logging.
- Registration: add a branch in `CtrlComponent::setupStateEstimate`, e.g.
  `estimator_type == "contact_ekf"`. This is a change to the team's
  controller (Aidan's code).

Trade-offs:
- For B: every IMU sample is used at the controller rate, with no transport
  latency, none of the roughly 6000 rclpy callbacks per second that saturate
  the Python node, and no second process.
- Against B: it needs a C++ port and its own tests, and tuning moves into the
  controller's config. The offline replay and evaluation tools here stay
  useful: record a bag and replay it through `ekf_core.py` to check the port
  sample by sample.

### 4.3 The `odom → base` transform

The team's planner takes `odom → base` from the controller's state estimate,
and the controller's `/odom` comes with no TF *[from team docs]*. In the
5434c58 sources, no estimator broadcasts TF *[verified here: no
`TransformBroadcaster` in `ocs2_quadruped_controller/src`]*. So:
- **Option A:** run this node with `publish_tf:=true`. It is then the single
  `odom → base` broadcaster.
- **Option B or `linear_kalman`:** something still has to broadcast TF from
  the controller's estimate, either a small odom-to-TF relay node or a
  broadcaster in the estimator. Never run two `odom → base` broadcasters.

## 5. Known limitations relevant to the team project

- The noise parameters are tuned to the simulator (REPORT.md, Phase 4): feet
  that do not slip, and low IMU noise. On sand, raise `foot_stance_walk`
  first; REPORT.md Task C has measurements on low-friction and uneven worlds.
- A 2–3 % speed under-read remains, from foot rolling (REPORT.md, Phase 4 and
  Task B).
- Yaw drifts by a few degrees per minute (yaw is unobservable), and more
  with turning at `imu_decimation: 2` (REPORT.md Phase 4).
- In the OCS2 loop through `FromOdomTopic` the robot stands and walks
  straight, but falls on the waypoint square with the defaults (roll and
  pitch from the filter alone). With `orientation_source:=imu_full` and
  `sensor_qos_depth:=2` it completed 2 of 6 squares; OCS2's own estimator
  copies the simulator's exact IMU orientation (REPORT.md Phase 4, Level 2).
- Shadow mode (REPORT.md Level 2 Phase 1): on the same runs, the built-in
  estimator under-reads distance by 12–20 %; this EKF reads within 1 %
  offline and within 4 % live.

## 6. Open questions for Aidan

1. Option A or option B? Is a C++ `StateEstimateBase` subclass plus a
   `setupStateEstimate` branch acceptable in your controller?
2. `FromOdomTopic` frames: this note reads its input as world-frame twist
   (linear and angular), and the controller's own Kalman filter publishes
   base-frame twist on the same topic name. Should `FromOdomTopic` rotate the
   input using the pose instead, so `/odom` stays REP 105 everywhere?
3. Should `FromOdomTopic` reject stale messages (stamp older than a few
   control periods)?
4. Who broadcasts `odom → base` in each configuration? Is this node with
   `publish_tf:=true` acceptable for option A?
5. Contact source: the controller's `feet_force_threshold` (4 N in sim
   config), this package's 15 N, or the gait schedule? The force signal has
   1–20 ms touchdown bounces.
6. *Answered by reading code [verified here, source only].* `KalmanFilterEstimate`
   (`linear_kalman`) does **not** share the frame bug in
   `unitree_guide_controller`'s estimator. It runs Pinocchio forward
   kinematics with the floating-base orientation and angular velocity set
   (`LinearKalmanFilter.cpp`, around lines 72–86), so the foot positions and
   velocities are world-aligned and include ω × r. It also adds `foot_radius_`
   to the foot height. The team's 20 % under-read therefore has another cause.
   Candidates worth checking on your side: the 4 N `feet_force_threshold`
   (this package found 15 N clean in simulation; very low thresholds chatter
   at 40–100 transitions/s), the process/measurement noise in the task file,
   and foot rolling (REPORT.md Task B). Can you record a bag with
   `estimator_type: linear_kalman` and `/ground_truth/odom`, so it can be
   scored with `tools/evaluate_run.py`?
7. Could the controller publish its own estimate in every mode (e.g.
   `/controller/odom`) so the two estimators can be compared on the same run?
