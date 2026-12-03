# Design

The `state_estimation` Python package: a ROS-independent contact-aided EKF for the Unitree Go2 (Bloesch et al. 2012), its evaluation, replay and test helpers, and thin ROS 2 nodes that convert messages and call the core. The robot model lives in the `robot_model/` subpackage.

## File Structure

```text
state_estimation/
├── __init__.py
├── bag_reader.py
├── bias_experiments.py
├── contact.py
├── drive_robot_node.py
├── ekf_core.py
├── evaluation.py
├── gait_commands.py
├── ground_truth.py
├── ground_truth_node.py
├── odometry_output.py
├── replay.py
├── ros_conversions.py
├── state_estimation_node.py
├── synthetic_data.py
├── waypoint_follower.py
├── waypoint_follower_node.py
├── robot_model/
└── design.md
```

Modules ending in `_node.py`, `ros_conversions.py` and `bag_reader.py` import ROS; every other module is ROS-independent. Everything that describes the robot rather than the filter (URDF loading, leg, joint and frame names, forward and inverse kinematics, the foot radius and rolling-contact geometry) is in [`robot_model/`](robot_model/design.md); the filter and the nodes import it, and it imports neither. `bias_experiments.py` holds the replay variants behind REPORT.md Task B. Extended derivations, evaluation methods and results are in the package [README](../README.md), [docs/](../docs/) and [REPORT](../REPORT.md); team integration is in [docs/team_integration.md](../docs/team_integration.md).

## Topics

### Classes

- [`DriveRobotNode`](#driverobotnode): Publish the active schedule segment as control inputs.
- [`GroundTruthDifferentiator`](#groundtruthdifferentiator): Keep the last three poses and emit central-difference samples.
- [`GroundTruthNode`](#groundtruthnode): Bridge Gazebo poses to nav_msgs/Odometry with finite-difference twist.
- [`StateEstimationNode`](#stateestimationnode): Wire ROS topics to the ROS-independent EKF functions.
- [`WaypointFollowerNode`](#waypointfollowernode): Walk a square of waypoints with proportional velocity commands.

### Structures

- [`OdometryLog`](#odometrylog): Odometry samples as arrays.
- [`RunLog`](#runlog): Everything recorded in one run.
- [`EkfNoise`](#ekfnoise): Noise and initial-uncertainty parameters (all standard deviations).
- [`EkfState`](#ekfstate): Nominal state plus error-state covariance.
- [`Trajectory`](#trajectory): Poses and body-frame twist on a common time base.
- [`ErrorSeries`](#errorseries): Per-sample errors on the ground-truth time base.
- [`CommandSegment`](#commandsegment): One constant-command stretch of a schedule.
- [`PoseSample`](#posesample): One world-frame pose.
- [`GroundTruthSample`](#groundtruthsample): Ground-truth pose and twist at one time.
- [`ReplayInputs`](#replayinputs): Per-IMU-sample filter inputs.
- [`SyntheticLog`](#syntheticlog): Ground truth and measurements for one synthetic run.
- [`FollowerGains`](#followergains): Waypoint-follower settings.

### Enumerations

- [`ControllerCommand`](#controllercommand): Set of named choices; see the cases below.
- [`Scenario`](#scenario): Set of named choices; see the cases below.
- [`TurnMode`](#turnmode): Set of named choices; see the cases below.
- [`TwistFrame`](#twistframe): Set of named choices; see the cases below.
- [`OrientationSource`](#orientationsource): Set of named choices; see the cases below.
- [`FollowerPhase`](#followerphase): Set of named choices; see the cases below.
- [`FollowerEvent`](#followerevent): Set of named choices; see the cases below.

### Functions

### StateEstimationNode.imu_callback

Processes an eligible IMU sample using the latest joint positions and foot-contact flags.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def imu_callback( self, message : Imu ) -> None:
```

#### Parameters

- `message` (`Imu`): Timestamped acceleration, angular velocity and orientation.

#### Returns

- `None`: Updates the node state and publishes odometry when a filter step completes.

#### Algorithmic Pseudocode

```text
if joint states or contact flags unavailable: return
increment eligible sample counter; if decimated: return
compute foot positions from latest joint angles
if state uninitialized: initialize state and timestamps; return
dt = current stamp - last IMU stamp
update last IMU stamp; if dt invalid: return
if any foot in stance: update last contact time
if no-contact hold active: rebuild state; publish; return
if rolling correction enabled: apply rolling foot motion
update EKF with IMU, leg kinematics and optional attitude measurement
publish odometry
```

#### Assumptions and Limitations

The current implementation uses the latest cached joint states, not synchronized measurements. Decimation drops samples rather than accumulating them. The no-contact hold assumes feet at ground height. These behaviors require further closed-loop validation.

### StateEstimationNode.publish_odometry

Publishes the state, timestamp, frame identifiers and covariance blocks.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def publish_odometry( self, imu_message : Imu, gyro : np.ndarray ) -> None:
```

#### Parameters

- `imu_message` (`Imu`): Source of the estimate timestamp.
- `gyro` (`np.ndarray`): Body-frame gyroscope measurement, rad/s, shape (3,).

#### Returns

- `None`: Publishes odometry and, if configured, the transform.

#### Algorithmic Pseudocode

```text
set stamp and frame identifiers
pose = position, quaternion(rotation)
twist = compute_twist(state, gyro, twist_frame)
copy position and attitude covariance blocks
copy velocity covariance in selected frame and gyro-noise variance
publish odometry; if TF enabled: publish transform
```

#### Assumptions and Limitations

The default child-frame twist follows the Odometry message contract. World-frame twist is a nonstandard compatibility option for FromOdomTopic. The published covariance currently omits cross-covariances and gyroscope-bias uncertainty; the attitude error is right-local. Do not treat it as a fully validated covariance interface for downstream fusion.


**[bag_reader.py](bag_reader.py)**

- `convert_odometry_messages_to_log(messages: list)` → `OdometryLog | None`: Convert a list of nav_msgs/Odometry messages to an OdometryLog sorted by stamp.
- `load_odometry_log(bag_path: str, topic: str)` → `OdometryLog | None`: Load one nav_msgs/Odometry topic of a rosbag2 directory.
- `load_run_log(bag_path: str, topics: dict | None = None)` → `RunLog`: Load a rosbag2 directory into a RunLog.
- `get_segment_intervals(run: RunLog)` → `list[tuple[str, float, float]]`: Get (name, start, end) per driver segment.

**[bias_experiments.py](bias_experiments.py)**

- `compute_hysteresis_contact_flags(magnitudes: np.ndarray, on_threshold: float, off_threshold: float)` → `np.ndarray`: Compute Schmitt-trigger contact flags: enter stance above on, leave below off.
- `compute_trimmed_contact_flags(flags: np.ndarray, times: np.ndarray, trim_start: float, trim_end: float)` → `np.ndarray`: Compute contact flags with the first and last part of each stance treated as swing.
- `compute_reconstructed_times(times: np.ndarray, step: float = PHYSICS_STEP, max_lead: float = 0.003)` → `np.ndarray`: Compute a rebuilt 1 kHz time base from quantized stamps.
- `run_replay_variant(inputs: ReplayInputs, noise: EkfNoise, contact_flags: np.ndarray | None = None, times: np.ndarray | None = None, foot_omega_rel_body: np.ndarray | None = None, foot_radius: float = FOOT_RADIUS, foot_force_threshold: float = 15.0, foot_force_timeout: float = 0.05, pitch_only: bool = False)` → `Trajectory`: Run the replay like replay.run_replay, with optional overrides.

**[contact.py](contact.py)**

- `compute_force_magnitude(force: np.ndarray)` → `float`: Compute the magnitude of a force vector.
- `is_foot_in_stance(force_magnitudes: np.ndarray, threshold: float)` → `np.ndarray`: Determine whether each foot is in stance by thresholding its force magnitude.
- `is_foot_force_stale(last_force_times: np.ndarray, now: float, timeout: float)` → `np.ndarray`: Determine whether each foot's force reading is missing or older than a timeout.

**[drive_robot_node.py](drive_robot_node.py)**

- `main(args = None)` → `None`: Create the driver and spin it until the schedule finishes.

**[ekf_core.py](ekf_core.py)**

- `compute_skew(vector: np.ndarray)` → `np.ndarray`: Compute the skew-symmetric matrix [w]x such that [w]x u = w x u.
- `compute_so3_exp(rotation_vector: np.ndarray)` → `np.ndarray`: Map a rotation vector to a rotation matrix (Rodrigues' formula).
- `compute_so3_log(rotation: np.ndarray)` → `np.ndarray`: Map a rotation matrix to its rotation vector (inverse of compute_so3_exp).
- `compute_orthonormalized_rotation(rotation: np.ndarray)` → `np.ndarray`: Project a nearly orthonormal matrix back onto SO(3).
- `compute_rotation_from_quaternion(quaternion_wxyz: np.ndarray)` → `np.ndarray`: Convert a unit quaternion (w, x, y, z) to a rotation matrix.
- `compute_quaternion_from_rotation(rotation: np.ndarray)` → `np.ndarray`: Convert a rotation matrix to a unit quaternion (w, x, y, z), w >= 0.
- `get_foot_slice(foot_index: int)` → `slice`: Get the error-state slice for one foot's position.
- `get_initial_state(rotation: np.ndarray, foot_positions_body: np.ndarray, noise: EkfNoise)` → `EkfState`: Build the initial state from the IMU orientation and leg kinematics.
- [`get_reinitialized_state(state: EkfState, rotation: np.ndarray, foot_positions_body: np.ndarray, noise: EkfNoise)`](#ekf_coreget_reinitialized_state) → `EkfState`: Rebuild the state from the IMU orientation and leg kinematics while no foot is in contact.
- `compute_process_jacobian(state: EkfState, accel_corrected: np.ndarray, gyro_corrected: np.ndarray, dt: float)` → `np.ndarray`: Linearize the discrete IMU propagation with respect to the error state.
- `compute_process_noise(contact_flags: np.ndarray, dt: float, noise: EkfNoise)` → `np.ndarray`: Compute the discrete process-noise covariance Q.
- `compute_predicted_covariance(covariance: np.ndarray, jacobian: np.ndarray, process_noise: np.ndarray)` → `np.ndarray`: Compute the predicted error-state covariance.
- `apply_imu_prediction(state: EkfState, accel_measured: np.ndarray, gyro_measured: np.ndarray, contact_flags: np.ndarray, dt: float, noise: EkfNoise)` → `EkfState`: Apply the IMU motion model: propagate the state with one IMU sample.
- `compute_rolled_foot_positions(foot_positions: np.ndarray, rotation: np.ndarray, foot_center_velocities_body: np.ndarray, contact_flags: np.ndarray, dt: float)` → `np.ndarray`: Compute the stance-foot positions after the foot spheres roll for one step.
- `apply_rolling_foot_motion(state: EkfState, foot_center_velocities_body: np.ndarray, contact_flags: np.ndarray, dt: float)` → `EkfState`: Apply the rolling-foot motion to the nominal stance-foot positions.
- `compute_predicted_foot_positions_body(state: EkfState)` → `np.ndarray`: Predict the forward-kinematics measurement from the state.
- `compute_measurement_jacobian(state: EkfState)` → `np.ndarray`: Linearize the foot-position measurement with respect to the error state.
- `compute_kinematics_residual(state: EkfState, foot_positions_body_measured: np.ndarray)` → `np.ndarray`: Compute the stacked foot-position residual.
- `compute_kalman_gain(covariance: np.ndarray, jacobian: np.ndarray, measurement_noise: np.ndarray)` → `np.ndarray`: Compute the Kalman gain.
- `compute_joseph_covariance(covariance: np.ndarray, gain: np.ndarray, jacobian: np.ndarray, measurement_noise: np.ndarray)` → `np.ndarray`: Compute the updated covariance in Joseph form.
- `update_state_with_error(state: EkfState, error: np.ndarray, covariance: np.ndarray)` → `EkfState`: Inject an estimated error-state correction into the nominal state.
- `update_state_with_kinematics(state: EkfState, foot_positions_body_measured: np.ndarray, noise: EkfNoise)` → `EkfState`: Correct the state with forward-kinematics foot positions (measurement update).
- `compute_tilt_residual(state: EkfState, rotation_measured: np.ndarray)` → `np.ndarray`: Compute the tilt residual: the measured minus the predicted world up direction in the base frame.
- `compute_tilt_jacobian(state: EkfState)` → `np.ndarray`: Linearize the tilt measurement with respect to the error state.
- `compute_orientation_residual(state: EkfState, rotation_measured: np.ndarray)` → `np.ndarray`: Compute the full orientation residual in the right (base-frame) error convention.
- `compute_orientation_jacobian()` → `np.ndarray`: Get the Jacobian of the full orientation measurement with respect to the error state.
- `update_state_with_measurement(state: EkfState, residual: np.ndarray, jacobian: np.ndarray, measurement_noise: np.ndarray)` → `EkfState`: Correct the state with one linearized measurement (generic EKF update, Joseph form).
- [`update_state_with_imu_orientation(state: EkfState, rotation_measured: np.ndarray, source: OrientationSource, noise: EkfNoise)`](#ekf_coreupdate_state_with_imu_orientation) → `EkfState`: Correct the state with the IMU's orientation output, as chosen by `source`.
- `update_state_estimate(state: EkfState, accel_measured: np.ndarray, gyro_measured: np.ndarray, foot_positions_body_measured: np.ndarray, contact_flags: np.ndarray, dt: float, noise: EkfNoise, rotation_measured: np.ndarray | None = None, orientation_source: OrientationSource = OrientationSource.FILTER)` → `EkfState`: Fold one IMU sample and one kinematics measurement (and, unless `FILTER`, the IMU orientation) into the state (one predict-correct cycle).
- `get_body_linear_velocity(state: EkfState)` → `np.ndarray`: Get the base linear velocity in the base frame.
- `get_body_angular_velocity(state: EkfState, gyro_measured: np.ndarray)` → `np.ndarray`: Get the bias-corrected angular velocity in the base frame.

**[evaluation.py](evaluation.py)**

- `build_trajectory(times: np.ndarray, positions: np.ndarray, quaternions_wxyz: np.ndarray, velocity_body: np.ndarray)` → `Trajectory`: Build a Trajectory from odometry-style arrays.
- `compute_euler_zyx(rotation: np.ndarray)` → `np.ndarray`: Compute (roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll).
- `compute_wrapped_angle(angle: np.ndarray)` → `np.ndarray`: Wrap angles to (-pi, pi].
- `compute_trajectory_at(traj: Trajectory, times: np.ndarray)` → `Trajectory`: Compute a trajectory sampled at given times.
- `compute_aligned_trajectory(estimate: Trajectory, truth: Trajectory, align_time: float)` → `Trajectory`: Align the estimate to the truth at one instant (translation + yaw only).
- `compute_error_series(estimate: Trajectory, truth: Trajectory, t_start: float, t_end: float)` → `ErrorSeries`: Align at t_start and compute errors on the truth samples in [t_start, t_end].
- `compute_path_length(times: np.ndarray, positions: np.ndarray, period: float = PATH_SAMPLE_PERIOD)` → `float`: Compute the horizontal path length, summed over samples spaced by `period`.
- `compute_metrics(errors: ErrorSeries)` → `dict`: Compute the summary metrics of an ErrorSeries.
- `get_evaluation_window(segments: list[tuple[str, float, float]], settle: float = 1.0)` → `tuple[float, float]`: Get the evaluation window from the driver's segments.

**[gait_commands.py](gait_commands.py)**

- `build_stand_up_segments()` → `list[CommandSegment]`: Build the segments that take the robot from Passive to FixedStand.
- `compute_ly_for_speed(speed: float)` → `float`: Compute the ly stick value for a forward speed command.
- `build_schedule(scenario: Scenario, speed: float = 0.2, side_length: float = 2.0, stand_time: float = 30.0, speed_scale: float = 1.0, turn_scale: float = 1.0, turn_mode: TurnMode = TurnMode.ARC, turn_rx: float = -1.0, ramp_time: float = 0.0, turn_angle_deg: float = 45.0)` → `list[CommandSegment]`: Build a named command schedule.
- `build_turn_segments(name: str, turn_time: float, ly: float, rx: float, ramp_time: float)` → `list[CommandSegment]`: Build one turn, optionally with stepped ramps in and out.
- `compute_schedule_duration(segments: list[CommandSegment])` → `float`: Compute the total schedule length.
- `get_command_at(segments: list[CommandSegment], elapsed: float)` → `tuple[CommandSegment | None, ControllerCommand]`: Get the active segment and the command value at a time.
- `has_joints_moved(joint_positions: np.ndarray, initial_joint_positions: np.ndarray, threshold: float)` → `bool`: Determine whether any joint has moved more than a threshold from its initial angle.

**[ground_truth.py](ground_truth.py)**

- `compute_composed_pose(parent_position: np.ndarray, parent_rotation: np.ndarray, child_position: np.ndarray, child_rotation: np.ndarray)` → `tuple[np.ndarray, np.ndarray]`: Compose a child pose given relative to its parent with the parent's world pose.
- `get_base_pose_from_entities(entities: dict, model_name: str = 'robot', link_name: str = BASE_LINK)` → `tuple[np.ndarray, np.ndarray] | None`: Get the base link's world pose out of a Gazebo Pose_V-like dictionary.
- `compute_central_difference_sample(previous: PoseSample, current: PoseSample, following: PoseSample)` → `GroundTruthSample`: Compute the ground-truth twist at the middle of three pose samples.

**[ground_truth_node.py](ground_truth_node.py)**

- `convert_pose_v_message_to_entities(message: Pose_V)` → `dict`: Convert a gz.msgs.Pose_V to a name -> (position, quaternion wxyz) dictionary.
- `main(args = None)` → `None`: Create the node and spin it.

**[odometry_output.py](odometry_output.py)**

- `compute_twist(state: EkfState, gyro_measured: np.ndarray, twist_frame: TwistFrame)` → `tuple[np.ndarray, np.ndarray]`: Compute the (linear, angular) velocity in the requested frame.
- `compute_linear_velocity_covariance(state: EkfState, twist_frame: TwistFrame)` → `np.ndarray`: Compute the 3x3 linear-velocity covariance in the requested frame.

**[replay.py](replay.py)**

- `get_latest_indices(sample_times: np.ndarray, query_times: np.ndarray)` → `np.ndarray`: Get the index of the latest sample at or before each query time.
- `build_replay_inputs(run, kinematics, t_end: float | None = None)` → `ReplayInputs`: Build per-IMU-sample inputs from a bag_reader.RunLog.
- `run_replay(inputs: ReplayInputs, noise: EkfNoise, foot_force_threshold: float = 15.0, foot_force_timeout: float = 0.05, assume_stance_without_force: bool = False, imu_decimation: int = 1, rolling_foot_radius: float = 0.0, no_contact_hold_time: float = 0.0, orientation_source: OrientationSource = OrientationSource.FILTER)` → `Trajectory`: Run the filter over precomputed inputs.

**[ros_conversions.py](ros_conversions.py)**

- `convert_stamp_to_seconds(message)` → `float`: Convert a message's header stamp to seconds.
- `convert_seconds_to_stamp(seconds: float)` → `Time`: Convert seconds to a builtin_interfaces/Time.
- `convert_imu_message_to_arrays(message: Imu)` → `tuple[np.ndarray, np.ndarray, np.ndarray]`: Convert an Imu message to arrays.
- `convert_joint_state_message_to_positions(message: JointState)` → `dict`: Convert a JointState message to a joint-name -> angle dictionary.
- `convert_joint_state_message_to_velocities(message: JointState)` → `dict`: Convert a JointState message to a joint-name -> angular rate dictionary.
- `convert_wrench_message_to_force(message: WrenchStamped)` → `np.ndarray`: Convert a WrenchStamped message to its force vector.
- `convert_odometry_message_to_planar_pose(message: Odometry)` → `tuple[float, np.ndarray, float]`: Convert an Odometry message to (stamp, position xy, yaw).

**[state_estimation_node.py](state_estimation_node.py)**

- `main(args = None)` → `None`: Create the node and spin it.

**[synthetic_data.py](synthetic_data.py)**

- `compute_rotation_from_euler_zyx(yaw: float, pitch: float, roll: float)` → `np.ndarray`: Compute R = Rz(yaw) Ry(pitch) Rx(roll).
- `compute_so3_log(rotation: np.ndarray)` → `np.ndarray`: Map a rotation matrix to its rotation vector.
- `compute_true_base_pose(t: float)` → `tuple[np.ndarray, np.ndarray, float]`: Compute the true base position, velocity, and yaw at time t.
- `compute_true_rotation(t: float)` → `np.ndarray`: Compute the true R_world_base at time t (small roll/pitch oscillation).
- `compute_nominal_foot_position(t: float, foot_index: int)` → `np.ndarray`: Compute where a foot should touch down if the base were at its pose at t.
- `is_synthetic_foot_in_stance(t: float, foot_index: int)` → `bool`: Determine whether a foot is in stance in the synthetic trot.
- `run_synthetic_trot(duration: float = 10.0, dt: float = 0.002, accel_bias: np.ndarray | None = None, gyro_bias: np.ndarray | None = None, accel_noise_std: float = 0.05, gyro_noise_std: float = 0.005, kinematics_noise_std: float = 0.005, seed: int = 0)` → `SyntheticLog`: Generate a synthetic trotting run with ground truth and measurements.
- `run_imu_dead_reckoning(log: SyntheticLog)` → `np.ndarray`: Integrate the IMU alone from the true initial state (baseline).

**[waypoint_follower.py](waypoint_follower.py)**

- `get_square_waypoints(side: float = 2.0)` → `np.ndarray`: Get the corners of a counter-clockwise square in the start frame, ending at the start.
- `compute_yaw_rotation(yaw: float)` → `np.ndarray`: Compute Rz(yaw) restricted to the plane.
- `compute_waypoint_in_feedback_frame(waypoint: np.ndarray, origin_xy: np.ndarray, origin_yaw: float)` → `np.ndarray`: Compute a start-frame waypoint's position in the feedback (odom/world) frame.
- `compute_body_velocity_command(position_xy: np.ndarray, yaw: float, target_xy: np.ndarray, gains: FollowerGains)` → `tuple[np.ndarray, float]`: Compute the body-frame velocity command toward a target.
- `compute_yaw_rate_command(yaw: float, target_yaw: float, gains: FollowerGains)` → `float`: Compute the heading-hold yaw-rate command.
- `compute_rx_from_yaw_rate(yaw_rate: float)` → `float`: Compute the rx stick value for a yaw-rate command.
- `compute_sticks_from_body_velocity(v_body: np.ndarray)` → `tuple[float, float]`: Compute the controller's (lx, ly) sticks for a body velocity.
- `compute_waypoint_errors(truth_xy_at_reach: np.ndarray, truth_origin_xy: np.ndarray, truth_origin_yaw: float, waypoints: np.ndarray)` → `np.ndarray`: Compute true reached positions in the start frame minus the waypoints.

**[waypoint_follower_node.py](waypoint_follower_node.py)**

- `main(args = None)` → `None`: Create the follower and spin it until the square is done.

### Subdirectories

- [`robot_model/`](robot_model/design.md): Go2 robot model: names, URDF loading, forward and inverse kinematics, rolling-contact geometry.

### Constants

**[bag_reader.py](bag_reader.py)**: `DEFAULT_TOPICS`, `MAX_OFFSET_SAMPLES`

**[bias_experiments.py](bias_experiments.py)**: `PHYSICS_STEP`, `PITCH_AXIS`

**[drive_robot_node.py](drive_robot_node.py)**: `PUBLISH_PERIOD_S`, `DISCOVERY_MARGIN_S`, `JOINT_MOTION_RAD`, `FIRST_COMMAND_TIMEOUT_S`, `DEFAULT_SCENARIO`, `DEFAULT_SPEED`, `DEFAULT_SIDE_LENGTH`, `DEFAULT_STAND_TIME`, `DEFAULT_SPEED_SCALE`, `DEFAULT_TURN_SCALE`, `DEFAULT_TURN_MODE`, `DEFAULT_TURN_RX`, `DEFAULT_RAMP_TIME`, `DEFAULT_TURN_ANGLE_DEG`, `COMMAND_QOS`, `SENSOR_QOS`

**[ekf_core.py](ekf_core.py)**: `GRAVITY_WORLD`, `IDX_P`, `IDX_V`, `IDX_TH`, `IDX_D`, `IDX_BA`, `IDX_BG`, `ERROR_DIM`

**[evaluation.py](evaluation.py)**: `PATH_SAMPLE_PERIOD`, `MIN_DISTANCE`, `MIN_SPEED`, `MOVING_SPEED`, `ENDPOINT_TOLERANCE`

**[gait_commands.py](gait_commands.py)**: `COMMAND_HOLD_S`, `MAX_FORWARD_SPEED`, `MAX_YAW_RATE`, `MAX_LATERAL_SPEED`, `SLOW_SPEED`, `QUARTER_TURN`

**[ground_truth.py](ground_truth.py)**: `WINDOW_SIZE`

**[ground_truth_node.py](ground_truth_node.py)**: `STATUS_PERIOD`, `DEFAULT_WORLD_NAME`, `DEFAULT_MODEL_NAME`, `DEFAULT_LINK_NAME`, `DEFAULT_WORLD_FRAME`, `DEFAULT_BASE_FRAME`, `DEFAULT_OUTPUT_TOPIC`, `GROUND_TRUTH_QOS`

**[replay.py](replay.py)**: `MAX_DT`, `MIN_QUATERNION_NORM`

**[ros_conversions.py](ros_conversions.py)**: `NANOSECONDS_PER_SECOND`

**[state_estimation_node.py](state_estimation_node.py)**: `MAX_DT`, `WARN_THROTTLE_S`, `MIN_QUATERNION_NORM`, `DEFAULT_URDF_PATH`, `DEFAULT_IMU_TOPIC`, `DEFAULT_JOINT_STATES_TOPIC`, `DEFAULT_FOOT_FORCE_TOPICS`, `DEFAULT_OUTPUT_TOPIC`, `DEFAULT_ODOM_FRAME`, `DEFAULT_BASE_FRAME`, `DEFAULT_FOOT_FORCE_THRESHOLD`, `DEFAULT_FOOT_FORCE_TIMEOUT`, `DEFAULT_ASSUME_STANCE_WITHOUT_FORCE`, `DEFAULT_IMU_DECIMATION`, `DEFAULT_PUBLISH_TF`, `DEFAULT_TWIST_FRAME`, `DEFAULT_ROLLING_FOOT_RADIUS`, `DEFAULT_NO_CONTACT_HOLD_TIME`, `DEFAULT_SENSOR_QOS_DEPTH`, `DEFAULT_ORIENTATION_SOURCE`, `ODOMETRY_QOS`

**[synthetic_data.py](synthetic_data.py)**: `NOMINAL_FOOT_OFFSETS_XY`, `TROT_PAIR_A`, `GAIT_PERIOD`, `SWING_HEIGHT`, `DEFAULT_ACCEL_BIAS`, `DEFAULT_GYRO_BIAS`

**[waypoint_follower_node.py](waypoint_follower_node.py)**: `PUBLISH_PERIOD_S`, `EVENT_SUBSCRIBER_WAIT_S`, `FINAL_ZERO_COMMANDS`, `DEFAULT_FEEDBACK_TOPIC`, `DEFAULT_SIDE_LENGTH`, `DEFAULT_GAIN`, `DEFAULT_MAX_SPEED`, `DEFAULT_MIN_SPEED`, `DEFAULT_TOLERANCE`, `DEFAULT_YAW_GAIN`, `DEFAULT_MAX_YAW_RATE`, `DEFAULT_DWELL_S`, `DEFAULT_WAYPOINT_TIMEOUT_S`, `COMMAND_QOS`, `FEEDBACK_QOS`

## Classes

### DriveRobotNode

Publish the active schedule segment as control inputs.

**File:** [drive_robot_node.py](drive_robot_node.py)

#### Initializers

- `__init__(self)`: Declare parameters, build the schedule, and create the publishers and timer.

#### Instance Attributes

Name-mangled (`self.__name`); not enforced privacy.
- `__segments`
- `__start_time`
- `__subscribed_time`
- `__initial_joints`
- `__has_joints_moved`
- `__last_segment_name`
- `__is_done`
- `__joint_states_subscription`
- `__control_input_publisher`
- `__segment_publisher`
- `__command_timer`

#### Instance Methods

- `is_done(self)` → `bool`: Determine whether the schedule has finished (or the driver gave up).
- `joint_states_callback(self, message: JointState)` → `None`: Record the initial joint angles and detect the first leg motion.
- `command_timer_callback(self)` → `None`: Publish the command for the current schedule time.

#### Private Methods

- `__start_schedule_when_ready(self, now: float)` → `None`: Wait for the controller, confirm the first transition, then start the schedule clock.

### GroundTruthDifferentiator

Keep the last three poses and emit central-difference samples.

**File:** [ground_truth.py](ground_truth.py)

#### Initializers

- `__init__(self, min_dt: float = 1e-06, max_gap: float = 0.2)`: Create an empty three-sample window.

#### Instance Attributes

Name-mangled (`self.__name`); not enforced privacy.
- `__window`
- `__min_dt`
- `__max_gap`

#### Instance Methods

- `update_with_pose(self, sample: PoseSample)` → `GroundTruthSample | None`: Add a pose and return the sample for the middle pose once three are available.

### GroundTruthNode

Bridge Gazebo poses to nav_msgs/Odometry with finite-difference twist.

**File:** [ground_truth_node.py](ground_truth_node.py)

#### Initializers

- `__init__(self)`: Declare parameters, subscribe to the Gazebo pose stream, and create the publisher.

#### Instance Attributes

Name-mangled (`self.__name`); not enforced privacy.
- `__model_name`
- `__link_name`
- `__world_frame`
- `__base_frame`
- `__differentiator`
- `__received_count`
- `__odometry_publisher`
- `__gz_node`
- `__status_timer`

#### Instance Methods

- `status_timer_callback(self)` → `None`: Warn while no pose for the robot model has arrived.
- `pose_v_callback(self, message: Pose_V)` → `None`: Differentiate the robot's base pose and publish the ground-truth sample.
- `publish_odometry(self, sample: GroundTruthSample)` → `None`: Publish one ground-truth sample as nav_msgs/Odometry.

### StateEstimationNode

Wire ROS topics to the ROS-independent EKF functions.

**Declaration:** `class StateEstimationNode( Node )`

**File:** [state_estimation_node.py](state_estimation_node.py)

**Inherits from:** `Node`

#### Initializers

- `__init__(self)`: Declare parameters, load the kinematics, and create subscriptions and publishers.

#### Private Properties

Name-mangled (`self.__name`); not enforced privacy.
- `__odom_frame`: `str`: Parent frame of the estimated pose.
- `__base_frame`: `str`: Robot base frame.
- `__foot_force_threshold`: `float`: Stance threshold, N.
- `__foot_force_timeout`: `float`: Maximum accepted force-sample age, s.
- `__assume_stance_without_force`: `bool`: Whether missing forces imply all feet in stance.
- `__imu_decimation`: `int`: Process every Nth eligible IMU sample.
- `__publish_tf`: `bool`: Whether to broadcast the estimated transform.
- `__twist_frame`: `TwistFrame`: Output velocity convention.
- `__rolling_foot_radius`: `float`: Rolling-contact sphere radius, m.
- `__no_contact_hold_time`: `float`: No-contact interval before hold, s.
- `__orientation_source`: `OrientationSource`: Attitude measurement policy.
- `__noise`: `EkfNoise`: Filter noise parameters.
- `__kinematics`: `LegKinematicsModel`: Pinocchio leg model.
- `__state`: `EkfState | None`: Current filter estimate.
- `__last_imu_time`: `float | None`: Previous processed IMU timestamp, s.
- `__last_contact_time`: `float | None`: Most recent detected stance timestamp, s.
- `__joint_positions`: `dict | None`: Latest joint angles indexed by name.
- `__joint_velocities`: `dict`: Latest joint angular velocities indexed by name.
- `__contact_flags`: `np.ndarray`: Latest stance flags.
- `__force_magnitudes`: `np.ndarray`: Latest force magnitudes, N.
- `__last_force_times`: `np.ndarray`: Latest force timestamps, s.
- `__imu_count`: `int`: Eligible IMU sample counter.
- `__imu_subscription`: ROS 2 IMU subscription.
- `__joint_states_subscription`: ROS 2 joint-state subscription.
- `__foot_force_subscriptions`: ROS 2 per-foot force subscriptions.
- `__odometry_publisher`: ROS 2 odometry publisher.
- `__transform_broadcaster`: Optional TF broadcaster.

#### Public Methods

- `joint_states_callback(self, message: JointState)` → `None`: Store the latest joint angles and rates.
- `foot_force_callback(self, message: WrenchStamped, foot_index: int)` → `None`: Store one foot's force magnitude and stamp, and refresh the contact flags.
- [`imu_callback(self, message: Imu)`](#stateestimationnodeimu_callback) → `None`: Process an eligible IMU sample and publish the estimate.
- [`publish_odometry(self, imu_message: Imu, gyro: np.ndarray)`](#stateestimationnodepublish_odometry) → `None`: Publish the estimate and optional transform.
- `publish_transform(self, odom: Odometry)` → `None`: Broadcast odom_frame -> base_frame from the estimate's pose.

#### Private Methods

- `__has_received_joint_states(self)` → `bool`: Determine whether a joint state has arrived.
- `__get_contact_flags(self, stamp: float)` → `np.ndarray | None`: Get the contact flags for an IMU stamp, applying the missing-force policy.

### WaypointFollowerNode

Walk a square of waypoints with proportional velocity commands.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

#### Initializers

- `__init__(self)`: Declare parameters and create the subscription, publishers and timer.

#### Instance Attributes

Name-mangled (`self.__name`); not enforced privacy.
- `__feedback_topic`
- `__waypoints`
- `__gains`
- `__dwell_s`
- `__waypoint_timeout_s`
- `__pose`
- `__origin`
- `__index`
- `__phase`
- `__phase_start`
- `__is_done`
- `__feedback_subscription`
- `__control_input_publisher`
- `__events_publisher`
- `__control_timer`

#### Instance Methods

- `is_done(self)` → `bool`: Determine whether every corner has been visited.
- `feedback_callback(self, message: Odometry)` → `None`: Store the latest planar pose from the feedback source.
- `publish_event(self, event: FollowerEvent, **fields)` → `None`: Publish one follower event as JSON (and log it).
- `publish_sticks(self, lx: float = 0.0, ly: float = 0.0, rx: float = 0.0)` → `None`: Publish one control input with the given stick values and no FSM command.
- `control_timer_callback(self)` → `None`: Advance the follower state machine and publish the velocity command.

#### Private Methods

- `__fix_origin_when_recorded(self, stamp: float, xy: np.ndarray, yaw: float)` → `None`: Fix the start frame once a recorder listens to the events (or after a wait).
- `__advance_waypoint(self, stamp: float)` → `None`: Move on to the next corner, or finish after the last one.

## Structures

### OdometryLog

Odometry samples as arrays.

**File:** [bag_reader.py](bag_reader.py)

#### Properties

- `times` (`np.ndarray`)
- `positions` (`np.ndarray`)
- `quaternions_wxyz` (`np.ndarray`)
- `linear_twist` (`np.ndarray`)
- `angular_twist` (`np.ndarray`)

### RunLog

Everything recorded in one run.

**File:** [bag_reader.py](bag_reader.py)

#### Properties

- `imu_times` (`np.ndarray`)
- `imu_quaternions_wxyz` (`np.ndarray`)
- `imu_accel` (`np.ndarray`)
- `imu_gyro` (`np.ndarray`)
- `joint_times` (`np.ndarray`)
- `joint_names` (`list`)
- `joint_positions` (`np.ndarray`)
- `force_times` (`list`)
- `force_vectors` (`list`)
- `joint_velocities` (`np.ndarray | None`) = `None`
- `estimate` (`OdometryLog | None`) = `None`
- `ground_truth` (`OdometryLog | None`) = `None`
- `segments` (`list`) = `field(default_factory=list)`

### EkfNoise

Noise and initial-uncertainty parameters (all standard deviations).

**File:** [ekf_core.py](ekf_core.py)

#### Properties

- `accel_noise` (`float`) = `0.1`
- `gyro_noise` (`float`) = `0.01`
- `accel_bias_walk` (`float`) = `0.001`
- `gyro_bias_walk` (`float`) = `0.0001`
- `foot_stance_walk` (`float`) = `0.01`
- `foot_swing_walk` (`float`) = `100.0`
- `position_walk` (`float`) = `0.0001`
- `kinematics_noise` (`float`) = `0.01`
- `orientation_noise` (`float`) = `0.01`: IMU orientation measurement noise, rad per axis (`OrientationSource.IMU_TILT`, `IMU_FULL`)
- `init_position` (`float`) = `0.01`
- `init_velocity` (`float`) = `0.1`
- `init_roll_pitch` (`float`) = `0.1`
- `init_yaw` (`float`) = `0.01`
- `init_foot` (`float`) = `0.02`
- `init_accel_bias` (`float`) = `0.1`
- `init_gyro_bias` (`float`) = `0.01`

### EkfState

Nominal state plus error-state covariance.

**File:** [ekf_core.py](ekf_core.py)

#### Properties

- `position` (`np.ndarray`)
- `velocity` (`np.ndarray`)
- `rotation` (`np.ndarray`)
- `foot_positions` (`np.ndarray`)
- `accel_bias` (`np.ndarray`)
- `gyro_bias` (`np.ndarray`)
- `covariance` (`np.ndarray`)

### Trajectory

Poses and body-frame twist on a common time base.

**File:** [evaluation.py](evaluation.py)

#### Properties

- `times` (`np.ndarray`)
- `positions` (`np.ndarray`)
- `rotations` (`np.ndarray`)
- `velocity_body` (`np.ndarray`)

### ErrorSeries

Per-sample errors on the ground-truth time base.

**File:** [evaluation.py](evaluation.py)

#### Properties

- `times` (`np.ndarray`)
- `position_error` (`np.ndarray`)
- `velocity_error_body` (`np.ndarray`)
- `euler_error` (`np.ndarray`)
- `truth` (`Trajectory`)
- `estimate` (`Trajectory`)

### CommandSegment

One constant-command stretch of a schedule.

**File:** [gait_commands.py](gait_commands.py)

#### Properties

- `name` (`str`)
- `duration` (`float`)
- `command` (`ControllerCommand`) = `ControllerCommand.NONE`
- `lx` (`float`) = `0.0`
- `ly` (`float`) = `0.0`
- `rx` (`float`) = `0.0`

### PoseSample

One world-frame pose.

**File:** [ground_truth.py](ground_truth.py)

#### Properties

- `time` (`float`)
- `position` (`np.ndarray`)
- `rotation` (`np.ndarray`)

### GroundTruthSample

Ground-truth pose and twist at one time.

**File:** [ground_truth.py](ground_truth.py)

#### Properties

- `time` (`float`)
- `position` (`np.ndarray`)
- `rotation` (`np.ndarray`)
- `velocity_world` (`np.ndarray`)
- `velocity_body` (`np.ndarray`)
- `angular_velocity_body` (`np.ndarray`)

### ReplayInputs

Per-IMU-sample filter inputs.

**File:** [replay.py](replay.py)

#### Properties

- `times` (`np.ndarray`)
- `accel` (`np.ndarray`)
- `gyro` (`np.ndarray`)
- `quaternions_wxyz` (`np.ndarray`)
- `foot_positions_body` (`np.ndarray`)
- `force_magnitudes` (`np.ndarray`)
- `force_age` (`np.ndarray`)
- `joints_available` (`np.ndarray`)
- `foot_angular_velocities_body` (`np.ndarray | None`) = `None`

### SyntheticLog

Ground truth and measurements for one synthetic run.

**File:** [synthetic_data.py](synthetic_data.py)

#### Properties

- `times` (`np.ndarray`)
- `positions` (`np.ndarray`)
- `velocities` (`np.ndarray`)
- `rotations` (`np.ndarray`)
- `foot_positions_world` (`np.ndarray`)
- `contact_flags` (`np.ndarray`)
- `accel_measured` (`np.ndarray`)
- `gyro_measured` (`np.ndarray`)
- `foot_positions_body_measured` (`np.ndarray`)

### FollowerGains

Waypoint-follower settings.

**File:** [waypoint_follower.py](waypoint_follower.py)

#### Properties

- `gain` (`float`) = `0.8`
- `max_speed` (`float`) = `0.2`
- `min_speed` (`float`) = `0.05`
- `tolerance` (`float`) = `0.05`
- `yaw_gain` (`float`) = `1.0`
- `max_yaw_rate` (`float`) = `0.15`

## Enumerations

### ControllerCommand

**File:** [gait_commands.py](gait_commands.py)

#### Cases

- `NONE` = `0`: no transition
- `PASSIVE` = `1`: any state -> Passive
- `DOWN_OR_STAND` = `2`: Passive -> FixedDown, FixedDown -> FixedStand, FixedStand -> FixedDown, Trotting -> FixedStand
- `TROT` = `4`: FixedStand -> Trotting

### Scenario

**File:** [gait_commands.py](gait_commands.py)

#### Cases

- `STAND` = `'stand'`: stand still for stand_time
- `STAND_TROT` = `'stand_trot'`: stand up and enter Trotting, then end (hand-over to a closed-loop tool)
- `TROT_TEST` = `'trot_test'`: stand, trot in place, walk briefly
- `STRAIGHT` = `'straight'`: walk forward side_length
- `TURN_TEST` = `'turn_test'`: forward, one arc turn of turn_angle_deg, forward
- `BOX` = `'box'`: square at constant heading: forward, strafe left, backward, strafe right
- `SQUARE` = `'square'`: four sides with 90 degree left turns

### TurnMode

**File:** [gait_commands.py](gait_commands.py)

#### Cases

- `ARC` = `'arc'`: keep walking forward while turning (radius about v / w)
- `IN_PLACE` = `'in_place'`: stop and turn on the spot

### TwistFrame

**File:** [odometry_output.py](odometry_output.py)

#### Cases

- `BASE` = `'base'`: REP 105: twist in the child (base) frame
- `WORLD` = `'world'`: twist in the odom/world frame, for the OCS2 controller's FromOdomTopic

### OrientationSource

**File:** [ekf_core.py](ekf_core.py)

#### Cases

- `FILTER` = `'filter'`: gyro integration corrected by the leg kinematics only; the IMU orientation is used at start-up and in the no-contact hold (default)
- `IMU_TILT` = `'imu_tilt'`: also a measurement update with the IMU's roll and pitch (the gravity direction); heading stays the filter's
- `IMU_FULL` = `'imu_full'`: also a measurement update with the IMU's full orientation, heading included

### FollowerPhase

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

#### Cases

- `MOVE` = `'move'`: walking toward the current corner
- `DWELL` = `'dwell'`: at the corner, holding a zero command

### FollowerEvent

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

#### Cases

- `START` = `'start'`: origin fixed, waypoints published
- `REACHED` = `'reached'`: corner within tolerance (per feedback)
- `DWELL_DONE` = `'dwell_done'`: end of the hold at a corner
- `TIMEOUT` = `'timeout'`: corner not reached in time
- `DONE` = `'done'`: all corners visited

## Functions

### ekf_core.get_initial_state

Builds the initial filter state from the IMU orientation and the first forward-kinematics foot positions.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def get_initial_state( rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
```

#### Parameters

- `rotation` (`np.ndarray`): Initial $R_{wb}$ from the IMU, shape (3, 3).
- `foot_positions_body` (`np.ndarray`): Foot positions $s_i$ in the base frame, shape (4, 3), rows FL, FR, RL, RR.
- `noise` (`EkfNoise`): Supplies the initial standard deviations.

#### Returns

- `EkfState`: Position under the base at the mean foot height, zero velocity and biases, orthonormalized rotation, diagonal covariance.

#### Mathematical Formulation

$$
o_i = R\,s_i
$$

$$
p = \begin{bmatrix} 0 & 0 & -\tfrac{1}{4}\sum_i o_{i,z} \end{bmatrix}^\top
$$

$$
d_i = p + o_i
$$

$$
P_0 = \operatorname{diag}\left(\sigma_p^2 I_3,\ \sigma_v^2 I_3,\ \sigma_{rp}^2, \sigma_{rp}^2, \sigma_\psi^2,\ \sigma_d^2 I_{12},\ \sigma_{b_a}^2 I_3,\ \sigma_{b_g}^2 I_3\right)
$$

#### Mathematical Pseudocode

```text
offsets_world = foot_positions_body @ R^T
position = [0, 0, -mean(offsets_world[:, z])]
foot_positions = position + offsets_world

std = [init_position x3, init_velocity x3, init_roll_pitch x2, init_yaw, init_foot x12, init_accel_bias x3, init_gyro_bias x3]

return EkfState(position, 0, orthonormalized(R), foot_positions, 0, 0, diag(std^2))
```


### ekf_core.get_reinitialized_state

Rebuilds the state from the IMU orientation and the leg kinematics, for use while no foot has been in contact for longer than `no_contact_hold_time`.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def get_reinitialized_state( state : EkfState, rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Current state; its horizontal position and biases are kept.
- `rotation` (`np.ndarray`): $R$ from the IMU orientation, shape (3, 3).
- `foot_positions_body` (`np.ndarray`): $s_i$, forward-kinematics foot positions, base frame, shape (4, 3).
- `noise` (`EkfNoise`): Supplies the initial standard deviations.

#### Returns

- `EkfState`: The `get_initial_state` state shifted to the current $(p_x, p_y)$, with $b_a$ and $b_g$ kept and the covariance reset to the initial covariance $P_0$.

#### Mathematical Formulation

$$
x_0 = \text{get\_initial\_state}(R, s, \text{noise})
$$

$$
\delta = (p_x, p_y, 0)
$$

$$
p = p_0 + \delta
$$

$$
d_i = d_{0,i} + \delta
$$

#### Assumptions and Limitations

- With no stance foot nothing observes velocity, and IMU-only integration drifts with the accelerometer bias (about 0.1 m/s² in simulation: 6 m of height error in 12 s with the robot lying in OCS2's passive mode, REPORT.md Phase 4). OCS2 stands up with the estimate, so the hold matters with `FromOdomTopic`.
- Assumes the feet are at ground height. A robot lying on its belly with limp legs reads a few centimetres low (0.048 m against a true 0.068 m).
- A brief flight phase shorter than the hold time is unaffected.
- The covariance reset also resets the bias uncertainty, so the bias estimates re-converge after the robot stands up.

### ekf_core.update_state_with_imu_orientation

Corrects the state with the IMU's own orientation output (the Go2 IMU's onboard filter; in Gazebo, the true orientation), as an EKF measurement update rather than by overwriting the state.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def update_state_with_imu_orientation( state             : EkfState,
                                       rotation_measured : np.ndarray,
                                       source            : OrientationSource,
                                       noise             : EkfNoise ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Predicted (or kinematics-corrected) state.
- `rotation_measured` (`np.ndarray`): $R_m$, the IMU orientation as $R_{wb}$, shape (3, 3). Its world frame is the filter's world frame, because the filter starts from the IMU orientation.
- `source` (`OrientationSource`): `FILTER` (no update), `IMU_TILT` or `IMU_FULL`.
- `noise` (`EkfNoise`): Supplies $\sigma_R$ = `orientation_noise`, rad per axis.

#### Returns

- `EkfState`: The corrected state (unchanged for `FILTER`).

#### Mathematical Formulation

The error convention is $R = \hat{R}\,\mathrm{Exp}(\delta\theta)$. For `IMU_TILT` the measurement is the world up direction in the base frame, which does not depend on the heading:

$$
u = R^\top e_z
$$

$$
r = R_m^\top e_z - \hat{R}^\top e_z
$$

$$
H_{\theta} = [\hat{R}^\top e_z]_\times
$$

$H_\theta$ has rank 2: a rotation about $u$ is a change of heading and is not observed. For `IMU_FULL`:

$$
r = \mathrm{Log}(\hat{R}^\top R_m)
$$

$$
H_{\theta} = I_3
$$

Both use the generic update with $N = \sigma_R^2 I_3$ (all other columns of $H$ are zero):

$$
K = P H^\top (H P H^\top + N)^{-1}
$$

$$
\delta x = K r
$$

$$
P^+ = (I - K H) P (I - K H)^\top + K N K^\top
$$

#### Assumptions and Limitations

- A measurement update, not an overwrite, so the covariance stays consistent: the attitude correction also corrects the velocity, position and gyro bias through their correlations, and the published orientation covariance stays meaningful. Overwriting $R$ (what the controller's `linear_kalman` does) would leave $P$ claiming an attitude uncertainty the state no longer has, and would make the velocity and bias estimates inconsistent with the attitude.
- Applied at every processed IMU sample, with errors treated as independent from sample to sample. A real onboard-filter output is correlated over time, so on hardware raise `orientation_noise` (the 0.01 rad default suits simulation).
- **In Gazebo the IMU orientation is the true orientation** (checked against ground truth: within 0.06°, REPORT.md Level 2 Phase 1), so simulated results with `IMU_TILT` or `IMU_FULL` are optimistic. On the Go2 it is the IMU's onboard attitude filter: a legitimate measurement, but with its own errors, and its heading drifts or follows the magnetometer.
- `IMU_FULL` assumes the IMU's heading reference is the filter's (true at start-up, since the filter initializes from it).

### ekf_core.apply_imu_prediction

Applies the IMU motion model: propagates the nominal state and the error-state covariance by one IMU sample.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def apply_imu_prediction( state          : EkfState,
                          accel_measured : np.ndarray,
                          gyro_measured  : np.ndarray,
                          contact_flags  : np.ndarray,
                          dt             : float,
                          noise          : EkfNoise ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): State at time $k$.
- `accel_measured` (`np.ndarray`): Specific force $a_m$, body frame, m/s², shape (3,).
- `gyro_measured` (`np.ndarray`): Angular rate $\omega_m$, body frame, rad/s, shape (3,).
- `contact_flags` (`np.ndarray`): Stance flags, bool, shape (4,).
- `dt` (`float`): Time step, s.
- `noise` (`EkfNoise`): Noise parameters.

#### Returns

- `EkfState`: Predicted state at time $k+1$ (feet and biases unchanged; covariance symmetrized).

#### Mathematical Formulation

**Nominal state**

$$
\hat a = a_m - b_a
$$

$$
\hat\omega = \omega_m - b_g
$$

$$
a_w = R\,\hat a + g
$$

$$
p' = p + v\,\Delta t + \tfrac{1}{2} a_w \Delta t^2
$$

$$
v' = v + a_w \Delta t
$$

$$
R' = R\,\operatorname{Exp}(\hat\omega\,\Delta t)
$$

**Covariance**

$$
P' = F P F^\top + Q
$$

- $F$: `compute_process_jacobian`; $Q$: `compute_process_noise`, with $\sigma_{foot} = $ `foot_stance_walk` for stance feet and `foot_swing_walk` for swing feet.

#### Mathematical Pseudocode

```text
accel_corrected = a_m - b_a
gyro_corrected = w_m - b_g
accel_world = R @ accel_corrected + g

F = compute_process_jacobian(state, accel_corrected, gyro_corrected, dt)
Q = compute_process_noise(contact_flags, dt, noise)
P' = (F P F^T + Q + (F P F^T + Q)^T) / 2

return state with p' = p + v dt + 0.5 accel_world dt^2, v' = v + accel_world dt, R' = R Exp(gyro_corrected dt), P'
```

### ekf_core.apply_rolling_foot_motion

Moves the nominal stance-foot positions by the rolling velocity of the foot spheres for one step.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def apply_rolling_foot_motion( state                       : EkfState,
                               foot_center_velocities_body : np.ndarray,
                               contact_flags               : np.ndarray,
                               dt                          : float ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Current state.
- `foot_center_velocities_body` (`np.ndarray`): Rolling foot-sphere centre velocities $v_{c,i}$, base axes, m/s, shape (4, 3); from [`rolling_contact.compute_rolling_foot_center_velocities_body`](robot_model/design.md#rolling_contactcompute_rolling_foot_center_velocities_body).
- `contact_flags` (`np.ndarray`): `True` for stance feet, shape (4,).
- `dt` (`float`): Time step, s.

#### Returns

- `EkfState`: The same state with each stance foot moved; covariance unchanged.

#### Mathematical Formulation

The filter models a stance foot as fixed in the world, but the kinematics measure the centre of the foot sphere, which moves when the sphere rolls. Before each prediction:

$$
d_i^{+} = d_i + R \, v_{c,i} \, \Delta t \quad \text{(stance feet)}
$$

$$
d_i^{+} = d_i \quad \text{(swing feet)}
$$

#### Mathematical Pseudocode

```text
d' = compute_rolled_foot_positions(d, R, v_c, contact, dt)
return state with d replaced by d'
```

#### Assumptions and Limitations

- Only the nominal state changes; the process Jacobian and noise do not model the term, so the filter does not know the foot moves (REPORT.md, Task B: this is a candidate cause of the larger yaw error in some runs).

### ekf_core.compute_kalman_gain

Computes the Kalman gain of the kinematics measurement.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_kalman_gain( covariance : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `covariance` (`np.ndarray`): Predicted covariance $P$, shape (27, 27).
- `jacobian` (`np.ndarray`): Measurement Jacobian $H$, shape (12, 27).
- `measurement_noise` (`np.ndarray`): $N$, shape (12, 12).

#### Returns

- `np.ndarray`: $K$, shape (27, 12).

#### Mathematical Formulation

$$
S = H P H^\top + N
$$

$$
K = P H^\top S^{-1}
$$

#### Mathematical Pseudocode

```text
S = H P H^T + N
return P H^T inverse(S)
```

#### Assumptions and Limitations

- Uses the explicit inverse; the solver form `solve(S, H P)^T` is the robust alternative. On the synthetic trot the two agree to about 1e-13.

### ekf_core.update_state_with_kinematics

Folds the forward-kinematics foot positions into the predicted state (measurement update).

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def update_state_with_kinematics( state : EkfState, foot_positions_body_measured : np.ndarray, noise : EkfNoise ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Predicted state.
- `foot_positions_body_measured` (`np.ndarray`): Measured $s_i$, base frame, m, shape (4, 3).
- `noise` (`EkfNoise`): Supplies `kinematics_noise`.

#### Returns

- `EkfState`: Corrected state.

#### Mathematical Formulation

**Measurement model** (rotation error on the right, $R = \hat R\,\operatorname{Exp}(\delta\theta)$)

$$
s_i = R^\top (d_i - p)
$$

$$
\delta s_i = -R^\top \delta p + [\hat s_i]_\times \delta\theta + R^\top \delta d_i
$$

**Update**

$$
r = s_{meas} - \hat s
$$

$$
\delta x = K r
$$

$$
P^+ = (I - K H) P (I - K H)^\top + K N K^\top
$$

with $N = \sigma_{kin}^2 I_{12}$; $\delta x$ is injected by `update_state_with_error` ($p \mathrel{+}= \delta p$, $R \leftarrow R\,\operatorname{Exp}(\delta\theta)$, ...).

#### Mathematical Pseudocode

```text
r = vec(s_meas - R^T (d - p))
H = compute_measurement_jacobian(state)
N = kinematics_noise^2 I_12

K = compute_kalman_gain(P, H, N)
dx = K r
P+ = (I - K H) P (I - K H)^T + K N K^T

return update_state_with_error(state, dx, P+)
```

### ground_truth.compute_central_difference_sample

Computes the ground-truth velocities at the middle of three consecutive simulator poses.

**File:** [ground_truth.py](ground_truth.py)

**Declaration:**

```python
def compute_central_difference_sample( previous : PoseSample, current : PoseSample, following : PoseSample ) -> GroundTruthSample:
```

#### Parameters

- `previous` (`PoseSample`): Sample $k-1$.
- `current` (`PoseSample`): Sample $k$.
- `following` (`PoseSample`): Sample $k+1$.

#### Returns

- `GroundTruthSample`: Pose of sample $k$ with world and base-frame linear velocity and base-frame angular velocity.

#### Mathematical Formulation

$$
\Delta t = t_{k+1} - t_{k-1}
$$

$$
v_w = \frac{p_{k+1} - p_{k-1}}{\Delta t}
$$

$$
\omega_b \approx \frac{\operatorname{Log}(R_{k-1}^\top R_{k+1})}{\Delta t}
$$

$$
v_b = R_k^\top v_w
$$

#### Mathematical Pseudocode

```text
dt = t_next - t_prev
velocity_world = (p_next - p_prev) / dt
angular_velocity_body = Log(R_prev^T R_next) / dt

return sample at t_k with velocity_world, R_k^T velocity_world, angular_velocity_body
```

### evaluation.compute_aligned_trajectory

Aligns the estimate to the ground truth at one instant with a translation and a yaw rotation.

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_aligned_trajectory( estimate : Trajectory, truth : Trajectory, align_time : float ) -> Trajectory:
```

#### Parameters

- `estimate` (`Trajectory`): Estimate in the odom frame.
- `truth` (`Trajectory`): Ground truth in the world frame.
- `align_time` (`float`): $t_a$, s.

#### Returns

- `Trajectory`: Estimate expressed in the ground-truth world frame; body-frame velocities unchanged.

#### Mathematical Formulation

$$
\Delta\psi = \psi_{gt}(t_a) - \psi_{est}(t_a)
$$

$$
p'(t) = R_z(\Delta\psi)\,(p(t) - p(t_a)) + p_{gt}(t_a)
$$

$$
R'(t) = R_z(\Delta\psi)\,R(t)
$$

#### Mathematical Pseudocode

```text
est_a = compute_trajectory_at(estimate, t_a)
gt_a = compute_trajectory_at(truth, t_a)
dpsi = yaw(gt_a) - yaw(est_a)
Rz = R_zyx(dpsi, 0, 0)

return Trajectory(times, Rz (p - p_est_a) + p_gt_a, Rz R, v_body)
```

#### Assumptions and Limitations

- Roll and pitch are observable and are deliberately not aligned; their offsets remain in the errors.

### evaluation.compute_path_length

Computes the horizontal path length of a trajectory sampled at a fixed period.

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_path_length( times : np.ndarray, positions : np.ndarray, period : float = PATH_SAMPLE_PERIOD ) -> float:
```

#### Parameters

- `times` (`np.ndarray`): Stamps, s, shape (N,).
- `positions` (`np.ndarray`): Positions, m, shape (N, 3).
- `period` (`float`): Sampling period, s; default `PATH_SAMPLE_PERIOD` (0.5 s, about one gait cycle).

#### Returns

- `float`: Path length, m; 0 for fewer than two samples.

#### Mathematical Formulation

$$
L = \sum_k \left\lVert p_{xy}(\tau_{k+1}) - p_{xy}(\tau_k) \right\rVert
$$

$$
\tau_k = t_0 + k h \ (\text{plus } t_N)
$$

#### Algorithmic Pseudocode

```text
if fewer than two samples
    return 0

grid = t_0, t_0 + period, ...
if the last stamp lies beyond the grid
    add the last stamp to grid //keep the final partial interval

interpolate x, y at grid
return sum of segment lengths
```

### replay.run_replay

Runs the filter over precomputed recorded inputs with the node's processing rules.

**File:** [replay.py](replay.py)

**Declaration:**

```python
def run_replay( inputs                      : ReplayInputs,
                noise                       : EkfNoise,
                foot_force_threshold        : float = 15.0,
                foot_force_timeout          : float = 0.05,
                assume_stance_without_force : bool  = False,
                imu_decimation              : int   = 1,
                rolling_foot_radius         : float = 0.0,
                no_contact_hold_time        : float = 0.0,
                orientation_source          : OrientationSource = OrientationSource.FILTER ) -> Trajectory:
```

#### Parameters

- `inputs` (`ReplayInputs`): From `build_replay_inputs`.
- `noise` (`EkfNoise`): Noise parameters.
- `foot_force_threshold` (`float`): Stance threshold, N.
- `foot_force_timeout` (`float`): Maximum force age, s.
- `assume_stance_without_force` (`bool`): Missing-force policy.
- `imu_decimation` (`int`): Process every Nth eligible IMU sample.
- `rolling_foot_radius` (`float`): Foot sphere radius for the rolling-foot term, m; `0.0` turns it off. A positive value needs `inputs.foot_angular_velocities_body`.
- `no_contact_hold_time` (`float`): With no stance foot for longer than this, s, the state is rebuilt every sample by `get_reinitialized_state`; `0.0` turns it off (the node's default is 0.5 s; `tools/replay_bag.py` passes the configured value).
- `orientation_source` (`OrientationSource`): `FILTER` (default), `IMU_TILT` or `IMU_FULL`: whether the recorded IMU orientation is folded in after each kinematics correction (`update_state_with_imu_orientation`).

#### Returns

- `Trajectory`: Estimate after every processed sample (odom-frame pose, base-frame velocity).

#### Algorithmic Pseudocode

```text
state = none //EkfState once initialized
count = 0 //eligible IMU samples

foreach IMU sample k
    if no joint state yet
        skip to the next iteration

    if any foot force is older than foot_force_timeout
        if not assume_stance_without_force
            skip to the next iteration
        contact = all stance
    else
        contact = |f| > foot_force_threshold

    count = count + 1
    if state exists and count is not a multiple of imu_decimation
        skip to the next iteration

    if state is none
        state = get_initial_state(R(q_k) or identity, s_k, noise)
        set last time and last contact time to t_k
        skip to the next iteration

    dt = t_k - last time
    set last time to t_k
    if dt <= 0 or dt > MAX_DT
        skip to the next iteration

    if any foot is in contact: last contact time = t_k
    if no_contact_hold_time > 0 and t_k - last contact time > no_contact_hold_time
        state = get_reinitialized_state(state, R(q_k) or R, s_k, noise)
        add (t_k, p, R, R^T v) to the output
        skip to the next iteration

    if rolling_foot_radius > 0
        v_c = compute_rolling_foot_center_velocities_body(w_k - b_g, w_rel_k, R, rolling_foot_radius)
        state = apply_rolling_foot_motion(state, v_c, contact, dt)

    R_m = R(q_k) if orientation_source is not FILTER, else none
    state = update_state_estimate(state, a_k, w_k, s_k, contact, dt, noise, R_m, orientation_source)
    add (t_k, p, R, R^T v) to the output

return output trajectory
```

### waypoint_follower.compute_body_velocity_command

Computes the saturated proportional body-frame velocity command toward a waypoint.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_body_velocity_command( position_xy : np.ndarray, yaw : float, target_xy : np.ndarray, gains : FollowerGains ) -> tuple[ np.ndarray, float ]:
```

#### Parameters

- `position_xy` (`np.ndarray`): Feedback position, m, shape (2,).
- `yaw` (`float`): Feedback heading, rad.
- `target_xy` (`np.ndarray`): Waypoint in the feedback frame, m, shape (2,).
- `gains` (`FollowerGains`): Gain, speed limits and tolerance.

#### Returns

- `tuple[np.ndarray, float]`: Body-frame velocity command (2,) m/s, zero inside the tolerance, and the distance to the waypoint, m.

#### Mathematical Formulation

$$
e = w - p
$$

$$
s = \operatorname{clip}(k \lVert e \rVert,\ v_{min},\ v_{max})
$$

$$
v_b = R_z(\psi)^\top \frac{e}{\lVert e \rVert} s
$$

#### Algorithmic Pseudocode

```text
error = target - position
distance = |error|
if distance < tolerance
    return 0, distance

speed = clip(gain * distance, min_speed, max_speed)
return Rz(yaw)^T (error / distance * speed), distance
```

### StateEstimationNode.imu_callback

Processes the IMU message by running one filter step and publishing the estimate.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def imu_callback( self, message : Imu ) -> None:
```

#### Parameters

- `message` (`Imu`): IMU sample.

#### Algorithmic Pseudocode

```text
contact = contact flags for the IMU stamp //None if forces are stale and the policy is to skip
if no joint state yet or contact is none
    return

increment the IMU counter
if the state exists and the counter is not a multiple of imu_decimation
    return

convert the message to (q, a, w); compute FK feet from the latest joint state
if the state is none
    initialize from R(q) (identity if |q| <= 0.5) and the FK feet
    last stamp = last contact time = stamp
    return

dt = stamp - last stamp
if dt <= 0 or dt > MAX_DT //duplicate stamps (dt = 0) are skipped
    return

if any foot is in contact: last contact time = stamp
if no_contact_hold_time > 0 and stamp - last contact time > no_contact_hold_time //lying or lifted
    state = get_reinitialized_state(state, R(q) or R, feet, noise)
    publish_odometry(message, w)
    return

if rolling_foot_radius > 0 //rolling-foot term
    w_rel = foot angular velocities from the latest joint angles and rates
    v_c = compute_rolling_foot_center_velocities_body(w - b_g, w_rel, R, rolling_foot_radius)
    state = apply_rolling_foot_motion(state, v_c, contact, dt)

R_m = R(q) if orientation_source is not filter and |q| > 0.5, else none //imu_tilt, imu_full
state = update_state_estimate(state, a, w, feet, contact, dt, noise, R_m, orientation_source)
publish_odometry(message, w)
```

#### Side Effects

- Publishes `nav_msgs/Odometry` on `output_topic` (default `/state_estimation/odom`; `/odom` to feed the OCS2 controller's `FromOdomTopic`); broadcasts `odom -> base` when `publish_tf` is true.
