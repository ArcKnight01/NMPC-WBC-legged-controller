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

Modules ending in `_node.py`, `ros_conversions.py` and `bag_reader.py` import ROS; every other module is ROS-independent. Everything that describes the robot rather than the filter (URDF loading, leg, joint and frame names, forward and inverse kinematics, the foot radius and rolling-contact geometry) is in [`robot_model/`](robot_model/design.md); the filter and the nodes import it, and it imports neither. `bias_experiments.py` holds the replay variants behind REPORT.md Task B. Each module's per-function equations are in its companion in [`pseudocode/`](../pseudocode/ekf_core.md); the component walkthroughs are in [docs/](../docs/README.md); evaluation methods and results are in the package [README](../README.md), [overview](../docs/overview.md) and [REPORT](../REPORT.md); team integration is in [docs/team_integration.md](../docs/team_integration.md).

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

- [`OrientationSource`](#orientationsource): Where the base orientation comes from after start-up.
- [`ControllerCommand`](#controllercommand): FSM transition command the controller reads from control_input_msgs/Inputs.command.
- [`Scenario`](#scenario): Open-loop command schedule the driver can run.
- [`TurnMode`](#turnmode): How the schedules turn a corner.
- [`TwistFrame`](#twistframe): Frame the published odometry twist is expressed in.
- [`FollowerPhase`](#followerphase): Phase of the follower at the current corner.
- [`FollowerEvent`](#followerevent): Event published on waypoint_follower/events.

### Functions

**[bag_reader.py](bag_reader.py)**

- [`convert_odometry_messages_to_log(messages: list)`](#bag_readerconvert_odometry_messages_to_log) → `OdometryLog | None`: Convert a list of nav_msgs/Odometry messages to an OdometryLog sorted by stamp.
- [`load_run_log(bag_path: str, topics: dict | None = None)`](#bag_readerload_run_log) → `RunLog`: Load a rosbag2 directory into a RunLog.
- [`load_odometry_log(bag_path: str, topic: str)`](#bag_readerload_odometry_log) → `OdometryLog | None`: Load one nav_msgs/Odometry topic of a rosbag2 directory.
- [`get_segment_intervals(run: RunLog)`](#bag_readerget_segment_intervals) → `list[tuple[str, float, float]]`: Get (name, start, end) per driver segment.

**[bias_experiments.py](bias_experiments.py)**

- [`compute_hysteresis_contact_flags(magnitudes: np.ndarray, on_threshold: float, off_threshold: float)`](#bias_experimentscompute_hysteresis_contact_flags) → `np.ndarray`: Compute Schmitt-trigger contact flags: enter stance above on, leave below off.
- [`compute_trimmed_contact_flags(flags: np.ndarray, times: np.ndarray, trim_start: float, trim_end: float)`](#bias_experimentscompute_trimmed_contact_flags) → `np.ndarray`: Compute contact flags with the first and last part of each stance treated as swing.
- [`compute_reconstructed_times(times: np.ndarray, step: float = PHYSICS_STEP, max_lead: float = 0.003)`](#bias_experimentscompute_reconstructed_times) → `np.ndarray`: Compute a rebuilt 1 kHz time base from quantized stamps.
- [`run_replay_variant(inputs: ReplayInputs, noise: EkfNoise, contact_flags: np.ndarray | None = None, times: np.ndarray | None = None, foot_omega_rel_body: np.ndarray | None = None, foot_radius: float = FOOT_RADIUS, foot_force_threshold: float = 15.0, foot_force_timeout: float = 0.05, pitch_only: bool = False)`](#bias_experimentsrun_replay_variant) → `Trajectory`: Run the replay like replay.run_replay, with optional overrides.

**[contact.py](contact.py)**

- [`compute_force_magnitude(force: np.ndarray)`](#contactcompute_force_magnitude) → `float`: Compute the magnitude of a force vector.
- [`is_foot_in_stance(force_magnitudes: np.ndarray, threshold: float)`](#contactis_foot_in_stance) → `np.ndarray`: Determine whether each foot is in stance by thresholding its force magnitude.
- [`is_foot_force_stale(last_force_times: np.ndarray, now: float, timeout: float)`](#contactis_foot_force_stale) → `np.ndarray`: Determine whether each foot's force reading is missing or older than a timeout.

**[drive_robot_node.py](drive_robot_node.py)**

- [`main(args: list[str] | None = None)`](#drive_robot_nodemain) → `None`: Create the driver and spin it until the schedule finishes.

**[ekf_core.py](ekf_core.py)**

- [`compute_skew(vector: np.ndarray)`](#ekf_corecompute_skew) → `np.ndarray`: Compute the skew-symmetric matrix [w]x such that [w]x u = w x u.
- [`compute_so3_exp(rotation_vector: np.ndarray)`](#ekf_corecompute_so3_exp) → `np.ndarray`: Map a rotation vector to a rotation matrix (Rodrigues' formula).
- [`compute_so3_log(rotation: np.ndarray)`](#ekf_corecompute_so3_log) → `np.ndarray`: Map a rotation matrix to its rotation vector (inverse of compute_so3_exp).
- [`compute_orthonormalized_rotation(rotation: np.ndarray)`](#ekf_corecompute_orthonormalized_rotation) → `np.ndarray`: Project a nearly orthonormal matrix back onto SO(3).
- [`compute_rotation_from_quaternion(quaternion_wxyz: np.ndarray)`](#ekf_corecompute_rotation_from_quaternion) → `np.ndarray`: Convert a unit quaternion (w, x, y, z) to a rotation matrix.
- [`compute_quaternion_from_rotation(rotation: np.ndarray)`](#ekf_corecompute_quaternion_from_rotation) → `np.ndarray`: Convert a rotation matrix to a unit quaternion (w, x, y, z), w >= 0.
- [`get_foot_slice(foot_index: int)`](#ekf_coreget_foot_slice) → `slice`: Get the error-state slice for one foot's position.
- [`get_initial_state(rotation: np.ndarray, foot_positions_body: np.ndarray, noise: EkfNoise)`](#ekf_coreget_initial_state) → `EkfState`: Build the initial state from the IMU orientation and leg kinematics.
- [`get_reinitialized_state(state: EkfState, rotation: np.ndarray, foot_positions_body: np.ndarray, noise: EkfNoise)`](#ekf_coreget_reinitialized_state) → `EkfState`: Rebuild the state from the IMU orientation and leg kinematics while no foot is in contact.
- [`compute_process_jacobian(state: EkfState, accel_corrected: np.ndarray, gyro_corrected: np.ndarray, dt: float)`](#ekf_corecompute_process_jacobian) → `np.ndarray`: Linearize the discrete IMU propagation with respect to the error state.
- [`compute_process_noise(contact_flags: np.ndarray, dt: float, noise: EkfNoise)`](#ekf_corecompute_process_noise) → `np.ndarray`: Compute the discrete process-noise covariance Q.
- [`compute_predicted_covariance(covariance: np.ndarray, jacobian: np.ndarray, process_noise: np.ndarray)`](#ekf_corecompute_predicted_covariance) → `np.ndarray`: Compute the predicted error-state covariance.
- [`apply_imu_prediction(state: EkfState, accel_measured: np.ndarray, gyro_measured: np.ndarray, contact_flags: np.ndarray, dt: float, noise: EkfNoise, gravity: float = GRAVITY)`](#ekf_coreapply_imu_prediction) → `EkfState`: Apply the IMU motion model: propagate the state with one IMU sample.
- [`compute_rolled_foot_positions(foot_positions: np.ndarray, rotation: np.ndarray, foot_center_velocities_body: np.ndarray, contact_flags: np.ndarray, dt: float)`](#ekf_corecompute_rolled_foot_positions) → `np.ndarray`: Compute the stance-foot positions after the foot spheres roll for one step.
- [`apply_rolling_foot_motion(state: EkfState, foot_center_velocities_body: np.ndarray, contact_flags: np.ndarray, dt: float)`](#ekf_coreapply_rolling_foot_motion) → `EkfState`: Apply the rolling-foot motion to the nominal stance-foot positions.
- [`compute_predicted_foot_positions_body(state: EkfState)`](#ekf_corecompute_predicted_foot_positions_body) → `np.ndarray`: Predict the forward-kinematics measurement from the state.
- [`compute_measurement_jacobian(state: EkfState)`](#ekf_corecompute_measurement_jacobian) → `np.ndarray`: Linearize the foot-position measurement with respect to the error state.
- [`compute_kinematics_residual(state: EkfState, foot_positions_body_measured: np.ndarray)`](#ekf_corecompute_kinematics_residual) → `np.ndarray`: Compute the stacked foot-position residual.
- [`compute_kalman_gain(covariance: np.ndarray, jacobian: np.ndarray, measurement_noise: np.ndarray)`](#ekf_corecompute_kalman_gain) → `np.ndarray`: Compute the Kalman gain.
- [`compute_joseph_covariance(covariance: np.ndarray, gain: np.ndarray, jacobian: np.ndarray, measurement_noise: np.ndarray)`](#ekf_corecompute_joseph_covariance) → `np.ndarray`: Compute the updated covariance in Joseph form.
- [`update_state_with_error(state: EkfState, error: np.ndarray, covariance: np.ndarray)`](#ekf_coreupdate_state_with_error) → `EkfState`: Inject an estimated error-state correction into the nominal state.
- [`update_state_with_kinematics(state: EkfState, foot_positions_body_measured: np.ndarray, noise: EkfNoise)`](#ekf_coreupdate_state_with_kinematics) → `EkfState`: Correct the state with forward-kinematics foot positions (measurement update).
- [`compute_tilt_residual(state: EkfState, rotation_measured: np.ndarray)`](#ekf_corecompute_tilt_residual) → `np.ndarray`: Compute the tilt residual: the measured minus the predicted world up direction in the base frame.
- [`compute_tilt_jacobian(state: EkfState)`](#ekf_corecompute_tilt_jacobian) → `np.ndarray`: Linearize the tilt measurement with respect to the error state.
- [`compute_orientation_residual(state: EkfState, rotation_measured: np.ndarray)`](#ekf_corecompute_orientation_residual) → `np.ndarray`: Compute the full orientation residual in the right (base-frame) error convention.
- [`compute_orientation_jacobian()`](#ekf_corecompute_orientation_jacobian) → `np.ndarray`: Get the Jacobian of the full orientation measurement with respect to the error state.
- [`update_state_with_measurement(state: EkfState, residual: np.ndarray, jacobian: np.ndarray, measurement_noise: np.ndarray)`](#ekf_coreupdate_state_with_measurement) → `EkfState`: Correct the state with one linearized measurement (generic EKF update, Joseph form).
- [`update_state_with_imu_orientation(state: EkfState, rotation_measured: np.ndarray, source: OrientationSource, noise: EkfNoise)`](#ekf_coreupdate_state_with_imu_orientation) → `EkfState`: Correct the state with the IMU's orientation output, as chosen by `source`.
- [`update_state_estimate(state: EkfState, accel_measured: np.ndarray, gyro_measured: np.ndarray, foot_positions_body_measured: np.ndarray, contact_flags: np.ndarray, dt: float, noise: EkfNoise, rotation_measured: np.ndarray | None = None, orientation_source: OrientationSource = OrientationSource.FILTER, gravity: float = GRAVITY)`](#ekf_coreupdate_state_estimate) → `EkfState`: Fold one IMU sample and one kinematics measurement into the state (one predict-correct cycle).
- [`get_body_linear_velocity(state: EkfState)`](#ekf_coreget_body_linear_velocity) → `np.ndarray`: Get the base linear velocity in the base frame.
- [`get_body_angular_velocity(state: EkfState, gyro_measured: np.ndarray)`](#ekf_coreget_body_angular_velocity) → `np.ndarray`: Get the bias-corrected angular velocity in the base frame.

**[evaluation.py](evaluation.py)**

- [`build_trajectory(times: np.ndarray, positions: np.ndarray, quaternions_wxyz: np.ndarray, velocity_body: np.ndarray)`](#evaluationbuild_trajectory) → `Trajectory`: Build a Trajectory from odometry-style arrays.
- [`compute_euler_zyx(rotation: np.ndarray)`](#evaluationcompute_euler_zyx) → `np.ndarray`: Compute (roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll).
- [`compute_wrapped_angle(angle: np.ndarray)`](#evaluationcompute_wrapped_angle) → `np.ndarray`: Wrap angles to (-pi, pi].
- [`compute_trajectory_at(traj: Trajectory, times: np.ndarray)`](#evaluationcompute_trajectory_at) → `Trajectory`: Compute a trajectory sampled at given times.
- [`compute_aligned_trajectory(estimate: Trajectory, truth: Trajectory, align_time: float)`](#evaluationcompute_aligned_trajectory) → `Trajectory`: Align the estimate to the truth at one instant (translation + yaw only).
- [`compute_error_series(estimate: Trajectory, truth: Trajectory, t_start: float, t_end: float)`](#evaluationcompute_error_series) → `ErrorSeries`: Align at t_start and compute errors on the truth samples in [t_start, t_end].
- [`compute_path_length(times: np.ndarray, positions: np.ndarray, period: float = PATH_SAMPLE_PERIOD)`](#evaluationcompute_path_length) → `float`: Compute the horizontal path length, summed over samples spaced by `period`.
- [`compute_metrics(errors: ErrorSeries)`](#evaluationcompute_metrics) → `dict`: Compute the summary metrics of an ErrorSeries.
- [`get_evaluation_window(segments: list[tuple[str, float, float]], settle: float = 1.0)`](#evaluationget_evaluation_window) → `tuple[float, float]`: Get the evaluation window from the driver's segments.

**[gait_commands.py](gait_commands.py)**

- [`build_stand_up_segments()`](#gait_commandsbuild_stand_up_segments) → `list[CommandSegment]`: Build the segments that take the robot from Passive to FixedStand.
- [`compute_ly_for_speed(speed: float)`](#gait_commandscompute_ly_for_speed) → `float`: Compute the ly stick value for a forward speed command.
- [`build_schedule(scenario: Scenario, speed: float = 0.2, side_length: float = 2.0, stand_time: float = 30.0, speed_scale: float = 1.0, turn_scale: float = 1.0, turn_mode: TurnMode = TurnMode.ARC, turn_rx: float = -1.0, ramp_time: float = 0.0, turn_angle_deg: float = 45.0)`](#gait_commandsbuild_schedule) → `list[CommandSegment]`: Build a named command schedule.
- [`build_turn_segments(name: str, turn_time: float, ly: float, rx: float, ramp_time: float)`](#gait_commandsbuild_turn_segments) → `list[CommandSegment]`: Build one turn, optionally with stepped ramps in and out.
- [`compute_schedule_duration(segments: list[CommandSegment])`](#gait_commandscompute_schedule_duration) → `float`: Compute the total schedule length.
- [`get_command_at(segments: list[CommandSegment], elapsed: float, command_hold_s: float = COMMAND_HOLD_S)`](#gait_commandsget_command_at) → `tuple[CommandSegment | None, ControllerCommand]`: Get the active segment and the command value at a time.
- [`has_joints_moved(joint_positions: np.ndarray, initial_joint_positions: np.ndarray, threshold: float)`](#gait_commandshas_joints_moved) → `bool`: Determine whether any joint has moved more than a threshold from its initial angle.

**[ground_truth.py](ground_truth.py)**

- [`compute_composed_pose(parent_position: np.ndarray, parent_rotation: np.ndarray, child_position: np.ndarray, child_rotation: np.ndarray)`](#ground_truthcompute_composed_pose) → `tuple[np.ndarray, np.ndarray]`: Compose a child pose given relative to its parent with the parent's world pose.
- [`get_base_pose_from_entities(entities: dict, model_name: str = 'robot', link_name: str = BASE_LINK)`](#ground_truthget_base_pose_from_entities) → `tuple[np.ndarray, np.ndarray] | None`: Get the base link's world pose out of a Gazebo Pose_V-like dictionary.
- [`compute_central_difference_sample(previous: PoseSample, current: PoseSample, following: PoseSample)`](#ground_truthcompute_central_difference_sample) → `GroundTruthSample`: Compute the ground-truth twist at the middle of three pose samples.

**[ground_truth_node.py](ground_truth_node.py)**

- [`convert_pose_v_message_to_entities(message: Pose_V)`](#ground_truth_nodeconvert_pose_v_message_to_entities) → `dict[str, tuple[np.ndarray, np.ndarray]]`: Convert a gz.msgs.Pose_V to a name -> (position, quaternion wxyz) dictionary.
- [`convert_pose_v_message_to_seconds(message: Pose_V)`](#ground_truth_nodeconvert_pose_v_message_to_seconds) → `float`: Convert a gz.msgs.Pose_V header stamp to seconds.
- [`main(args: list[str] | None = None)`](#ground_truth_nodemain) → `None`: Create the node and spin it.

**[odometry_output.py](odometry_output.py)**

- [`compute_twist(state: EkfState, gyro_measured: np.ndarray, twist_frame: TwistFrame)`](#odometry_outputcompute_twist) → `tuple[np.ndarray, np.ndarray]`: Compute the (linear, angular) velocity in the requested frame.
- [`compute_linear_velocity_covariance(state: EkfState, twist_frame: TwistFrame)`](#odometry_outputcompute_linear_velocity_covariance) → `np.ndarray`: Compute the 3x3 linear-velocity covariance in the requested frame.
- [`compute_pose_covariance(state: EkfState)`](#odometry_outputcompute_pose_covariance) → `np.ndarray`: Compute the 6x6 pose covariance of nav_msgs/Odometry from the filter covariance.
- [`compute_twist_covariance(state: EkfState, twist_frame: TwistFrame, gyro_noise: float)`](#odometry_outputcompute_twist_covariance) → `np.ndarray`: Compute the 6x6 twist covariance of nav_msgs/Odometry.

**[replay.py](replay.py)**

- [`get_latest_indices(sample_times: np.ndarray, query_times: np.ndarray)`](#replayget_latest_indices) → `np.ndarray`: Get the index of the latest sample at or before each query time.
- [`build_replay_inputs(run: Any, kinematics: Any, t_end: float | None = None)`](#replaybuild_replay_inputs) → `ReplayInputs`: Build per-IMU-sample inputs from a bag_reader.RunLog.
- [`run_replay(inputs: ReplayInputs, noise: EkfNoise, foot_force_threshold: float = 15.0, foot_force_timeout: float = 0.05, assume_stance_without_force: bool = False, imu_decimation: int = 1, rolling_foot_radius: float = 0.0, no_contact_hold_time: float = 0.0, orientation_source: OrientationSource = OrientationSource.FILTER)`](#replayrun_replay) → `Trajectory`: Run the filter over precomputed inputs.

**[ros_conversions.py](ros_conversions.py)**

- [`convert_stamp_to_seconds(message: object)`](#ros_conversionsconvert_stamp_to_seconds) → `float`: Convert a message's header stamp to seconds.
- [`convert_seconds_to_stamp(seconds: float)`](#ros_conversionsconvert_seconds_to_stamp) → `Time`: Convert seconds to a builtin_interfaces/Time.
- [`convert_imu_message_to_arrays(message: Imu)`](#ros_conversionsconvert_imu_message_to_arrays) → `tuple[np.ndarray, np.ndarray, np.ndarray]`: Convert an Imu message to arrays.
- [`convert_joint_state_message_to_positions(message: JointState)`](#ros_conversionsconvert_joint_state_message_to_positions) → `dict[str, float]`: Convert a JointState message to a joint-name -> angle dictionary.
- [`convert_joint_state_message_to_velocities(message: JointState)`](#ros_conversionsconvert_joint_state_message_to_velocities) → `dict[str, float]`: Convert a JointState message to a joint-name -> angular rate dictionary.
- [`convert_wrench_message_to_force(message: WrenchStamped)`](#ros_conversionsconvert_wrench_message_to_force) → `np.ndarray`: Convert a WrenchStamped message to its force vector.
- [`convert_odometry_message_to_planar_pose(message: Odometry)`](#ros_conversionsconvert_odometry_message_to_planar_pose) → `tuple[float, np.ndarray, float]`: Convert an Odometry message to (stamp, position xy, yaw).
- [`convert_joint_state_message_to_position_array(message: JointState)`](#ros_conversionsconvert_joint_state_message_to_position_array) → `np.ndarray`: Convert a JointState message to its joint angles in the message's own order.
- [`convert_sticks_to_inputs_message(lx: float = 0.0, ly: float = 0.0, rx: float = 0.0, command: int = 0)`](#ros_conversionsconvert_sticks_to_inputs_message) → `Inputs`: Convert stick values and a state-machine command to a control_input_msgs/Inputs message.
- [`convert_state_to_odometry_message(state: EkfState, gyro: np.ndarray, stamp: Time, odom_frame: str, base_frame: str, twist_frame: TwistFrame, gyro_noise: float)`](#ros_conversionsconvert_state_to_odometry_message) → `Odometry`: Convert the filter estimate to nav_msgs/Odometry.
- [`convert_odometry_message_to_transform(message: Odometry)`](#ros_conversionsconvert_odometry_message_to_transform) → `TransformStamped`: Convert an Odometry message to the header.frame_id -> child_frame_id transform.
- [`convert_ground_truth_sample_to_odometry_message(sample: GroundTruthSample, world_frame: str, base_frame: str)`](#ros_conversionsconvert_ground_truth_sample_to_odometry_message) → `Odometry`: Convert a ground-truth sample to nav_msgs/Odometry.

**[state_estimation_node.py](state_estimation_node.py)**

- [`main(args: list[str] | None = None)`](#state_estimation_nodemain) → `None`: Create the node and spin it.

**[synthetic_data.py](synthetic_data.py)**

- [`compute_rotation_from_euler_zyx(yaw: float, pitch: float, roll: float)`](#synthetic_datacompute_rotation_from_euler_zyx) → `np.ndarray`: Compute R = Rz(yaw) Ry(pitch) Rx(roll).
- [`compute_so3_log(rotation: np.ndarray)`](#synthetic_datacompute_so3_log) → `np.ndarray`: Map a rotation matrix to its rotation vector.
- [`compute_true_base_pose(t: float)`](#synthetic_datacompute_true_base_pose) → `tuple[np.ndarray, np.ndarray, float]`: Compute the true base position, velocity, and yaw at time t.
- [`compute_true_rotation(t: float)`](#synthetic_datacompute_true_rotation) → `np.ndarray`: Compute the true R_world_base at time t (small roll/pitch oscillation).
- [`compute_nominal_foot_position(t: float, foot_index: int)`](#synthetic_datacompute_nominal_foot_position) → `np.ndarray`: Compute where a foot should touch down if the base were at its pose at t.
- [`is_synthetic_foot_in_stance(t: float, foot_index: int)`](#synthetic_datais_synthetic_foot_in_stance) → `bool`: Determine whether a foot is in stance in the synthetic trot.
- [`run_synthetic_trot(duration: float = 10.0, dt: float = 0.002, accel_bias: np.ndarray | None = None, gyro_bias: np.ndarray | None = None, accel_noise_std: float = 0.05, gyro_noise_std: float = 0.005, kinematics_noise_std: float = 0.005, seed: int = 0)`](#synthetic_datarun_synthetic_trot) → `SyntheticLog`: Generate a synthetic trotting run with ground truth and measurements.
- [`run_imu_dead_reckoning(log: SyntheticLog)`](#synthetic_datarun_imu_dead_reckoning) → `np.ndarray`: Integrate the IMU alone from the true initial state (baseline).

**[waypoint_follower.py](waypoint_follower.py)**

- [`get_square_waypoints(side: float = 2.0)`](#waypoint_followerget_square_waypoints) → `np.ndarray`: Get the corners of a counter-clockwise square in the start frame, ending at the start.
- [`compute_yaw_rotation(yaw: float)`](#waypoint_followercompute_yaw_rotation) → `np.ndarray`: Compute Rz(yaw) restricted to the plane.
- [`compute_waypoint_in_feedback_frame(waypoint: np.ndarray, origin_xy: np.ndarray, origin_yaw: float)`](#waypoint_followercompute_waypoint_in_feedback_frame) → `np.ndarray`: Compute a start-frame waypoint's position in the feedback (odom/world) frame.
- [`compute_body_velocity_command(position_xy: np.ndarray, yaw: float, target_xy: np.ndarray, gains: FollowerGains)`](#waypoint_followercompute_body_velocity_command) → `tuple[np.ndarray, float]`: Compute the body-frame velocity command toward a target.
- [`compute_yaw_rate_command(yaw: float, target_yaw: float, gains: FollowerGains)`](#waypoint_followercompute_yaw_rate_command) → `float`: Compute the heading-hold yaw-rate command.
- [`compute_rx_from_yaw_rate(yaw_rate: float)`](#waypoint_followercompute_rx_from_yaw_rate) → `float`: Compute the rx stick value for a yaw-rate command.
- [`compute_sticks_from_body_velocity(v_body: np.ndarray)`](#waypoint_followercompute_sticks_from_body_velocity) → `tuple[float, float]`: Compute the controller's (lx, ly) sticks for a body velocity.
- [`compute_waypoint_errors(truth_xy_at_reach: np.ndarray, truth_origin_xy: np.ndarray, truth_origin_yaw: float, waypoints: np.ndarray)`](#waypoint_followercompute_waypoint_errors) → `np.ndarray`: Compute true reached positions in the start frame minus the waypoints.

**[waypoint_follower_node.py](waypoint_follower_node.py)**

- [`main(args: list[str] | None = None)`](#waypoint_follower_nodemain) → `None`: Create the follower and spin it until the square is done.

### Subdirectories

- [`robot_model/`](robot_model/design.md): Go2 robot model: names, URDF loading, forward and inverse kinematics, rolling-contact geometry.

### Constants

**[bag_reader.py](bag_reader.py)**: `DEFAULT_TOPICS`, `MAX_OFFSET_SAMPLES`

**[bias_experiments.py](bias_experiments.py)**: `PHYSICS_STEP`, `PITCH_AXIS`

**[drive_robot_node.py](drive_robot_node.py)**: `PUBLISH_PERIOD_S`, `DISCOVERY_MARGIN_S`, `JOINT_MOTION_RAD`, `FIRST_COMMAND_TIMEOUT_S`, `DEFAULT_SCENARIO`, `DEFAULT_SPEED`, `DEFAULT_SIDE_LENGTH`, `DEFAULT_STAND_TIME`, `DEFAULT_SPEED_SCALE`, `DEFAULT_TURN_SCALE`, `DEFAULT_TURN_MODE`, `DEFAULT_TURN_RX`, `DEFAULT_RAMP_TIME`, `DEFAULT_TURN_ANGLE_DEG`, `COMMAND_QOS`, `SENSOR_QOS`

**[ekf_core.py](ekf_core.py)**: `GRAVITY`, `GRAVITY_WORLD`, `IDX_P`, `IDX_V`, `IDX_TH`, `IDX_D`, `IDX_BA`, `IDX_BG`, `ERROR_DIM`, `WORLD_UP`

**[evaluation.py](evaluation.py)**: `PATH_SAMPLE_PERIOD`, `MIN_DISTANCE`, `MIN_SPEED`, `MOVING_SPEED`, `ENDPOINT_TOLERANCE`

**[gait_commands.py](gait_commands.py)**: `COMMAND_HOLD_S`, `MAX_FORWARD_SPEED`, `MAX_YAW_RATE`, `MAX_LATERAL_SPEED`, `SLOW_SPEED`, `QUARTER_TURN`

**[ground_truth.py](ground_truth.py)**: `WINDOW_SIZE`

**[ground_truth_node.py](ground_truth_node.py)**: `STATUS_PERIOD`, `DEFAULT_WORLD_NAME`, `DEFAULT_MODEL_NAME`, `DEFAULT_LINK_NAME`, `DEFAULT_WORLD_FRAME`, `DEFAULT_BASE_FRAME`, `DEFAULT_OUTPUT_TOPIC`, `GROUND_TRUTH_QOS`

**[replay.py](replay.py)**: `MAX_DT`, `MIN_QUATERNION_NORM`

**[ros_conversions.py](ros_conversions.py)**: `NANOSECONDS_PER_SECOND`

**[state_estimation_node.py](state_estimation_node.py)**: `MAX_DT`, `WARN_THROTTLE_S`, `MIN_QUATERNION_NORM`, `DEFAULT_URDF_PATH`, `DEFAULT_IMU_TOPIC`, `DEFAULT_JOINT_STATES_TOPIC`, `DEFAULT_FOOT_FORCE_TOPICS`, `DEFAULT_OUTPUT_TOPIC`, `DEFAULT_ODOM_FRAME`, `DEFAULT_BASE_FRAME`, `DEFAULT_FOOT_FORCE_THRESHOLD`, `DEFAULT_FOOT_FORCE_TIMEOUT`, `DEFAULT_ASSUME_STANCE_WITHOUT_FORCE`, `DEFAULT_IMU_DECIMATION`, `DEFAULT_PUBLISH_TF`, `DEFAULT_TWIST_FRAME`, `DEFAULT_ROLLING_FOOT_RADIUS`, `DEFAULT_NO_CONTACT_HOLD_TIME`, `DEFAULT_SENSOR_QOS_DEPTH`, `DEFAULT_ORIENTATION_SOURCE`, `DEFAULT_ODOMETRY_QOS_DEPTH`, `DEFAULT_GRAVITY`

**[synthetic_data.py](synthetic_data.py)**: `NOMINAL_FOOT_OFFSETS_XY`, `TROT_PAIR_A`, `GAIT_PERIOD`, `SWING_HEIGHT`, `DEFAULT_ACCEL_BIAS`, `DEFAULT_GYRO_BIAS`

**[waypoint_follower_node.py](waypoint_follower_node.py)**: `PUBLISH_PERIOD_S`, `EVENT_SUBSCRIBER_WAIT_S`, `FINAL_ZERO_COMMANDS`, `DEFAULT_FEEDBACK_TOPIC`, `DEFAULT_SIDE_LENGTH`, `DEFAULT_GAIN`, `DEFAULT_MAX_SPEED`, `DEFAULT_MIN_SPEED`, `DEFAULT_TOLERANCE`, `DEFAULT_YAW_GAIN`, `DEFAULT_MAX_YAW_RATE`, `DEFAULT_DWELL_S`, `DEFAULT_WAYPOINT_TIMEOUT_S`, `COMMAND_QOS`, `FEEDBACK_QOS`

## Classes

### DriveRobotNode

Publish the active schedule segment as control inputs.

**File:** [drive_robot_node.py](drive_robot_node.py)

**Inherits from:** `Node`

#### Initializers

- [`__init__(self)`](#driverobotnode__init__): Declare parameters, build the schedule, and create the publishers and timer.

#### Instance Attributes

Name-mangled (`self.__name`); privacy is not enforced.

- `__segments`
- `__start_time`
- `__subscribed_time`
- `__initial_joints`
- `__has_joints_moved`
- `__discovery_margin_s`: `float`: Sim time after the controller subscribes before the first command, s.
- `__joint_motion_rad`: `float`: Joint change that confirms the first transition, rad.
- `__first_command_timeout_s`: `float`: Time after the controller subscribed before giving up on the first transition, s.
- `__command_hold_s`: `float`: How long each transition command is sent, s.
- `__last_segment_name`
- `__is_done`
- `__joint_states_subscription`: ROS 2 joint-state subscription.
- `__control_input_publisher`
- `__segment_publisher`
- `__command_timer`

#### Instance Methods

- `is_done(self)` → `bool`: Determine whether the schedule has finished (or the driver gave up).
- [`joint_states_callback(self, message: JointState)`](#driverobotnodejoint_states_callback) → `None`: Record the initial joint angles and detect the first leg motion.
- [`command_timer_callback(self)`](#driverobotnodecommand_timer_callback) → `None`: Publish the command for the current schedule time.

#### Private Methods

- [`__initialize_schedule_when_ready(self, now: float)`](#driverobotnode__initialize_schedule_when_ready) → `None`: Wait for the controller, confirm the first transition, then start the schedule clock.

### GroundTruthDifferentiator

Keep the last three poses and emit central-difference samples.

**File:** [ground_truth.py](ground_truth.py)

#### Initializers

- `__init__(self, min_dt: float = 1e-06, max_gap: float = 0.2)`: Create an empty three-sample window.

#### Instance Attributes

Name-mangled (`self.__name`); privacy is not enforced.

- `__window`
- `__min_dt`
- `__max_gap`

#### Instance Methods

- [`update_with_pose(self, sample: PoseSample)`](#groundtruthdifferentiatorupdate_with_pose) → `GroundTruthSample | None`: Add a pose and return the sample for the middle pose once three are available.

### GroundTruthNode

Bridge Gazebo poses to nav_msgs/Odometry with finite-difference twist.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Inherits from:** `Node`

#### Initializers

- [`__init__(self)`](#groundtruthnode__init__): Declare parameters, subscribe to the Gazebo pose stream, and create the publisher.

#### Instance Attributes

Name-mangled (`self.__name`); privacy is not enforced.

- `__model_name`
- `__link_name`
- `__world_frame`
- `__base_frame`: `str`: Robot base frame.
- `__differentiator`
- `__received_count`
- `__odometry_publisher`: ROS 2 odometry publisher.
- `__gz_node`
- `__status_timer`

#### Instance Methods

- [`status_timer_callback(self)`](#groundtruthnodestatus_timer_callback) → `None`: Warn while no pose for the robot model has arrived.
- [`pose_v_callback(self, message: Pose_V)`](#groundtruthnodepose_v_callback) → `None`: Differentiate the robot's base pose and publish the ground-truth sample.
- [`publish_odometry(self, sample: GroundTruthSample)`](#groundtruthnodepublish_odometry) → `None`: Publish one ground-truth sample as nav_msgs/Odometry.

### StateEstimationNode

Wire ROS topics to the ROS-independent EKF functions.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Inherits from:** `Node`

#### Initializers

- [`__init__(self)`](#stateestimationnode__init__): Declare parameters, load the kinematics, and create subscriptions and publishers.

#### Instance Attributes

Name-mangled (`self.__name`); privacy is not enforced.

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
- `__max_dt`: `float`: Largest IMU time step propagated, s.
- `__gravity`: `float`: Gravity magnitude in the IMU prediction, m/s^2.
- `__noise`: `EkfNoise`: Filter noise parameters.
- `__kinematics`: `LegKinematicsModel`: Pinocchio leg model.
- `__state`: `EkfState | None`: Current filter estimate.
- `__last_imu_time`: `float | None`: Previous processed IMU timestamp, s.
- `__joint_positions`: `dict | None`: Latest joint angles indexed by name.
- `__joint_velocities`: `dict`: Latest joint angular velocities indexed by name.
- `__contact_flags`: `np.ndarray`: Latest stance flags.
- `__force_magnitudes`: `np.ndarray`: Latest force magnitudes, N.
- `__last_force_times`: `np.ndarray`: Latest force timestamps, s.
- `__imu_count`: `int`: Eligible IMU sample counter.
- `__last_contact_time`: `float | None`: Most recent detected stance timestamp, s.
- `__imu_subscription`: ROS 2 IMU subscription.
- `__joint_states_subscription`: ROS 2 joint-state subscription.
- `__foot_force_subscriptions`: ROS 2 per-foot force subscriptions.
- `__odometry_publisher`: ROS 2 odometry publisher.
- `__transform_broadcaster`: Optional TF broadcaster.

#### Instance Methods

- [`joint_states_callback(self, message: JointState)`](#stateestimationnodejoint_states_callback) → `None`: Store the latest joint angles and rates.
- [`foot_force_callback(self, message: WrenchStamped, foot_index: int)`](#stateestimationnodefoot_force_callback) → `None`: Store one foot's force magnitude and stamp, and refresh the contact flags.
- [`imu_callback(self, message: Imu)`](#stateestimationnodeimu_callback) → `None`: Process an eligible IMU sample, update the filter, and publish the estimate.
- [`publish_odometry(self, imu_message: Imu, gyro: np.ndarray)`](#stateestimationnodepublish_odometry) → `None`: Publish the current estimate as nav_msgs/Odometry (and the odom -> base transform if enabled).
- [`publish_transform(self, odom: Odometry)`](#stateestimationnodepublish_transform) → `None`: Broadcast odom_frame -> base_frame from the estimate's pose.

#### Private Methods

- [`__has_received_joint_states(self)`](#stateestimationnode__has_received_joint_states) → `bool`: Determine whether a joint state has arrived.
- [`__get_contact_flags(self, stamp: float)`](#stateestimationnode__get_contact_flags) → `np.ndarray | None`: Get the contact flags for an IMU stamp, applying the missing-force policy.

### WaypointFollowerNode

Walk a square of waypoints with proportional velocity commands.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Inherits from:** `Node`

#### Initializers

- [`__init__(self)`](#waypointfollowernode__init__): Declare parameters and create the subscription, publishers and timer.

#### Instance Attributes

Name-mangled (`self.__name`); privacy is not enforced.

- `__feedback_topic`
- `__waypoints`
- `__gains`
- `__dwell_s`
- `__waypoint_timeout_s`
- `__event_subscriber_wait_s`: `float`: Sim time to wait for an events subscriber before fixing the origin, s.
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
- [`feedback_callback(self, message: Odometry)`](#waypointfollowernodefeedback_callback) → `None`: Store the latest planar pose from the feedback source.
- [`publish_event(self, event: FollowerEvent, **fields: object)`](#waypointfollowernodepublish_event) → `None`: Publish one follower event as JSON (and log it).
- [`publish_sticks(self, lx: float = 0.0, ly: float = 0.0, rx: float = 0.0)`](#waypointfollowernodepublish_sticks) → `None`: Publish one control input with the given stick values and no FSM command.
- [`control_timer_callback(self)`](#waypointfollowernodecontrol_timer_callback) → `None`: Advance the follower state machine and publish the velocity command.

#### Private Methods

- [`__set_origin_when_recorded(self, stamp: float, xy: np.ndarray, yaw: float)`](#waypointfollowernode__set_origin_when_recorded) → `None`: Fix the start frame once a recorder listens to the events (or after a wait).
- [`__update_waypoint(self, stamp: float)`](#waypointfollowernode__update_waypoint) → `None`: Move on to the next corner, or finish after the last one.

## Structures

### OdometryLog

Odometry samples as arrays.

**File:** [bag_reader.py](bag_reader.py)

**Decorators:** `@dataclass`

#### Properties

- `times` (`np.ndarray`): Header stamps, s, (N,).
- `positions` (`np.ndarray`): Pose position, (N, 3).
- `quaternions_wxyz` (`np.ndarray`): Pose orientation (w, x, y, z), (N, 4).
- `linear_twist` (`np.ndarray`)
- `angular_twist` (`np.ndarray`)

### RunLog

Everything recorded in one run.

**File:** [bag_reader.py](bag_reader.py)

**Decorators:** `@dataclass`

#### Properties

- `imu_times` (`np.ndarray`): (N,).
- `imu_quaternions_wxyz` (`np.ndarray`)
- `imu_accel` (`np.ndarray`)
- `imu_gyro` (`np.ndarray`)
- `joint_times` (`np.ndarray`): (M,).
- `joint_names` (`list`)
- `joint_positions` (`np.ndarray`): (M, J), columns follow joint_names.
- `force_times` (`list`): Per foot FL, FR, RL, RR, (K_i,).
- `force_vectors` (`list`): Per foot, (K_i, 3), N.
- `joint_velocities` (`np.ndarray | None`) = `None`: (M, J), rad/s, columns follow joint_names; None if the joint states carry no velocities. Used by the rolling-foot term.
- `estimate` (`OdometryLog | None`) = `None`
- `ground_truth` (`OdometryLog | None`) = `None`
- `segments` (`list`) = `field(default_factory=list)`: (stamp time, segment name) whenever the driver's segment changes. The segment topic has no header, so its receive time is mapped to stamp time with the median IMU (stamp - receive) offset.

### EkfNoise

Noise and initial-uncertainty parameters (all standard deviations).

**File:** [ekf_core.py](ekf_core.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `accel_noise` (`float`) = `0.1`: Accelerometer white noise, m/s^2/sqrt(Hz).
- `gyro_noise` (`float`) = `0.01`: Gyroscope white noise, rad/s/sqrt(Hz).
- `accel_bias_walk` (`float`) = `0.001`: Accelerometer bias random walk, m/s^3/sqrt(Hz).
- `gyro_bias_walk` (`float`) = `0.0001`: Gyroscope bias random walk, rad/s^2/sqrt(Hz).
- `foot_stance_walk` (`float`) = `0.01`: How far a stance foot may drift (slip), m/sqrt(s). Raise on sand.
- `foot_swing_walk` (`float`) = `100.0`: Swing-foot drift, m/sqrt(s). Large, so swing feet carry no information.
- `position_walk` (`float`) = `0.0001`: Small base-position process noise for numerical conditioning, m/sqrt(s).
- `kinematics_noise` (`float`) = `0.01`: Forward-kinematics foot-position measurement noise, m.
- `orientation_noise` (`float`) = `0.01`: IMU orientation measurement noise (OrientationSource IMU_TILT and IMU_FULL), rad per axis.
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

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `position` (`np.ndarray`): p, base position in the world frame, (3,).
- `velocity` (`np.ndarray`): v, base velocity in the world frame, (3,).
- `rotation` (`np.ndarray`): R = R_world_base, (3, 3).
- `foot_positions` (`np.ndarray`): d, foot positions in the world frame, (4, 3), rows FL, FR, RL, RR.
- `accel_bias` (`np.ndarray`): b_a, (3,).
- `gyro_bias` (`np.ndarray`): b_g, (3,).
- `covariance` (`np.ndarray`): P, error-state covariance, (27, 27).

### Trajectory

Poses and body-frame twist on a common time base.

**File:** [evaluation.py](evaluation.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `times` (`np.ndarray`): (N,), s.
- `positions` (`np.ndarray`): World/odom-frame positions, (N, 3).
- `rotations` (`np.ndarray`): R_world_base, (N, 3, 3).
- `velocity_body` (`np.ndarray`): Linear velocity in the base frame, (N, 3).

### ErrorSeries

Per-sample errors on the ground-truth time base.

**File:** [evaluation.py](evaluation.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `times` (`np.ndarray`): (N,), s, relative to the window start.
- `position_error` (`np.ndarray`): p_est - p_gt, world frame, (N, 3).
- `velocity_error_body` (`np.ndarray`): v_est - v_gt, each in its own base frame, (N, 3).
- `euler_error` (`np.ndarray`): (roll, pitch, yaw)_est - (roll, pitch, yaw)_gt, wrapped, rad, (N, 3).
- `truth` (`Trajectory`)
- `estimate` (`Trajectory`)

### CommandSegment

One constant-command stretch of a schedule.

**File:** [gait_commands.py](gait_commands.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `name` (`str`): Label used in logs and results (e.g. "forward_1").
- `duration` (`float`): Length, s (simulation time).
- `command` (`ControllerCommand`) = `ControllerCommand.NONE`: FSM command sent for the first command_hold_s (default COMMAND_HOLD_S) of the segment, NONE for none.
- `lx` (`float`) = `0.0`
- `ly` (`float`) = `0.0`
- `rx` (`float`) = `0.0`

### PoseSample

One world-frame pose.

**File:** [ground_truth.py](ground_truth.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `time` (`float`): Stamp, s.
- `position` (`np.ndarray`): p, (3,).
- `rotation` (`np.ndarray`): R_world_base, (3, 3).

### GroundTruthSample

Ground-truth pose and twist at one time.

**File:** [ground_truth.py](ground_truth.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `time` (`float`): Stamp, s.
- `position` (`np.ndarray`): Base position, world frame, (3,).
- `rotation` (`np.ndarray`): R_world_base, (3, 3).
- `velocity_world` (`np.ndarray`): Base linear velocity, world frame, (3,).
- `velocity_body` (`np.ndarray`): R^T v_world, base frame, (3,).
- `angular_velocity_body` (`np.ndarray`): Base angular velocity, base frame, (3,).

### ReplayInputs

Per-IMU-sample filter inputs.

**File:** [replay.py](replay.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `times` (`np.ndarray`): IMU stamps, (N,).
- `accel` (`np.ndarray`)
- `gyro` (`np.ndarray`)
- `quaternions_wxyz` (`np.ndarray`): IMU orientation, (N, 4): initialization, the no-contact hold, and the measurement update when orientation_source is not FILTER.
- `foot_positions_body` (`np.ndarray`): Forward kinematics from the latest joint state, (N, 4, 3).
- `force_magnitudes` (`np.ndarray`): Latest |f| per foot, (N, 4).
- `force_age` (`np.ndarray`): t_imu - t_force per foot, s, (N, 4); inf before the first force.
- `joints_available` (`np.ndarray`): True once a joint state has arrived, (N,).
- `foot_angular_velocities_body` (`np.ndarray | None`) = `None`: Foot angular velocity relative to the base from the latest joint state, base axes, rad/s, (N, 4, 3); None if the bag has no joint velocities. Used by the rolling-foot term.

### SyntheticLog

Ground truth and measurements for one synthetic run.

**File:** [synthetic_data.py](synthetic_data.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `times` (`np.ndarray`): (N,).
- `positions` (`np.ndarray`)
- `velocities` (`np.ndarray`)
- `rotations` (`np.ndarray`): True R_world_base, (N, 3, 3).
- `foot_positions_world` (`np.ndarray`): True foot positions, (N, 4, 3).
- `contact_flags` (`np.ndarray`): True stance flags, (N, 4).
- `accel_measured` (`np.ndarray`)
- `gyro_measured` (`np.ndarray`)
- `foot_positions_body_measured` (`np.ndarray`): Noisy forward-kinematics foot positions, base frame, (N, 4, 3).

### FollowerGains

Waypoint-follower settings.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `gain` (`float`) = `0.8`: Proportional gain k, 1/s.
- `max_speed` (`float`) = `0.2`: Commanded speed limit, m/s.
- `min_speed` (`float`) = `0.05`: Commanded speed floor while outside the tolerance, m/s (the controller stops stepping below 0.03 m/s).
- `tolerance` (`float`) = `0.05`: A waypoint counts as reached when |e_xy| < tolerance, m (per the feedback source, which is what the robot "knows").
- `yaw_gain` (`float`) = `1.0`: Heading-hold gain, 1/s: w_cmd = k_psi * wrap(psi0 - psi).
- `max_yaw_rate` (`float`) = `0.15`: Heading-hold limit, rad/s; kept below the controller's 0.2 rad/s stepping threshold so heading hold alone never forces stepping.

## Enumerations

### OrientationSource

Where the base orientation comes from after start-up.

**File:** [ekf_core.py](ekf_core.py)

**Inherits from:** `str`, `Enum`

#### Cases

- `FILTER` = `'filter'`
- `IMU_TILT` = `'imu_tilt'`
- `IMU_FULL` = `'imu_full'`

#### Methods

- `__str__(self)` → `str`: Return the parameter string.

### ControllerCommand

FSM transition command the controller reads from control_input_msgs/Inputs.command.

**File:** [gait_commands.py](gait_commands.py)

**Inherits from:** `IntEnum`

#### Cases

- `NONE` = `0`: no transition
- `PASSIVE` = `1`: any state -> Passive
- `DOWN_OR_STAND` = `2`: Passive -> FixedDown, FixedDown -> FixedStand, FixedStand -> FixedDown, Trotting -> FixedStand
- `TROT` = `4`: FixedStand -> Trotting

### Scenario

Open-loop command schedule the driver can run.

**File:** [gait_commands.py](gait_commands.py)

**Inherits from:** `StrEnum`

#### Cases

- `STAND` = `'stand'`: stand still for stand_time
- `STAND_TROT` = `'stand_trot'`: stand up and enter Trotting, then end (hand-over to a closed-loop tool)
- `TROT_TEST` = `'trot_test'`: stand, trot in place, walk briefly
- `STRAIGHT` = `'straight'`: walk forward side_length
- `TURN_TEST` = `'turn_test'`: forward, one arc turn of turn_angle_deg, forward
- `BOX` = `'box'`: square at constant heading: forward, strafe left, backward, strafe right
- `SQUARE` = `'square'`: four sides with 90 degree left turns

### TurnMode

How the schedules turn a corner.

**File:** [gait_commands.py](gait_commands.py)

**Inherits from:** `StrEnum`

#### Cases

- `ARC` = `'arc'`: keep walking forward while turning (radius about v / w)
- `IN_PLACE` = `'in_place'`: stop and turn on the spot

### TwistFrame

Frame the published odometry twist is expressed in.

**File:** [odometry_output.py](odometry_output.py)

**Inherits from:** `StrEnum`

#### Cases

- `BASE` = `'base'`: REP 105: twist in the child (base) frame
- `WORLD` = `'world'`: twist in the odom/world frame, for the OCS2 controller's FromOdomTopic

### FollowerPhase

Phase of the follower at the current corner.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Inherits from:** `StrEnum`

#### Cases

- `MOVE` = `'move'`: walking toward the current corner
- `DWELL` = `'dwell'`: at the corner, holding a zero command

### FollowerEvent

Event published on waypoint_follower/events.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Inherits from:** `StrEnum`

#### Cases

- `START` = `'start'`: origin fixed, waypoints published
- `REACHED` = `'reached'`: corner within tolerance (per feedback)
- `DWELL_DONE` = `'dwell_done'`: end of the hold at a corner
- `TIMEOUT` = `'timeout'`: corner not reached in time
- `DONE` = `'done'`: all corners visited

## Functions

### bag_reader.convert_odometry_messages_to_log

Convert a list of nav_msgs/Odometry messages to an OdometryLog sorted by stamp.

**File:** [bag_reader.py](bag_reader.py)

**Declaration:**

```python
def convert_odometry_messages_to_log( messages : list ) -> OdometryLog | None:
```

#### Parameters

- `messages` (`list`): Messages in any order.

#### Returns

- `OdometryLog | None`: Arrays, or None for an empty list.

#### Algorithmic Pseudocode

```text
no messages: none
stack position, quaternion ( w, x, y, z ), linear and angular velocity and stamp per message ; sort all by stamp
```

### bag_reader.load_run_log

Load a rosbag2 directory into a RunLog.

**File:** [bag_reader.py](bag_reader.py)

**Declaration:**

```python
def load_run_log( bag_path : str, topics : dict | None = None ) -> RunLog:
```

#### Parameters

- `bag_path` (`str`): Bag directory (as written by ``ros2 bag record -o``).
- `topics` (`dict | None`): Overrides for DEFAULT_TOPICS. Optional.

#### Returns

- `RunLog`: Arrays sorted by header stamp.

#### Algorithmic Pseudocode

```text
read every wanted message ; segment names keep their receive time + median( IMU stamp - receive )
sort each stream by header stamp and stack into arrays
```

### bag_reader.load_odometry_log

Load one nav_msgs/Odometry topic of a rosbag2 directory.

**File:** [bag_reader.py](bag_reader.py)

**Declaration:**

```python
def load_odometry_log( bag_path : str, topic : str ) -> OdometryLog | None:
```

#### Parameters

- `bag_path` (`str`): Bag directory (as written by ``ros2 bag record -o``).
- `topic` (`str`): Odometry topic, for example /state_estimation/odom.

#### Returns

- `OdometryLog | None`: Arrays sorted by header stamp, or None if the bag has no such messages.

#### Algorithmic Pseudocode

```text
read every message of the topic ; sort by header stamp and stack into arrays
```

### bag_reader.get_segment_intervals

Get (name, start, end) per driver segment.

**File:** [bag_reader.py](bag_reader.py)

**Declaration:**

```python
def get_segment_intervals( run : RunLog ) -> list[ tuple[ str, float, float ] ]:
```

#### Parameters

- `run` (`RunLog`): Recorded run.

#### Returns

- `list[ tuple[ str, float, float ] ]`: Segment intervals in stamp time, s; the last one ends at infinity.

#### Algorithmic Pseudocode

```text
segment k runs from t_k to t_{k+1} ; the last runs to infinity
```

### bias_experiments.compute_hysteresis_contact_flags

Compute Schmitt-trigger contact flags: enter stance above on, leave below off.

**File:** [bias_experiments.py](bias_experiments.py)

**Declaration:**

```python
def compute_hysteresis_contact_flags( magnitudes : np.ndarray, on_threshold : float, off_threshold : float ) -> np.ndarray:
```

#### Parameters

- `magnitudes` (`np.ndarray`): Foot force magnitudes, N; shape (N, 4).
- `on_threshold` (`float`): Swing -> stance threshold, N.
- `off_threshold` (`float`): Stance -> swing threshold, N.

#### Returns

- `ndarray of bool, shape (N, 4)`: Stance flags.

#### Mathematical Pseudocode

```text
c_k = |f_k| > off   if c_{k-1}   else   |f_k| > on
```

### bias_experiments.compute_trimmed_contact_flags

Compute contact flags with the first and last part of each stance treated as swing.

**File:** [bias_experiments.py](bias_experiments.py)

**Declaration:**

```python
def compute_trimmed_contact_flags( flags : np.ndarray, times : np.ndarray, trim_start : float, trim_end : float ) -> np.ndarray:
```

#### Parameters

- `flags` (`np.ndarray`): Stance flags; shape (N, 4).
- `times` (`np.ndarray`): Sample stamps, s; shape (N,).
- `trim_start` (`float`): Time removed from the start and the end of each stance, s.
- `trim_end` (`float`): Time removed from the start and the end of each stance, s.

#### Returns

- `ndarray of bool, shape (N, 4)`: Trimmed stance flags.

#### Mathematical Pseudocode

```text
for each stance interval [t0, t1] of each foot: c(t) = c(t) and t0 + trim_start <= t <= t1 - trim_end
```

### bias_experiments.compute_reconstructed_times

Compute a rebuilt 1 kHz time base from quantized stamps.

**File:** [bias_experiments.py](bias_experiments.py)

**Declaration:**

```python
def compute_reconstructed_times( times : np.ndarray, step : float = PHYSICS_STEP, max_lead : float = 0.003 ) -> np.ndarray:
```

#### Parameters

- `times` (`np.ndarray`): Recorded stamps, s; shape (N,).
- `step` (`float`): Physics step, s.
- `max_lead` (`float`): Largest allowed lead of the rebuilt time over the stamp, s.

#### Returns

- `ndarray, shape (N,)`: Rebuilt stamps, s.

#### Mathematical Pseudocode

```text
t_hat_k = t_hat_{k-1} + h ; if t_k - t_hat_k > h: t_hat_k = t_k ; t_hat_k <= t_k + max_lead
```

### bias_experiments.run_replay_variant

Run the replay like replay.run_replay, with optional overrides.

**File:** [bias_experiments.py](bias_experiments.py)

**Declaration:**

```python
def run_replay_variant( inputs               : ReplayInputs,
                        noise                : EkfNoise,
                        contact_flags        : np.ndarray | None = None,
                        times                : np.ndarray | None = None,
                        foot_omega_rel_body  : np.ndarray | None = None,
                        foot_radius          : float             = FOOT_RADIUS,
                        foot_force_threshold : float             = 15.0,
                        foot_force_timeout   : float             = 0.05,
                        pitch_only           : bool              = False ) -> Trajectory:
```

#### Parameters

- `inputs` (`ReplayInputs`): From replay.build_replay_inputs.
- `noise` (`EkfNoise`): Noise parameters.
- `contact_flags` (`np.ndarray | None`): Stance flags per sample, (N, 4); default = |f| > threshold. Optional.
- `times` (`np.ndarray | None`): Time base for dt, (N,); default = message stamps. Optional.
- `foot_omega_rel_body` (`np.ndarray | None`): Foot angular velocity relative to the base, (N, 4, 3). If given, stance foot positions advance by the pure-rolling centre velocity before each step: d_i += R v_c,i dt (nominal state only). Optional.
- `foot_radius` (`float`): Foot sphere radius for the rolling term, m.
- `foot_force_threshold` (`float`): Same meaning as the node parameters.
- `foot_force_timeout` (`float`): Same meaning as the node parameters.
- `pitch_only` (`bool`): Use only the base-y component of the base angular velocity as well (the foot-relative rate is masked by the caller), i.e. forward rolling only.

#### Returns

- `Trajectory`: Estimate after every processed IMU sample.

#### Mathematical Pseudocode

```text
same loop as replay.run_replay, with contacts, time base and rolling term replaceable
```

### contact.compute_force_magnitude

Compute the magnitude of a force vector.

**File:** [contact.py](contact.py)

**Declaration:**

```python
def compute_force_magnitude( force : np.ndarray ) -> float:
```

#### Parameters

- `force` (`np.ndarray`): f = (f_x, f_y, f_z) in any frame, N; shape (3,).

#### Returns

- `float`: |f|, N. Frame-independent, so the sensor frame does not matter.

#### Mathematical Pseudocode

```text
|f| = sqrt( f_x^2 + f_y^2 + f_z^2 )
```

### contact.is_foot_in_stance

Determine whether each foot is in stance by thresholding its force magnitude.

**File:** [contact.py](contact.py)

**Declaration:**

```python
def is_foot_in_stance( force_magnitudes : np.ndarray, threshold : float ) -> np.ndarray:
```

#### Parameters

- `force_magnitudes` (`np.ndarray`): |f_i| for FL, FR, RL, RR, N; shape (4,).
- `threshold` (`float`): Stance threshold, N.

#### Returns

- `ndarray of bool, shape (4,)`: contact_i = |f_i| > threshold.

#### Mathematical Pseudocode

```text
contact_i = |f_i| > threshold
```

### contact.is_foot_force_stale

Determine whether each foot's force reading is missing or older than a timeout.

**File:** [contact.py](contact.py)

**Declaration:**

```python
def is_foot_force_stale( last_force_times : np.ndarray, now : float, timeout : float ) -> np.ndarray:
```

#### Parameters

- `last_force_times` (`np.ndarray`): Stamp of the latest force message per foot, s. NaN if none yet; shape (4,).
- `now` (`float`): Current stamp (e.g. the IMU message stamp), s.
- `timeout` (`float`): Maximum accepted age, s.

#### Returns

- `ndarray of bool, shape (4,)`: stale_i = (t_i is NaN) or (now - t_i > timeout).

#### Mathematical Pseudocode

```text
stale_i = isnan( t_i ) or ( now - t_i > timeout )
```

### DriveRobotNode.__init__

Declare parameters, build the schedule, and create the publishers and timer.

**File:** [drive_robot_node.py](drive_robot_node.py)

**Declaration:**

```python
def __init__( self ) -> None:
```

#### Algorithmic Pseudocode

```text
segments = build_schedule( scenario and its parameters ) ; timing and detection settings from the parameters
start time, subscription time and initial joints = none until the controller is ready
subscribe to the joint states ; create the control input and segment publishers and the steady-clock command timer
```

### DriveRobotNode.joint_states_callback

Record the initial joint angles and detect the first leg motion.

**File:** [drive_robot_node.py](drive_robot_node.py)

**Declaration:**

```python
def joint_states_callback( self, message : JointState ) -> None:
```

#### Parameters

- `message` (`JointState`): Joint angles, rad, in the message's own order.

#### Algorithmic Pseudocode

```text
q = the message's joint angles
first message ( or a different joint count ): q_0 = q ; otherwise moved = has_joints_moved( q, q_0, threshold )
```

### DriveRobotNode.command_timer_callback

Publish the command for the current schedule time.

**File:** [drive_robot_node.py](drive_robot_node.py)

**Declaration:**

```python
def command_timer_callback( self ) -> None:
```

#### Algorithmic Pseudocode

```text
t = sim time ; return before /clock arrives
not started: wait for the controller and the first transition, then start
( segment, command ) = get_command_at( segments, t - t_start, hold )
past the end: publish a zero input and finish ; otherwise publish ( command, lx, ly, rx ) and the segment name
```

### DriveRobotNode.__initialize_schedule_when_ready

Wait for the controller, confirm the first transition, then start the schedule clock.

**File:** [drive_robot_node.py](drive_robot_node.py)

**Declaration:**

```python
def __initialize_schedule_when_ready( self, now : float ) -> None:
```

#### Parameters

- `now` (`float`): Current sim time, s.

#### Algorithmic Pseudocode

```text
no controller subscribed: return
first subscribed tick: t_sub = t ; until t - t_sub >= discovery margin: publish a zero input
legs not moving: resend the first transition command ( give up after the timeout )
legs moving: t_start = t
```

### drive_robot_node.main

Create the driver and spin it until the schedule finishes.

**File:** [drive_robot_node.py](drive_robot_node.py)

**Declaration:**

```python
def main( args : list[ str ] | None = None ) -> None:
```

#### Parameters

- `args` (`list[str] | None`): Command-line arguments for rclpy; None uses sys.argv.

#### Algorithmic Pseudocode

```text
initialize rclpy ; node = DriveRobotNode()
spin once at a time until the schedule is done ; destroy the node
```

### ekf_core.compute_skew

Compute the skew-symmetric matrix [w]x such that [w]x u = w x u.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_skew( vector : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `vector` (`np.ndarray`): w; shape (3,).

#### Returns

- `ndarray, shape (3, 3)`: [w]x.

#### Mathematical Pseudocode

```text
[w]x = [ [ 0, -z, y ], [ z, 0, -x ], [ -y, x, 0 ] ]
```

### ekf_core.compute_so3_exp

Map a rotation vector to a rotation matrix (Rodrigues' formula).

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_so3_exp( rotation_vector : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `rotation_vector` (`np.ndarray`): phi; shape (3,).

#### Returns

- `ndarray, shape (3, 3)`: Exp(phi).

#### Mathematical Pseudocode

```text
theta = |phi|; Exp(phi) = I + sin(theta)/theta [phi]x
                         + (1 - cos(theta))/theta^2 [phi]x^2
```

### ekf_core.compute_so3_log

Map a rotation matrix to its rotation vector (inverse of compute_so3_exp).

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_so3_log( rotation : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `rotation` (`np.ndarray`): R; shape (3, 3).

#### Returns

- `ndarray, shape (3,)`: phi = Log(R), |phi| <= pi.

#### Mathematical Pseudocode

```text
theta = arccos( ( trace(R) - 1 ) / 2 )
phi = theta / ( 2 sin(theta) ) * [ R32 - R23, R13 - R31, R21 - R12 ]   (small theta: 1/2 [ ... ])

robust alternative near theta = pi: take the axis from the eigenvector of R for eigenvalue 1
```

### ekf_core.compute_orthonormalized_rotation

Project a nearly orthonormal matrix back onto SO(3).

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_orthonormalized_rotation( rotation : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `rotation` (`np.ndarray`): R, possibly with small numerical drift; shape (3, 3).

#### Returns

- `ndarray, shape (3, 3)`: Closest rotation matrix to R.

#### Mathematical Pseudocode

```text
R = U S V^T  ->  U V^T, with the sign fixed so det = +1
```

### ekf_core.compute_rotation_from_quaternion

Convert a unit quaternion (w, x, y, z) to a rotation matrix.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_rotation_from_quaternion( quaternion_wxyz : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `quaternion_wxyz` (`np.ndarray`): Normalized internally; shape (4,).

#### Returns

- `ndarray, shape (3, 3)`: R.

#### Mathematical Pseudocode

```text
q = q / |q|
R = standard quaternion-to-matrix formula
```

### ekf_core.compute_quaternion_from_rotation

Convert a rotation matrix to a unit quaternion (w, x, y, z), w >= 0.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_quaternion_from_rotation( rotation : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `rotation` (`np.ndarray`): R; shape (3, 3).

#### Returns

- `ndarray, shape (4,)`: q.

#### Mathematical Pseudocode

```text
branch on the largest of trace(R), R00, R11, R22 (Shepperd's method)
q = q / |q| ; q = -q if w < 0
```

### ekf_core.get_foot_slice

Get the error-state slice for one foot's position.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def get_foot_slice( foot_index : int ) -> slice:
```

#### Parameters

- `foot_index` (`int`): 0..3 for FL, FR, RL, RR.

#### Returns

- `slice`: Slice into the 27-dim error state.

#### Mathematical Pseudocode

```text
start = 9 + 3 i ; slice = [ start, start + 3 )
```

### ekf_core.get_initial_state

Build the initial state from the IMU orientation and leg kinematics.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def get_initial_state( rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
```

#### Parameters

- `rotation` (`np.ndarray`): Initial R_world_base from the IMU; shape (3, 3).
- `foot_positions_body` (`np.ndarray`): Foot positions in the base frame from forward kinematics; shape (4, 3).
- `noise` (`EkfNoise`): Supplies the initial standard deviations.

#### Returns

- `EkfState`: Initial state.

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
offset_i = R s_i ; height = -mean(offset_i,z) ; p = [0, 0, height]
```

### ekf_core.get_reinitialized_state

Rebuild the state from the IMU orientation and leg kinematics while no foot is in contact.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def get_reinitialized_state( state : EkfState, rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Current state.
- `rotation` (`np.ndarray`): R_world_base from the IMU; shape (3, 3).
- `foot_positions_body` (`np.ndarray`): Foot positions in the base frame from forward kinematics; shape (4, 3).
- `noise` (`EkfNoise`): Supplies the initial standard deviations.

#### Returns

- `EkfState`: Reinitialized state: position p0 + ( p_x, p_y, 0 ), velocity zero, rotation from the IMU, feet shifted like the position, biases of state, covariance of get_initial_state.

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

#### Mathematical Pseudocode

```text
x0 = get_initial_state( R, s, noise ) ; shift = [ p_x, p_y, 0 ]
p = p0 + shift ; d_i = d0_i + shift ; keep b_a, b_g
```

#### Assumptions and Limitations

- With no stance foot nothing observes velocity, and IMU-only integration drifts with the accelerometer bias (about 0.1 m/s² in simulation: 6 m of height error in 12 s with the robot lying in OCS2's passive mode, REPORT.md Phase 4). OCS2 stands up with the estimate, so the hold matters with `FromOdomTopic`.
- Assumes the feet are at ground height. A robot lying on its belly with limp legs reads a few centimetres low (0.048 m against a true 0.068 m).
- A brief flight phase shorter than the hold time is unaffected.
- The covariance reset also resets the bias uncertainty, so the bias estimates re-converge after the robot stands up.

### ekf_core.compute_process_jacobian

Linearize the discrete IMU propagation with respect to the error state.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_process_jacobian( state : EkfState, accel_corrected : np.ndarray, gyro_corrected : np.ndarray, dt : float ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): State before propagation.
- `accel_corrected` (`np.ndarray`): a_hat = a_meas - b_a, body frame; shape (3,).
- `gyro_corrected` (`np.ndarray`): w_hat = w_meas - b_g, body frame; shape (3,).
- `dt` (`float`): Time step, s.

#### Returns

- `ndarray, shape (27, 27)`: F.

#### Mathematical Pseudocode

```text
dp' = dp + dv dt - 1/2 R [a_hat]x dtheta dt^2 - 1/2 R db_a dt^2
dv' = dv - R [a_hat]x dtheta dt - R db_a dt
dtheta' = Exp(w_hat dt)^T dtheta - db_g dt
dd', db' unchanged
```

### ekf_core.compute_process_noise

Compute the discrete process-noise covariance Q.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_process_noise( contact_flags : np.ndarray, dt : float, noise : EkfNoise ) -> np.ndarray:
```

#### Parameters

- `contact_flags` (`np.ndarray`): True for stance feet, order FL, FR, RL, RR; shape (4,).
- `dt` (`float`): Time step, s.
- `noise` (`EkfNoise`): Noise parameters.

#### Returns

- `ndarray, shape (27, 27)`: Q.

#### Mathematical Pseudocode

```text
Q = diag(sigma^2 dt); stance feet get a small sigma (zero foot velocity),
swing feet a huge one (free to move)
```

### ekf_core.compute_predicted_covariance

Compute the predicted error-state covariance.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_predicted_covariance( covariance : np.ndarray, jacobian : np.ndarray, process_noise : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `covariance` (`np.ndarray`): P at time k; shape (27, 27).
- `jacobian` (`np.ndarray`): F; shape (27, 27).
- `process_noise` (`np.ndarray`): Q; shape (27, 27).

#### Returns

- `ndarray, shape (27, 27)`: P' = F P F^T + Q, symmetrized.

#### Mathematical Pseudocode

```text
P' = F P F^T + Q ; P' = ( P' + P'^T ) / 2
```

### ekf_core.apply_imu_prediction

Apply the IMU motion model: propagate the state with one IMU sample.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def apply_imu_prediction( state          : EkfState,
                          accel_measured : np.ndarray,
                          gyro_measured  : np.ndarray,
                          contact_flags  : np.ndarray,
                          dt             : float,
                          noise          : EkfNoise,
                          gravity        : float = GRAVITY ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): State at time k.
- `accel_measured` (`np.ndarray`): Accelerometer specific force, body frame; shape (3,).
- `gyro_measured` (`np.ndarray`): Gyroscope angular rate, body frame; shape (3,).
- `contact_flags` (`np.ndarray`): True for stance feet; shape (4,).
- `dt` (`float`): Time step, s.
- `noise` (`EkfNoise`): Noise parameters.
- `gravity` (`float`): Gravity magnitude |g|, m/s^2; g = ( 0, 0, -|g| ) in the world frame (z up). Default `GRAVITY` (9.81).

#### Returns

- `EkfState`: Predicted state at time k+1.

#### Mathematical Formulation

**Nominal state**

$$
\hat a = a_m - b_a
$$

$$
\hat\omega = \omega_m - b_g
$$

$$
g = (0,\ 0,\ -\lvert g\rvert)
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
g = ( 0, 0, -|g| ) ; a_hat = a_m - b_a ; w_hat = w_m - b_g ; a_world = R a_hat + g
p' = p + v dt + 1/2 a_world dt^2 ; v' = v + a_world dt ; R' = R Exp(w_hat dt)
P' = F P F^T + Q
```

### ekf_core.compute_rolled_foot_positions

Compute the stance-foot positions after the foot spheres roll for one step.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_rolled_foot_positions( foot_positions              : np.ndarray,
                                   rotation                    : np.ndarray,
                                   foot_center_velocities_body : np.ndarray,
                                   contact_flags               : np.ndarray,
                                   dt                          : float ) -> np.ndarray:
```

#### Parameters

- `foot_positions` (`np.ndarray`): d, foot positions in the world frame, m; shape (4, 3).
- `rotation` (`np.ndarray`): R = R_world_base; shape (3, 3).
- `foot_center_velocities_body` (`np.ndarray`): v_c, rolling foot-sphere centre velocities, base axes, m/s; shape (4, 3).
- `contact_flags` (`np.ndarray`): True for stance feet; swing feet are left unchanged; shape (4,).
- `dt` (`float`): Time step, s.

#### Returns

- `ndarray, shape (4, 3)`: d_i + R v_c,i dt for stance feet, d_i for swing feet.

#### Mathematical Pseudocode

```text
d_i' = d_i + R v_c,i dt   if foot i is in stance
d_i' = d_i                otherwise
```

### ekf_core.apply_rolling_foot_motion

Apply the rolling-foot motion to the nominal stance-foot positions.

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
- `foot_center_velocities_body` (`np.ndarray`): v_c, rolling foot-sphere centre velocities, base axes, m/s; shape (4, 3).
- `contact_flags` (`np.ndarray`): True for stance feet; shape (4,).
- `dt` (`float`): Time step, s.

#### Returns

- `EkfState`: State with the stance feet moved by R v_c dt.

#### Mathematical Formulation

The filter models a stance foot as fixed in the world, but the kinematics measure the centre of the foot sphere, which moves when the sphere rolls. Before each prediction, each stance foot moves with its sphere centre:

$$
d_i^{+} = d_i + R \, v_{c,i} \, \Delta t
$$

and each swing foot stays where it is:

$$
d_i^{+} = d_i
$$

#### Mathematical Pseudocode

```text
d' = compute_rolled_foot_positions( d, R, v_c, contact, dt )
```

#### Assumptions and Limitations

- Only the nominal state changes; the process Jacobian and noise do not model the term, so the filter does not know the foot moves (REPORT.md, Task B: this is a candidate cause of the larger yaw error in some runs).

### ekf_core.compute_predicted_foot_positions_body

Predict the forward-kinematics measurement from the state.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_predicted_foot_positions_body( state : EkfState ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current state.

#### Returns

- `ndarray, shape (4, 3)`: s_hat_i = R^T (d_i - p) for each foot.

#### Mathematical Pseudocode

```text
s_hat_i = R^T ( d_i - p )
```

### ekf_core.compute_measurement_jacobian

Linearize the foot-position measurement with respect to the error state.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_measurement_jacobian( state : EkfState ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current state.

#### Returns

- `ndarray, shape (12, 27)`: H.

#### Mathematical Pseudocode

```text
s_i = R^T (d_i - p), R = R_hat Exp(dtheta)
ds_i = -R^T dp + [s_hat_i]x dtheta + R^T dd_i
```

### ekf_core.compute_kinematics_residual

Compute the stacked foot-position residual.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_kinematics_residual( state : EkfState, foot_positions_body_measured : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Predicted state.
- `foot_positions_body_measured` (`np.ndarray`): Foot positions in the base frame from forward kinematics; shape (4, 3).

#### Returns

- `ndarray, shape (12,)`: r = s_meas - s_hat, stacked FL, FR, RL, RR.

#### Mathematical Pseudocode

```text
r = vec( s_meas - s_hat )
```

### ekf_core.compute_kalman_gain

Compute the Kalman gain.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_kalman_gain( covariance : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `covariance` (`np.ndarray`): Predicted covariance P; shape (27, 27).
- `jacobian` (`np.ndarray`): Measurement Jacobian H; shape (12, 27).
- `measurement_noise` (`np.ndarray`): N; shape (12, 12).

#### Returns

- `ndarray, shape (27, 12)`: K.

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
K = P H^T inverse(S)

robust alternative: K = solve( S, H P ).T  (S and P symmetric)
```

#### Assumptions and Limitations

- Uses the explicit inverse; the solver form `solve(S, H P)^T` is the robust alternative. On the synthetic trot the two agree to about 1e-13.

### ekf_core.compute_joseph_covariance

Compute the updated covariance in Joseph form.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_joseph_covariance( covariance : np.ndarray, gain : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `covariance` (`np.ndarray`): Predicted covariance P; shape (27, 27).
- `gain` (`np.ndarray`): K; shape (27, 12).
- `jacobian` (`np.ndarray`): H; shape (12, 27).
- `measurement_noise` (`np.ndarray`): N; shape (12, 12).

#### Returns

- `ndarray, shape (27, 27)`: Updated covariance.

#### Mathematical Pseudocode

```text
P = (I - K H) P (I - K H)^T + K N K^T   (Joseph form)
```

### ekf_core.update_state_with_error

Inject an estimated error-state correction into the nominal state.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def update_state_with_error( state : EkfState, error : np.ndarray, covariance : np.ndarray ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): State before injection.
- `error` (`np.ndarray`): dx; shape (27,).
- `covariance` (`np.ndarray`): Updated covariance; shape (27, 27).

#### Returns

- `EkfState`: Corrected state.

#### Mathematical Pseudocode

```text
p += dp ; v += dv ; R = R Exp(dtheta) ; d += dd ; b += db
```

### ekf_core.update_state_with_kinematics

Correct the state with forward-kinematics foot positions (measurement update).

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def update_state_with_kinematics( state : EkfState, foot_positions_body_measured : np.ndarray, noise : EkfNoise ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Predicted state.
- `foot_positions_body_measured` (`np.ndarray`): Foot positions in the base frame from forward kinematics; shape (4, 3).
- `noise` (`EkfNoise`): Noise parameters.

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
r = s_meas - s_hat ; S = H P H^T + N ; K = P H^T S^-1 ; dx = K r
P = (I - K H) P (I - K H)^T + K N K^T   (Joseph form)
```

### ekf_core.compute_tilt_residual

Compute the tilt residual: the measured minus the predicted world up direction in the base frame.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_tilt_residual( state : EkfState, rotation_measured : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Predicted state.
- `rotation_measured` (`np.ndarray`): R_m = R_world_base from the IMU's orientation output; shape (3, 3).

#### Returns

- `ndarray, shape (3,)`: r = R_m^T e_z - R_hat^T e_z. It does not depend on either heading.

#### Mathematical Pseudocode

```text
r = R_m^T e_z - R_hat^T e_z
```

### ekf_core.compute_tilt_jacobian

Linearize the tilt measurement with respect to the error state.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_tilt_jacobian( state : EkfState ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current state.

#### Returns

- `ndarray, shape (3, 27)`: H, nonzero only in the rotation-error columns: [u]x with u = R_hat^T e_z.

#### Mathematical Pseudocode

```text
u = R^T e_z, R = R_hat Exp(dtheta):  u ~ Exp(-dtheta) u_hat ~ u_hat + [u_hat]x dtheta
H_theta = [u_hat]x  (rank 2: a rotation about u, the heading, is not observed)
```

### ekf_core.compute_orientation_residual

Compute the full orientation residual in the right (base-frame) error convention.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_orientation_residual( state : EkfState, rotation_measured : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Predicted state.
- `rotation_measured` (`np.ndarray`): R_m = R_world_base from the IMU's orientation output; shape (3, 3).

#### Returns

- `ndarray, shape (3,)`: r = Log( R_hat^T R_m ).

#### Mathematical Pseudocode

```text
R_m = R_hat Exp(dtheta)  =>  r = Log( R_hat^T R_m )
```

### ekf_core.compute_orientation_jacobian

Get the Jacobian of the full orientation measurement with respect to the error state.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def compute_orientation_jacobian() -> np.ndarray:
```

#### Returns

- `ndarray, shape (3, 27)`: H = [ 0  0  I  0 ... ] (identity in the rotation-error columns).

#### Mathematical Pseudocode

```text
r = dtheta  =>  H_theta = I
```

### ekf_core.update_state_with_measurement

Correct the state with one linearized measurement (generic EKF update, Joseph form).

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def update_state_with_measurement( state : EkfState, residual : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Predicted state.
- `residual` (`np.ndarray`): r = z - h( x_hat ); shape (m,).
- `jacobian` (`np.ndarray`): H; shape (m, 27).
- `measurement_noise` (`np.ndarray`): N; shape (m, m).

#### Returns

- `EkfState`: Corrected state.

#### Mathematical Pseudocode

```text
K = P H^T ( H P H^T + N )^-1 ; dx = K r ; P = (I - K H) P (I - K H)^T + K N K^T ; inject dx
```

### ekf_core.update_state_with_imu_orientation

Correct the state with the IMU's orientation output, as chosen by `source`.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def update_state_with_imu_orientation( state             : EkfState,
                                       rotation_measured : np.ndarray,
                                       source            : OrientationSource,
                                       noise             : EkfNoise ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): Predicted state.
- `rotation_measured` (`np.ndarray`): R_m = R_world_base from the IMU (world frame = the filter's world at start-up); shape (3, 3).
- `source` (`OrientationSource`): FILTER: no update. IMU_TILT: roll and pitch only. IMU_FULL: the full orientation.
- `noise` (`EkfNoise`): Supplies orientation_noise.

#### Returns

- `EkfState`: Corrected state (unchanged for FILTER).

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

#### Mathematical Pseudocode

```text
FILTER:   x
IMU_TILT: r = R_m^T e_z - R_hat^T e_z,  H_theta = [R_hat^T e_z]x
IMU_FULL: r = Log( R_hat^T R_m ),       H_theta = I
x = update_state_with_measurement( x, r, H, sigma^2 I )
```

#### Assumptions and Limitations

- A measurement update, not an overwrite, so the covariance stays consistent: the attitude correction also corrects the velocity, position and gyro bias through their correlations, and the published orientation covariance stays meaningful. Overwriting $R$ (what the controller's `linear_kalman` does) would leave $P$ claiming an attitude uncertainty the state no longer has, and would make the velocity and bias estimates inconsistent with the attitude.
- Applied at every processed IMU sample, with errors treated as independent from sample to sample. A real onboard-filter output is correlated over time, so on hardware raise `orientation_noise` (the 0.01 rad default suits simulation).
- **In Gazebo the IMU orientation is the true orientation** (checked against ground truth: within 0.06°, REPORT.md Level 2 Phase 1), so simulated results with `IMU_TILT` or `IMU_FULL` are optimistic. On the Go2 it is the IMU's onboard attitude filter: a legitimate measurement, but with its own errors, and its heading drifts or follows the magnetometer.
- `IMU_FULL` assumes the IMU's heading reference is the filter's (true at start-up, since the filter initializes from it).

### ekf_core.update_state_estimate

Fold one IMU sample and one kinematics measurement into the state (one predict-correct cycle).

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def update_state_estimate( state                        : EkfState,
                           accel_measured               : np.ndarray,
                           gyro_measured                : np.ndarray,
                           foot_positions_body_measured : np.ndarray,
                           contact_flags                : np.ndarray,
                           dt                           : float,
                           noise                        : EkfNoise,
                           rotation_measured            : np.ndarray | None = None,
                           orientation_source           : OrientationSource = OrientationSource.FILTER,
                           gravity                      : float             = GRAVITY ) -> EkfState:
```

#### Parameters

- `state` (`EkfState`): State at time k.
- `accel_measured` (`np.ndarray`): IMU sample, body frame; shape (3,).
- `gyro_measured` (`np.ndarray`): IMU sample, body frame; shape (3,).
- `foot_positions_body_measured` (`np.ndarray`): Forward-kinematics foot positions, base frame; shape (4, 3).
- `contact_flags` (`np.ndarray`): True for stance feet; shape (4,).
- `dt` (`float`): Time step, s.
- `noise` (`EkfNoise`): Noise parameters.
- `rotation_measured` (`np.ndarray | None`): R_m from the IMU's orientation output; used unless orientation_source is FILTER; shape (3, 3). Optional.
- `orientation_source` (`OrientationSource`): FILTER (default: the IMU orientation is not used here), IMU_TILT or IMU_FULL.
- `gravity` (`float`): Gravity magnitude |g|, m/s^2, passed to the prediction. Default `GRAVITY` (9.81).

#### Returns

- `EkfState`: State at time k+1.

#### Mathematical Pseudocode

```text
x' = apply_imu_prediction( x, imu, |g| )
x  = update_state_with_kinematics( x', s_meas )
if orientation_source is not FILTER:  x = update_state_with_imu_orientation( x, R_m )
```

### ekf_core.get_body_linear_velocity

Get the base linear velocity in the base frame.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def get_body_linear_velocity( state : EkfState ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current state.

#### Returns

- `ndarray, shape (3,)`: R^T v.

#### Mathematical Pseudocode

```text
v_b = R^T v
```

### ekf_core.get_body_angular_velocity

Get the bias-corrected angular velocity in the base frame.

**File:** [ekf_core.py](ekf_core.py)

**Declaration:**

```python
def get_body_angular_velocity( state : EkfState, gyro_measured : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current state.
- `gyro_measured` (`np.ndarray`): Gyroscope sample, body frame; shape (3,).

#### Returns

- `ndarray, shape (3,)`: w_m - b_g.

#### Mathematical Pseudocode

```text
w_b = w_m - b_g
```

### evaluation.build_trajectory

Build a Trajectory from odometry-style arrays.

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def build_trajectory( times : np.ndarray, positions : np.ndarray, quaternions_wxyz : np.ndarray, velocity_body : np.ndarray ) -> Trajectory:
```

#### Parameters

- `times` (`np.ndarray`): Stamps, s; shape (N,).
- `positions` (`np.ndarray`): Positions; shape (N, 3).
- `quaternions_wxyz` (`np.ndarray`): Orientations (w, x, y, z); shape (N, 4).
- `velocity_body` (`np.ndarray`): Linear velocity, base frame; shape (N, 3).

#### Returns

- `Trajectory`: With rotation matrices.

#### Mathematical Pseudocode

```text
R_k = R( q_k ) for each quaternion ; trajectory = ( t, p, R, v_b )
```

### evaluation.compute_euler_zyx

Compute (roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll).

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_euler_zyx( rotation : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `rotation` (`np.ndarray`): R; shape (3, 3).

#### Returns

- `ndarray, shape (3,)`: (roll, pitch, yaw), rad.

#### Mathematical Pseudocode

```text
roll = atan2(R21, R22) ; pitch = -asin(R20) ; yaw = atan2(R10, R00)
```

### evaluation.compute_wrapped_angle

Wrap angles to (-pi, pi].

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_wrapped_angle( angle : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `angle` (`np.ndarray`): Angles, rad.

#### Returns

- `ndarray`: Wrapped angles, rad.

#### Mathematical Pseudocode

```text
a = ( a + pi ) mod 2 pi - pi
```

### evaluation.compute_trajectory_at

Compute a trajectory sampled at given times.

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_trajectory_at( traj : Trajectory, times : np.ndarray ) -> Trajectory:
```

#### Parameters

- `traj` (`Trajectory`): Source trajectory.
- `times` (`np.ndarray`): Query times, s; shape (M,).

#### Returns

- `Trajectory`: Sampled trajectory.

#### Mathematical Pseudocode

```text
p(t), v(t) = linear interpolation ; R(t) = R at the nearest stamp
```

### evaluation.compute_aligned_trajectory

Align the estimate to the truth at one instant (translation + yaw only).

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_aligned_trajectory( estimate : Trajectory, truth : Trajectory, align_time : float ) -> Trajectory:
```

#### Parameters

- `estimate` (`Trajectory`): Raw trajectories.
- `truth` (`Trajectory`): Raw trajectories.
- `align_time` (`float`): t_a, s.

#### Returns

- `Trajectory`: Estimate expressed in the ground-truth world frame.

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
dpsi = yaw_gt(t_a) - yaw_est(t_a)
p' = Rz(dpsi) ( p - p(t_a) ) + p_gt(t_a) ; R' = Rz(dpsi) R
```

#### Assumptions and Limitations

- Roll and pitch are observable and are deliberately not aligned; their offsets remain in the errors.

### evaluation.compute_error_series

Align at t_start and compute errors on the truth samples in [t_start, t_end].

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_error_series( estimate : Trajectory, truth : Trajectory, t_start : float, t_end : float ) -> ErrorSeries:
```

#### Parameters

- `estimate` (`Trajectory`): Raw trajectories (estimate in odom, truth in world).
- `truth` (`Trajectory`): Raw trajectories (estimate in odom, truth in world).
- `t_start` (`float`): Evaluation window, s. Clipped to the overlap of both trajectories.
- `t_end` (`float`): Evaluation window, s. Clipped to the overlap of both trajectories.

#### Returns

- `ErrorSeries`: Errors at each ground-truth sample.

#### Mathematical Pseudocode

```text
window = [ t_start, t_end ] clipped to both ; align at t_start
e_p = p_est - p_gt ; e_v = v_est - v_gt ; e_euler = wrap( euler_est - euler_gt )
```

### evaluation.compute_path_length

Compute the horizontal path length, summed over samples spaced by `period`.

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_path_length( times : np.ndarray, positions : np.ndarray, period : float = PATH_SAMPLE_PERIOD ) -> float:
```

#### Parameters

- `times` (`np.ndarray`): Stamps, s; shape (N,).
- `positions` (`np.ndarray`): Positions, m; shape (N, 3).
- `period` (`float`): Sampling period of the path, s.

#### Returns

- `float`: sum_k |p_xy(t_k+1) - p_xy(t_k)|, t_k = t_0 + k * period, m.

#### Mathematical Formulation

$$
L = \sum_k \left\lVert p_{xy}(\tau_{k+1}) - p_{xy}(\tau_k) \right\rVert
$$

$$
\tau_k = t_0 + k h \ (\text{plus } t_N)
$$

#### Mathematical Pseudocode

```text
grid = t_0, t_0 + h, ... (+ t_N) ; L = sum_k | p_xy(grid_k+1) - p_xy(grid_k) |
```

### evaluation.compute_metrics

Compute the summary metrics of an ErrorSeries.

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def compute_metrics( errors : ErrorSeries ) -> dict:
```

#### Parameters

- `errors` (`ErrorSeries`): Errors over the evaluation window.

#### Returns

- `dict`: Final position error (3D, horizontal, vertical), RMS and max horizontal error, distance walked by truth and estimate with the percentage difference ((est - gt) / gt * 100; negative = under-reads, the team's figure for the controller estimator is about -20 %), velocity RMSE (3D and per axis, base frame), roll/pitch RMS and max, final and max yaw error. Angles in degrees. Also the mean horizontal speed error (mean |v_xy| est / mean |v_xy| truth - 1, %), which, unlike path length, is not inflated by the body's lateral sway, and the projected speed error (estimate velocity projected on the true velocity direction), which estimate noise cannot inflate either.

#### Mathematical Pseudocode

```text
L_gt, L_est = path lengths ; dist % = ( L_est - L_gt ) / L_gt
speed % = mean |v_est| / mean |v_gt| - 1 ; projected % = mean( v_est . v_gt / |v_gt| ) / mean |v_gt| - 1
RMS / max / final of the position, velocity and attitude errors
```

### evaluation.get_evaluation_window

Get the evaluation window from the driver's segments.

**File:** [evaluation.py](evaluation.py)

**Declaration:**

```python
def get_evaluation_window( segments : list[ tuple[ str, float, float ] ], settle : float = 1.0 ) -> tuple[ float, float ]:
```

#### Parameters

- `segments` (`list[tuple[str, float, float]]`): (name, start, end) in stamp time, as from bag_reader.get_segment_intervals.
- `settle` (`float`): Time skipped after the window's first segment starts, s.

#### Returns

- `tuple[ float, float ]`: (t_start, t_end). Standing runs: the "stand" segment. Walking runs: from "trot_in_place" (robot up and trotting) to the start of "trot_stop". The stop and stand-down are excluded: they exercise the controller's stop behavior, not the estimator, and the robot sometimes stumbles there.

#### Mathematical Pseudocode

```text
stand runs: [ stand.start + settle, stand.end ]
walking runs: [ trot_in_place.start + settle, trot_stop.start ]
```

### gait_commands.build_stand_up_segments

Build the segments that take the robot from Passive to FixedStand.

**File:** [gait_commands.py](gait_commands.py)

**Declaration:**

```python
def build_stand_up_segments() -> list[ CommandSegment ]:
```

#### Returns

- `list[ CommandSegment ]`: FixedDown, then FixedStand.

#### Algorithmic Pseudocode

```text
FixedDown for 3 s, then FixedStand for 4 s, both by the down-or-stand command
```

### gait_commands.compute_ly_for_speed

Compute the ly stick value for a forward speed command.

**File:** [gait_commands.py](gait_commands.py)

**Declaration:**

```python
def compute_ly_for_speed( speed : float ) -> float:
```

#### Parameters

- `speed` (`float`): Desired forward speed, m/s, in [-0.4, 0.4].

#### Returns

- `float`: ly = speed / 0.4 (invNormalize is linear and symmetric about 0), clipped to [-1, 1].

#### Mathematical Pseudocode

```text
ly = clip( speed / v_max, -1, 1 )
```

### gait_commands.build_schedule

Build a named command schedule.

**File:** [gait_commands.py](gait_commands.py)

**Declaration:**

```python
def build_schedule( scenario       : Scenario,
                    speed          : float    = 0.2,
                    side_length    : float    = 2.0,
                    stand_time     : float    = 30.0,
                    speed_scale    : float    = 1.0,
                    turn_scale     : float    = 1.0,
                    turn_mode      : TurnMode = TurnMode.ARC,
                    turn_rx        : float    = -1.0,
                    ramp_time      : float    = 0.0,
                    turn_angle_deg : float    = 45.0 ) -> list[ CommandSegment ]:
```

#### Parameters

- `scenario` (`Scenario`): Which schedule (see Scenario).
- `speed` (`float`): Commanded forward speed, m/s.
- `side_length` (`float`): Distance per straight segment, m (open loop: duration = length / speed).
- `stand_time` (`float`): Standing duration for STAND, s.
- `speed_scale` (`float`): Correction for the controller's own speed tracking: walking segments last side_length / (speed * speed_scale). Measured against ground truth.
- `turn_scale` (`float`): Same correction for turns: a 90 degree turn lasts (pi/2) / (0.5 * turn_scale).
- `turn_mode` (`TurnMode`): ARC keeps walking while turning; IN_PLACE stops first. In simulation, the robot fell right after an in-place turn, so ARC is the default.
- `turn_rx` (`float`): Stick value during turns; -1 = 0.5 rad/s left, -0.5 = 0.25 rad/s left.
- `ramp_time` (`float`): If > 0, the turn's yaw rate is ramped in and out over this time in three steps (abrupt command changes preceded every fall we saw).
- `turn_angle_deg` (`float`): Turn angle for TURN_TEST, deg.

#### Returns

- `list[ CommandSegment ]`: The schedule, starting from Passive.

#### Exceptions

- `ValueError`: If scenario is not a Scenario value (from Scenario).

#### Algorithmic Pseudocode

```text
stand-up segments ; then the scenario's walking segments
walk_time = L / ( v * speed_scale ) ; turn_time = (pi/2) / ( w_max |rx| turn_scale )
end: slow walk, stop, stand down
```

### gait_commands.build_turn_segments

Build one turn, optionally with stepped ramps in and out.

**File:** [gait_commands.py](gait_commands.py)

**Declaration:**

```python
def build_turn_segments( name : str, turn_time : float, ly : float, rx : float, ramp_time : float ) -> list[ CommandSegment ]:
```

#### Parameters

- `name` (`str`): Segment name of the hold; ramps get "_in0", "_in1", "_out0", "_out1".
- `turn_time` (`float`): Turn duration at full rate, s.
- `ly` (`float`): Stick values during the turn.
- `rx` (`float`): Stick values during the turn.
- `ramp_time` (`float`): Ramp time, s; 0 for an abrupt turn.

#### Returns

- `list[ CommandSegment ]`: Turn segments.

#### Algorithmic Pseudocode

```text
angle ~ rx * T ; ramp in and out ( rx / 3, 2 rx / 3, each ramp_time / 3 ) contribute 2/3 rx * ramp_time
hold = T - 2/3 ramp_time, so the total is still rx * T
```

### gait_commands.compute_schedule_duration

Compute the total schedule length.

**File:** [gait_commands.py](gait_commands.py)

**Declaration:**

```python
def compute_schedule_duration( segments : list[ CommandSegment ] ) -> float:
```

#### Parameters

- `segments` (`list[CommandSegment]`): Schedule.

#### Returns

- `float`: Sum of segment durations, s.

#### Mathematical Pseudocode

```text
T = sum_k duration_k
```

### gait_commands.get_command_at

Get the active segment and the command value at a time.

**File:** [gait_commands.py](gait_commands.py)

**Declaration:**

```python
def get_command_at( segments : list[ CommandSegment ], elapsed : float, command_hold_s : float = COMMAND_HOLD_S ) -> tuple[ CommandSegment | None, ControllerCommand ]:
```

#### Parameters

- `segments` (`list[CommandSegment]`): Schedule.
- `elapsed` (`float`): Time since the schedule started, s.
- `command_hold_s` (`float`): How long a segment's transition command is sent before it resets to NONE, s.

#### Returns

- `tuple[ CommandSegment | None, ControllerCommand ]`: (active segment or None once finished, command to publish now).

#### Algorithmic Pseudocode

```text
segment k is active on [T_k, T_k + duration_k); command only while t - T_k < hold
```

### gait_commands.has_joints_moved

Determine whether any joint has moved more than a threshold from its initial angle.

**File:** [gait_commands.py](gait_commands.py)

**Declaration:**

```python
def has_joints_moved( joint_positions : np.ndarray, initial_joint_positions : np.ndarray, threshold : float ) -> bool:
```

#### Parameters

- `joint_positions` (`np.ndarray`): Current joint angles, rad; shape (J,).
- `initial_joint_positions` (`np.ndarray`): Joint angles when the driver started, rad; shape (J,).
- `threshold` (`float`): Motion that counts as moved, rad.

#### Returns

- `bool`: max_j | q_j - q0_j | > threshold.

#### Algorithmic Pseudocode

```text
moved = max_j | q_j - q0_j | > threshold
```

### ground_truth.compute_composed_pose

Compose a child pose given relative to its parent with the parent's world pose.

**File:** [ground_truth.py](ground_truth.py)

**Declaration:**

```python
def compute_composed_pose( parent_position : np.ndarray, parent_rotation : np.ndarray,
                           child_position  : np.ndarray, child_rotation  : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
```

#### Parameters

- `parent_position` (`np.ndarray`): Parent position, world frame; shape (3,).
- `parent_rotation` (`np.ndarray`): R_world_parent; shape (3, 3).
- `child_position` (`np.ndarray`): Child position, parent frame; shape (3,).
- `child_rotation` (`np.ndarray`): R_parent_child; shape (3, 3).

#### Returns

- `tuple[ np.ndarray, np.ndarray ]`: Child position (3,) and R_world_child (3, 3).

#### Mathematical Pseudocode

```text
p = p_parent + R_parent p_child ; R = R_parent R_child
```

### ground_truth.get_base_pose_from_entities

Get the base link's world pose out of a Gazebo Pose_V-like dictionary.

**File:** [ground_truth.py](ground_truth.py)

**Declaration:**

```python
def get_base_pose_from_entities( entities : dict, model_name : str = "robot", link_name : str = BASE_LINK ) -> tuple[ np.ndarray, np.ndarray ] | None:
```

#### Parameters

- `entities` (`dict`): name -> (position (3,), quaternion wxyz (4,)). In Gazebo's pose messages the model pose is in the world frame and link poses are relative to their model.
- `model_name` (`str`): Model and link to report.
- `link_name` (`str`): Model and link to report.

#### Returns

- `tuple[ np.ndarray, np.ndarray ] | None`: (p_world_base, R_world_base), or None if the model is absent. If the link is absent the model pose is used (the Go2's base link is the model's canonical link at identity).

#### Mathematical Pseudocode

```text
if model absent: None ; if link absent: model pose
else: compose( model pose, link pose )
```

### ground_truth.compute_central_difference_sample

Compute the ground-truth twist at the middle of three pose samples.

**File:** [ground_truth.py](ground_truth.py)

**Declaration:**

```python
def compute_central_difference_sample( previous : PoseSample, current : PoseSample, following : PoseSample ) -> GroundTruthSample:
```

#### Parameters

- `previous` (`PoseSample`): Consecutive samples k-1, k, k+1.
- `current` (`PoseSample`): Consecutive samples k-1, k, k+1.
- `following` (`PoseSample`): Consecutive samples k-1, k, k+1.

#### Returns

- `GroundTruthSample`: Pose of sample k with central-difference velocities.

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
dt = t_{k+1} - t_{k-1} ; v = dp / dt ; w_body = Log(R_{k-1}^T R_{k+1}) / dt
```

### GroundTruthDifferentiator.update_with_pose

Add a pose and return the sample for the middle pose once three are available.

**File:** [ground_truth.py](ground_truth.py)

**Declaration:**

```python
def update_with_pose( self, sample : PoseSample ) -> GroundTruthSample | None:
```

#### Parameters

- `sample` (`PoseSample`): New pose.

#### Returns

- `GroundTruthSample | None`: Central-difference sample for the middle pose, or None while the window is filling or for a duplicate stamp.

#### Mathematical Pseudocode

```text
gap = t - t_last ; ignore if gap < min_dt ; restart window if gap > max_gap
once 3 samples: central difference of the window
```

### ground_truth_node.convert_pose_v_message_to_entities

Convert a gz.msgs.Pose_V to a name -> (position, quaternion wxyz) dictionary.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Declaration:**

```python
def convert_pose_v_message_to_entities( message : Pose_V ) -> dict[ str, tuple[ np.ndarray, np.ndarray ] ]:
```

#### Parameters

- `message` (`Pose_V`): Poses of the world's dynamic entities.

#### Returns

- `dict[ str, tuple[ np.ndarray, np.ndarray ] ]`: Position (3,) and quaternion (w, x, y, z) (4,) per entity name.

#### Algorithmic Pseudocode

```text
entities[ name ] = ( position, ( w, x, y, z ) ) for every pose in the message
```

### ground_truth_node.convert_pose_v_message_to_seconds

Convert a gz.msgs.Pose_V header stamp to seconds.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Declaration:**

```python
def convert_pose_v_message_to_seconds( message : Pose_V ) -> float:
```

#### Parameters

- `message` (`Pose_V`): Poses of the world's dynamic entities, stamped with Gazebo sim time.

#### Returns

- `float`: sec + 1e-9 nsec, s.

#### Algorithmic Pseudocode

```text
t = sec + 1e-9 nsec
```

### GroundTruthNode.__init__

Declare parameters, subscribe to the Gazebo pose stream, and create the publisher.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Declaration:**

```python
def __init__( self ) -> None:
```

#### Exceptions

- `RuntimeError`: raised with "Could not subscribe to Gazebo topic {gz_topic}".

#### Algorithmic Pseudocode

```text
read the world, model, link, frames and topics from the parameters
differentiator = GroundTruthDifferentiator() ; create the publisher ; subscribe to the Gazebo Pose_V topic ; start the status timer
```

### GroundTruthNode.status_timer_callback

Warn while no pose for the robot model has arrived.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Declaration:**

```python
def status_timer_callback( self ) -> None:
```

#### Algorithmic Pseudocode

```text
warn when no pose has been received
```

### GroundTruthNode.pose_v_callback

Differentiate the robot's base pose and publish the ground-truth sample.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Declaration:**

```python
def pose_v_callback( self, message : Pose_V ) -> None:
```

#### Parameters

- `message` (`Pose_V`): Poses of the world's dynamic entities, stamped with Gazebo sim time.

#### Algorithmic Pseudocode

```text
base = the robot link's pose among the entities, or return when absent
sample = differentiator.update_with_pose( ( t, p, q ) ) ; publish it once there are three poses
```

### GroundTruthNode.publish_odometry

Publish one ground-truth sample as nav_msgs/Odometry.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Declaration:**

```python
def publish_odometry( self, sample : GroundTruthSample ) -> None:
```

#### Parameters

- `sample` (`GroundTruthSample`): Pose in the world frame and central-difference twist in the base frame.

#### Algorithmic Pseudocode

```text
publish convert_ground_truth_sample_to_odometry_message( sample, world frame, base frame )
```

### ground_truth_node.main

Create the node and spin it.

**File:** [ground_truth_node.py](ground_truth_node.py)

**Declaration:**

```python
def main( args : list[ str ] | None = None ) -> None:
```

#### Parameters

- `args` (`list[str] | None`): Command-line arguments for rclpy; None uses sys.argv.

#### Algorithmic Pseudocode

```text
initialize rclpy ; node = GroundTruthNode() ; spin until shutdown ; destroy the node
```

### odometry_output.compute_twist

Compute the (linear, angular) velocity in the requested frame.

**File:** [odometry_output.py](odometry_output.py)

**Declaration:**

```python
def compute_twist( state : EkfState, gyro_measured : np.ndarray, twist_frame : TwistFrame ) -> tuple[ np.ndarray, np.ndarray ]:
```

#### Parameters

- `state` (`EkfState`): Current estimate.
- `gyro_measured` (`np.ndarray`): Latest gyroscope sample, body frame; shape (3,).
- `twist_frame` (`TwistFrame`): BASE: v_b = R^T v, w_b = w_m - b_g (REP 105, default). WORLD: v = v_world, w = R (w_m - b_g).

#### Returns

- `tuple[ np.ndarray, np.ndarray ]`: Linear (3,) and angular (3,) velocity.

#### Exceptions

- `ValueError`: If twist_frame is not a TwistFrame value (from TwistFrame).

#### Mathematical Pseudocode

```text
w_b = w_m - b_g
base:  ( R^T v, w_b ) ; world: ( v, R w_b )
```

### odometry_output.compute_linear_velocity_covariance

Compute the 3x3 linear-velocity covariance in the requested frame.

**File:** [odometry_output.py](odometry_output.py)

**Declaration:**

```python
def compute_linear_velocity_covariance( state : EkfState, twist_frame : TwistFrame ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current estimate.
- `twist_frame` (`TwistFrame`): Frame of the published twist.

#### Returns

- `ndarray, shape (3, 3)`: Linear-velocity covariance.

#### Mathematical Pseudocode

```text
world: P_vv ; base: R^T P_vv R
```

### odometry_output.compute_pose_covariance

Compute the 6x6 pose covariance of nav_msgs/Odometry from the filter covariance.

**File:** [odometry_output.py](odometry_output.py)

**Declaration:**

```python
def compute_pose_covariance( state : EkfState ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current estimate.

#### Returns

- `ndarray, shape (6, 6)`: Block diagonal: position (m^2, world frame), then orientation error (rad^2); the cross terms are zero.

#### Mathematical Pseudocode

```text
Sigma_pose = blockdiag( P_pp, P_thth )
```

### odometry_output.compute_twist_covariance

Compute the 6x6 twist covariance of nav_msgs/Odometry.

**File:** [odometry_output.py](odometry_output.py)

**Declaration:**

```python
def compute_twist_covariance( state : EkfState, twist_frame : TwistFrame, gyro_noise : float ) -> np.ndarray:
```

#### Parameters

- `state` (`EkfState`): Current estimate.
- `twist_frame` (`TwistFrame`): Frame of the published twist.
- `gyro_noise` (`float`): Gyroscope white-noise standard deviation, rad/s.

#### Returns

- `ndarray, shape (6, 6)`: Block diagonal: linear velocity in the twist frame (m^2/s^2), then angular velocity sigma_g^2 I (rad^2/s^2).

#### Mathematical Pseudocode

```text
Sigma_twist = blockdiag( P_vv in the twist frame, sigma_g^2 I )
```

### replay.get_latest_indices

Get the index of the latest sample at or before each query time.

**File:** [replay.py](replay.py)

**Declaration:**

```python
def get_latest_indices( sample_times : np.ndarray, query_times : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `sample_times` (`np.ndarray`): Sorted sample stamps, s; shape (M,).
- `query_times` (`np.ndarray`): Query stamps, s; shape (N,).

#### Returns

- `ndarray of int, shape (N,)`: idx_k = max{ j : t_j <= q_k }, or -1 if none.

#### Mathematical Pseudocode

```text
idx_k = max{ j : t_j <= q_k }
```

### replay.build_replay_inputs

Build per-IMU-sample inputs from a bag_reader.RunLog.

**File:** [replay.py](replay.py)

**Declaration:**

```python
def build_replay_inputs( run : Any, kinematics : Any, t_end : float | None = None ) -> ReplayInputs:
```

#### Parameters

- `run` (`Any`): Recorded sensors (typed Any: this core module does not import the ROS bag reader).
- `kinematics` (`Any`): Loaded Pinocchio model.
- `t_end` (`float | None`): Ignore IMU samples after this stamp. Optional.

#### Returns

- `ReplayInputs`: Inputs aligned to the IMU samples.

#### Mathematical Pseudocode

```text
for each IMU stamp t: latest joint state -> FK feet (and foot angular velocities, if recorded) ;
                      latest force per foot -> |f|, age = t - t_f
```

### replay.run_replay

Run the filter over precomputed inputs.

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

- `inputs` (`ReplayInputs`): From build_replay_inputs.
- `noise` (`EkfNoise`): Noise parameters to evaluate.
- `foot_force_threshold` (`float`): Same meaning as the node parameters (0 turns the last two off). The rolling-foot term needs inputs.foot_angular_velocities_body.
- `foot_force_timeout` (`float`): Same meaning as the node parameters (0 turns the last two off). The rolling-foot term needs inputs.foot_angular_velocities_body.
- `assume_stance_without_force` (`bool`): Same meaning as the node parameters (0 turns the last two off). The rolling-foot term needs inputs.foot_angular_velocities_body.
- `imu_decimation` (`int`): Same meaning as the node parameters (0 turns the last two off). The rolling-foot term needs inputs.foot_angular_velocities_body.
- `rolling_foot_radius` (`float`): Same meaning as the node parameters (0 turns the last two off). The rolling-foot term needs inputs.foot_angular_velocities_body.
- `no_contact_hold_time` (`float`): Same meaning as the node parameters (0 turns the last two off). The rolling-foot term needs inputs.foot_angular_velocities_body.
- `orientation_source` (`OrientationSource`): Same as the node parameter: FILTER (default), IMU_TILT or IMU_FULL.

#### Returns

- `Trajectory`: Estimate after every processed IMU sample (pose in odom, velocity in the base frame), the same quantities the node publishes.

#### Mathematical Pseudocode

```text
for each IMU sample k with joints available:
    contact = |f| > threshold, unless any foot's force is missing/stale
    every imu_decimation-th sample: init on the first, else dt = t_k - t_last ;
    skip if dt <= 0 or dt > MAX_DT ;
    if no stance foot for longer than the hold time: x = reinitialized( x, R_imu, s_k ) ; output ; next
    if r > 0: v_c = rolling centre velocity( w_m - b_g, w_rel_k, R, r ) ; d_i += R v_c,i dt for stance feet
    x = update_state_estimate( x, imu_k, s_k, contact, dt [, R_imu_k, orientation_source] )
```

### ros_conversions.convert_stamp_to_seconds

Convert a message's header stamp to seconds.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_stamp_to_seconds( message : object ) -> float:
```

#### Parameters

- `message` (`object`): Message with a std_msgs/Header.

#### Returns

- `float`: sec + 1e-9 nanosec, s.

#### Algorithmic Pseudocode

```text
t = sec + 1e-9 nanosec
```

### ros_conversions.convert_seconds_to_stamp

Convert seconds to a builtin_interfaces/Time.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_seconds_to_stamp( seconds : float ) -> Time:
```

#### Parameters

- `seconds` (`float`): Time, s.

#### Returns

- `builtin_interfaces.msg.Time`: ( sec, nanosec ) = divmod( round( t * 1e9 ), 1e9 ).

#### Algorithmic Pseudocode

```text
( sec, nanosec ) = divmod( round( t 1e9 ), 1e9 )
```

### ros_conversions.convert_imu_message_to_arrays

Convert an Imu message to arrays.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_imu_message_to_arrays( message : Imu ) -> tuple[ np.ndarray, np.ndarray, np.ndarray ]:
```

#### Parameters

- `message` (`Imu`): IMU sample.

#### Returns

- `tuple[ np.ndarray, np.ndarray, np.ndarray ]`: Quaternion (w, x, y, z) (4,), linear acceleration (3,) m/s^2, angular velocity (3,) rad/s, body frame.

#### Algorithmic Pseudocode

```text
q = ( w, x, y, z ) of the orientation ; a = linear acceleration ; w = angular velocity
```

### ros_conversions.convert_joint_state_message_to_positions

Convert a JointState message to a joint-name -> angle dictionary.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_joint_state_message_to_positions( message : JointState ) -> dict[ str, float ]:
```

#### Parameters

- `message` (`JointState`): Joint states.

#### Returns

- `dict[ str, float ]`: Joint angles, rad.

#### Algorithmic Pseudocode

```text
q[ name_i ] = position_i
```

### ros_conversions.convert_joint_state_message_to_velocities

Convert a JointState message to a joint-name -> angular rate dictionary.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_joint_state_message_to_velocities( message : JointState ) -> dict[ str, float ]:
```

#### Parameters

- `message` (`JointState`): Joint states.

#### Returns

- `dict[ str, float ]`: Joint rates, rad/s; empty if the message carries no velocities.

#### Algorithmic Pseudocode

```text
qdot[ name_i ] = velocity_i
```

### ros_conversions.convert_wrench_message_to_force

Convert a WrenchStamped message to its force vector.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_wrench_message_to_force( message : WrenchStamped ) -> np.ndarray:
```

#### Parameters

- `message` (`WrenchStamped`): Foot force/torque.

#### Returns

- `ndarray, shape (3,)`: Force, N, in the message frame.

#### Algorithmic Pseudocode

```text
f = ( f_x, f_y, f_z )
```

### ros_conversions.convert_odometry_message_to_planar_pose

Convert an Odometry message to (stamp, position xy, yaw).

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_odometry_message_to_planar_pose( message : Odometry ) -> tuple[ float, np.ndarray, float ]:
```

#### Parameters

- `message` (`Odometry`): Odometry.

#### Returns

- `tuple[ float, np.ndarray, float ]`: Stamp (s), position xy (2,) m, yaw rad = atan2( R10, R00 ).

#### Algorithmic Pseudocode

```text
R = R( q ) ; yaw = atan2( R10, R00 )
```

### ros_conversions.convert_joint_state_message_to_position_array

Convert a JointState message to its joint angles in the message's own order.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_joint_state_message_to_position_array( message : JointState ) -> np.ndarray:
```

#### Parameters

- `message` (`JointState`): Joint states.

#### Returns

- `ndarray, shape (n,)`: Joint angles, rad, in the order of message.name.

#### Algorithmic Pseudocode

```text
q = ( position_1, ..., position_n )
```

### ros_conversions.convert_sticks_to_inputs_message

Convert stick values and a state-machine command to a control_input_msgs/Inputs message.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_sticks_to_inputs_message( lx : float = 0.0, ly : float = 0.0, rx : float = 0.0, command : int = 0 ) -> Inputs:
```

#### Parameters

- `lx` (`float`): Left stick x (lateral), in [-1, 1].
- `ly` (`float`): Left stick y (forward), in [-1, 1].
- `rx` (`float`): Right stick x (yaw; negative turns left), in [-1, 1].
- `command` (`int`): unitree_guide_controller command; 0 sends no state-machine transition.

#### Returns

- `control_input_msgs.msg.Inputs`: The control input.

#### Algorithmic Pseudocode

```text
message = ( command, lx, ly, rx )
```

### ros_conversions.convert_state_to_odometry_message

Convert the filter estimate to nav_msgs/Odometry.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_state_to_odometry_message( state : EkfState, gyro : np.ndarray, stamp : Time, odom_frame : str, base_frame : str,
                                       twist_frame : TwistFrame, gyro_noise : float ) -> Odometry:
```

#### Parameters

- `state` (`EkfState`): Current estimate.
- `gyro` (`np.ndarray`): Latest gyroscope sample, body frame, rad/s; shape (3,).
- `stamp` (`Time`): Stamp of the estimate (the IMU sample's).
- `odom_frame` (`str`): header.frame_id.
- `base_frame` (`str`): child_frame_id.
- `twist_frame` (`TwistFrame`): BASE: twist in base_frame (REP 105); WORLD: twist in odom_frame.
- `gyro_noise` (`float`): Gyroscope white-noise standard deviation, rad/s.

#### Returns

- `nav_msgs.msg.Odometry`: Pose in odom_frame, twist in the twist frame, and their covariances.

#### Algorithmic Pseudocode

```text
pose  = ( p, quaternion( R ) ),        Sigma_pose  = compute_pose_covariance( state )
twist = compute_twist( state, w_m ),   Sigma_twist = compute_twist_covariance( state, twist_frame, sigma_g )
```

### ros_conversions.convert_odometry_message_to_transform

Convert an Odometry message to the header.frame_id -> child_frame_id transform.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_odometry_message_to_transform( message : Odometry ) -> TransformStamped:
```

#### Parameters

- `message` (`Odometry`): Odometry.

#### Returns

- `geometry_msgs.msg.TransformStamped`: The pose as a transform, with the same stamp and frames.

#### Algorithmic Pseudocode

```text
T = ( header, child_frame_id, translation = position, rotation = orientation )
```

### ros_conversions.convert_ground_truth_sample_to_odometry_message

Convert a ground-truth sample to nav_msgs/Odometry.

**File:** [ros_conversions.py](ros_conversions.py)

**Declaration:**

```python
def convert_ground_truth_sample_to_odometry_message( sample : GroundTruthSample, world_frame : str, base_frame : str ) -> Odometry:
```

#### Parameters

- `sample` (`GroundTruthSample`): Pose in the Gazebo world frame and twist in the base frame.
- `world_frame` (`str`): header.frame_id.
- `base_frame` (`str`): child_frame_id.

#### Returns

- `nav_msgs.msg.Odometry`: Pose in world_frame, twist in base_frame, covariances zero.

#### Algorithmic Pseudocode

```text
pose = ( p, quaternion( R ) ) ; twist = ( v_body, w_body ) ; stamp = t
```

### StateEstimationNode.__init__

Declare parameters, load the kinematics, and create subscriptions and publishers.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def __init__( self ) -> None:
```

#### Exceptions

- `RuntimeError`: raised with "Parameter 'foot_force_topics' needs {len(FOOT_NAMES)} topics (FL, FR, RL, RR).".
- `RuntimeError`: raised with "Parameter 'urdf_path' is empty; point it at the Go2 URDF.".

#### Algorithmic Pseudocode

```text
read the topics, frames, contact policy, output options, time-gap limit, gravity and EKF noise from the parameters
kinematics = load_leg_kinematics_model( urdf_path )
state = none until the first IMU sample ; subscribe to the IMU, joint states and four foot forces ; create the publisher
```

### StateEstimationNode.joint_states_callback

Store the latest joint angles and rates.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def joint_states_callback( self, message : JointState ) -> None:
```

#### Parameters

- `message` (`JointState`): Joint names, angles (rad), and angular velocities (rad/s).

#### Algorithmic Pseudocode

```text
joint_positions = positions indexed by joint name
joint_velocities = velocities indexed by joint name
```

### StateEstimationNode.foot_force_callback

Store one foot's force magnitude and stamp, and refresh the contact flags.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def foot_force_callback( self, message : WrenchStamped, foot_index : int ) -> None:
```

#### Parameters

- `message` (`WrenchStamped`): Timestamped foot force, N.
- `foot_index` (`int`): Index in FL, FR, RL, RR order.

#### Algorithmic Pseudocode

```text
force_magnitude[i] = norm(force)
last_force_time[i] = stamp
contact_flags = force_magnitudes > threshold
```

### StateEstimationNode.imu_callback

Process an eligible IMU sample, update the filter, and publish the estimate.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def imu_callback( self, message : Imu ) -> None:
```

#### Parameters

- `message` (`Imu`): Timestamped orientation, acceleration (m/s^2), and angular velocity (rad/s).

#### Algorithmic Pseudocode

```text
if joint states or contact flags are unavailable: return
if initialized and this sample is decimated: return
foot_body = forward_kinematics(joint_positions)
if uninitialized: initialize state and timestamps; return
dt = stamp - last_imu_time; update last_imu_time
if dt <= 0 or dt > max_dt: return
if any foot is in contact: update last_contact_time
if no-contact hold is active: reinitialize state; publish; return
if rolling correction enabled: apply rolling foot motion
update state estimate from IMU, foot kinematics and optional attitude
publish odometry
```

#### Assumptions and Limitations

The current implementation uses the latest cached joint states, not synchronized measurements. Decimation drops samples rather than accumulating them. The no-contact hold assumes feet at ground height. These behaviors require further closed-loop validation.

#### Side Effects

- Publishes `nav_msgs/Odometry` on `output_topic` (default `/state_estimation/odom`; `/odom` to feed the OCS2 controller's `FromOdomTopic`); broadcasts `odom -> base` when `publish_tf` is true.

### StateEstimationNode.publish_odometry

Publish the current estimate as nav_msgs/Odometry (and the odom -> base transform if enabled).

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def publish_odometry( self, imu_message : Imu, gyro : np.ndarray ) -> None:
```

#### Parameters

- `imu_message` (`Imu`): IMU sample supplying the estimate timestamp.
- `gyro` (`np.ndarray`): Gyroscope measurement in the base frame, rad/s, shape (3,).

#### Algorithmic Pseudocode

```text
odometry = convert_state_to_odometry_message( state, gyro, IMU stamp, frames, twist frame, sigma_g )
publish odometry ; if TF is enabled, publish the odom -> base transform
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
- `apply_imu_prediction(state: EkfState, accel_measured: np.ndarray, gyro_measured: np.ndarray, contact_flags: np.ndarray, dt: float, noise: EkfNoise, gravity: float = GRAVITY)` → `EkfState`: Apply the IMU motion model: propagate the state with one IMU sample.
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
- `update_state_estimate(state: EkfState, accel_measured: np.ndarray, gyro_measured: np.ndarray, foot_positions_body_measured: np.ndarray, contact_flags: np.ndarray, dt: float, noise: EkfNoise, rotation_measured: np.ndarray | None = None, orientation_source: OrientationSource = OrientationSource.FILTER, gravity: float = GRAVITY)` → `EkfState`: Fold one IMU sample and one kinematics measurement (and, unless `FILTER`, the IMU orientation) into the state (one predict-correct cycle).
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
- `get_command_at(segments: list[CommandSegment], elapsed: float, command_hold_s: float = COMMAND_HOLD_S)` → `tuple[CommandSegment | None, ControllerCommand]`: Get the active segment and the command value at a time.
- `has_joints_moved(joint_positions: np.ndarray, initial_joint_positions: np.ndarray, threshold: float)` → `bool`: Determine whether any joint has moved more than a threshold from its initial angle.

**[ground_truth.py](ground_truth.py)**

- `compute_composed_pose(parent_position: np.ndarray, parent_rotation: np.ndarray, child_position: np.ndarray, child_rotation: np.ndarray)` → `tuple[np.ndarray, np.ndarray]`: Compose a child pose given relative to its parent with the parent's world pose.
- `get_base_pose_from_entities(entities: dict, model_name: str = 'robot', link_name: str = BASE_LINK)` → `tuple[np.ndarray, np.ndarray] | None`: Get the base link's world pose out of a Gazebo Pose_V-like dictionary.
- `compute_central_difference_sample(previous: PoseSample, current: PoseSample, following: PoseSample)` → `GroundTruthSample`: Compute the ground-truth twist at the middle of three pose samples.

**[ground_truth_node.py](ground_truth_node.py)**

- `convert_pose_v_message_to_entities(message: Pose_V)` → `dict[str, tuple[np.ndarray, np.ndarray]]`: Convert a gz.msgs.Pose_V to a name -> (position, quaternion wxyz) dictionary.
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
- `convert_joint_state_message_to_positions(message: JointState)` → `dict[str, float]`: Convert a JointState message to a joint-name -> angle dictionary.
- `convert_joint_state_message_to_velocities(message: JointState)` → `dict[str, float]`: Convert a JointState message to a joint-name -> angular rate dictionary.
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

### StateEstimationNode.publish_transform

Broadcast odom_frame -> base_frame from the estimate's pose.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def publish_transform( self, odom : Odometry ) -> None:
```

#### Parameters

- `odom` (`Odometry`): The published estimate; its header, child frame and pose define the transform.

#### Algorithmic Pseudocode

```text
broadcast convert_odometry_message_to_transform( odom )
```

### StateEstimationNode.__has_received_joint_states

Determine whether a joint state has arrived.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def __has_received_joint_states( self ) -> bool:
```

#### Returns

- `bool`: True once the first joint state message has been stored.

#### Algorithmic Pseudocode

```text
received = joint_positions is set
```

### StateEstimationNode.__get_contact_flags

Get the contact flags for an IMU stamp, applying the missing-force policy.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def __get_contact_flags( self, stamp : float ) -> np.ndarray | None:
```

#### Parameters

- `stamp` (`float`): IMU stamp, s.

#### Returns

- `ndarray of bool, shape (4,) | None`: Latest flags if every foot's force is fresh; all True if forces are missing and assume_stance_without_force; otherwise None (skip the sample).

#### Algorithmic Pseudocode

```text
stale_i = stamp - last_force_time_i > timeout
no stale foot: latest flags ; otherwise warn, then all True ( assume stance ) or None ( skip )
```

### state_estimation_node.main

Create the node and spin it.

**File:** [state_estimation_node.py](state_estimation_node.py)

**Declaration:**

```python
def main( args : list[ str ] | None = None ) -> None:
```

#### Parameters

- `args` (`list[str] | None`): Command-line arguments for rclpy; None uses sys.argv.

#### Algorithmic Pseudocode

```text
initialize rclpy ; node = StateEstimationNode() ; spin until shutdown ; destroy the node
```

### synthetic_data.compute_rotation_from_euler_zyx

Compute R = Rz(yaw) Ry(pitch) Rx(roll).

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def compute_rotation_from_euler_zyx( yaw : float, pitch : float, roll : float ) -> np.ndarray:
```

#### Parameters

- `yaw` (`float`): ZYX Euler angles, rad.
- `pitch` (`float`): ZYX Euler angles, rad.
- `roll` (`float`): ZYX Euler angles, rad.

#### Returns

- `ndarray, shape (3, 3)`: R.

#### Mathematical Pseudocode

```text
R = Rz( yaw ) Ry( pitch ) Rx( roll )
```

### synthetic_data.compute_so3_log

Map a rotation matrix to its rotation vector.

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def compute_so3_log( rotation : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `rotation` (`np.ndarray`): R; shape (3, 3).

#### Returns

- `ndarray, shape (3,)`: Log(R).

#### Mathematical Pseudocode

```text
theta = acos( ( trace(R) - 1 ) / 2 ) ; vee = ( R - R^T )^vee
Log(R) = theta / ( 2 sin theta ) vee   ( vee / 2 for small theta )
```

### synthetic_data.compute_true_base_pose

Compute the true base position, velocity, and yaw at time t.

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def compute_true_base_pose( t : float ) -> tuple[ np.ndarray, np.ndarray, float ]:
```

#### Parameters

- `t` (`float`): Time, s.

#### Returns

- `tuple[ np.ndarray, np.ndarray, float ]`: Position (3,), world velocity (3,), yaw (rad).

#### Mathematical Pseudocode

```text
p = [ 0.3 t, 0.02 sin( w_s t ), 0.30 + 0.01 sin( w_b t ) ] ; v = dp/dt
yaw = 0.1 t + 0.05 sin( 2 pi 0.3 t )
```

### synthetic_data.compute_true_rotation

Compute the true R_world_base at time t (small roll/pitch oscillation).

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def compute_true_rotation( t : float ) -> np.ndarray:
```

#### Parameters

- `t` (`float`): Time, s.

#### Returns

- `ndarray, shape (3, 3)`: R.

#### Mathematical Pseudocode

```text
pitch = 0.02 sin( 2 pi 1.5 t ) ; roll = 0.03 sin( 2 pi t ) ; R = R_zyx( yaw, pitch, roll )
```

### synthetic_data.compute_nominal_foot_position

Compute where a foot should touch down if the base were at its pose at t.

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def compute_nominal_foot_position( t : float, foot_index : int ) -> np.ndarray:
```

#### Parameters

- `t` (`float`): Time, s.
- `foot_index` (`int`): 0..3 for FL, FR, RL, RR.

#### Returns

- `ndarray, shape (3,)`: Touchdown point on the ground (z = 0), world frame.

#### Mathematical Pseudocode

```text
d = [ p_xy + Rz( yaw ) offset_xy, 0 ]
```

### synthetic_data.is_synthetic_foot_in_stance

Determine whether a foot is in stance in the synthetic trot.

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def is_synthetic_foot_in_stance( t : float, foot_index : int ) -> bool:
```

#### Parameters

- `t` (`float`): Time, s.
- `foot_index` (`int`): 0..3 for FL, FR, RL, RR.

#### Returns

- `bool`: True in stance.

#### Mathematical Pseudocode

```text
first_half = ( t mod T ) < T / 2 ; stance = first_half for pair A, else not first_half
```

### synthetic_data.run_synthetic_trot

Generate a synthetic trotting run with ground truth and measurements.

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def run_synthetic_trot( duration             : float = 10.0,
                        dt                   : float = 0.002,
                        accel_bias           : np.ndarray | None = None,
                        gyro_bias            : np.ndarray | None = None,
                        accel_noise_std      : float = 0.05,
                        gyro_noise_std       : float = 0.005,
                        kinematics_noise_std : float = 0.005,
                        seed                 : int = 0 ) -> SyntheticLog:
```

#### Parameters

- `duration` (`float`): Length and sample period, s.
- `dt` (`float`): Length and sample period, s.
- `accel_bias` (`np.ndarray | None`): Constant IMU biases; None uses DEFAULT_ACCEL_BIAS / DEFAULT_GYRO_BIAS; shape (3,). Optional.
- `gyro_bias` (`np.ndarray | None`): Constant IMU biases; None uses DEFAULT_ACCEL_BIAS / DEFAULT_GYRO_BIAS; shape (3,). Optional.
- `accel_noise_std` (`float`): Per-sample noise standard deviations.
- `gyro_noise_std` (`float`): Per-sample noise standard deviations.
- `kinematics_noise_std` (`float`): Per-sample noise standard deviations.
- `seed` (`int`): Random seed.

#### Returns

- `SyntheticLog`: Ground truth and measurements.

#### Mathematical Pseudocode

```text
truth: p(t), v(t), R(t) ; feet: stance feet fixed, swing feet arc to the next touchdown
IMU: a_k = R_k^T ( (v_{k+1} - v_k)/dt - g ) + b_a + n ; w_k = Log( R_k^T R_{k+1} )/dt + b_g + n
FK: s_i = R^T ( d_i - p ) + n
```

### synthetic_data.run_imu_dead_reckoning

Integrate the IMU alone from the true initial state (baseline).

**File:** [synthetic_data.py](synthetic_data.py)

**Declaration:**

```python
def run_imu_dead_reckoning( log : SyntheticLog ) -> np.ndarray:
```

#### Parameters

- `log` (`SyntheticLog`): Synthetic run.

#### Returns

- `ndarray, shape (N, 3)`: World-frame velocity from IMU integration only.

#### Mathematical Pseudocode

```text
v_{k+1} = v_k + ( R_k a_k + g ) dt ; R_{k+1} = R_k Exp( w_k dt )
```

### waypoint_follower.get_square_waypoints

Get the corners of a counter-clockwise square in the start frame, ending at the start.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def get_square_waypoints( side : float = 2.0 ) -> np.ndarray:
```

#### Parameters

- `side` (`float`): Side length, m.

#### Returns

- `ndarray, shape (4, 2)`: ( side, 0 ), ( side, side ), ( 0, side ), ( 0, 0 ).

#### Mathematical Pseudocode

```text
corners = ( s, 0 ), ( s, s ), ( 0, s ), ( 0, 0 )
```

### waypoint_follower.compute_yaw_rotation

Compute Rz(yaw) restricted to the plane.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_yaw_rotation( yaw : float ) -> np.ndarray:
```

#### Parameters

- `yaw` (`float`): Heading, rad.

#### Returns

- `ndarray, shape (2, 2)`: [ [ cos, -sin ], [ sin, cos ] ].

#### Mathematical Pseudocode

```text
R = [ [ cos psi, -sin psi ], [ sin psi, cos psi ] ]
```

### waypoint_follower.compute_waypoint_in_feedback_frame

Compute a start-frame waypoint's position in the feedback (odom/world) frame.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_waypoint_in_feedback_frame( waypoint : np.ndarray, origin_xy : np.ndarray, origin_yaw : float ) -> np.ndarray:
```

#### Parameters

- `waypoint` (`np.ndarray`): Waypoint, start frame, m; shape (2,).
- `origin_xy` (`np.ndarray`): Start position p0, feedback frame, m; shape (2,).
- `origin_yaw` (`float`): Start heading psi0, rad.

#### Returns

- `ndarray, shape (2,)`: p0 + R(psi0) w.

#### Mathematical Pseudocode

```text
w_feedback = p0 + R( psi0 ) w
```

### waypoint_follower.compute_body_velocity_command

Compute the body-frame velocity command toward a target.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_body_velocity_command( position_xy : np.ndarray, yaw : float, target_xy : np.ndarray, gains : FollowerGains ) -> tuple[ np.ndarray, float ]:
```

#### Parameters

- `position_xy` (`np.ndarray`): Current position from the feedback source; shape (2,).
- `yaw` (`float`): Current heading from the feedback source, rad.
- `target_xy` (`np.ndarray`): Target in the same frame; shape (2,).
- `gains` (`FollowerGains`): Settings.

#### Returns

- `tuple[ np.ndarray, float ]`: (v_body (2,), distance |e_xy|). v_body is zero once within tolerance.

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

#### Mathematical Pseudocode

```text
e = target - p ; v = k e clipped to [v_min, v_max] ; v_b = R(psi)^T v
```

### waypoint_follower.compute_yaw_rate_command

Compute the heading-hold yaw-rate command.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_yaw_rate_command( yaw : float, target_yaw : float, gains : FollowerGains ) -> float:
```

#### Parameters

- `yaw` (`float`): Current heading, rad.
- `target_yaw` (`float`): Heading to hold, rad.
- `gains` (`FollowerGains`): Settings (yaw_gain, max_yaw_rate).

#### Returns

- `float`: Yaw-rate command, rad/s.

#### Mathematical Pseudocode

```text
w = clip( k_psi * wrap( psi_target - psi ), +-w_max )
```

### waypoint_follower.compute_rx_from_yaw_rate

Compute the rx stick value for a yaw-rate command.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_rx_from_yaw_rate( yaw_rate : float ) -> float:
```

#### Parameters

- `yaw_rate` (`float`): Yaw rate, rad/s.

#### Returns

- `float`: rx in [-1, 1] (w = -0.5 rx, so rx = -w / 0.5).

#### Mathematical Pseudocode

```text
rx = clip( -w / w_max, -1, 1 )
```

### waypoint_follower.compute_sticks_from_body_velocity

Compute the controller's (lx, ly) sticks for a body velocity.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_sticks_from_body_velocity( v_body : np.ndarray ) -> tuple[ float, float ]:
```

#### Parameters

- `v_body` (`np.ndarray`): Body-frame velocity, m/s; shape (2,).

#### Returns

- `tuple[ float, float ]`: ( lx, ly ), each in [-1, 1].

#### Mathematical Pseudocode

```text
ly = clip( v_x / 0.4, -1, 1 ) ; lx = clip( -v_y / 0.3, -1, 1 )
```

### waypoint_follower.compute_waypoint_errors

Compute true reached positions in the start frame minus the waypoints.

**File:** [waypoint_follower.py](waypoint_follower.py)

**Declaration:**

```python
def compute_waypoint_errors( truth_xy_at_reach : np.ndarray, truth_origin_xy : np.ndarray, truth_origin_yaw : float,
                             waypoints         : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `truth_xy_at_reach` (`np.ndarray`): Ground-truth position when each waypoint was declared reached (or at the end of the dwell), world frame; shape (K, 2).
- `truth_origin_xy` (`np.ndarray`): Ground-truth position when following started; shape (2,).
- `truth_origin_yaw` (`float`): Ground-truth heading when following started, rad.
- `waypoints` (`np.ndarray`): Start-frame waypoints; shape (K, 2).

#### Returns

- `ndarray, shape (K, 2)`: e_k = R(psi0)^T (p_k - p0) - w_k, start frame.

#### Mathematical Pseudocode

```text
e_k = R( psi0 )^T ( p_k - p0 ) - w_k
```

### WaypointFollowerNode.__init__

Declare parameters and create the subscription, publishers and timer.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def __init__( self ) -> None:
```

#### Algorithmic Pseudocode

```text
waypoints = get_square_waypoints( side ) ; gains, dwell, timeout, command period and events wait from the parameters
pose and origin = none until feedback arrives ; corner 0, phase MOVE
subscribe to the feedback ; create the control input and events publishers and the steady-clock control timer
```

### WaypointFollowerNode.feedback_callback

Store the latest planar pose from the feedback source.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def feedback_callback( self, message : Odometry ) -> None:
```

#### Parameters

- `message` (`Odometry`): Feedback odometry; only its stamp, horizontal position and yaw are used.

#### Algorithmic Pseudocode

```text
pose = ( stamp, ( x, y ), yaw ) of the message
```

### WaypointFollowerNode.publish_event

Publish one follower event as JSON (and log it).

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def publish_event( self, event : FollowerEvent, **fields : object ) -> None:
```

#### Parameters

- `event` (`FollowerEvent`): The event.
- `**fields` (`object`): Extra JSON fields (distances in m, times in s, waypoints in m).

#### Algorithmic Pseudocode

```text
payload = { event, corner index, feedback stamp, xy and yaw, feedback topic, fields }
publish json( payload ) and log it
```

### WaypointFollowerNode.publish_sticks

Publish one control input with the given stick values and no FSM command.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def publish_sticks( self, lx : float = 0.0, ly : float = 0.0, rx : float = 0.0 ) -> None:
```

#### Parameters

- `lx` (`float`): Left stick x (lateral), in [-1, 1].
- `ly` (`float`): Left stick y (forward), in [-1, 1].
- `rx` (`float`): Right stick x (yaw; negative turns left), in [-1, 1].

#### Algorithmic Pseudocode

```text
publish ( command 0, lx, ly, rx )
```

### WaypointFollowerNode.control_timer_callback

Advance the follower state machine and publish the velocity command.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def control_timer_callback( self ) -> None:
```

#### Algorithmic Pseudocode

```text
wait for feedback and a subscribed controller ; fix the origin first
target = corner index in the feedback frame
DWELL: zero sticks ; after the dwell, next corner
MOVE: ( v_b, d ) = compute_body_velocity_command ; d < tolerance: REACHED, DWELL ; too long: TIMEOUT, next corner
      otherwise sticks from v_b and rx from the heading-hold yaw rate
```

### WaypointFollowerNode.__set_origin_when_recorded

Fix the start frame once a recorder listens to the events (or after a wait).

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def __set_origin_when_recorded( self, stamp : float, xy : np.ndarray, yaw : float ) -> None:
```

#### Parameters

- `stamp` (`float`): Feedback stamp, s (sim time).
- `xy` (`np.ndarray`): Feedback position, m, feedback frame; shape (2,).
- `yaw` (`float`): Feedback yaw, rad.

#### Algorithmic Pseudocode

```text
no events subscriber yet and waited less than the limit: return
origin = ( xy, yaw ) ; phase start = stamp ; publish START with the waypoints
```

### WaypointFollowerNode.__update_waypoint

Move on to the next corner, or finish after the last one.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def __update_waypoint( self, stamp : float ) -> None:
```

#### Parameters

- `stamp` (`float`): Feedback stamp, s; the start of the new MOVE phase.

#### Algorithmic Pseudocode

```text
index = index + 1 ; phase = MOVE from stamp
past the last corner: zero sticks, publish DONE, finish
```

### waypoint_follower_node.main

Create the follower and spin it until the square is done.

**File:** [waypoint_follower_node.py](waypoint_follower_node.py)

**Declaration:**

```python
def main( args : list[ str ] | None = None ) -> None:
```

#### Parameters

- `args` (`list[str] | None`): Command-line arguments for rclpy; None uses sys.argv.

#### Algorithmic Pseudocode

```text
initialize rclpy ; node = WaypointFollowerNode()
spin once at a time until the square is done, then send the final zero commands ; destroy the node
```
