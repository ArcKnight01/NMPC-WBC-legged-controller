# Design

Unit tests for state_estimation.

## File Structure

```text
test/
├── design.md
├── test_contact.py
├── test_ekf_core.py
├── test_evaluation.py
├── test_ground_truth.py
├── test_odometry_output.py
├── test_orientation_source.py
├── test_proposed_stubs.py
├── test_replay.py
└── test_robot_model.py
```

Unit tests for the ROS-independent core and the robot model, run with `python3 -m pytest -q test` (each file also runs directly). They use synthetic data from [`synthetic_data`](../pseudocode/synthetic_data.md) and need no ROS graph; `test_robot_model.py` needs Pinocchio and the Go2 URDF and skips without them.

- [`test_contact.py`](test_contact.py): Tests for foot contact detection and command schedules (no ROS needed).
- [`test_ekf_core.py`](test_ekf_core.py): Tests for the contact-aided EKF on synthetic trotting data.
- [`test_evaluation.py`](test_evaluation.py): Tests for the evaluation core (no ROS needed).
- [`test_ground_truth.py`](test_ground_truth.py): Tests for the ground-truth differentiator (no ROS or Gazebo needed).
- [`test_odometry_output.py`](test_odometry_output.py): Tests for the odometry output conventions (no ROS needed).
- [`test_orientation_source.py`](test_orientation_source.py): Tests for the IMU orientation measurement (OrientationSource imu_tilt and imu_full).
- [`test_proposed_stubs.py`](test_proposed_stubs.py): Hand-checked tests of the proposed functions (implemented 2026-12-06, not wired; see [proposed_stubs.md](../docs/proposed_stubs.md)).
- [`test_replay.py`](test_replay.py): Tests for the offline replay on synthetic data (no ROS or Pinocchio needed).
- [`test_robot_model.py`](test_robot_model.py): Tests for the Go2 robot model (names, URDF loading, forward and inverse kinematics, rolling contact).

## Topics

### Functions

**[test_contact.py](test_contact.py)**

- [`test_force_magnitude_is_frame_independent()`](#test_contacttest_force_magnitude_is_frame_independent) → `None`: The contact force magnitude is the Euclidean norm, independent of the sensor frame.
- [`test_contact_flags_threshold()`](#test_contacttest_contact_flags_threshold) → `None`: A foot is in stance only when its force magnitude exceeds the threshold.
- [`test_stale_feet()`](#test_contacttest_stale_feet) → `None`: Feet with no force message, or one older than the timeout, are stale.
- [`test_schedule_command_is_pulsed()`](#test_contacttest_schedule_command_is_pulsed) → `None`: The square schedule pulses command 2, then releases it, has four turns and ends.

**[test_ekf_core.py](test_ekf_core.py)**

- [`run_filter_on_log(log: SyntheticLog, noise: EkfNoise | None = None, initial_attitude_error: tuple = DEFAULT_INITIAL_ATTITUDE_ERROR)`](#test_ekf_corerun_filter_on_log) → `tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]`: Run the EKF over a synthetic log and return per-step estimates.
- [`compute_attitude_errors(est_rot: np.ndarray, true_rot: np.ndarray)`](#test_ekf_corecompute_attitude_errors) → `np.ndarray`: Compute roll/pitch/yaw-ish errors as the rotation vector of R_true^T R_est.
- [`compute_metrics(log: SyntheticLog, est_pos: np.ndarray, est_vel: np.ndarray, est_rot: np.ndarray)`](#test_ekf_corecompute_metrics) → `dict[str, float]`: Compute the estimation error summary after the warm-up period.
- [`test_quaternion_round_trip()`](#test_ekf_coretest_quaternion_round_trip) → `None`: Rotation -> quaternion -> rotation returns the original rotation.
- [`test_ekf_tracks_synthetic_trot()`](#test_ekf_coretest_ekf_tracks_synthetic_trot) → `None`: The EKF follows a synthetic trot with known contacts to centimetre accuracy.
- [`test_ekf_beats_imu_dead_reckoning()`](#test_ekf_coretest_ekf_beats_imu_dead_reckoning) → `None`: The leg-kinematics correction keeps the error far below IMU-only integration.
- [`main()`](#test_ekf_coremain) → `None`: Print the synthetic-trot metrics and run the tests.
- [`test_reinitialized_state_keeps_position_xy_and_biases()`](#test_ekf_coretest_reinitialized_state_keeps_position_xy_and_biases) → `None`: get_reinitialized_state keeps p_x, p_y and the biases, and resets everything else as get_initial_state.

**[test_evaluation.py](test_evaluation.py)**

- [`get_straight_walk(times: np.ndarray, speed: float, yaw: float, origin: np.ndarray)`](#test_evaluationget_straight_walk) → `Trajectory`: Get a trajectory walking straight ahead at a constant speed and heading.
- [`test_alignment_removes_offset_and_yaw()`](#test_evaluationtest_alignment_removes_offset_and_yaw) → `None`: Aligning the estimate to the truth at the window start removes a constant offset and yaw.
- [`test_distance_under_read_is_negative_percent()`](#test_evaluationtest_distance_under_read_is_negative_percent) → `None`: A path that is short of the truth gives a negative distance error in percent.
- [`test_path_length_ignores_fast_sway()`](#test_evaluationtest_path_length_ignores_fast_sway) → `None`: Small fast sideways sway does not lengthen the measured path.
- [`test_evaluation_window()`](#test_evaluationtest_evaluation_window) → `None`: The evaluation window starts 1 s into trot_in_place and ends at trot_stop, or at the end of a stand.

**[test_flake8.py](test_flake8.py)**

- [`test_flake8()`](#test_flake8test_flake8) → `None`: The package has no flake8 errors outside the style rules `setup.cfg` ignores.

**[test_ground_truth.py](test_ground_truth.py)**

- [`test_central_difference_recovers_constant_twist()`](#test_ground_truthtest_central_difference_recovers_constant_twist) → `None`: Central differences of ground-truth poses recover a constant body twist.
- [`test_duplicate_and_gap_handling()`](#test_ground_truthtest_duplicate_and_gap_handling) → `None`: Duplicate stamps are ignored and a gap longer than max_gap restarts the differentiator.
- [`test_link_pose_composed_with_model_pose()`](#test_ground_truthtest_link_pose_composed_with_model_pose) → `None`: A link pose relative to the model is composed with the model pose into the world frame.

**[test_odometry_output.py](test_odometry_output.py)**

- [`get_yawed_state()`](#test_odometry_outputget_yawed_state) → `EkfState`: Get a filter state yawed +90 deg and moving along world +y at 0.3 m/s.
- [`test_base_twist_is_body_frame()`](#test_odometry_outputtest_base_twist_is_body_frame) → `None`: With twist_frame base the published linear velocity is in base axes.
- [`test_world_twist_is_world_frame()`](#test_odometry_outputtest_world_twist_is_world_frame) → `None`: With twist_frame world the published linear velocity is in world axes.
- [`test_unknown_frame_rejected()`](#test_odometry_outputtest_unknown_frame_rejected) → `None`: An unknown twist_frame raises ValueError.
- [`test_pose_and_twist_covariance_blocks()`](#test_odometry_outputtest_pose_and_twist_covariance_blocks) → `None`: The 6x6 odometry covariances are the filter blocks on the diagonal.

**[test_orientation_source.py](test_orientation_source.py)**

- [`run_filter(log: SyntheticLog, source: OrientationSource, initial_error_zyx: tuple[float, float, float])`](#test_orientation_sourcerun_filter) → `np.ndarray`: Run the EKF over a synthetic log with the true orientation as the IMU orientation.
- [`test_so3_log_inverts_exp()`](#test_orientation_sourcetest_so3_log_inverts_exp) → `None`: Log( Exp( phi ) ) = phi for rotation vectors up to about 3 rad, and near zero.
- [`test_tilt_jacobian_matches_finite_differences()`](#test_orientation_sourcetest_tilt_jacobian_matches_finite_differences) → `None`: The tilt Jacobian [R^T e_z]x matches a numerical derivative of the residual with respect to dtheta.
- [`test_tilt_residual_ignores_heading()`](#test_orientation_sourcetest_tilt_residual_ignores_heading) → `None`: A measurement that differs from the estimate only in heading gives a zero tilt residual and leaves the state unchanged.
- [`test_filter_source_ignores_the_measurement()`](#test_orientation_sourcetest_filter_source_ignores_the_measurement) → `None`: With FILTER, passing an IMU orientation changes nothing: the result is identical to the call without one.
- [`test_orientation_update_keeps_covariance_consistent()`](#test_orientation_sourcetest_orientation_update_keeps_covariance_consistent) → `None`: One IMU_FULL / IMU_TILT update keeps P symmetric positive definite and shrinks the attitude variance it observes as a Kalman update should.
- [`test_imu_tilt_and_full_correct_a_wrong_start()`](#test_orientation_sourcetest_imu_tilt_and_full_correct_a_wrong_start) → `None`: Started 0.15 rad off in roll and pitch and 0.1 rad in yaw: IMU_TILT fixes roll and pitch, IMU_FULL also yaw, FILTER neither as fast.

**[test_proposed_stubs.py](test_proposed_stubs.py)**

- [`get_rotation_z(angle: float)`](#test_proposed_stubsget_rotation_z) → `np.ndarray`: Get the rotation about z by an angle.
- [`get_rotation_y(angle: float)`](#test_proposed_stubsget_rotation_y) → `np.ndarray`: Get the rotation about y by an angle.
- [`get_unit_state(position: np.ndarray = None, rotation: np.ndarray = None)`](#test_proposed_stubsget_unit_state) → `EkfState`: Get a state with P = I_27, zero velocity and biases, and every foot at the base origin.
- [`test_noise_input_matrix_blocks()`](#test_proposed_stubstest_noise_input_matrix_blocks) → `None`: G_c for R = Rz(90 deg): -R on (dv, w_a), -I on (dtheta, w_g), I on the bias and anchor blocks, zero rows for dp.
- [`test_continuous_noise_covariance_diagonal()`](#test_proposed_stubstest_continuous_noise_covariance_diagonal) → `None`: Q_c with the defaults and contacts ( stance, swing, stance, swing ): the squared densities, three per block.
- [`test_discrete_process_noise_symmetric_psd_and_values()`](#test_proposed_stubstest_discrete_process_noise_symmetric_psd_and_values) → `None`: Q_d = G_c Q_c G_c^T dt, dt = 0.002 s, R = Rz(0.7), all feet in stance: symmetric PSD (27, 27) with the isotropic diagonal.
- [`test_kinematics_measurement_noise_blocks()`](#test_proposed_stubstest_kinematics_measurement_noise_blocks) → `None`: R_KF,i = sigma_s^2 I + sigma_q^2 J_i J_i^T, sigma_s = 0.01 m, sigma_q = 0.002 rad, J_i = diag( 0.1, 0.2, 0.3 ) m/rad.
- [`test_stance_measurement_indices()`](#test_proposed_stubstest_stance_measurement_indices) → `None`: Flags ( FL, FR, RL, RR ) = ( 1, 0, 0, 1 ) select rows 0, 1, 2, 9, 10, 11; no stance foot selects none.
- [`test_stance_kinematics_update_by_hand()`](#test_proposed_stubstest_stance_kinematics_update_by_hand) → `None`: One stance foot (FL), P = I_27, R = I, p = d_FL = 0, z_FL = ( 0.03, 0, 0 ) m, R_KF = I m^2.
- [`test_stance_kinematics_update_without_stance_is_identity()`](#test_proposed_stubstest_stance_kinematics_update_without_stance_is_identity) → `None`: No foot in stance: the predicted state is returned unchanged.
- [`test_stance_kinematics_update_matches_standard_form()`](#test_proposed_stubstest_stance_kinematics_update_matches_standard_form) → `None`: Random SPD P (seed 3), two stance feet, consistent measurement plus 1 cm: the covariance equals the standard form P - P H^T S^-1 H P.
- [`test_reset_jacobian_and_covariance()`](#test_proposed_stubstest_reset_jacobian_and_covariance) → `None`: The reset Jacobian and reset covariance for a pure yaw correction match the hand values.
- [`test_touchdown_foot_position()`](#test_proposed_stubstest_touchdown_foot_position) → `None`: The touchdown anchor is p + R z.
- [`test_touchdown_covariance_by_hand()`](#test_proposed_stubstest_touchdown_covariance_by_hand) → `None`: P = I_27, R = I, z = ( 0.2, 0.1, -0.3 ) m, foot FR (rows 12:15), R_KF = 0.01 I m^2.
- [`test_update_state_at_touchdown_only_touches_flagged_feet()`](#test_proposed_stubstest_update_state_at_touchdown_only_touches_flagged_feet) → `None`: Only the flagged foot is re-anchored.
- [`test_flight_hold()`](#test_proposed_stubstest_flight_hold) → `None`: The held state has p and d_i of the previous state, and v, R and P of the prediction.
- [`test_hysteresis()`](#test_proposed_stubstest_hysteresis) → `None`: F = ( 25, 12, 12, 5 ) N, previous ( 0, 1, 0, 1 ), F_on = 20 N, F_off = 10 N: ( 1, 1, 0, 0 ).
- [`test_predicted_foot_velocity()`](#test_proposed_stubstest_predicted_foot_velocity) → `None`: The predicted foot velocity is v + R ( w x r + r_dot ).
- [`test_slip_statistics_and_gate()`](#test_proposed_stubstest_slip_statistics_and_gate) → `None`: The slip statistic is r^T S^-1 r and the slip gate is strict.
- [`test_chi_square_gate_values()`](#test_proposed_stubstest_chi_square_gate_values) → `None`: The documented gates are the 95 % chi-square quantiles: 7.81 for 3 and 12.59 for 6 degrees of freedom (scipy, 0.01 tolerance).
- [`test_contact_confidence_is_chi_square_tail()`](#test_proposed_stubstest_contact_confidence_is_chi_square_tail) → `None`: gamma_i = c_i ( 1 - F_chi2_3( D_i^2 ) ), compared with scipy's chi-square survival function (1e-12); zero in swing, one at D^2 = 0.
- [`test_terrain_valid_touchdown_and_mode()`](#test_proposed_stubstest_terrain_valid_touchdown_and_mode) → `None`: Terrain confidence, valid contacts, touchdown edges and the contact mode match the hand values.
- [`test_time_alignment_and_interpolation()`](#test_proposed_stubstest_time_alignment_and_interpolation) → `None`: The time gate and the pose interpolation match the hand values.
- [`test_odometry_pose_and_covariance_in_world()`](#test_proposed_stubstest_odometry_pose_and_covariance_in_world) → `None`: The odometry pose and covariance are rotated into the world frame.
- [`test_odometry_residual_and_jacobian()`](#test_proposed_stubstest_odometry_residual_and_jacobian) → `None`: The odometry residual and Jacobian match the hand values.
- [`test_covariance_intersection_information_and_error()`](#test_proposed_stubstest_covariance_intersection_information_and_error) → `None`: The fused information matrix and error match the hand values.
- [`test_covariance_intersection_weight_symmetric_case()`](#test_proposed_stubstest_covariance_intersection_weight_symmetric_case) → `None`: Both criteria choose omega = 0.5 in a symmetric two-dimensional case.
- [`test_covariance_intersection_weight_full_state()`](#test_proposed_stubstest_covariance_intersection_weight_full_state) → `None`: P = I_27, R_odo = 0.01 I_6: Lambda( w ) has 6 eigenvalues 100 - 99 w and 21 eigenvalues w.
- [`test_odometry_gate()`](#test_proposed_stubstest_odometry_gate) → `None`: P = I, R_odo = I: S = 2 I; r = ( 1, 1, 0, 0, 0, 0 ) gives D^2 = 1. The gate accepts D^2 <= 12.59 and rejects above it.
- [`test_update_state_with_odometry_by_hand()`](#test_proposed_stubstest_update_state_with_odometry_by_hand) → `None`: P = I_27, p = 0, R = I, p_odo = ( 0.1, 0, 0 ) m, R_odo = I, R_odo covariance 0.01 I, DETERMINANT: w* = 2100 / 2673.
- [`test_rigid_body_state_layout()`](#test_proposed_stubstest_rigid_body_state_layout) → `None`: R = Rz(0.3) Ry(0.1), p = ( 1, 2, 0.3 ) m, v = ( 0.5, 0, 0 ) m/s, w_m = ( 0, 0, 0.2 ) rad/s, b_g = 0, q_j = 0..11, q_dot_j = -( 0..11 ) / 10.
- [`test_base_state_covariance_at_identity()`](#test_proposed_stubstest_base_state_covariance_at_identity) → `None`: R = I (zero angles), P_thth = diag( 0.01, 0.02, 0.03 ), P_pp = 0.1 I, P_vv = 0.2 I, P_bgbg = 1e-4 I, sigma_g = 0.01, dt = 0.002 s.
- [`test_base_state_covariance_euler_jacobian_by_finite_difference()`](#test_proposed_stubstest_base_state_covariance_euler_jacobian_by_finite_difference) → `None`: The Euler-angle Jacobian of the base covariance matches a finite difference.
- [`test_ros_conversions()`](#test_proposed_stubstest_ros_conversions) → `None`: The contact-message and external-odometry conversions match the hand values (skipped without ROS).

**[test_replay.py](test_replay.py)**

- [`get_synthetic_inputs(log: SyntheticLog)`](#test_replayget_synthetic_inputs) → `ReplayInputs`: Get replay inputs from a synthetic log: stance feet push 60 N, swing feet 1 N.
- [`test_replay_tracks_synthetic_trot_with_real_contacts()`](#test_replaytest_replay_tracks_synthetic_trot_with_real_contacts) → `None`: The replay with contact flags from forces tracks the synthetic trot.
- [`test_all_stance_assumption_under_reads_distance()`](#test_replaytest_all_stance_assumption_under_reads_distance) → `None`: Assuming all feet in stance without force data under-reads the distance walked.
- [`test_no_contact_hold_stops_drift_without_stance()`](#test_replaytest_no_contact_hold_stops_drift_without_stance) → `None`: With no stance foot, the hold keeps the velocity at zero; without it the accelerometer bias integrates.

**[test_robot_model.py](test_robot_model.py)**

- [`get_urdf_path()`](#test_robot_modelget_urdf_path) → `str`: Get the installed Go2 URDF, or skip the test if it is not available.
- [`test_names_are_consistent()`](#test_robot_modeltest_names_are_consistent) → `None`: The foot, foot-frame, joint and base-link names have the expected values and order.
- [`test_urdf_matches_constants()`](#test_robot_modeltest_urdf_matches_constants) → `None`: The URDF joint order, base link and foot-sphere radius match go2_constants.
- [`test_urdf_joint_limits_match_constants()`](#test_robot_modeltest_urdf_joint_limits_match_constants) → `None`: JOINT_LOWER_LIMITS and JOINT_UPPER_LIMITS match the URDF joint limits on every leg.
- [`test_forward_kinematics_at_zero_angles()`](#test_robot_modeltest_forward_kinematics_at_zero_angles) → `None`: At zero joint angles every foot is 0.426 m straight below its thigh joint.
- [`test_foot_angular_velocity_of_a_calf_joint()`](#test_robot_modeltest_foot_angular_velocity_of_a_calf_joint) → `None`: A calf joint rate gives that foot an angular velocity about the base y axis only.
- [`compute_feet_from_angles(model: LegKinematicsModel, angles: np.ndarray)`](#test_robot_modelcompute_feet_from_angles) → `np.ndarray`: Compute the Pinocchio forward kinematics of a (4, 3) angle array in the base frame.
- [`compute_hip_plane_height(angles: np.ndarray)`](#test_robot_modelcompute_hip_plane_height) → `np.ndarray`: Compute u_z per leg: the foot height below the thigh joint in the leg plane.
- [`test_inverse_kinematics_round_trip_across_the_joint_ranges()`](#test_robot_modeltest_inverse_kinematics_round_trip_across_the_joint_ranges) → `None`: Random joint angles -> forward kinematics -> inverse kinematics returns the angles.
- [`test_inverse_kinematics_round_trip_over_a_foot_workspace_grid()`](#test_robot_modeltest_inverse_kinematics_round_trip_over_a_foot_workspace_grid) → `None`: Foot positions on a grid around the standing foot are reached exactly by every leg.
- [`test_inverse_kinematics_flags_unreachable_targets()`](#test_robot_modeltest_inverse_kinematics_flags_unreachable_targets) → `None`: Targets out of reach come back within the limits and flagged as not exact.
- [`test_rolling_centre_velocity_for_pure_pitch()`](#test_robot_modeltest_rolling_centre_velocity_for_pure_pitch) → `None`: A sphere pitching on flat ground moves its centre forward at omega times radius.
- [`test_rolling_centre_does_not_move_for_spin_about_the_normal()`](#test_robot_modeltest_rolling_centre_does_not_move_for_spin_about_the_normal) → `None`: Spinning about the ground normal does not move the sphere centre.
- [`test_rolling_motion_moves_stance_feet_only()`](#test_robot_modeltest_rolling_motion_moves_stance_feet_only) → `None`: apply_rolling_foot_motion moves the stance feet and leaves the swing feet.
- [`test_hip_positions_match_the_urdf()`](#test_robot_modeltest_hip_positions_match_the_urdf) → `None`: compute_hip_position_body matches the URDF hip joint origins in the base frame, order FOOT_NAMES.

### Constants

**[test_ekf_core.py](test_ekf_core.py)**: `WARMUP_S`, `DEFAULT_INITIAL_ATTITUDE_ERROR`

**[test_flake8.py](test_flake8.py)**: `PACKAGE_ROOT`

**[test_orientation_source.py](test_orientation_source.py)**: `FEET`, `WARMUP_S`

**[test_proposed_stubs.py](test_proposed_stubs.py)**: `STUB_MESSAGE`

**[test_replay.py](test_replay.py)**: `STANCE_FORCE`, `SWING_FORCE`

## Functions

### test_contact.test_force_magnitude_is_frame_independent

The contact force magnitude is the Euclidean norm, independent of the sensor frame.

**File:** [test_contact.py](test_contact.py)

**Declaration:**

```python
def test_force_magnitude_is_frame_independent() -> None:
```

#### Algorithmic Pseudocode

```text
|( 3, 4, 0 )|  = 5
|( 0, -3, 4 )| = 5
```

### test_contact.test_contact_flags_threshold

A foot is in stance only when its force magnitude exceeds the threshold.

**File:** [test_contact.py](test_contact.py)

**Declaration:**

```python
def test_contact_flags_threshold() -> None:
```

#### Algorithmic Pseudocode

```text
flags = |f| > 15 N for |f| = ( 60, 1.2, 1.0, 75 )
expect flags = ( True, False, False, True )
```

### test_contact.test_stale_feet

Feet with no force message, or one older than the timeout, are stale.

**File:** [test_contact.py](test_contact.py)

**Declaration:**

```python
def test_stale_feet() -> None:
```

#### Algorithmic Pseudocode

```text
stale_i = isnan( t_i ) or ( now - t_i > timeout ), t = ( 1.0, NaN, 0.9, 0.99 ), now = 1.0, timeout = 0.05
expect stale = ( False, True, True, False )
```

### test_contact.test_schedule_command_is_pulsed

The square schedule pulses command 2, then releases it, has four turns and ends.

**File:** [test_contact.py](test_contact.py)

**Declaration:**

```python
def test_schedule_command_is_pulsed() -> None:
```

#### Algorithmic Pseudocode

```text
segments = build_schedule( "square" )
expect command( 0.1 s ) = 2, command( 1.0 s ) = 0
expect no segment after the schedule duration
expect four segments named turn_*
```

### test_ekf_core.run_filter_on_log

Run the EKF over a synthetic log and return per-step estimates.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def run_filter_on_log( log                    : SyntheticLog,
                       noise                  : EkfNoise | None = None,
                       initial_attitude_error : tuple           = DEFAULT_INITIAL_ATTITUDE_ERROR ) -> tuple[ np.ndarray, np.ndarray, np.ndarray, np.ndarray ]:
```

#### Parameters

- `log` (`SyntheticLog`): Synthetic run.
- `noise` (`EkfNoise | None`): Filter noise; defaults to EkfNoise(). Optional.
- `initial_attitude_error` (`tuple`): (roll, pitch, yaw) error added to the initial orientation, rad.

#### Returns

- `tuple of ndarray`: Positions (N, 3), velocities (N, 3), rotations (N, 3, 3), gyro biases (N, 3).

#### Algorithmic Pseudocode

```text
R_0   = R_true,0 @ R_zyx( yaw_err, pitch_err, roll_err )
x_0   = initial state at R_0 and the first measured feet
shift = p_true,0 - p_0
for k = 0 .. N - 2:
    x_k+1 = update_state_estimate( x_k, a_k, w_k, feet_k+1, contact_k, t_k+1 - t_k )
return p + shift, v, R, b_g per step
```

### test_ekf_core.compute_attitude_errors

Compute roll/pitch/yaw-ish errors as the rotation vector of R_true^T R_est.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def compute_attitude_errors( est_rot : np.ndarray, true_rot : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `est_rot` (`np.ndarray`): Estimated rotations, body to world; shape (N, 3, 3).
- `true_rot` (`np.ndarray`): True rotations, body to world; shape (N, 3, 3).

#### Returns

- `ndarray, shape (N, 3)`: Attitude error rotation vectors, rad.

#### Mathematical Pseudocode

```text
e_k = Log( R_true,k^T R_est,k )
```

### test_ekf_core.compute_metrics

Compute the estimation error summary after the warm-up period.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def compute_metrics( log : SyntheticLog, est_pos : np.ndarray, est_vel : np.ndarray, est_rot : np.ndarray ) -> dict[ str, float ]:
```

#### Parameters

- `log` (`SyntheticLog`): Synthetic run with the true trajectory.
- `est_pos` (`np.ndarray`): Estimated positions, m; shape (N, 3).
- `est_vel` (`np.ndarray`): Estimated velocities, m/s; shape (N, 3).
- `est_rot` (`np.ndarray`): Estimated rotations, body to world; shape (N, 3, 3).

#### Returns

- `dict[ str, float ]`: velocity_rmse (m/s) and roll_pitch_max_err (rad) over t >= WARMUP_S, final_xy_err and final_z_err (m) and final_yaw_err (rad) at the last step.

#### Mathematical Pseudocode

```text
mask = t >= WARMUP_S
e_v  = v_est - v_true
e_R  = Log( R_true^T R_est )
velocity_rmse      = sqrt( mean_k |e_v,k|^2 ) over mask
roll_pitch_max_err = max |e_R,k[ 0 : 2 ]| over mask
final errors       = |p_est - p_true| in xy and z, |e_R[ 2 ]| at the last step
```

### test_ekf_core.test_quaternion_round_trip

Rotation -> quaternion -> rotation returns the original rotation.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def test_quaternion_round_trip() -> None:
```

#### Algorithmic Pseudocode

```text
R = Exp( ( 0.3, -0.2, 1.1 ) )
q = quaternion( R )
expect rotation( q ) = R
```

### test_ekf_core.test_ekf_tracks_synthetic_trot

The EKF follows a synthetic trot with known contacts to centimetre accuracy.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def test_ekf_tracks_synthetic_trot() -> None:
```

#### Algorithmic Pseudocode

```text
log     = 10 s synthetic trot
metrics = errors of the EKF run on log after the warm-up
expect velocity RMSE < 0.05 m/s, roll/pitch error < 0.02 rad,
       final z error < 0.05 m, final xy error < 0.2 m
```

### test_ekf_core.test_ekf_beats_imu_dead_reckoning

The leg-kinematics correction keeps the error far below IMU-only integration.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def test_ekf_beats_imu_dead_reckoning() -> None:
```

#### Algorithmic Pseudocode

```text
log   = 10 s synthetic trot
v_ekf = EKF velocities, v_imu = IMU dead-reckoning velocities
rmse  = sqrt( mean_k |v_k - v_true,k|^2 ) over t >= WARMUP_S
expect rmse_ekf < 0.2 rmse_imu
```

### test_ekf_core.main

Print the synthetic-trot metrics and run the tests.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
run the quaternion test
metrics = EKF errors on a 10 s synthetic trot, plus the IMU-only velocity RMSE and the final gyro bias
print each metric
run the tracking and dead-reckoning tests
```

### test_ekf_core.test_reinitialized_state_keeps_position_xy_and_biases

get_reinitialized_state keeps p_x, p_y and the biases, and resets everything else as get_initial_state.

**File:** [test_ekf_core.py](test_ekf_core.py)

**Declaration:**

```python
def test_reinitialized_state_keeps_position_xy_and_biases() -> None:
```

#### Algorithmic Pseudocode

```text
initial = get_initial_state( R, feet )
drifted = initial with p = ( 1.5, -0.7, 3.0 ), v, b_a, b_g changed and P scaled by 10
held    = get_reinitialized_state( drifted, R, feet )
expect p and feet = initial + ( 1.5, -0.7, 0 ), v = 0, R kept,
       biases = drifted biases, P = initial P
```

### test_evaluation.get_straight_walk

Get a trajectory walking straight ahead at a constant speed and heading.

**File:** [test_evaluation.py](test_evaluation.py)

**Declaration:**

```python
def get_straight_walk( times : np.ndarray, speed : float, yaw : float, origin : np.ndarray ) -> Trajectory:
```

#### Parameters

- `times` (`np.ndarray`): Sample stamps, s; shape (N,).
- `speed` (`float`): Forward speed along the body x axis, m/s.
- `yaw` (`float`): Constant heading, rad.
- `origin` (`np.ndarray`): Position at t = 0, m; shape (3,).

#### Returns

- `Trajectory`: p_k = origin + speed t_k R[ :, 0 ], constant rotation R = R_zyx( yaw, 0, 0 ), body velocity ( speed, 0, 0 ).

#### Algorithmic Pseudocode

```text
R   = R_zyx( yaw, 0, 0 )
p_k = origin + speed t_k R[ :, 0 ]
return Trajectory( t, p, R for every k, ( speed, 0, 0 ) for every k )
```

### test_evaluation.test_alignment_removes_offset_and_yaw

Aligning the estimate to the truth at the window start removes a constant offset and yaw.

**File:** [test_evaluation.py](test_evaluation.py)

**Declaration:**

```python
def test_alignment_removes_offset_and_yaw() -> None:
```

#### Algorithmic Pseudocode

```text
truth    = straight walk at 0.3 m/s, yaw 0.4 rad, from ( 1, 2, 0.3 )
estimate = straight walk at 0.3 m/s, yaw -0.2 rad, from ( 0, 0, 0.3 )
metrics  = errors after alignment over [ 1, 9 ] s
expect final position error, final yaw error and distance error all zero
```

### test_evaluation.test_distance_under_read_is_negative_percent

A path that is short of the truth gives a negative distance error in percent.

**File:** [test_evaluation.py](test_evaluation.py)

**Declaration:**

```python
def test_distance_under_read_is_negative_percent() -> None:
```

#### Algorithmic Pseudocode

```text
truth    = straight walk at 0.3 m/s
estimate = straight walk at 0.24 m/s
metrics  = errors over [ 0, 10 ] s
expect distance error = ( 0.24 / 0.3 - 1 ) 100 = -20 %, velocity RMSE = 0.06 m/s
```

### test_evaluation.test_path_length_ignores_fast_sway

Small fast sideways sway does not lengthen the measured path.

**File:** [test_evaluation.py](test_evaluation.py)

**Declaration:**

```python
def test_path_length_ignores_fast_sway() -> None:
```

#### Algorithmic Pseudocode

```text
p( t ) = ( 0.2 t, 0.002 sin( 2 pi 50 t ), 0 ), t in [ 0, 10 ) s
expect path length = 0.2 * 10 = 2.0 m
```

### test_evaluation.test_evaluation_window

The evaluation window starts 1 s into trot_in_place and ends at trot_stop, or at the end of a stand.

**File:** [test_evaluation.py](test_evaluation.py)

**Declaration:**

```python
def test_evaluation_window() -> None:
```

#### Algorithmic Pseudocode

```text
walking segments: expect window = ( trot_in_place.start + 1, trot_stop.start ) = ( 8, 20 )
standing segments: expect window = ( stand.start + 1, stand.end ) = ( 8, 37 )
```

### test_flake8.test_flake8

The package has no flake8 errors outside the style rules `setup.cfg` ignores.

**File:** [test_flake8.py](test_flake8.py)

**Declaration:**

```python
@pytest.mark.flake8
@pytest.mark.linter
def test_flake8() -> None:
```

#### Algorithmic Pseudocode

```text
errors = ament_flake8( package root, config = setup.cfg )
pass when there are none
```

### test_ground_truth.test_central_difference_recovers_constant_twist

Central differences of ground-truth poses recover a constant body twist.

**File:** [test_ground_truth.py](test_ground_truth.py)

**Declaration:**

```python
def test_central_difference_recovers_constant_twist() -> None:
```

#### Algorithmic Pseudocode

```text
for k = 0 .. 9: t = k / 60, feed pose ( p = ( 0.3 t, 0, 0.3 ), R = Exp( ( 0, 0, 0.5 t ) ) )
expect 8 samples; last: v_w = ( 0.3, 0, 0 ), w_b = ( 0, 0, 0.5 ), v_b = R^T v_w
```

### test_ground_truth.test_duplicate_and_gap_handling

Duplicate stamps are ignored and a gap longer than max_gap restarts the differentiator.

**File:** [test_ground_truth.py](test_ground_truth.py)

**Declaration:**

```python
def test_duplicate_and_gap_handling() -> None:
```

#### Algorithmic Pseudocode

```text
max_gap = 0.2 s
feed stamps 0.0, 0.0 (duplicate), 0.1, 1.0 (gap 0.9 s > max_gap)
expect no sample from any of them
```

### test_ground_truth.test_link_pose_composed_with_model_pose

A link pose relative to the model is composed with the model pose into the world frame.

**File:** [test_ground_truth.py](test_ground_truth.py)

**Declaration:**

```python
def test_link_pose_composed_with_model_pose() -> None:
```

#### Algorithmic Pseudocode

```text
model: p_m = ( 1, 2, 0.3 ), R_m = Exp( ( 0, 0, pi / 2 ) ); link: p_l = ( 0.1, 0, 0 ), R_l = I
expect p = p_m + R_m p_l = ( 1, 2.1, 0.3 ), R = R_m R_l = R_m
expect no pose when the model is missing
```

### test_odometry_output.get_yawed_state

Get a filter state yawed +90 deg and moving along world +y at 0.3 m/s.

**File:** [test_odometry_output.py](test_odometry_output.py)

**Declaration:**

```python
def get_yawed_state() -> EkfState:
```

#### Returns

- `EkfState`: Initial state with rotation Exp( ( 0, 0, pi / 2 ) ), velocity ( 0, 0.3, 0 ) m/s in the world frame and velocity covariance diag( 1, 4, 9 ) (m/s)^2 in the world frame.

#### Algorithmic Pseudocode

```text
R     = Exp( ( 0, 0, pi / 2 ) )
state = initial state at R with four nominal feet
P_v   = diag( 1, 4, 9 )
return state with v = ( 0, 0.3, 0 ) and P_v
```

### test_odometry_output.test_base_twist_is_body_frame

With twist_frame base the published linear velocity is in base axes.

**File:** [test_odometry_output.py](test_odometry_output.py)

**Declaration:**

```python
def test_base_twist_is_body_frame() -> None:
```

#### Algorithmic Pseudocode

```text
v_b, w_b = compute_twist( state, w_b = ( 0, 0, 0.5 ), "base" )
expect v_b = R^T ( 0, 0.3, 0 ) = ( 0.3, 0, 0 ), w_b = ( 0, 0, 0.5 )
```

### test_odometry_output.test_world_twist_is_world_frame

With twist_frame world the published linear velocity is in world axes.

**File:** [test_odometry_output.py](test_odometry_output.py)

**Declaration:**

```python
def test_world_twist_is_world_frame() -> None:
```

#### Algorithmic Pseudocode

```text
v_w, w_w = compute_twist( state, w_b = ( 0.1, 0, 0.5 ), "world" )
expect v_w = ( 0, 0.3, 0 ), w_w = R w_b = ( 0, 0.1, 0.5 )
expect diag( P_v,world ) = ( 1, 4, 9 ), diag( R^T P_v R ) = ( 4, 1, 9 )
```

### test_odometry_output.test_unknown_frame_rejected

An unknown twist_frame raises ValueError.

**File:** [test_odometry_output.py](test_odometry_output.py)

**Declaration:**

```python
def test_unknown_frame_rejected() -> None:
```

#### Exceptions

- `AssertionError`: raised with "expected ValueError".

#### Algorithmic Pseudocode

```text
compute_twist( state, 0, "odom" )
pass on ValueError, fail otherwise
```

### test_odometry_output.test_pose_and_twist_covariance_blocks

The 6x6 odometry covariances are the filter blocks on the diagonal.

**File:** [test_odometry_output.py](test_odometry_output.py)

**Declaration:**

```python
def test_pose_and_twist_covariance_blocks() -> None:
```

#### Algorithmic Pseudocode

```text
Sigma_pose  = compute_pose_covariance( state ) ; expect blocks P_pp and P_thth, zero cross terms
Sigma_twist = compute_twist_covariance( state, "base", 0.1 ) ; expect diag( 4, 1, 9, 0.01, 0.01, 0.01 )
```

### test_orientation_source.run_filter

Run the EKF over a synthetic log with the true orientation as the IMU orientation.

**File:** [test_orientation_source.py](test_orientation_source.py)

**Declaration:**

```python
def run_filter( log : SyntheticLog, source : OrientationSource, initial_error_zyx : tuple[ float, float, float ] ) -> np.ndarray:
```

#### Parameters

- `log` (`SyntheticLog`): Synthetic run.
- `source` (`OrientationSource`): How the IMU orientation corrects the attitude.
- `initial_error_zyx` (`tuple[ float, float, float ]`): (yaw, pitch, roll) error applied to the initial orientation, rad.

#### Returns

- `ndarray, shape (N, 3)`: Attitude errors Log( R_true^T R_est ) per step, rad.

#### Algorithmic Pseudocode

```text
x_0 = initial state at R_true,0 @ R_zyx( initial_error_zyx )
for k = 0 .. N - 2:
    x_k+1 = update_state_estimate( x_k, ..., R_meas = R_true,k+1, source )
e_k = Log( R_true,k^T R_est,k )
```

### test_orientation_source.test_so3_log_inverts_exp

Log( Exp( phi ) ) = phi for rotation vectors up to about 3 rad, and near zero.

**File:** [test_orientation_source.py](test_orientation_source.py)

**Declaration:**

```python
def test_so3_log_inverts_exp() -> None:
```

#### Algorithmic Pseudocode

```text
for phi in { 0, ( 1e-10, 0, 0 ), 50 random vectors with components in [ -1.7, 1.7 ] }:
    expect Log( Exp( phi ) ) = phi
```

### test_orientation_source.test_tilt_jacobian_matches_finite_differences

The tilt Jacobian [R^T e_z]x matches a numerical derivative of the residual with respect to dtheta.

**File:** [test_orientation_source.py](test_orientation_source.py)

**Declaration:**

```python
def test_tilt_jacobian_matches_finite_differences() -> None:
```

#### Algorithmic Pseudocode

```text
H = tilt Jacobian columns of dtheta
for each axis i: H_num[ :, i ] = -( r( R Exp( h e_i ) ) - r( R ) ) / h, h = 1e-6
expect H = H_num
```

### test_orientation_source.test_tilt_residual_ignores_heading

A measurement that differs from the estimate only in heading gives a zero tilt residual and leaves the state unchanged.

**File:** [test_orientation_source.py](test_orientation_source.py)

**Declaration:**

```python
def test_tilt_residual_ignores_heading() -> None:
```

#### Algorithmic Pseudocode

```text
R_meas = Exp( ( 0, 0, 0.4 ) ) R_est (a world yaw rotation)
expect tilt residual = 0
expect R unchanged by an IMU_TILT update
expect the full orientation residual to be nonzero (|r| > 0.3)
```

### test_orientation_source.test_filter_source_ignores_the_measurement

With FILTER, passing an IMU orientation changes nothing: the result is identical to the call without one.

**File:** [test_orientation_source.py](test_orientation_source.py)

**Declaration:**

```python
def test_filter_source_ignores_the_measurement() -> None:
```

#### Algorithmic Pseudocode

```text
plain     = update_state_estimate( x, inputs )
with_meas = update_state_estimate( x, inputs, R_meas, FILTER )
expect every field of plain = the same field of with_meas
```

### test_orientation_source.test_orientation_update_keeps_covariance_consistent

One IMU_FULL / IMU_TILT update keeps P symmetric positive definite and shrinks the attitude variance it observes as a Kalman update should.

**File:** [test_orientation_source.py](test_orientation_source.py)

**Declaration:**

```python
def test_orientation_update_keeps_covariance_consistent() -> None:
```

#### Algorithmic Pseudocode

```text
x = level initial state, R_meas = Exp( ( 0.02, -0.01, 0.03 ) )
for source in ( IMU_FULL, IMU_TILT ):
    P' = covariance after one orientation update
    expect P' = P'^T and min eig( P' ) > 0
    expected = P_theta sigma^2 / ( P_theta + sigma^2 )
    IMU_FULL: expect P'_theta = expected
    IMU_TILT: expect roll and pitch = expected, yaw unchanged
```

### test_orientation_source.test_imu_tilt_and_full_correct_a_wrong_start

Started 0.15 rad off in roll and pitch and 0.1 rad in yaw: IMU_TILT fixes roll and pitch, IMU_FULL also yaw, FILTER neither as fast.

**File:** [test_orientation_source.py](test_orientation_source.py)

**Declaration:**

```python
def test_imu_tilt_and_full_correct_a_wrong_start() -> None:
```

#### Algorithmic Pseudocode

```text
log = 4 s synthetic trot, start error ( yaw, pitch, roll ) = ( 0.1, 0.15, -0.15 ) rad
for each source: max roll/pitch and max yaw error over t >= WARMUP_S
expect tilt error < 0.01 rad for IMU_TILT and IMU_FULL, FILTER > 2 x IMU_TILT
expect yaw error < 0.01 rad for IMU_FULL, > 0.05 rad for IMU_TILT
```

### test_proposed_stubs.get_rotation_z

Get the rotation about z by an angle.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def get_rotation_z( angle : float ) -> np.ndarray:
```

#### Parameters

- `angle` (`float`): Rotation angle, rad.

#### Returns

- `ndarray, shape (3, 3)`: Rz( angle ).

#### Algorithmic Pseudocode

```text
Rz = [ [ c, -s, 0 ], [ s, c, 0 ], [ 0, 0, 1 ] ]
```

### test_proposed_stubs.get_rotation_y

Get the rotation about y by an angle.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def get_rotation_y( angle : float ) -> np.ndarray:
```

#### Parameters

- `angle` (`float`): Rotation angle, rad.

#### Returns

- `ndarray, shape (3, 3)`: Ry( angle ).

#### Algorithmic Pseudocode

```text
Ry = [ [ c, 0, s ], [ 0, 1, 0 ], [ -s, 0, c ] ]
```

### test_proposed_stubs.get_unit_state

Get a state with P = I_27, zero velocity and biases, and every foot at the base origin.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def get_unit_state( position : np.ndarray = None, rotation : np.ndarray = None ) -> EkfState:
```

#### Parameters

- `position` (`array_like, shape (3,), optional`): p, m; zero by default.
- `rotation` (`array_like, shape (3, 3), optional`): R; identity by default.

#### Returns

- `EkfState`: The test state.

#### Algorithmic Pseudocode

```text
x = ( p, 0, R, d_i = p, 0, 0, I_27 )
```

### test_proposed_stubs.test_noise_input_matrix_blocks

G_c for R = Rz(90 deg): -R on (dv, w_a), -I on (dtheta, w_g), I on the bias and anchor blocks, zero rows for dp.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_noise_input_matrix_blocks() -> None:
```

#### Algorithmic Pseudocode

```text
G[ 3:6, 0:3 ] = -Rz(90) = [ [ 0, 1, 0 ], [ -1, 0, 0 ], [ 0, 0, -1 ] ] ; G[ 6:9, 3:6 ] = -I ; ...
```

### test_proposed_stubs.test_continuous_noise_covariance_diagonal

Q_c with the defaults and contacts ( stance, swing, stance, swing ): the squared densities, three per block.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_continuous_noise_covariance_diagonal() -> None:
```

#### Algorithmic Pseudocode

```text
diag = 3 x ( 0.1^2, 0.01^2, 0.001^2, 0.0001^2, 0.01^2, 100^2, 0.01^2, 100^2 )
```

### test_proposed_stubs.test_discrete_process_noise_symmetric_psd_and_values

Q_d = G_c Q_c G_c^T dt, dt = 0.002 s, R = Rz(0.7), all feet in stance: symmetric PSD (27, 27) with the isotropic diagonal.
Because R sigma^2 I R^T = sigma^2 I, the expected matrix is diagonal: zero for dp, sigma_a^2 dt for dv, sigma_g^2 dt for dtheta, sigma_stance^2 dt for each anchor, and the bias walks squared times dt.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_discrete_process_noise_symmetric_psd_and_values() -> None:
```

#### Algorithmic Pseudocode

```text
expected = diag( 0 x3, 0.1^2 dt x3, 0.01^2 dt x3, 0.01^2 dt x12, 0.001^2 dt x3, 0.0001^2 dt x3 )
```

### test_proposed_stubs.test_kinematics_measurement_noise_blocks

R_KF,i = sigma_s^2 I + sigma_q^2 J_i J_i^T, sigma_s = 0.01 m, sigma_q = 0.002 rad, J_i = diag( 0.1, 0.2, 0.3 ) m/rad.
Hand value: 1e-4 + 4e-6 ( 0.01, 0.04, 0.09 ) = ( 1.0004e-4, 1.0016e-4, 1.0036e-4 ) m^2; off-diagonal blocks zero.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_kinematics_measurement_noise_blocks() -> None:
```

#### Algorithmic Pseudocode

```text
R_KF = blockdiag( diag( 1.0004e-4, 1.0016e-4, 1.0036e-4 ) x 4 )
```

### test_proposed_stubs.test_stance_measurement_indices

Flags ( FL, FR, RL, RR ) = ( 1, 0, 0, 1 ) select rows 0, 1, 2, 9, 10, 11; no stance foot selects none.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_stance_measurement_indices() -> None:
```

#### Algorithmic Pseudocode

```text
rows = [ 0, 1, 2, 9, 10, 11 ]
```

### test_proposed_stubs.test_stance_kinematics_update_by_hand

One stance foot (FL), P = I_27, R = I, p = d_FL = 0, z_FL = ( 0.03, 0, 0 ) m, R_KF = I m^2.
With s_hat = 0 the rows of H are -e_k on dp and +e_k on dd_FL, so S = H H^T + I = 3 I, K = H^T / 3, dx = K r: dp = ( -0.01, 0, 0 ) m, dd_FL = ( 0.01, 0, 0 ) m. Joseph (= standard form for the optimal gain): P = I - H^T H / 3, so P[p_x, p_x] = 2/3, P[p_x, dFL_x] = 1/3. dtheta = 0, so the reset leaves P unchanged. Tolerance 1e-12.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_stance_kinematics_update_by_hand() -> None:
```

#### Algorithmic Pseudocode

```text
p = ( -0.01, 0, 0 ) ; d_FL = ( 0.01, 0, 0 ) ; P[ 0, 0 ] = 2/3 ; P[ 0, 9 ] = 1/3 ; other feet unchanged
```

### test_proposed_stubs.test_stance_kinematics_update_without_stance_is_identity

No foot in stance: the predicted state is returned unchanged.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_stance_kinematics_update_without_stance_is_identity() -> None:
```

#### Algorithmic Pseudocode

```text
x+ is x
```

### test_proposed_stubs.test_stance_kinematics_update_matches_standard_form

Random SPD P (seed 3), two stance feet, consistent measurement plus 1 cm: the covariance equals the standard form P - P H^T S^-1 H P.
The Joseph form equals the standard form for the optimal gain; dtheta is small but nonzero, so the reset G P G^T is applied to the hand-built standard form as well. Tolerance 1e-10.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_stance_kinematics_update_matches_standard_form() -> None:
```

#### Algorithmic Pseudocode

```text
P_std = P - P H^T inverse( H P H^T + N ) H P ; G = I - [ dtheta / 2 ]x ; expected = G P_std G^T
```

### test_proposed_stubs.test_reset_jacobian_and_covariance

The reset Jacobian and reset covariance for a pure yaw correction match the hand values.
dtheta = ( 0, 0, 0.2 ) rad: G_theta = I - [ ( 0, 0, 0.1 ) ]x = [ [ 1, 0.1, 0 ], [ -0.1, 1, 0 ], [ 0, 0, 1 ] ]; with P = I, G P G^T has rotation block diag( 1.01, 1.01, 1 ) and identity elsewhere.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_reset_jacobian_and_covariance() -> None:
```

#### Algorithmic Pseudocode

```text
G_theta = [ [ 1, 0.1, 0 ], [ -0.1, 1, 0 ], [ 0, 0, 1 ] ] ; ( G G^T )_theta = diag( 1.01, 1.01, 1 )
```

### test_proposed_stubs.test_touchdown_foot_position

The touchdown anchor is p + R z.
p = ( 1, 2, 0.3 ) m, R = Rz(90 deg), z = ( 0.2, 0.1, -0.3 ) m: R z = ( -0.1, 0.2, -0.3 ), d = ( 0.9, 2.2, 0 ) m.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_touchdown_foot_position() -> None:
```

#### Algorithmic Pseudocode

```text
d = ( 0.9, 2.2, 0.0 )
```

### test_proposed_stubs.test_touchdown_covariance_by_hand

P = I_27, R = I, z = ( 0.2, 0.1, -0.3 ) m, foot FR (rows 12:15), R_KF = 0.01 I m^2.
A = [ I on dp, -[z]x on dtheta ], so P[dd, dp] = I, P[dd, dtheta] = -[z]x, P[dd, dd_FL] = 0, P[dd, dd] = I + [z]x [z]x^T + 0.01 I = ( 1.01 + |z|^2 ) I - z z^T with |z|^2 = 0.14 m^2.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_touchdown_covariance_by_hand() -> None:
```

#### Algorithmic Pseudocode

```text
P[ 12:15, 12:15 ] = 1.15 I - z z^T ; P[ 12:15, 0:3 ] = I ; P[ 12:15, 6:9 ] = -[z]x
```

### test_proposed_stubs.test_update_state_at_touchdown_only_touches_flagged_feet

Only the flagged foot is re-anchored.
p = ( 1, 0, 0.3 ) m, R = I, touchdown of RL only with z_RL = ( -0.2, 0.1, -0.3 ) m: d_RL = ( 0.8, 0.1, 0 ) m, others unchanged.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_update_state_at_touchdown_only_touches_flagged_feet() -> None:
```

#### Algorithmic Pseudocode

```text
d_RL = p + z_RL = ( 0.8, 0.1, 0.0 ) ; P[ RL, dp ] = I
```

### test_proposed_stubs.test_flight_hold

The held state has p and d_i of the previous state, and v, R and P of the prediction.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_flight_hold() -> None:
```

#### Algorithmic Pseudocode

```text
p+ = p_prev ; d+ = d_prev ; v+ = v_pred ; P+ = P_pred
```

### test_proposed_stubs.test_hysteresis

F = ( 25, 12, 12, 5 ) N, previous ( 0, 1, 0, 1 ), F_on = 20 N, F_off = 10 N: ( 1, 1, 0, 0 ).

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_hysteresis() -> None:
```

#### Algorithmic Pseudocode

```text
25 > 20 -> 1 ; 12 in band -> keep 1 ; 12 in band -> keep 0 ; 5 < 10 -> 0
```

### test_proposed_stubs.test_predicted_foot_velocity

The predicted foot velocity is v + R ( w x r + r_dot ).
v = ( 0.1, 0, 0 ) m/s, R = I, w_B = ( 0, 0, 1 ) rad/s, r = ( 0.2, 0.1, -0.3 ) m, r_dot = ( 0, 0, 0.05 ) m/s.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_predicted_foot_velocity() -> None:
```

#### Algorithmic Pseudocode

```text
p_dot = v + R ( w x r + r_dot )
```

### test_proposed_stubs.test_slip_statistics_and_gate

The slip statistic is r^T S^-1 r and the slip gate is strict.
r = ( 0.1, 0, 0 ) m/s with S = 0.01 I gives D^2 = 1; r = ( 0.3, 0.4, 0 ) with S = 0.01 I gives 25. Gate chi^2_3(95 %) = 7.81: strict.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_slip_statistics_and_gate() -> None:
```

#### Algorithmic Pseudocode

```text
D^2 = ( 1, 25, 1, 25 ) ; slip = c and D^2 > 7.81
```

### test_proposed_stubs.test_chi_square_gate_values

The documented gates are the 95 % chi-square quantiles: 7.81 for 3 and 12.59 for 6 degrees of freedom (scipy, 0.01 tolerance).

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_chi_square_gate_values() -> None:
```

#### Algorithmic Pseudocode

```text
chi2.ppf( 0.95, 3 ) ~ 7.8147 ; chi2.ppf( 0.95, 6 ) ~ 12.5916
```

### test_proposed_stubs.test_contact_confidence_is_chi_square_tail

gamma_i = c_i ( 1 - F_chi2_3( D_i^2 ) ), compared with scipy's chi-square survival function (1e-12); zero in swing, one at D^2 = 0.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_contact_confidence_is_chi_square_tail() -> None:
```

#### Algorithmic Pseudocode

```text
gamma = c * chi2.sf( D^2, 3 )
```

### test_proposed_stubs.test_terrain_valid_touchdown_and_mode

Terrain confidence, valid contacts, touchdown edges and the contact mode match the hand values.
Terrain: ( 0.9, 0.5, 0.2, 1 ) x ( 1, 0, 1, 1 ) = ( 0.9, 0, 0.2, 1 ). Valid: c ( 1, 1, 0, 1 ), gamma ( 0.6, 0.4, 0.9, 0.5 ), gamma_min 0.5 -> ( 1, 0, 0, 1 ). Touchdown: c ( 1, 1, 0, 0 ), c_prev ( 0, 1, 1, 0 ) -> ( 1, 0, 0, 0 ). Mode ( 1, 0, 1, 1 ) = 8 + 2 + 1 = 11.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_terrain_valid_touchdown_and_mode() -> None:
```

#### Algorithmic Pseudocode

```text
as in the docstring
```

### test_proposed_stubs.test_time_alignment_and_interpolation

The time gate and the pose interpolation match the hand values.
| 0.105 - 0.1 | = 5 ms <= 10 ms: aligned; 20 ms is not. Interpolation at t = 0.5 s between t = 0 and 2 s: alpha = 0.25, p = ( 0.5, 1, 0 ) m from ( 0, 0, 0 ) to ( 2, 4, 0 ), R = Rz(22.5 deg) from I to Rz(90 deg).

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_time_alignment_and_interpolation() -> None:
```

#### Algorithmic Pseudocode

```text
alpha = 0.25 ; p = ( 0.5, 1, 0 ) ; R = Rz( pi / 8 )
```

### test_proposed_stubs.test_odometry_pose_and_covariance_in_world

The odometry pose and covariance are rotated into the world frame.
T_W<-odom = ( Rz(90 deg), ( 1, 0, 0 ) m ), p_odo = ( 1, 0, 0 ) m, R_odo = Rz(30 deg): p_W = ( 1, 1, 0 ) m, R_W = Rz(120 deg). Sigma_odo = diag( 1, 4, 9, 0.01, 0.04, 0.09 ) with R_Wo = R_odo = Rz(90 deg): both x and y variances swap, giving diag( 4, 1, 9, 0.04, 0.01, 0.09 ).

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_odometry_pose_and_covariance_in_world() -> None:
```

#### Algorithmic Pseudocode

```text
p_W = R_Wo p + t ; R_W = R_Wo R_odo ; A Sigma A^T with A = blockdiag( R_Wo, R_odo^T )
```

### test_proposed_stubs.test_odometry_residual_and_jacobian

The odometry residual and Jacobian match the hand values.
p = 0, R = I, p_odo = ( 0.1, -0.2, 0.3 ) m, R_odo = Rz(0.1): r = ( 0.1, -0.2, 0.3, 0, 0, 0.1 ). H: I on dp and on dtheta.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_odometry_residual_and_jacobian() -> None:
```

#### Algorithmic Pseudocode

```text
r = ( p_odo - p, Log( R^T R_odo ) ) ; H[ 0:3, 0:3 ] = I ; H[ 3:6, 6:9 ] = I
```

### test_proposed_stubs.test_covariance_intersection_information_and_error

The fused information matrix and error match the hand values.
P = I_27, R_odo = 0.5 I_6, omega = 0.5: Lambda = 0.5 I + 0.5 x 2 on the 6 observed coordinates, i.e. 1.5 there and 0.5 elsewhere; dx = Lambda^-1 0.5 H^T 2 r = r / 1.5 on the observed coordinates, zero elsewhere.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_covariance_intersection_information_and_error() -> None:
```

#### Algorithmic Pseudocode

```text
Lambda = diag( 1.5 observed, 0.5 otherwise ) ; dx_observed = r / 1.5
```

### test_proposed_stubs.test_covariance_intersection_weight_symmetric_case

Both criteria choose omega = 0.5 in a symmetric two-dimensional case.
Two-dimensional full observation, P = diag( 1, 4 ), H = I, R = diag( 4, 1 ): Lambda = diag( 0.25 + 0.75 w, 1 - 0.75 w ) is symmetric about w = 0.5, so both criteria give omega* = 0.5 (tolerance 1e-6); omega* stays in [0, 1].

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_covariance_intersection_weight_symmetric_case() -> None:
```

#### Algorithmic Pseudocode

```text
omega* = 0.5 for DETERMINANT and TRACE
```

### test_proposed_stubs.test_covariance_intersection_weight_full_state

P = I_27, R_odo = 0.01 I_6: Lambda( w ) has 6 eigenvalues 100 - 99 w and 21 eigenvalues w.
DETERMINANT: d/dw [ -6 log( 100 - 99 w ) - 21 log w ] = 0 gives 594 w = 21 ( 100 - 99 w ), w* = 2100 / 2673. TRACE: d/dw [ 6 / ( 100 - 99 w ) + 21 / w ] = 0 gives w* = 100 sqrt(21) / ( sqrt(594) + 99 sqrt(21) ). Tolerance 1e-6. With R_odo = I_6 the determinant slope at w = 1 is 6 - 27 < 0, so w* is the bound 1 (the odometry is ignored).

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_covariance_intersection_weight_full_state() -> None:
```

#### Algorithmic Pseudocode

```text
w*_det = 2100 / 2673 ; w*_trace = 100 sqrt(21) / ( sqrt(594) + 99 sqrt(21) ) ; w*_det( R = I ) = 1
```

### test_proposed_stubs.test_odometry_gate

P = I, R_odo = I: S = 2 I; r = ( 1, 1, 0, 0, 0, 0 ) gives D^2 = 1. The gate accepts D^2 <= 12.59 and rejects above it.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_odometry_gate() -> None:
```

#### Algorithmic Pseudocode

```text
D^2 = r^T ( 2 I )^-1 r = 1 ; accepted = D^2 <= chi2
```

### test_proposed_stubs.test_update_state_with_odometry_by_hand

P = I_27, p = 0, R = I, p_odo = ( 0.1, 0, 0 ) m, R_odo = I, R_odo covariance 0.01 I, DETERMINANT: w* = 2100 / 2673.
Observed coordinates: Lambda = 100 - 99 w = 59400 / 2673, dx = ( 1 - w ) 100 r / Lambda = ( 57300 / 59400 ) r, P+ = 2673 / 59400 = 0.045; unobserved: P+ = 1 / w = 2673 / 2100. dtheta = 0, so no reset. D^2 = 0.01 / 1.01 passes the 12.59 gate; a gate of 1e-6 rejects and returns the state unchanged. Tolerance 1e-6.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_update_state_with_odometry_by_hand() -> None:
```

#### Algorithmic Pseudocode

```text
p+ = ( 0.1 x 57300 / 59400, 0, 0 ) ; P+[ p, p ] = 0.045 ; P+[ v, v ] = 2673 / 2100
```

### test_proposed_stubs.test_rigid_body_state_layout

R = Rz(0.3) Ry(0.1), p = ( 1, 2, 0.3 ) m, v = ( 0.5, 0, 0 ) m/s, w_m = ( 0, 0, 0.2 ) rad/s, b_g = 0, q_j = 0..11, q_dot_j = -( 0..11 ) / 10.
x_rbd[ 0:3 ] = ( yaw, pitch, roll ) = ( 0.3, 0.1, 0 ); [ 3:6 ] = p; [ 6:18 ] = q_j; [ 18:21 ] = R w_m = 0.2 ( cos 0.3 sin 0.1, sin 0.3 sin 0.1, cos 0.1 ); [ 21:24 ] = v; [ 24:36 ] = q_dot_j.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_rigid_body_state_layout() -> None:
```

#### Algorithmic Pseudocode

```text
x_rbd = ( 0.3, 0.1, 0, 1, 2, 0.3, q_j, 0.2 ( c0.3 s0.1, s0.3 s0.1, c0.1 ), 0.5, 0, 0, q_dot_j )
```

### test_proposed_stubs.test_base_state_covariance_at_identity

R = I (zero angles), P_thth = diag( 0.01, 0.02, 0.03 ), P_pp = 0.1 I, P_vv = 0.2 I, P_bgbg = 1e-4 I, sigma_g = 0.01, dt = 0.002 s.
At zero angles E maps ( dx, dy, dz ) to ( yaw, pitch, roll ) = ( dz, dy, dx ): Sigma_theta = diag( 0.03, 0.02, 0.01 ). Sigma_omega = ( 1e-4 / 0.002 + 1e-4 ) I = 0.0501 I. Cross blocks zero.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_base_state_covariance_at_identity() -> None:
```

#### Algorithmic Pseudocode

```text
Sigma_b = blockdiag( diag( 0.03, 0.02, 0.01 ), 0.1 I, 0.0501 I, 0.2 I )
```

### test_proposed_stubs.test_base_state_covariance_euler_jacobian_by_finite_difference

The Euler-angle Jacobian of the base covariance matches a finite difference.
R = Rz(0.4) Ry(0.3) Rx(0.2): with P_thth = e_k e_k^T, Sigma_theta = E e_k ( E e_k )^T, where E e_k is checked against the central difference of zyx( R Exp( h e_k ) ), h = 1e-6 rad, tolerance 1e-8.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_base_state_covariance_euler_jacobian_by_finite_difference() -> None:
```

#### Algorithmic Pseudocode

```text
column_k = ( zyx( R Exp( h e_k ) ) - zyx( R Exp( -h e_k ) ) ) / 2h, reordered ( yaw, pitch, roll )
```

### test_proposed_stubs.test_ros_conversions

The contact-message and external-odometry conversions match the hand values (skipped without ROS).
Contact message: stamp kept, contact ( 1, 0, 1, 1 ), mode 11. External odometry: stamp 12 s + 5e8 ns = 12.5 s, position ( 1, 2, 3 ) m, q = ( cos 45 deg, 0, 0, sin 45 deg ) -> Rz(90 deg), covariance 0..35 row-major -> reshape( 6, 6 ).

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_ros_conversions() -> None:
```

#### Algorithmic Pseudocode

```text
as in the docstring
```

### test_replay.get_synthetic_inputs

Get replay inputs from a synthetic log: stance feet push 60 N, swing feet 1 N.

**File:** [test_replay.py](test_replay.py)

**Declaration:**

```python
def get_synthetic_inputs( log : SyntheticLog ) -> ReplayInputs:
```

#### Parameters

- `log` (`SyntheticLog`): Synthetic run.

#### Returns

- `ReplayInputs`: IMU samples delayed by one step, so that replay step k pairs IMU sample k with kinematics k+1 as the filter does; force magnitudes STANCE_FORCE or SWING_FORCE from the contact flags; fresh forces and joints throughout.

#### Algorithmic Pseudocode

```text
feet_k    = measured feet k+1 (last repeated), feet_0 = measured feet 0
contact_k = contact k-1 (first repeated)
a_k, w_k  = IMU sample k-1 (first repeated)
|f_i,k|   = STANCE_FORCE if contact_i,k else SWING_FORCE
q_k       = quaternion( R_true,k ), force age 0, joints available
```

### test_replay.test_replay_tracks_synthetic_trot_with_real_contacts

The replay with contact flags from forces tracks the synthetic trot.

**File:** [test_replay.py](test_replay.py)

**Declaration:**

```python
def test_replay_tracks_synthetic_trot_with_real_contacts() -> None:
```

#### Algorithmic Pseudocode

```text
log      = 10 s synthetic trot
estimate = replay with a 15 N stance threshold
expect |d_est - d_true| / d_true < 5 %
v_true,b = R_true^T v_true
expect body velocity RMSE after the first 500 samples < 0.05 m/s
```

### test_replay.test_all_stance_assumption_under_reads_distance

Assuming all feet in stance without force data under-reads the distance walked.

**File:** [test_replay.py](test_replay.py)

**Declaration:**

```python
def test_all_stance_assumption_under_reads_distance() -> None:
```

#### Algorithmic Pseudocode

```text
stale    = synthetic inputs with infinite force age (no force data)
estimate = replay of stale with assume_stance_without_force
expect distance < 0.5 m
expect the default replay of stale to produce no samples
```

### test_replay.test_no_contact_hold_stops_drift_without_stance

With no stance foot, the hold keeps the velocity at zero; without it the accelerometer bias integrates.

**File:** [test_replay.py](test_replay.py)

**Declaration:**

```python
def test_no_contact_hold_stops_drift_without_stance() -> None:
```

#### Algorithmic Pseudocode

```text
lying    = synthetic inputs with a 0.1 m/s^2 accelerometer bias on x and every foot at SWING_FORCE
drifting = replay of lying without the hold
held     = replay of lying with a 0.5 s no-contact hold
expect |v_drifting| at the end > 0.1 m/s
expect v_held = 0 and p_held,xy constant once the hold is on (after 0.6 s)
```

### test_robot_model.get_urdf_path

Get the installed Go2 URDF, or skip the test if it is not available.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def get_urdf_path() -> str:
```

#### Returns

- `str`: Absolute path of the Go2 URDF in the go2_description share directory.

#### Algorithmic Pseudocode

```text
skip if Pinocchio or ament_index_python is missing
share = share directory of DESCRIPTION_PACKAGE, skip if not installed
return share / URDF_RELATIVE_PATH
```

### test_robot_model.test_names_are_consistent

The foot, foot-frame, joint and base-link names have the expected values and order.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_names_are_consistent() -> None:
```

#### Algorithmic Pseudocode

```text
expect feet FL, FR, RL, RR and their *_foot frames
expect 12 joints, the first three hip, thigh, calf of FL
expect base link "base"
```

### test_robot_model.test_urdf_matches_constants

The URDF joint order, base link and foot-sphere radius match go2_constants.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_urdf_matches_constants() -> None:
```

#### Algorithmic Pseudocode

```text
model = Pinocchio model of the URDF
expect model joint names (after the universe joint) = JOINT_NAMES
expect the URDF to have link BASE_LINK
expect every foot frame's collision sphere radius = FOOT_RADIUS
```

### test_robot_model.test_urdf_joint_limits_match_constants

JOINT_LOWER_LIMITS and JOINT_UPPER_LIMITS match the URDF joint limits on every leg.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_urdf_joint_limits_match_constants() -> None:
```

#### Algorithmic Pseudocode

```text
for each joint: k = index of its type (hip, thigh, calf)
    expect URDF lower = JOINT_LOWER_LIMITS[ k ], URDF upper = JOINT_UPPER_LIMITS[ k ]
```

### test_robot_model.test_forward_kinematics_at_zero_angles

At zero joint angles every foot is 0.426 m straight below its thigh joint.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_forward_kinematics_at_zero_angles() -> None:
```

#### Algorithmic Pseudocode

```text
feet = forward kinematics with every joint at 0
expect feet = ( +-0.1934, +-0.1420, -0.426 ) in FL, FR, RL, RR order
```

### test_robot_model.test_foot_angular_velocity_of_a_calf_joint

A calf joint rate gives that foot an angular velocity about the base y axis only.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_foot_angular_velocity_of_a_calf_joint() -> None:
```

#### Algorithmic Pseudocode

```text
w = foot angular velocities at zero angles with q_dot( FL_calf ) = 2 rad/s
expect w_FL = ( 0, 2, 0 ), w_others = 0
```

### test_robot_model.compute_feet_from_angles

Compute the Pinocchio forward kinematics of a (4, 3) angle array in the base frame.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def compute_feet_from_angles( model : LegKinematicsModel, angles : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `model` (`LegKinematicsModel`): Pinocchio leg kinematics model of the URDF.
- `angles` (`np.ndarray`): Joint angles per leg (hip, thigh, calf) in JOINT_NAMES order, rad; shape (4, 3).

#### Returns

- `ndarray, shape (4, 3)`: Foot positions in the base frame, m.

#### Mathematical Pseudocode

```text
feet = FK( model, { JOINT_NAMES[ j ] : angles.ravel()[ j ] } )
```

### test_robot_model.compute_hip_plane_height

Compute u_z per leg: the foot height below the thigh joint in the leg plane.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def compute_hip_plane_height( angles : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `angles` (`np.ndarray`): Joint angles per leg (hip, thigh, calf), rad; shape (4, 3).

#### Returns

- `ndarray, shape (4,)`: u_z, m (negative = foot below the hip).

#### Mathematical Pseudocode

```text
u_z = -L cos( q_thigh ) - L cos( q_thigh + q_calf ), L = THIGH_LENGTH
```

### test_robot_model.test_inverse_kinematics_round_trip_across_the_joint_ranges

Random joint angles -> forward kinematics -> inverse kinematics returns the angles.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_inverse_kinematics_round_trip_across_the_joint_ranges() -> None:
```

#### Algorithmic Pseudocode

```text
repeat 500 times:
    q = uniform within the joint limits for four legs
    q_solved, exact = IK( FK( q ) )
    expect q_solved within the limits
    expect FK( q_solved ) = FK( q ) on the exact legs
    below = legs with u_z < -0.02 m and q_calf < -0.9 rad (walking branch)
    expect exact and q_solved = q on below
expect more than 500 legs on the walking branch in total
```

### test_robot_model.test_inverse_kinematics_round_trip_over_a_foot_workspace_grid

Foot positions on a grid around the standing foot are reached exactly by every leg.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_inverse_kinematics_round_trip_over_a_foot_workspace_grid() -> None:
```

#### Algorithmic Pseudocode

```text
for each leg:
    p_0 = FK( thigh 0.8, calf -1.5 ) of the leg
    for every grid offset ( dx, dy, dz ):
        q, exact = IK( p_0 + ( dx, dy, dz ), leg )
        expect exact and FK( q ) = p_0 + ( dx, dy, dz )
```

### test_robot_model.test_inverse_kinematics_flags_unreachable_targets

Targets out of reach come back within the limits and flagged as not exact.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_inverse_kinematics_flags_unreachable_targets() -> None:
```

#### Algorithmic Pseudocode

```text
for each unreachable target:
    q, exact = IK( target, FL )
    expect not exact and q within the joint limits
```

### test_robot_model.test_rolling_centre_velocity_for_pure_pitch

A sphere pitching on flat ground moves its centre forward at omega times radius.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_rolling_centre_velocity_for_pure_pitch() -> None:
```

#### Algorithmic Pseudocode

```text
w_i = ( 0, 3, 0 ) for every foot, base level and not rotating
expect v_c,i = w_i x ( r z ) = ( 0.06, 0, 0 )
```

### test_robot_model.test_rolling_centre_does_not_move_for_spin_about_the_normal

Spinning about the ground normal does not move the sphere centre.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_rolling_centre_does_not_move_for_spin_about_the_normal() -> None:
```

#### Algorithmic Pseudocode

```text
w_base = ( 0, 0, 1.5 ), feet not rotating relative to the base, base level
expect v_c = w x ( r z ) = 0
```

### test_robot_model.test_rolling_motion_moves_stance_feet_only

apply_rolling_foot_motion moves the stance feet and leaves the swing feet.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_rolling_motion_moves_stance_feet_only() -> None:
```

#### Algorithmic Pseudocode

```text
v_i = ( 0.1, 0, 0 ) for every foot, contact = ( True, False, False, True ), dt = 0.01 s
delta = feet after - feet before
expect delta = ( 0.001, 0, 0 ) on stance feet, 0 on swing feet, P unchanged
```

### test_robot_model.test_hip_positions_match_the_urdf

compute_hip_position_body matches the URDF hip joint origins in the base frame, order FOOT_NAMES.

**File:** [test_robot_model.py](test_robot_model.py)

**Declaration:**

```python
def test_hip_positions_match_the_urdf() -> None:
```

#### Algorithmic Pseudocode

```text
urdf_i = translation of joint <foot_i>_hip_joint in the Pinocchio model
hip_i  = compute_hip_position_body( i )
expect hip_i = urdf_i for every leg
```
