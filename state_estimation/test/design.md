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
- [`test_proposed_stubs.py`](test_proposed_stubs.py): Tests that every proposed stub raises NotImplementedError (see [proposed_stubs.md](../docs/proposed_stubs.md)).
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

- [`get_stub_calls()`](#test_proposed_stubsget_stub_calls) → `list[ tuple[ str, object, tuple ] ]`: Get one call per ROS-independent stub with arguments of the right shapes.
- [`test_proposed_stub_raises(name: str, function: object, arguments: tuple)`](#test_proposed_stubstest_proposed_stub_raises) → `None`: Every ROS-independent proposed stub raises NotImplementedError with the review message.
- [`test_ros_conversion_stubs_raise()`](#test_proposed_stubstest_ros_conversion_stubs_raise) → `None`: The two proposed ROS conversion stubs raise NotImplementedError (skipped without ROS).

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

### test_proposed_stubs.get_stub_calls

Get one call per ROS-independent stub with arguments of the right shapes.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def get_stub_calls() -> list[ tuple[ str, object, tuple ] ]:
```

#### Returns

- `list[ tuple[ str, object, tuple ] ]`: ( name, function, arguments ).

#### Algorithmic Pseudocode

```text
calls = [ ( name, f, args ) for each stub ]
```

### test_proposed_stubs.test_proposed_stub_raises

Every ROS-independent proposed stub raises NotImplementedError with the review message.

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
@pytest.mark.parametrize( "name, function, arguments", get_stub_calls() )
def test_proposed_stub_raises( name : str, function : object, arguments : tuple ) -> None:
```

#### Parameters

- `name` (`str`): Stub name (test id).
- `function` (`object`): The stub.
- `arguments` (`tuple`): Arguments of the right shapes.

#### Algorithmic Pseudocode

```text
calling the stub raises NotImplementedError( "proposed stub: needs review" )
```

### test_proposed_stubs.test_ros_conversion_stubs_raise

The two proposed ROS conversion stubs raise NotImplementedError (skipped without ROS).

**File:** [test_proposed_stubs.py](test_proposed_stubs.py)

**Declaration:**

```python
def test_ros_conversion_stubs_raise() -> None:
```

#### Algorithmic Pseudocode

```text
each ros_conversions stub raises NotImplementedError( "proposed stub: needs review" )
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
