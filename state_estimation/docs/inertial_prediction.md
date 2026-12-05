# Inertial Prediction

Companion document for the prediction half of the contact-aided EKF: initialization from the first IMU orientation and leg kinematics, propagation of the nominal state with one IMU sample, and propagation of the 27-dimensional error-state covariance. It follows the [companion documentation format](../../docs/coding-standards/companion-doc-format.md).

## 1. Purpose and Scope

Between leg-kinematics corrections, the filter integrates the IMU. It removes the estimated biases, rotates the specific force into the world frame, adds gravity and integrates position, velocity and orientation over one sample. The covariance grows by the linearized transition and the process noise, in which each foot's noise depends on whether it is in stance.

**Implemented:**

- Initialization from the IMU orientation and the first forward-kinematics foot positions.
- Zero-order-hold propagation of position, velocity and orientation (exponential map), with feet and biases held constant.
- A hand-derived one-step transition $\mathbf F$ and a diagonal process noise $\mathbf Q = \mathbf Q_c\,\Delta t$.
- The rolling-foot shift of the stance feet before each prediction (documented in [contact_and_kinematic_correction.md](contact_and_kinematic_correction.md#33-rolling-feet)).

**Not implemented (drawn in the diagram):** none of the prediction blocks are missing. The diagram's single *Bias Compensation & Initialization* block corresponds to two separate code paths: the bias subtraction inside the propagation, and the start-up initialization in the node.

## 2. Diagram and Contracts

![State Estimation: Inertial Prediction](../../docs/diagrams/components/State_Estimation/subcomponents/Inertial_Prediction/state_estimation_inertial_prediction.svg)

How the diagram's blocks map onto the implementation:

- **Bias Compensation & Initialization**:
  - $\hat{\mathbf a} = \tilde{\mathbf a} - \hat{\mathbf b}_a$ and $\hat{\boldsymbol\omega} = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g$ inside [`ekf_core.apply_imu_prediction`](../state_estimation/design.md#ekf_coreapply_imu_prediction).
  - **Initialize Filter** is [`ekf_core.get_initial_state`](../state_estimation/design.md#ekf_coreget_initial_state), called on the first eligible IMU sample by [`StateEstimationNode.imu_callback`](../state_estimation/design.md#stateestimationnodeimu_callback).
- **Nominal State Propagation**: the nominal update in [`ekf_core.apply_imu_prediction`](../pseudocode/ekf_core.md#14-propagate-the-state-with-one-imu-sample).
- **Error-State Covariance Propagation**: three functions:
  - [`compute_process_jacobian`](../pseudocode/ekf_core.md#11-linearize-the-imu-propagation);
  - [`compute_process_noise`](../pseudocode/ekf_core.md#12-build-the-process-noise-covariance);
  - [`compute_predicted_covariance`](../pseudocode/ekf_core.md#13-predict-the-error-state-covariance).
- **Assemble Predicted State**: the `EkfState` returned by `apply_imu_prediction`, with feet and biases unchanged.

**Inputs**

- `sensor_msgs/Imu` on `/imu_sensor_broadcaster/imu`, converted by [`convert_imu_message_to_arrays`](../pseudocode/ros_conversions.md):
  - $\tilde{\mathbf a}$ (m/s², specific force, base frame);
  - $\tilde{\boldsymbol\omega}$ (rad/s, base frame);
  - the orientation quaternion, used only for initialization, the no-contact hold and the optional orientation update.
- Contact flags $c_i$ from [contact detection](contact_and_kinematic_correction.md#31-contact-detection).
- The time step $\Delta t$, the difference between consecutive processed IMU stamps. A sample with $\Delta t \le 0$ or $\Delta t >$ `max_dt` (node parameter, 0.1 s; `MAX_DT` in the replay) is skipped.

**Output**

- The predicted state $\hat{\mathbf x}^- = (\hat{\mathbf p}^-, \hat{\mathbf v}^-, \hat{\mathbf R}^-, \hat{\mathbf d}_{1:4}, \hat{\mathbf b}_a, \hat{\mathbf b}_g)$ and $\mathbf P^- \in \mathbb R^{27\times27}$, passed straight to the kinematics correction inside [`ekf_core.update_state_estimate`](../pseudocode/ekf_core.md#30-run-one-predict-correct-cycle).

**Frames and ordering.**

- $W$ is the filter's odom frame. Its origin is directly under the base at start-up, with the mean foot height at zero, and its heading is the IMU's at start-up.
- $\mathbf R = \mathbf R_{WB}$, and the rotation error is on the right: $\mathbf R = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)$.
- The error-state order is $[\delta\mathbf p, \delta\mathbf v, \delta\boldsymbol\theta, \delta\mathbf d_{1:4}, \delta\mathbf b_a, \delta\mathbf b_g]$: indices 0–2, 3–5, 6–8, 9–20, 21–23 and 24–26 (`IDX_*` in `ekf_core.py`).

## 3. Equations

### 3.1 Initialization

With $\mathbf R_0$ the IMU orientation and $\mathbf s_i$ the forward-kinematics foot positions in $B$:

$$
\mathbf o_i = \mathbf R_0\,\mathbf s_i
$$

$$
\hat{\mathbf p}_0 = \Big(0,\ 0,\ -\tfrac14\textstyle\sum_{i=1}^{4} o_{i,z}\Big)
$$

$$
\hat{\mathbf d}_{i,0} = \hat{\mathbf p}_0 + \mathbf o_i
$$

$$
\hat{\mathbf R}_0 = \mathrm{orth}(\mathbf R_0)
$$

$$
\mathbf P_0 = \mathrm{diag}\big(\sigma_{p_0}^2\mathbf I_3,\ \sigma_{v_0}^2\mathbf I_3,\ \sigma_{rp_0}^2,\ \sigma_{rp_0}^2,\ \sigma_{\psi_0}^2,\ \sigma_{d_0}^2\mathbf I_{12},\ \sigma_{b_a0}^2\mathbf I_3,\ \sigma_{b_g0}^2\mathbf I_3\big)
$$

Velocity and both biases start at zero.

### 3.2 Nominal state propagation

**Analytical (continuous).**

$$
\dot{\mathbf p} = \mathbf v
$$

$$
\dot{\mathbf v} = \mathbf R(\tilde{\mathbf a} - \mathbf b_a) + \mathbf g
$$

$$
\dot{\mathbf R} = \mathbf R\,[\tilde{\boldsymbol\omega} - \mathbf b_g]_\times
$$

$$
\dot{\mathbf d}_i = \dot{\mathbf b}_a = \dot{\mathbf b}_g = \mathbf 0
$$

**Discrete (as computed, zero-order hold of the bias-corrected sample over $\Delta t$, exponential map for the rotation).**

$$
\mathbf a_W = \hat{\mathbf R}\,(\tilde{\mathbf a} - \hat{\mathbf b}_a) + \mathbf g
$$

$$
\hat{\mathbf p}^- = \hat{\mathbf p} + \hat{\mathbf v}\Delta t + \tfrac12\mathbf a_W\Delta t^2
$$

$$
\hat{\mathbf v}^- = \hat{\mathbf v} + \mathbf a_W\Delta t
$$

$$
\hat{\mathbf R}^- = \hat{\mathbf R}\,\mathrm{Exp}\big((\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g)\Delta t\big)
$$

Here $\mathbf g = (0, 0, -g)$ with $g$ = `gravity` = 9.81 m/s² (node parameter; Gazebo's default is 9.8 m/s², and the 0.01 m/s² difference is absorbed by $b_{a,z}$).

### 3.3 Error-state covariance propagation

**Analytical (continuous).** With $\hat{\mathbf a} = \tilde{\mathbf a} - \hat{\mathbf b}_a$ and $\hat{\boldsymbol\omega} = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g$:

$$
\delta\dot{\mathbf v} = -\hat{\mathbf R}[\hat{\mathbf a}]_\times\delta\boldsymbol\theta - \hat{\mathbf R}\,\delta\mathbf b_a
$$

$$
\delta\dot{\boldsymbol\theta} = -[\hat{\boldsymbol\omega}]_\times\delta\boldsymbol\theta - \delta\mathbf b_g
$$

$$
\dot{\mathbf P} = \mathbf A\mathbf P + \mathbf P\mathbf A^\top + \mathbf Q_c
$$

**Discrete (as computed, the one-step transition of the nominal update, white noise integrated over one step).** $\mathbf F = \mathbf I_{27}$ except for these blocks:

$$
\mathbf F_{pv} = \mathbf I\,\Delta t
$$

$$
\mathbf F_{p\theta} = -\tfrac12\hat{\mathbf R}[\hat{\mathbf a}]_\times\Delta t^2
$$

$$
\mathbf F_{pb_a} = -\tfrac12\hat{\mathbf R}\,\Delta t^2
$$

$$
\mathbf F_{v\theta} = -\hat{\mathbf R}[\hat{\mathbf a}]_\times\Delta t
$$

$$
\mathbf F_{vb_a} = -\hat{\mathbf R}\,\Delta t
$$

$$
\mathbf F_{\theta\theta} = \mathrm{Exp}(\hat{\boldsymbol\omega}\Delta t)^\top
$$

$$
\mathbf F_{\theta b_g} = -\mathbf I\,\Delta t
$$

The foot noise depends on contact:

$$
\sigma_{d_i} = \begin{cases} \sigma_{st} & c_i = 1 \\ \sigma_{sw} & c_i = 0 \end{cases}
$$

$$
\mathbf Q = \mathrm{diag}\big(\sigma_{pw}^2\mathbf I_3,\ \sigma_a^2\mathbf I_3,\ \sigma_g^2\mathbf I_3,\ \sigma_{d_1}^2\mathbf I_3, \dots, \sigma_{d_4}^2\mathbf I_3,\ \sigma_{ba,w}^2\mathbf I_3,\ \sigma_{bg,w}^2\mathbf I_3\big)\,\Delta t
$$

$$
\mathbf P^- = \mathbf F\mathbf P\mathbf F^\top + \mathbf Q
$$

### 3.4 Symbol-to-source correspondence

- $\tilde{\mathbf a}, \tilde{\boldsymbol\omega}$: `accel_measured`, `gyro_measured`.
- $\hat{\mathbf p}, \hat{\mathbf v}, \hat{\mathbf R}, \hat{\mathbf d}_i, \hat{\mathbf b}_a, \hat{\mathbf b}_g, \mathbf P$: `EkfState.position`, `velocity`, `rotation`, `foot_positions`, `accel_bias`, `gyro_bias`, `covariance`.
- Noise densities:
  - $\sigma_a, \sigma_g$: `noise.accel_noise`, `noise.gyro_noise`;
  - $\sigma_{ba,w}, \sigma_{bg,w}$: `accel_bias_walk`, `gyro_bias_walk`;
  - $\sigma_{st}, \sigma_{sw}$: `foot_stance_walk`, `foot_swing_walk`;
  - $\sigma_{pw}$: `position_walk`.
- Initial standard deviations: $\sigma_{p_0} \ldots \sigma_{b_g0}$ are `noise.init_*`.
- $\mathbf g$: $(0, 0, -g)$, with $g$ the `gravity` argument of `apply_imu_prediction` and `update_state_estimate` (default `GRAVITY` = 9.81; the node passes its `gravity` parameter).

## 4. Pseudocode and Implementation

### Mathematical Pseudocode

```text
a_hat = a_m - b_a ; w_hat = w_m - b_g ; a_world = R a_hat + g
F = transition( R, a_hat, w_hat, dt ) ; Q = diag( noise densities, sigma_st or sigma_sw per foot )^2 dt
p' = p + v dt + 1/2 a_world dt^2 ; v' = v + a_world dt ; R' = R Exp( w_hat dt )
P' = F P F^T + Q ; P' = ( P' + P'^T ) / 2
```

### Algorithmic Pseudocode

```text
on each IMU message:
    contact = contact flags for the stamp ( skip the sample if a force is stale and stance is not assumed )
    skip if no joint state yet, or the sample is decimated ( imu_decimation )
    s = forward kinematics of the latest joint angles
    first sample: state = initial state( R_imu, s ) ; return
    dt = stamp - last stamp ; skip if dt <= 0 or dt > max_dt
    no stance foot for longer than no_contact_hold_time: state = reinitialized state ; publish ; return
    rolling_foot_radius > 0: shift the stance feet by their rolling motion
    state = update_state_estimate( state, a_m, w_m, s, contact, dt, noise, R_imu, orientation_source )
    publish odometry
```

Implementation, function by function:

- [`ekf_core.get_initial_state`](../pseudocode/ekf_core.md#9-build-the-initial-state).
- [`ekf_core.compute_process_jacobian`](../pseudocode/ekf_core.md#11-linearize-the-imu-propagation).
- [`ekf_core.compute_process_noise`](../pseudocode/ekf_core.md#12-build-the-process-noise-covariance).
- [`ekf_core.compute_predicted_covariance`](../pseudocode/ekf_core.md#13-predict-the-error-state-covariance).
- [`ekf_core.apply_imu_prediction`](../pseudocode/ekf_core.md#14-propagate-the-state-with-one-imu-sample).
- [`ekf_core.update_state_estimate`](../pseudocode/ekf_core.md#30-run-one-predict-correct-cycle), the predict-correct cycle.
- [`StateEstimationNode.imu_callback`](../pseudocode/state_estimation_node.md), the orchestration above.
- [`replay.run_replay`](../pseudocode/replay.md), the same loop offline over a recorded bag.

## 5. Verification

- `test/test_ekf_core.py`:
  - `test_ekf_tracks_synthetic_trot`: on a synthetic 10 s trot with IMU noise, biases and an initial tilt error, the velocity RMSE is 0.015 m/s.
  - `test_ekf_beats_imu_dead_reckoning`: the filter beats IMU-only integration by more than an order of magnitude.
  - `test_quaternion_round_trip`: checks the rotation conversions.
- `test/test_replay.py`:
  - `test_replay_tracks_synthetic_trot_with_real_contacts`: the offline replay, with force-based contact, matches the synthetic truth.
  - `test_no_contact_hold_stops_drift_without_stance`: the hold stops drift with no stance foot.
- In simulation the velocity RMSE is 0.02–0.04 m/s while walking ([overview.md](overview.md#results-in-simulation), [REPORT.md](../REPORT.md) Phase 3).

These tests check the propagated *state*. No test compares $\mathbf F$ against a finite-difference Jacobian of the nominal update (the tilt Jacobian has such a test, `test_tilt_jacobian_matches_finite_differences`).

## 6. Rationale and Limitations

- **Hand-derived one-step $\mathbf F$.** It is the exact Jacobian of the discrete nominal update to first order in the error. It is not $\exp(\mathbf A\Delta t)$, and $\mathbf F_{\theta b_g}$ leaves out the right Jacobian of $\mathrm{Exp}$. At 1 kHz the difference is negligible.
- **Diagonal $\mathbf Q$ without a noise-input matrix.** This is exact for isotropic accelerometer and gyroscope noise, because $\hat{\mathbf R}\,\mathbf I\,\hat{\mathbf R}^\top = \mathbf I$. The small position walk $\sigma_{pw}$ keeps $\mathbf P_{pp}$ from becoming singular.
- **Swing feet are freed by noise, not removed from the state.** The large $\sigma_{sw}$ (100 m/√s) lets a swing foot's estimate move freely. This keeps the state dimension fixed, as in Bloesch et al. (2012).
- **Tuned noise.** The values in [`config/state_estimation.yaml`](../config/state_estimation.yaml) were tuned against Gazebo ground truth by 2-fold cross-validation ([REPORT.md](../REPORT.md) Phase 4). They suit the simulator (low IMU noise, no slip) and need re-tuning on hardware.
- **Decimation** (`imu_decimation`) integrates over the skipped samples with one larger $\Delta t$. This aliases gait vibration, which is part of why the OCS2 gait degrades the estimate ([overview.md](overview.md#results-with-the-ocs2-controller)).
- **Unobservable states.** Yaw and horizontal position drift slowly, as in every proprioceptive legged estimator. A small accelerometer bias cannot be told apart from a slight tilt.

## References

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, ["State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU"](https://www.roboticsproceedings.org/rss08/p03.pdf), Robotics: Science and Systems VIII, 2012.
- J. Solà, ["Quaternion kinematics for the error-state Kalman filter"](https://arxiv.org/abs/1711.02508), arXiv:1711.02508, 2017.
- Go2 equation reference: 03_state_estimation/01_inertial_prediction.md (target design) and 03_state_estimation/implementation/01_our_ekf.md (this filter), in the `EECE555x_Project_Diagrams` repository.
- Per-function equations and code: [pseudocode/ekf_core.md](../pseudocode/ekf_core.md).
