# Contact and Kinematic Correction

Companion document for the correction half of the contact-aided EKF. It covers:

- contact detection from the foot forces;
- the rolling-foot shift of the stance feet;
- the leg-kinematics measurement update;
- the optional IMU orientation update;
- the reinitialization while no foot is in contact.

It follows the [companion documentation format](../../docs/coding-standards/companion-doc-format.md).

## 1. Purpose and Scope

A foot in stance does not move in the world frame, while the joint encoders and forward kinematics measure where each foot is relative to the base. The difference between that measurement and the filter's prediction, $\hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p})$, corrects position, velocity, orientation, the foot positions and the biases. The foot forces decide which feet are in stance. Stance feet get a small process noise, so their residuals move the base. Swing feet get a huge one, so their residuals only move their own position.

**Implemented:**

- Contact by a threshold on the force magnitude, with a policy for stale force readings.
- The pure-rolling shift of the foot-sphere centres before each prediction.
- A 12-dimensional kinematics update every IMU sample, with a Joseph-form covariance update.
- An optional IMU orientation measurement: roll and pitch only, or the full orientation.
- A state rebuilt from the IMU orientation and the kinematics while no foot has been in stance for longer than `no_contact_hold_time`.

**Not implemented (drawn in the diagram as proposed):**

- Compute Contact Confidence and Adjust Confidence for Terrain.
- Slip detection.

Contact is binary per sample, and the measurement noise does not depend on contact quality or terrain.

## 2. Diagram and Contracts

![State Estimation: Contact & Kinematic Correction](../../docs/diagrams/components/State_Estimation/subcomponents/Contact_and_Kinematic_Correction/state_estimation_contact_and_kinematic_correction.svg)

How the diagram's blocks map onto the implementation:

- **Contact Classification, Slip & Confidence**:
  - Classification is [`contact.is_foot_in_stance`](../pseudocode/contact.md#2-classify-each-foot-as-stance-or-swing) on [`contact.compute_force_magnitude`](../pseudocode/contact.md#1-compute-the-force-magnitude). The staleness check is [`contact.is_foot_force_stale`](../pseudocode/contact.md#3-flag-missing-or-stale-force-readings), applied by `StateEstimationNode.__get_contact_flags`.
  - Slip, **Compute Contact Confidence** and **Adjust Confidence for Terrain** (with its Terrain Processing input) are proposed and not implemented.
- **Kinematic Measurement Model** (with the Forward Kinematics input):
  - [`forward_kinematics.compute_foot_positions_body`](../pseudocode/forward_kinematics.md) gives $\mathbf s_i$;
  - [`ekf_core.compute_measurement_prediction`](../pseudocode/ekf_core.md#17-predict-the-foot-positions-in-the-base-frame) gives $\hat{\mathbf s}_i$;
  - [`compute_measurement_jacobian`](../pseudocode/ekf_core.md#18-linearize-the-foot-position-measurement) gives $\mathbf H$;
  - [`compute_measurement_residual`](../pseudocode/ekf_core.md#19-compute-the-foot-position-residual) gives $\mathbf r$.
- **Kalman Measurement Correction**:
  - [`compute_kalman_gain`](../pseudocode/ekf_core.md#20-compute-the-kalman-gain) and [`compute_updated_covariance`](../pseudocode/ekf_core.md#21-update-the-covariance-in-joseph-form);
  - [`apply_error_state_correction`](../pseudocode/ekf_core.md#22-inject-the-error-state-correction), the injection;
  - [`update_state_with_kinematics`](../pseudocode/ekf_core.md#23-correct-the-state-with-the-leg-kinematics), the whole update.
- **Orientation Update & Reinitialization**:
  - **Update Orientation from IMU** is [`update_state_with_imu_orientation`](../pseudocode/ekf_core.md#29-correct-the-state-with-the-imu-orientation).
  - **Reinitialize Without Contact** is [`get_reinitialized_state`](../pseudocode/ekf_core.md#10-reinitialize-the-state-while-no-foot-is-in-contact).
- The rolling-foot shift ([`apply_rolling_foot_motion`](../pseudocode/ekf_core.md#16-apply-the-rolling-foot-motion-to-the-state), with [`rolling_contact.compute_rolling_foot_center_velocities_body`](../pseudocode/rolling_contact.md)) has no block of its own. It runs between prediction and correction and changes the stance-foot positions before the kinematics update.

**Inputs**

- `geometry_msgs/WrenchStamped` on `/foot_force/{FL,FR,RL,RR}`: force magnitude and stamp per foot.
- `sensor_msgs/JointState` on `/joint_states`: joint angles and rates, matched by name, the latest message kept.
- The predicted state $\hat{\mathbf x}^-$, $\mathbf P^-$ from [inertial prediction](inertial_prediction.md).
- The IMU orientation $\mathbf R_m$, only for `orientation_source` `imu_tilt` or `imu_full` and for the hold.

**Output**

- The kinematically corrected state $\hat{\mathbf x}'$, $\mathbf P' \in \mathbb R^{27\times27}$ (`EkfState`), passed to [odometry output](odometry_fusion_and_output.md).

**Leg order.** FL, FR, RL, RR everywhere (`FOOT_NAMES` in `go2_constants.py`). The 12 kinematics residuals are stacked in that order.

## 3. Equations

### 3.1 Contact detection

$$
c_i = \mathbb 1\big[\lVert\tilde{\mathbf f}_i\rVert > f_{th}\big]
$$

$$
\mathrm{stale}_i = \mathbb 1\big[t - t_i > \tau\big]
$$

If any foot is stale, the flags are all ones when `assume_stance_without_force` is true. Otherwise the sample is skipped. The defaults are $f_{th} = 15$ N and $\tau = 0.05$ s.

### 3.2 Leg-kinematics measurement

$$
\hat{\mathbf s}_i = \hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p})
$$

$$
\mathbf r_i = \mathbf s_i - \hat{\mathbf s}_i
$$

$$
\mathbf H_i = \begin{bmatrix} -\hat{\mathbf R}^\top & \mathbf 0 & [\hat{\mathbf s}_i]_\times & \cdots & \hat{\mathbf R}^\top\ (\text{foot } i) & \cdots & \mathbf 0 & \mathbf 0 \end{bmatrix}
$$

$$
\mathbf N = \sigma_{kin}^2\mathbf I_{12}
$$

$$
\mathbf K = \mathbf P^-\mathbf H^\top\big(\mathbf H\mathbf P^-\mathbf H^\top + \mathbf N\big)^{-1}
$$

$$
\mathbf P' = (\mathbf I - \mathbf K\mathbf H)\,\mathbf P^-(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\mathbf N\mathbf K^\top
$$

$$
\hat{\mathbf x}' = \hat{\mathbf x}^- \boxplus \mathbf K\mathbf r
$$

The operator $\boxplus$ adds the correction to every block except the rotation, which becomes $\hat{\mathbf R}' = \mathrm{orth}\big(\hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)\big)$.

### 3.3 Rolling feet

The kinematics measure the centre of each foot sphere of radius $r$, not the ground contact point. With $\boldsymbol\omega_{f,i}$ the angular velocity of foot $i$ in $B$ (the base rate plus the leg's own rotation):

$$
\mathbf v_{c,i} = \boldsymbol\omega_{f,i} \times \big(r\,\hat{\mathbf R}^\top\mathbf e_z\big)
$$

$$
\hat{\mathbf d}_i \leftarrow \hat{\mathbf d}_i + c_i\,\hat{\mathbf R}\,\mathbf v_{c,i}\,\Delta t
$$

The covariance is left unchanged.

### 3.4 IMU orientation measurement

For `imu_tilt` (roll and pitch only), with $\hat{\mathbf u} = \hat{\mathbf R}^\top\mathbf e_z$:

$$
\mathbf r_{\mathrm{tilt}} = \mathbf R_m^\top\mathbf e_z - \hat{\mathbf u}
$$

$$
\mathbf H_{\mathrm{tilt}} = \begin{bmatrix} \mathbf 0_{3\times6} & [\hat{\mathbf u}]_\times & \mathbf 0_{3\times18} \end{bmatrix}
$$

For `imu_full`:

$$
\mathbf r_{\mathrm{ori}} = \mathrm{Log}\big(\hat{\mathbf R}^\top\mathbf R_m\big)
$$

$$
\mathbf H_{\mathrm{ori}} = \begin{bmatrix} \mathbf 0_{3\times6} & \mathbf I_3 & \mathbf 0_{3\times18} \end{bmatrix}
$$

Both use the update of section 3.2 with $\mathbf N = \sigma_{ori}^2\mathbf I_3$.

### 3.5 Reinitialization without contact

With $(\hat{\mathbf p}_0, \hat{\mathbf d}_{i,0}, \mathbf P_0)$ the initial state of [inertial_prediction.md](inertial_prediction.md#31-initialization), evaluated at the current $(\mathbf R_m, \mathbf s_i)$:

$$
\boldsymbol\Delta = (\hat p_x,\ \hat p_y,\ 0)
$$

$$
\hat{\mathbf p}^+ = \hat{\mathbf p}_0 + \boldsymbol\Delta
$$

$$
\hat{\mathbf d}_i^+ = \hat{\mathbf d}_{i,0} + \boldsymbol\Delta
$$

The velocity becomes zero, the biases are kept, and $\mathbf P^+ = \mathbf P_0$.

### 3.6 Symbol-to-source correspondence

- $\lVert\tilde{\mathbf f}_i\rVert$ and $t_i$: `StateEstimationNode.__force_magnitudes` and `__last_force_times`.
- $f_{th}, \tau$: `foot_force_threshold`, `foot_force_timeout`.
- $\mathbf s_i$: `foot_positions_body`.
- $\sigma_{kin}, \sigma_{ori}$: `noise.kinematics_noise`, `noise.orientation_noise`.
- $r$: `rolling_foot_radius`.
- $\boldsymbol\omega_{f,i}$: the bias-corrected gyro plus `compute_foot_angular_velocities_body`.
- $\mathbf R_m$: `rotation_measured`.

## 4. Pseudocode and Implementation

### Mathematical Pseudocode

```text
c_i = |f_i| > f_th
d_i += c_i R v_c,i dt                                    rolling feet, nominal only
s_hat_i = R^T ( d_i - p ) ; r = s - s_hat ; H as above ; N = sigma_kin^2 I
K = P H^T ( H P H^T + N )^-1 ; P = ( I - K H ) P ( I - K H )^T + K N K^T ; x = x [+] K r
imu_tilt: r = R_m^T e_z - R^T e_z, H = [ 0 [R^T e_z]x 0 ] ; imu_full: r = Log( R^T R_m ), H = [ 0 I 0 ] ; same update
```

### Algorithmic Pseudocode

```text
foot force message i: store |f_i| and its stamp ; c = |f| > f_th
IMU message: stale = stamp - t_i > tau ; if any stale: c = all stance or skip the sample
    if no stance for longer than the hold time: state = reinitialized( state, R_m, s ) ; publish ; return
    if rolling_foot_radius > 0: state = apply_rolling_foot_motion( state, v_c, c, dt )
    state = update_state_estimate( ... ) -> predict, update_state_with_kinematics, update_state_with_imu_orientation
```

Implementation, function by function:

- [`contact.md`](../pseudocode/contact.md): blocks 1–3.
- [`ekf_core.md`](../pseudocode/ekf_core.md):
  - blocks 15–16, the rolling feet;
  - blocks 17–23, the kinematics update;
  - blocks 24–29, the orientation update;
  - block 10, the reinitialization.
- [`rolling_contact.md`](../pseudocode/rolling_contact.md) and [`forward_kinematics.md`](../pseudocode/forward_kinematics.md): the robot-model inputs.
- [`state_estimation_node.md`](../pseudocode/state_estimation_node.md): the callbacks and the stale-force policy.

## 5. Verification

- `test/test_contact.py`:
  - `test_force_magnitude_is_frame_independent`;
  - `test_contact_flags_threshold`;
  - `test_stale_feet`.
- `test/test_orientation_source.py`:
  - `test_tilt_jacobian_matches_finite_differences` checks $\mathbf H_{\mathrm{tilt}}$ numerically;
  - `test_tilt_residual_ignores_heading`;
  - `test_so3_log_inverts_exp`;
  - `test_filter_source_ignores_the_measurement`;
  - `test_orientation_update_keeps_covariance_consistent`;
  - `test_imu_tilt_and_full_correct_a_wrong_start`.
- `test/test_robot_model.py`:
  - `test_rolling_centre_velocity_for_pure_pitch`;
  - `test_rolling_centre_does_not_move_for_spin_about_the_normal`;
  - `test_rolling_motion_moves_stance_feet_only`.
- `test/test_replay.py`:
  - `test_all_stance_assumption_under_reads_distance` shows why forces are needed;
  - `test_no_contact_hold_stops_drift_without_stance`.
- `test/test_ekf_core.py`: `test_reinitialized_state_keeps_position_xy_and_biases`.
- In simulation:
  - The rolling-foot term moved the distance error from −5…−7 % to −0.8…+1.0 % over 10 walking runs ([REPORT.md](../REPORT.md) Task B).
  - The 15 N threshold separates the measured swing forces (0.5–8 N) from the stance forces (33–100 N) ([REPORT.md](../REPORT.md) Phase 1).
  - Contact detection stays reliable on slippery ground ([REPORT.md](../REPORT.md) Task C).

No test checks the kinematics Jacobian $\mathbf H$ against finite differences.

## 6. Rationale and Limitations

- **Measure all four feet every step.** A swing foot's large process noise makes its residual correct its own $\hat{\mathbf d}_i$ rather than the base, so the update needs no branching on contact (Bloesch et al. 2012). The cost is a fixed 12-dimensional update at the IMU rate.
- **Joseph form.** It keeps $\mathbf P$ symmetric positive semidefinite for any gain, at the cost of two more matrix products than the short form.
- **No reset Jacobian after injection.** This is the usual first-order approximation (Solà 2017). It is accurate while $\delta\boldsymbol\theta$ is small.
- **Rolling shift in the nominal state only.** It removed the systematic distance under-read. It made yaw worse in 2 of 10 runs, possibly because the covariance does not account for the shift ([overview.md](overview.md#results-in-simulation)).
- **Hard threshold, no slip test.** On slippery ground, foot slip of 7–8 % shows up as an 8–10 % distance under-read. Raise `foot_stance_walk` on low-friction or deformable ground.
- **IMU orientation in simulation.** Gazebo's IMU orientation is the true orientation, so `imu_tilt` and `imu_full` results in simulation are optimistic.
- **The hold assumes flat ground.** The feet are placed at height zero.

## References

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, ["State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU"](https://www.roboticsproceedings.org/rss08/p03.pdf), Robotics: Science and Systems VIII, 2012.
- J. Solà, ["Quaternion kinematics for the error-state Kalman filter"](https://arxiv.org/abs/1711.02508), arXiv:1711.02508, 2017.
- J. Solà, J. Deray and D. Atchuthan, ["A micro Lie theory for state estimation in robotics"](https://arxiv.org/abs/1812.01537), arXiv:1812.01537, 2018.
- Go2 equation reference: 03_state_estimation/02_contact_and_kinematic_correction.md (target design) and 03_state_estimation/implementation/01_our_ekf.md (this filter), in the `EECE555x_Project_Diagrams` repository.
