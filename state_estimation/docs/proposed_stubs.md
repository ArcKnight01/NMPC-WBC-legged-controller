# Proposed Stubs (Needs Review)

Purpose: index the function stubs added for the parts of the State Estimation design that the code does not implement. Every entry has its proposed final signature, a NumPy docstring with the equation, a `# pseudo-code:` block, and (since 2026-12-06) a body that implements that pseudocode directly with NumPy. **None is wired: no node, launch file, replay or tool calls them, so the filter's live behaviour is unchanged.** Each is marked in the source by a `# PROPOSED (implemented 2026-12-06, not wired; review): <equation source>` line above its `def`, and its docstring summary starts with "Proposed, not wired.".

Status of every entry: **proposed, implemented 2026-12-06, not wired; needs review.**

- Equations and designs: Go2 equation reference `03_state_estimation/` (01, 02, 03), `01_sensors/02_joint_encoders_and_foot_force.md`, `00_foundations/04` and `07`, and the State Estimation diagrams (blocks drawn as proposed, fill `#fff3bf`).
- Gaps they answer: [code_vs_design_review.md](code_vs_design_review.md) (summary table, items A2, A5, A8, A9, A10, C4) and [state_output_review.md](state_output_review.md) §5.
- Per-function equations and the stub code: the companions [contact.md](../pseudocode/contact.md) (blocks 4-12), [ekf_core.md](../pseudocode/ekf_core.md) (blocks 33-45), [odometry_fusion.md](../pseudocode/odometry_fusion.md) (blocks 1-12), [odometry_output.md](../pseudocode/odometry_output.md) (blocks 5-6), [ros_conversions.md](../pseudocode/ros_conversions.md) (blocks 13-14); symbol entries in [design.md](../state_estimation/design.md).
- Test: [`test/test_proposed_stubs.py`](../test/test_proposed_stubs.py) checks each function against a hand-calculated value (or scipy, or a finite difference) with stated inputs, units and tolerance.
- Choices made while implementing, which need the owner's review, are listed under [Implementation choices](#implementation-choices-2026-12-06) and in each companion block's last paragraph.

## Index

### Contact (`contact.py`)

| Stub | Equation source (heading) | Replaces or adds | Open review questions |
|---|---|---|---|
| `is_foot_in_stance_with_hysteresis` | 01_sensors/02, "Step 6: from force to contact, four ways" (B. Hysteresis) | Adds a per-sample alternative to `is_foot_in_stance` (single 15 N threshold). The offline `bias_experiments.compute_hysteresis_contact_flags` already exists for replays. | $F_{\mathrm{on}}$, $F_{\mathrm{off}}$; reuse the offline function's rule exactly? |
| `compute_predicted_foot_velocities_world` | 03/02, "Contact detection" (slip residual); diagram "Predict Foot Velocity" | Adds $\dot{\mathbf p}_i^W = \mathbf v + \mathbf R(\boldsymbol\omega\times\mathbf r_i + \dot{\mathbf r}_i)$ | `robot_model` has no leg Jacobian / foot linear velocity: who produces $\dot{\mathbf r}_i^B$? |
| `compute_slip_statistics` | 03/02, "Contact detection" (slip test) | Adds $D_i^2 = \mathbf r^\top\mathbf S_i^{-1}\mathbf r$ | $\mathbf S_i$ is undefined in the reference (velocity Jacobian on $\mathbf P$ plus joint-rate noise?) |
| `is_foot_slipping` | 03/02, "Contact detection" (chi-square threshold) | Adds the gate (item A5) | Gate level ($\chi^2_3$ 7.81 at 95 %?); drop the foot or inflate its noise; touchdown false rejections |
| `compute_contact_confidence` | Diagram "Compute Contact Confidence" (no equation) | Adds $\gamma_i = c_i(1 - F_{\chi^2_3}(D_i^2))$ | Proposed form only: accept, or another mapping |
| `compute_terrain_adjusted_confidence` | Diagram "Adjust Confidence for Terrain", input "Terrain Contact Capability" (no equation) | Adds $\gamma'_i = v_i\gamma_i$ | Role of $s_{\Sigma,i}$ (scales $\gamma$ or $\mathbf R_{\mathrm{KF},i}$?); interface with terrain processing |
| `is_stance_contact_valid` | Diagram data object "Valid Stance Contacts" | Adds $c_{\mathrm{valid},i} = c_i \land \gamma_i \ge \gamma_{\min}$ | $\gamma_{\min}$; do $c_{\mathrm{valid}}$ or $c_{\mathrm{meas}}$ select the anchor process noise? |
| `is_foot_touching_down` | 03/02, "Algorithmic Pseudocode" | Adds the swing-to-stance edge | Measured or valid flags? |
| `compute_contact_mode` | 03/03, "Output assembly" (contact mode) | Adds $8c_1 + 4c_2 + 2c_3 + c_4$ (item A8) | Bit order against the gait scheduler's `stanceLegs` |

### Prediction and correction (`ekf_core.py`)

| Stub | Equation source (heading) | Replaces or adds | Open review questions |
|---|---|---|---|
| `compute_noise_input_matrix` | 03/01, "Covariance propagation"; diagram "Linearize Error Dynamics"; 00/07, Step 3 | Adds $\mathbf G_c$ (the code has no $\mathbf G$) | With isotropic noise it equals today's diagonal $\mathbf Q$; worth it only with exact or 2nd-order discretization |
| `compute_continuous_noise_covariance` | 03/01, "Covariance propagation" ($\mathbf Q_{d_i}$) | Adds $\mathbf Q_c$ | Drop `position_walk` (not in the design)? |
| `compute_discrete_process_noise` | 00/07, "Step 3: discretizing the error dynamics" | Would replace `compute_process_noise` | First order or Van Loan |
| `compute_kinematics_measurement_noise` | 03/02, "Kinematic measurement" ($\mathbf R_{\mathrm{KF},i}$) | Would replace $\sigma_{kin}^2\mathbf I_{12}$ in `update_state_with_kinematics` (item A10) | Needs a leg Jacobian in `robot_model`; hardware $\sigma_q$ |
| `get_stance_measurement_indices` | 03/02, "Kinematic measurement" (stance feet only) | Adds the row selection | — |
| `update_state_with_stance_kinematics` | 03/02, "Kinematic measurement", "Kalman correction" | Would replace the four-foot update (swing feet decoupled only by $\sigma_{sw}$) | Only together with explicit touchdown; conditioning gain vs. tuned behaviour |
| `compute_reset_jacobian` | 00/04, "Reset Jacobian"; 03/02, "Kalman correction" | Adds $\mathbf G = \mathbf I - [\tfrac12\delta\boldsymbol\theta]_\times$ (item A9) | — |
| `compute_reset_covariance` | 03/02, "Kalman correction" (error reset) | Adds $\mathbf P^+ = \mathbf G\mathbf P\mathbf G^\top$ | — |
| `apply_error_reset` | 03/02, "Algorithmic Pseudocode" | Would follow every `update_state_with_error` | Effect is $O(\lvert\delta\boldsymbol\theta\rvert)$ per update: measurable? |
| `compute_touchdown_foot_position` | 03/02, "Touchdown and flight handling" | Adds $\mathbf d_i = \mathbf p + \mathbf R\mathbf z_i$ (today implicit) | — |
| `compute_touchdown_covariance` | 03/02, "Touchdown and flight handling" | Adds the covariance rebuild ($\mathbf A_i\mathbf P$, $\mathbf A_i\mathbf P\mathbf A_i^\top + \mathbf R\mathbf R_{\mathrm{KF},i}\mathbf R^\top$) | Formula derived here; the reference has none |
| `update_state_at_touchdown` | 03/02, "Algorithmic Pseudocode" | Adds explicit re-anchoring | Needed only with stance-only stacking |
| `apply_flight_hold` | 03/02, "Touchdown and flight handling" (flight) | Alternative to the node's `get_reinitialized_state` rebuild | Velocity during the hold; replace the rebuild or not (the rebuild resets $z$ to the feet-at-zero height, item A3) |

### Odometry fusion (`odometry_fusion.py`, new module)

| Stub | Equation source (heading) | Replaces or adds | Open review questions |
|---|---|---|---|
| `IntersectionCriterion` (enum) | 03/03, "Choosing $\omega$" | Adds `DETERMINANT`, `TRACE` | Which one |
| `is_odometry_time_aligned` | Diagram "Align Timestamps" (no equation) | Adds $\lvert t_{\mathrm{odo}} - t\rvert \le \Delta t_{\max}$ | $\Delta t_{\max}$; buffer past estimates for late odometry? |
| `compute_interpolated_odometry_pose` | Diagram "Align Timestamps" (no equation) | Adds linear / geodesic interpolation | Interpolate, or take the nearest sample |
| `compute_odometry_pose_in_world` | Diagram "Transform Odometry Frame" | Adds $\mathbf T_{W\leftarrow\mathrm{odom}}$ | How $\mathbf T_{W\leftarrow\mathrm{odom}}$ is found (first match, static TF); same base frame? |
| `compute_odometry_covariance_in_world` | Diagram "Transform Odometry Frame" ("covariance rotation") | Adds $\mathbf A\boldsymbol\Sigma\mathbf A^\top$, $\mathbf A = \operatorname{blockdiag}(\mathbf R_{Wo}, \mathbf R_{\mathrm{odo}}^\top)$ | Derived here |
| `compute_odometry_residual` | 03/03, "Odometry fusion (proposed)" | Adds $\mathbf r_{\mathrm{odo}}$ | — |
| `compute_odometry_jacobian` | 03/03, "Odometry fusion (proposed)" | Adds $\mathbf H$ (identity on $\delta\mathbf p$, $\delta\boldsymbol\theta$) | Blocks not written in the reference |
| `compute_covariance_intersection_information` | 03/03, "Odometry fusion (proposed)" | Adds $\boldsymbol\Lambda$ | — |
| `compute_covariance_intersection_error` | 03/03, "Odometry fusion (proposed)" | Adds $\delta\mathbf x$, $\mathbf P^+ = \boldsymbol\Lambda^{-1}$ | Information form or Kalman form with $\mathbf P/\omega$, $\mathbf R/(1-\omega)$ |
| `compute_covariance_intersection_weight` | 03/03, "Choosing $\omega$" | Adds the 1-D search | Criterion; trace over the 6 observed coordinates or with scaling |
| `compute_odometry_mahalanobis_distance` | 03/03 ("fails a Mahalanobis gate"); diagram "Gate & Fall Back" | Adds $D^2$ with $\mathbf S = \mathbf H\mathbf P\mathbf H^\top + \mathbf R_{\mathrm{odo}}$ | $\mathbf S$ assumes independence, which CI does not; use the inflated covariances? |
| `is_odometry_accepted` | Diagram "Gate & Fall Back" | Adds the gate and fallback | Gate level ($\chi^2_6$ 12.59 at 95 %?); reset $\mathbf T_{W\leftarrow\mathrm{odom}}$ after repeated rejections? |
| `update_state_with_odometry` | 03/03, "Odometry fusion (proposed)" | Adds the whole fusion step ($\mathbf X^+ = \mathbf X'$ today) | The reference says the form must be validated before implementation; which odometry source |

### Output (`odometry_output.py`, `ros_conversions.py`)

| Stub | Equation source (heading) | Replaces or adds | Open review questions |
|---|---|---|---|
| `odometry_output.build_rigid_body_state` | 03/03, "Output assembly"; diagram "Assemble Rigid-Body State" | Adds $\mathbf x_{\mathrm{rbd}} \in \mathbb R^{36}$ (OCS2 order) | [state_output_review.md](state_output_review.md) §5.4 recommends not exporting it: keep or drop |
| `odometry_output.compute_base_state_covariance` | Diagram "Export Covariance" ($\boldsymbol\Sigma_b$, 12 × 12; no equation, item C4) | Adds $\boldsymbol\Sigma_b$ | Proposed form; cross terms; consumer; also fixes the density-vs-variance issue of item A2 for $\boldsymbol\omega$ |
| `ros_conversions.convert_contact_flags_to_message` | 03/03, "Output assembly"; [state_output_review.md](state_output_review.md) §5.1 | Adds the measured-contact output (item A8) | Message design (below); measured or valid flags; topic |
| `ros_conversions.convert_odometry_message_to_pose` | Diagram data object "External Odometry" | Adds the external-odometry input conversion | Input topic and frames |

## Proposed Message and Wiring (not created)

No `.msg` file and no node wiring were added. Proposed, for review:

- **Message** `traversability_aware_legged_interfaces/msg/ContactFlags`: `std_msgs/Header header`, `bool[4] contact` (FL, FR, RL, RR), `uint8 mode` ($8c_1 + 4c_2 + 2c_3 + c_4$); optionally `float64[4] confidence` ($\gamma_i$). `state_estimation/package.xml` would then depend on `traversability_aware_legged_interfaces`.
- **Topic** `state_estimation/contact_flags`, one message per processed IMU sample, stamped like the odometry; subscribed by the MPC (`buildOcs2SystemObservation`).
- **External odometry**: a subscription `external_odometry_callback` in `StateEstimationNode` on a parameterized topic, buffering samples for `compute_interpolated_odometry_pose`, and calling `update_state_with_odometry` after the kinematic correction.

## Judged Already Implemented (not stubbed)

- Contact detection by a fixed threshold, with staleness (`contact.is_foot_in_stance`, `is_foot_force_stale`).
- Nominal propagation, the error transition $\mathbf F$ (hand-derived one-step form; agrees with finite differences to $1.6\times10^{-6}$) and $\mathbf P^- = \mathbf F\mathbf P\mathbf F^\top + \mathbf Q$; only $\mathbf G_c$ is stubbed.
- Kinematic measurement, Jacobian, residual, gain, Joseph update, injection; the innovation covariance $\mathbf S$ (computed inside `compute_kalman_gain`).
- Orientation measurement (`update_state_with_imu_orientation`).
- ZYX Euler angles (`evaluation.compute_euler_zyx`) and the world angular velocity $\hat{\mathbf R}(\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g)$ (`odometry_output.compute_twist` with `WORLD`); `build_rigid_body_state` reuses them.
- A no-contact handler exists (`get_reinitialized_state`), but it differs from the design's hold, so the hold is stubbed separately.

## Implementation choices (2026-12-06)

Each function implements the most direct reading of its equation. Where the equation left a choice, the one below was taken; all need review before any wiring.

- `compute_discrete_process_noise`: first order, $\mathbf G_c\mathbf Q_c\mathbf G_c^\top\Delta t$ (not Van Loan); no `position_walk`.
- `update_state_with_stance_kinematics`: composes `compute_kalman_gain`, `compute_joseph_covariance` and `update_state_with_error`, then `apply_error_reset`; `update_state_with_measurement` is not called because it does not return $\delta\mathbf x$, which the reset needs.
- `compute_touchdown_covariance`: the derived $\mathbf A_i$ form, rows from the old $\mathbf P$, diagonal block written last. `update_state_at_touchdown` re-anchors feet in the order FL, FR, RL, RR, each from the covariance already rebuilt for the earlier ones.
- `apply_flight_hold`: $\hat{\mathbf p}$ and $\hat{\mathbf d}_i$ held; $\hat{\mathbf v}$, $\hat{\mathbf R}$, biases and the whole $\mathbf P$ from the prediction.
- Threshold comparisons: hysteresis strict ($> F_{\mathrm{on}}$, $< F_{\mathrm{off}}$, otherwise keep); slip gate strict ($D^2 > \chi^2$); valid contact inclusive ($\gamma \ge \gamma_{\min}$); time alignment inclusive ($\le \Delta t_{\max}$); odometry gate inclusive ($D^2 \le \chi^2_6$).
- `compute_contact_confidence`: the proposed $\chi^2_3$ tail form, with `math.erf` per foot (NumPy has no erf; scipy is not a declared dependency).
- `compute_interpolated_odometry_pose`: $\alpha$ not clipped (extrapolates outside the bracket).
- `compute_covariance_intersection_weight`: golden-section search on $[0, 1]$, 40 iterations, `slogdet` for $\log\det$, both criteria over the full 27-dimensional $\boldsymbol\Lambda$. Over the full state the determinant optimum is interior only when $\operatorname{tr}(\mathbf H\mathbf P\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}) > 27$; otherwise $\omega^* \to 1$ and the odometry is effectively ignored (see the test `test_covariance_intersection_weight_full_state`). This supports the open question of restricting the criterion to the 6 observed coordinates.
- `update_state_with_odometry`: $\mathbf P^+ = \boldsymbol\Lambda^{-1}$, then the error reset.
- `build_rigid_body_state`: $\boldsymbol\theta_b$ = (yaw, pitch, roll) from `evaluation.compute_euler_zyx`; `odometry_output` now imports `evaluation`.
- `compute_base_state_covariance`: $\mathbf E$ written analytically (singular at pitch $\pm 90^\circ$); $\sigma_g^2/\Delta t$ per-sample variance; cross terms omitted.
- `convert_contact_flags_to_message`: returns a `types.SimpleNamespace` with the proposed `ContactFlags` fields, because the message type does not exist.
- `convert_odometry_message_to_pose`: covariance returned in the message's own coordinates (rotation is `compute_odometry_covariance_in_world`'s job).
