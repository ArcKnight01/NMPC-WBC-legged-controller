# state_estimation: code compared with the diagrams and the equation reference

Purpose: check the `state_estimation` Python EKF against the State Estimation diagrams and the equations reference, block by block, and list what each side should change. Report only; no code, diagram or reference was edited.

## Versions compared

- **Code:** repository `NMPC-WBC-legged-controller` (checkout at `traversability/src/NMPC-WBC-legged-controller`), branch `devel`, HEAD `f408045` (2026-12-04 21:12). The working tree has uncommitted changes in 42 files under `state_estimation/` (2814 insertions, 556 deletions): mostly docstrings and `# pseudo-code:` comments, plus a refactor that moved the odometry message construction from `state_estimation_node.py` into `ros_conversions.convert_state_to_odometry_message` and `odometry_output.compute_pose_covariance` / `compute_twist_covariance` (no behaviour change intended). **All line numbers below refer to the working tree**, not to HEAD. The `pseudocode/` folder was ignored.
- **Diagrams and equation reference:** repository `EECE555x_Project_Diagrams`, HEAD `16afc5a` (2026-12-05 02:53), clean working tree.
- **Superproject:** `traversability` HEAD `8707aac` (for context only).
- **Tests:** `python3 -m pytest -q test` in the package: 40 passed (9.3 s), on the working tree.

### Which diagram copy is newer

- `EECE555x_Project_Diagrams/high level/components/State_Estimation/` was last changed in `16afc5a` (2026-12-05, "Rebuild all diagrams ... with the new generator") and `a06a685` (2026-12-04).
- `NMPC-WBC-legged-controller/docs/diagrams/components/State_Estimation/` was last changed in `eef3954` (2026-12-03), a sync of Diagrams commit `9c4ee51`. Both later Diagrams commits touch this folder, so the NMPC copy is two commits behind.
- All eight files (four `.drawio`, four `.svg`) differ between the copies. This review compares against the **Diagrams repository copy**.
- Content drift, NMPC copy → Diagrams copy: type subtitles changed from generic (`Composite state + Matrix (27, 27)`, `Matrix (3, 4)`, `Vector (12,) ×2`) to concrete (`state_estimation.ekf_core.EkfState`, `numpy.ndarray`, `ocs2::vector_t ×2`); foot positions changed from $3\times4$ to $4\times3$; block "Contact Detection | force magnitude threshold, stale-sensor check" became "Detect Contacts" (the staleness check is no longer mentioned); block "Foot Kinematics | forward kinematics, rolling contact" became "Compute Foot Kinematics" (the rolling-contact term is no longer mentioned); a "proposed / not yet implemented" legend colour was added.
- `high level/components/DATA_DICTIONARY.md` still lists the old subtitles (`Composite state + Matrix (27, 27)`, `Matrix (3, 4)`) under "Type subtitle (as displayed)", so it lags the drawio files it claims to describe.

## Summary of verdicts

| Block / section | Reference | Verdict |
|---|---|---|
| Inputs: IMU, joints, foot forces | 00/01, 01/01, 01/02, main diagram | Matches topics; diagram types differ |
| Initialization | I1, Inertial Prediction diagram | Matches; diagram misses the FK input |
| Bias compensation, nominal propagation | 03/01 eqs. "Nominal propagation" | Matches |
| Error transition $\mathbf F$, process noise $\mathbf Q$ | 03/01 "Covariance propagation" | Code differs (one-step $\mathbf F$, no $\mathbf G$, extra position walk) |
| Contact-dependent anchor noise | 03/01 $\mathbf Q_{d_i}$ | Matches in form; ratio far above the stated range |
| Rolling-foot anchor shift | none (I1 only) | Code differs (not in target design or diagrams) |
| Contact detection | 03/02 "Contact detection", 01/02 Step 6A | Matches (magnitude, 15 N) plus staleness policy not in the target |
| Slip test, contact confidence, terrain | 03/02 slip test; correction diagram | Not implemented |
| Kinematic measurement, Jacobian | 03/02 "Kinematic measurement" | Matches (all four feet instead of stance only) |
| Measurement noise | 03/02 $\mathbf R_{\mathrm{KF},i}$ | Code differs (constant $\sigma_{kin}^2\mathbf I$) |
| Kalman correction, Joseph form | 03/02 "Kalman correction" | Matches; reset $\mathbf G$ not applied |
| Orientation measurement | 03/02 "Orientation measurement" | Code differs (off by default; adds a tilt-only form) |
| Touchdown | 03/02 "Touchdown and flight handling" | Code differs (implicit) |
| No contact (flight / lying) | 03/02 "Flight" | Code differs (full rebuild, not a hold) |
| Odometry fusion (CI) | 03/03 | Not implemented (drawn as proposed) |
| Output assembly | 03/03 "Output assembly" | Code differs (Odometry only; no $\mathbf x_{\mathrm{rbd}}$, no contact mode) |
| Output covariance | 03/03, Odometry diagram | Code differs (frame and unit issues) |
| Robot model FK | 02/01, 02/02 | Matches |

## 1. Interfaces and inputs

**Reference.** `03_state_estimation/README.md` "In/Out"; main diagram data objects `imu`, `ori`, `jm`, `ff`, `od`, `xr`, `cm`; `00_foundations/01_notation_and_frames.md` frames $W$, $B$.

**Code.**

- Subscriptions (`state_estimation_node.py:176-183`): `sensor_msgs/Imu` on `imu_topic`, `sensor_msgs/JointState` on `joint_states_topic`, four `geometry_msgs/WrenchStamped` on `foot_force_topics`, all BEST_EFFORT, depth `sensor_qos_depth` (default 1, `DEFAULT_SENSOR_QOS_DEPTH`; 50 before 2026-12-06). Config values (`config/state_estimation.yaml:7-11`): `/imu_sensor_broadcaster/imu`, `/joint_states`, `/foot_force/{FL,FR,RL,RR}` (bridged from Gazebo by `config/foot_force_bridge.yaml`).
- Publications: `nav_msgs/Odometry` on `output_topic` (`:184`, default `/state_estimation/odom`, yaml `:12`), frame `odom` → child `base` (`:88-89`); TF `odom → base` only if `publish_tf` (`:185`, `:355-356`, default false).
- The IMU quaternion is read as $(w, x, y, z)$ (`ros_conversions.py:99`); no lever arm is applied, which matches `01_sensors/01_imu_model.md` Step 1 (the simulated `imu_link` is at the base origin).

**Verdict: matches** for topics and frames ($W$ = `odom`, $B$ = `base`). Differences in the diagram:

- `Joint Measurements` is typed `ocs2::vector_t ×2`; the node receives `sensor_msgs/JointState` and keeps name → value dicts (`ros_conversions.py:127, 150`).
- `Device Orientation` is drawn as a separate input typed `Eigen::Quaternion` (main and correction diagrams) and `numpy.ndarray` (prediction diagram); in the code it is a field of the same `Imu` message.
- `Scalar Foot Forces` ($\mathbf F_{\mathrm{meas}} \in \mathbb R^4$): the node receives 3-D wrench vectors and takes the norm itself (`contact.py:39`).
- `Measured Contacts` is typed `ocs2::legged_robot::contact_flag_t` and drawn going to the MPC; the code keeps a NumPy bool array and does not publish it.
- Published but not drawn: the `twist_frame: world` mode and the `/odom` route into OCS2's `FromOdomTopic` (`config/ocs2_from_odom.yaml`, README "Feed the OCS2 controller"), which is how the controller actually consumes this node.

## 2. Inertial prediction

### 2.1 Initialization

**Reference.** `implementation/01_our_ekf.md` "Initialization", $\mathbf p_0 = (0, 0, -\tfrac14\sum_i(\mathbf R_0\mathbf s_i)_z)$. Inertial Prediction diagram: `Device Orientation → Initialize Filter → Initial Filter State`.

**Code.** `ekf_core.py:get_initial_state` (`:420-440`): world origin under the base, mean foot height zero, $\mathbf v_0 = \mathbf b_{a,0} = \mathbf b_{g,0} = \mathbf 0$, diagonal $\mathbf P_0$ from `init_*`. Called from `state_estimation_node.py:286-291` on the first IMU sample that has joint states and fresh forces; an unset quaternion (norm < 0.5) gives $\mathbf I$ (`:287`).

**Verdict: matches I1.** The diagram omits the second input: `Base-Relative Foot Positions` also feeds `Initialize Filter` (the base height comes from FK).

### 2.2 Bias compensation and nominal propagation

**Reference.** `03_state_estimation/01_inertial_prediction.md` "Nominal propagation" (bias-compensated rate and specific force, orientation, world acceleration, velocity, position, anchors).

$$
\mathbf a_W = \mathbf R_k\,\mathbf a_B + \mathbf g
$$

$$
\mathbf p_{k+1} = \mathbf p_k + \mathbf v_k\,\Delta t + \tfrac12\mathbf a_W\,\Delta t^2
$$

**Code.** `ekf_core.py:apply_imu_prediction` (`:651-665`): `accel_corrected`, `gyro_corrected`, `accel_world = R a + g` with $\mathbf g = (0, 0, -9.81)$ (`:47`), then the same $\mathbf p$, $\mathbf v$, $\mathbf R\,\mathrm{Exp}(\boldsymbol\omega\Delta t)$ updates; feet and biases unchanged.

**Verdict: matches.** Two notes:

- Gazebo's default gravity is 9.8 m/s² (`sdformat14/1.10/world.sdf:51`, and no world in use sets `<gravity>`); the code and `01_sensors/01_imu_model.md` use 9.81. The 0.01 m/s² difference is absorbed by $b_{a,z}$.
- The diagram writes $\mathrm{Exp}([\boldsymbol\omega_B\Delta t]_\times)$ ("Integrate Rotation", and $\mathrm{Exp}([\delta\hat{\boldsymbol\theta}]_\times)$ in "Correct & Inject"); the reference and code use $\mathrm{Exp}$ of a vector.
- In the diagram "Compensate IMU Biases", "Compute World Acceleration", "Integrate Velocity & Position", "Propagate Contact Anchors" and "Propagate Bias Random Walk" are coloured "proposed / not yet implemented"; all five are implemented in `apply_imu_prediction`.

### 2.3 Error transition and process noise

**Reference.** `01_inertial_prediction.md` "Covariance propagation": continuous error dynamics, $\mathbf P^- = \mathbf F_k\mathbf P^+\mathbf F_k^\top + \mathbf Q_{d,k}$; diagram "Linearize Error Dynamics" $\delta\mathbf x_{k+1} = \mathbf F_k\delta\mathbf x_k + \mathbf G_k\mathbf w_k$.

$$
\delta\dot{\boldsymbol\theta} = -[\boldsymbol\omega_B]_\times\,\delta\boldsymbol\theta - \delta\mathbf b_g - \mathbf w_g
$$

**Code.** `compute_process_jacobian` (`:528-542`): hand-derived one-step $\mathbf F$ with $\mathbf F_{\theta\theta} = \mathrm{Exp}(\hat{\boldsymbol\omega}\Delta t)^\top$, $\mathbf F_{\theta b_g} = -\mathbf I\Delta t$. `compute_process_noise` (`:570-581`): diagonal $\sigma^2\Delta t$ per block, no $\mathbf G$, plus `position_walk` on $\delta\mathbf p$. `compute_predicted_covariance` symmetrizes (`:608-611`).

**Verdict: code differs, as I1 already records.** Checked here:

- A finite-difference check of $\mathbf F$ against `apply_imu_prediction` (random state, $\Delta t$ = 2 ms) gives a largest error of $1.6\times10^{-6}$, in the $\theta$–$b_g$ block: the omitted right Jacobian, $O(\Delta t^2|\boldsymbol\omega|)$. Every other block matches. No unit test checks $\mathbf F$ or $\mathbf H$ by finite differences.
- Because the accelerometer and gyro noise are isotropic, $\mathbf R\,\sigma_a^2\mathbf I\,\mathbf R^\top = \sigma_a^2\mathbf I$, so omitting $\mathbf G$ loses only the $\mathbf p$–$\mathbf v$ discretization cross terms; it is not a modelling error of practical size.
- Error-state order differs (code $[\delta\mathbf p, \delta\mathbf v, \delta\boldsymbol\theta, \delta\mathbf d, \delta\mathbf b_a, \delta\mathbf b_g]$, `:49-55`; reference $[\delta\boldsymbol\theta, \delta\mathbf p, \delta\mathbf v, \delta\mathbf b_a, \delta\mathbf b_g, \delta\mathbf d]$). Documented in I1.

### 2.4 Contact-dependent anchor noise

**Reference.** `01_inertial_prediction.md` $\mathbf Q_{d_i}$: $\sigma_{\mathrm{foot}}^2\mathbf I_3\Delta t$ in stance, "in practice $10^{2}$ to $10^{6}$ times larger" in swing. Diagram: contacts feed only "Propagate Contact Anchors", not "Propagate Covariance".

**Code.** `compute_process_noise` (`:574-576`) picks `foot_stance_walk` (0.000625 m/√s, yaml `:48`) or `foot_swing_walk` (100 m/√s, `:49`) from the measured flags.

**Verdict: matches in form.** The variance ratio is $(100/0.000625)^2 \approx 2.6\times10^{10}$, four orders above the range the reference states. The diagram lacks the contact → covariance edge.

### 2.5 Rolling-foot anchor shift

**Reference.** None in the target files (`01_inertial_prediction.md`: $\mathbf d_{i,k+1} = \mathbf d_{i,k}$). I1 "Rolling-foot velocity" and "Rolling-foot nominal shift" document it. The NMPC (older) diagram copy mentions "rolling contact" in the FK block; the current copy does not.

$$
\mathbf v_{c,i} = \boldsymbol\omega_{f,i} \times \big(r\,\hat{\mathbf R}^\top\mathbf e_z\big)
$$

**Code.** `robot_model/rolling_contact.py:50-54` (the equation above, $\boldsymbol\omega_{f,i}$ = bias-corrected gyro + foot angular velocity relative to the base from `forward_kinematics.py:compute_foot_angular_velocities_body`, `:93-105`); `ekf_core.py:compute_rolled_foot_positions` (`:706`) and `apply_rolling_foot_motion` (`:744-747`) shift stance anchors by $\hat{\mathbf R}\mathbf v_{c,i}\Delta t$; applied in `state_estimation_node.py:311-315` before the prediction when `rolling_foot_radius > 0` (yaml `:25`: 0.02 m). Covariance and Jacobians untouched.

**Verdict: code differs (code ahead of the target design).** Assumes flat ground (normal = world $z$). See "better" item 1 and "improve" A6.

## 3. Contact and kinematic correction

### 3.1 Contact detection and staleness

**Reference.** `03_state_estimation/02_contact_and_kinematic_correction.md` "Contact detection", $c_{\mathrm{meas},i} = \mathbb 1[\tilde F_i > F_{\mathrm{th}}]$; `01_sensors/02_joint_encoders_and_foot_force.md` Step 6A; I1 "Contact" (15 N, 0.05 s, sample skipped).

**Code.** `contact.py:39` (norm), `:64` (threshold), `:91-95` (stale = NaN or older than timeout); flags refreshed on every force message (`state_estimation_node.py:238-240`); per IMU sample `__get_contact_flags` (`:417-427`) returns the latest flags, or with any stale foot either all-stance (`assume_stance_without_force: true`) or `None` (skip the sample, default false, yaml `:17`), with a throttled warning.

**Verdict: matches** the scalar-threshold model ($\tilde F_i$ is the magnitude in simulation, `01/02` Step 5). The staleness check and the fallback policy are not in the target file or in the current diagram. I1's sentence "a reading older than 0.05 s is stale, and then the IMU sample is skipped" describes only the default; with `assume_stance_without_force: true` every foot is pinned instead (the coordinator's item 6 holds).

### 3.2 Slip test, contact confidence, terrain adjustment

**Reference.** `02_contact_and_kinematic_correction.md` "Slip residual", "Slip test" ($D_i^2$, "not implemented in the draft yet"); correction diagram blocks "Predict Foot Velocity", "Test for Slip", "Compute Contact Confidence", "Adjust Confidence for Terrain" (all coloured proposed), inputs `Base-Relative Foot Velocities`, `Foot Position Covariances`, `Terrain Contact Capability`.

**Code.** None. Joint velocities are used only by the rolling term.

**Verdict: not implemented, and correctly drawn as proposed.** But the diagram routes "Valid Stance Contacts" (output of the proposed confidence block) into "Predict Measurements" and into Inertial Prediction; in the code the measured flags go straight to the process noise, and the measurement uses all four feet.

### 3.3 Kinematic measurement, residual and Jacobian

**Reference.** `02_contact_and_kinematic_correction.md` "Kinematic measurement".

$$
\hat{\mathbf z}_i = \hat{\mathbf R}_{WB}^\top\,(\hat{\mathbf d}_i - \hat{\mathbf p})
$$

$$
\mathbf H_i = \begin{bmatrix} [\hat{\mathbf z}_i]_\times & -\hat{\mathbf R}^\top & \mathbf 0 & \mathbf 0 & \mathbf 0 & \cdots & \hat{\mathbf R}^\top & \cdots \end{bmatrix}
$$

Residual "stacked over stance feet only".

**Code.** `compute_predicted_foot_positions_body` (`:775`), `compute_measurement_jacobian` (`:799-811`), `compute_kinematics_residual` (`:836`), all four feet every sample. FK from `robot_model/forward_kinematics.py:compute_foot_positions_body` (`:48-59`), measured at the latest joint state (`state_estimation_node.py:283`).

**Verdict: matches** the measurement and Jacobian (same blocks, code column order). A finite-difference check of $\mathbf H$ gives a largest error of $1.5\times10^{-7}$. The stance-only stacking differs: swing feet are measured too and decoupled only by $\sigma_{sw}$. The diagram sizes $\mathbf H \in \mathbb R^{12\times27}$ and $\mathbf S \in \mathbb R^{12\times12}$ (all four feet, as coded) but $\mathbf r \in \mathbb R^n$ and $\mathbf R_{\mathrm{KF}} \in \mathbb R^{n\times n}$ (stance only), so it is inconsistent with itself.

### 3.4 Measurement noise

**Reference.** `02_contact_and_kinematic_correction.md` "Measurement noise"; `02_robot_model/01_forward_kinematics.md` "Encoder noise mapped to foot position".

$$
\mathbf R_{\mathrm{KF},i} = \mathbf R_s + \mathbf J_{j,i}\,\boldsymbol\Sigma_q\,\mathbf J_{j,i}^\top
$$

**Code.** `update_state_with_kinematics` (`:965`): $\sigma_{kin}^2\mathbf I_{12}$, $\sigma_{kin}$ = 0.02 m (yaml `:51`).

**Verdict: code differs.** In simulation the encoders are noise-free (`01/02` Step 4), so $\mathbf J\boldsymbol\Sigma_q\mathbf J^\top = \mathbf 0$ and the constant is equivalent there; on hardware it is not.

### 3.5 Kalman correction and injection

**Reference.** `02_contact_and_kinematic_correction.md` "Kalman correction": $\mathbf S$, $\mathbf K$, $\delta\hat{\mathbf x} = \mathbf K\mathbf r$, $\hat{\mathbf R}^+ = \hat{\mathbf R}^-\mathrm{Exp}(\delta\hat{\boldsymbol\theta})$, Joseph form, then the reset.

$$
\mathbf P^+ = \mathbf G\,\mathbf P\,\mathbf G^\top
$$

**Code.** `compute_kalman_gain` (`:866-869`, explicit `np.linalg.inv`), `compute_joseph_covariance` (`:898-901`), `update_state_with_error` (`:928-935`: additive injection, SVD re-orthonormalization of $\mathbf R$, symmetrized $\mathbf P$, no $\mathbf G$).

**Verdict: matches** except the reset ($\mathbf G = \mathbf I$). The diagram block "Update Covariance (Joseph) & Reset" is coloured implemented although the reset is not; "Compute Innovation Covariance" is coloured proposed although $\mathbf S$ is computed (`:866`).

### 3.6 Orientation measurement

**Reference.** `02_contact_and_kinematic_correction.md` "Orientation measurement": $\mathbf r_{\mathrm{ori}} = \mathrm{Log}(\hat{\mathbf R}_{WB}^\top\mathbf R_{\mathrm{imu}})$; pseudocode "add the IMU orientation residual if enabled" in the same stacked update. Correction diagram: "Update Orientation from IMU" fed by `Predicted Filter State` and `Device Orientation`, in parallel with the kinematic update.

**Code.** `update_state_with_imu_orientation` (`:1152-1159`): `filter` (default, yaml `:39`) no update; `imu_tilt` residual $\mathbf R_m^\top\mathbf e_z - \hat{\mathbf R}^\top\mathbf e_z$ (`:1003`) with $\mathbf H_\theta = [\hat{\mathbf R}^\top\mathbf e_z]_\times$ (`:1027-1031`); `imu_full` residual `compute_so3_log` (`:1056`) with $\mathbf H_\theta = \mathbf I$ (`:1074-1075`); noise $\sigma_{ori}^2\mathbf I_3$ (`:1152`). Applied sequentially after the kinematic update (`update_state_estimate`, `:1211-1217`); the node passes $\mathbf R_m$ only when the source is not `filter` and the quaternion is set (`state_estimation_node.py:319-320`).

**Verdict: code differs.** Off by default; adds the tilt-only form; sequential rather than stacked (equivalent to first order for independent noises, but relinearized). The diagram shows the update in parallel from $\mathbf X^-$, not after the kinematic correction. `compute_so3_log` (`:253-259`) divides by $\sin\theta$ and the axis $(\mathbf R - \mathbf R^\top)^\vee$ vanishes at $\theta = \pi$, so the residual is inaccurate near 180° (relevant only to `imu_full` with a near-180° disagreement; the comment at `:250` names the eigenvector fix but it is not implemented). The coordinator's item 1 holds.

### 3.7 Touchdown

**Reference.** `02_contact_and_kinematic_correction.md` "Anchor re-initialization at touchdown", $\hat{\mathbf d}_i = \hat{\mathbf p} + \hat{\mathbf R}_{WB}\mathbf z_i$ with rebuilt covariance rows; prediction diagram "Propagate Contact Anchors | touchdown: $\mathbf d_i = \mathbf p + \mathbf R_{WB}\mathbf r_i^B$".

**Code.** No explicit step. Each swing sample adds $\sigma_{sw}^2\Delta t$ = 10 m² (at 1 ms) to the anchor variance and the four-foot measurement pulls the anchor onto the kinematics, so at touchdown it already sits at $\hat{\mathbf p} + \hat{\mathbf R}\mathbf z_i$.

**Verdict: code differs in mechanism, equivalent in effect** (I1 "Touchdown: implicit").

### 3.8 No stance foot (flight, lying, lifted)

**Reference.** `02_contact_and_kinematic_correction.md` "Flight": after 0.5 s without contact, "position and anchors are held", re-initialized at the next touchdown; pseudocode "return predicted state". Correction diagram "Reinitialize Without Contact" (inputs: contacts, FK, device orientation) → $\mathbf X'$.

**Code.** `state_estimation_node.py:302-308`: after `no_contact_hold_time` (0.5 s, yaml `:32`) without any stance foot, every sample calls `get_reinitialized_state` (`ekf_core.py:483-491`): rotation from the IMU, zero velocity, base height from FK with **feet at world $z = 0$**, current $x, y$, biases kept, $\mathbf P = \mathbf P_0$; it publishes and skips prediction and correction.

**Verdict: code differs.** The code also removes the velocity drift the reference's "hold" would leave, and it bypasses prediction, whereas the diagram puts the block after it. It resets $z$ to the "feet at zero" height, which is wrong whenever the ground under the robot is not at $z = 0$ (steps, the multi-terrain world). Tested by `test/test_replay.py::test_no_contact_hold_stops_drift_without_stance` and `test/test_ekf_core.py::test_reinitialized_state_keeps_position_xy_and_biases`.

## 4. Odometry fusion and output

### 4.1 Odometry fusion (covariance intersection)

**Reference.** `03_state_estimation/03_odometry_fusion_and_output.md` "Odometry fusion (proposed)"; Odometry Fusion & Output diagram blocks "Align Timestamps", "Transform Odometry Frame", "Compute Pose Residual", "Fuse by Covariance Intersection", "Gate & Fall Back" (all coloured proposed).

**Code.** None; no external-odometry subscription. $\mathbf X^+ = \mathbf X'$.

**Verdict: not implemented, drawn as proposed.** The main diagram's `External Odometry` is typed `nav_msgs/msg/Odometry (?)`.

### 4.2 Output assembly

**Reference.** `03_odometry_fusion_and_output.md` "Output assembly": $\mathbf x_{\mathrm{rbd}} \in \mathbb R^{36}$ with ZYX Euler angles, world angular velocity $\hat{\mathbf R}(\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g)$, world linear velocity, and $\mathrm{mode}_{\mathrm{meas}} = 8c_1 + 4c_2 + 2c_3 + c_4$. Diagram: "Convert Orientation & Rates | ZYX Euler angles" (implemented colour), "Assemble Rigid-Body State" (implemented colour in the main diagram, proposed colour in the subdiagram), "Publish Odometry & TF", "Export Covariance" → $\boldsymbol\Sigma_b \in \mathbb R^{12\times12}$.

**Code.** `ros_conversions.convert_state_to_odometry_message` (`:299-320`): position, quaternion from $\hat{\mathbf R}$ (`:310`, via `ekf_core.compute_quaternion_from_rotation`), twist from `odometry_output.compute_twist` (`:59-66`): `base` $(\hat{\mathbf R}^\top\hat{\mathbf v}, \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g)$ or `world` $(\hat{\mathbf v}, \hat{\mathbf R}(\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g))$; stamp = IMU stamp. Published once per processed IMU sample (`state_estimation_node.py:323`) and in the hold (`:307`).

**Verdict: code differs.** No $\mathbf x_{\mathrm{rbd}}$, no Euler angles, no contact flags or mode, no joint states in the output. The `world` twist matches the reference's world-frame velocities; `base` is REP 105. In the actual stack OCS2's `FromOdomTopic` builds its own rigid-body state from the Odometry (`03/03` "Third-party entry points"). The "Assemble Rigid-Body State" colour is inconsistent between the two diagrams.

### 4.3 Output covariance

**Reference.** Main diagram `Odometry & Base Transform` $(\boldsymbol\Sigma_T, \boldsymbol\Sigma_{\mathcal V}) \in (\mathbb R^{6\times6})^2$; subdiagram "Export Covariance" → $\boldsymbol\Sigma_b \in \mathbb R^{12\times12}$. No equation in the reference.

**Code.**

- `compute_pose_covariance` (`odometry_output.py:122-127`): block diagonal $(\mathbf P_{pp}, \mathbf P_{\theta\theta})$. $\mathbf P_{\theta\theta}$ is the right (base-axis) rotation error; `nav_msgs/Odometry` expects rotation about the fixed axes of `header.frame_id`, i.e. $\hat{\mathbf R}\mathbf P_{\theta\theta}\hat{\mathbf R}^\top$. Position–orientation cross terms are dropped.
- `compute_linear_velocity_covariance` (`:94-99`): $\hat{\mathbf R}^\top\mathbf P_{vv}\hat{\mathbf R}$ in `base`; treats $\hat{\mathbf R}$ as exact, so the attitude term $[\hat{\mathbf v}_b]_\times\mathbf P_{\theta\theta}[\hat{\mathbf v}_b]_\times^\top$ and the $v$–$\theta$ cross terms are missing.
- `compute_twist_covariance` (`:154-159`): angular block $\sigma_g^2\mathbf I$ with $\sigma_g$ = `noise.gyro_noise`, which `EkfNoise` documents as a density in rad/s/√Hz (`ekf_core.py:97`). The per-sample variance is $\sigma_g^2/\Delta t$, so at 1 kHz the published value is 1000 times too small (yaml value 0.000625: $3.9\times10^{-7}$ published, $3.9\times10^{-4}$ rad²/s² per sample). The gyro-bias uncertainty $\mathbf P_{b_gb_g}$ is omitted.

**Verdict: code differs** (the coordinator's items 2, 3 and 4 hold). These are pre-existing behaviours; the working-tree refactor only moved them out of the node. No $12\times12$ covariance is exported separately.

## 5. Robot model used by the estimator

**Reference.** `02_robot_model/01_forward_kinematics.md` ${}^{B}\mathbf r_i = FK_i^{B}(\mathbf q_j)$; `02_robot_model/02_leg_kinematics_and_inverse_kinematics.md` (foot frame = sphere centre, $r_f$ = 0.02 m, closed-form IK at `inverse_kinematics.py:94-117`).

**Code.** `robot_model/urdf_model.py:80` builds a fixed-base Pinocchio model (no root joint), so `oMf` is in $B$; foot frames `<leg>_foot` (`go2_constants.py:21`) are the sphere centres; `FOOT_RADIUS` 0.02 m (`go2_constants.py:26`). `forward_kinematics.py:48-59` (positions), `:93-105` (foot angular velocity, `LOCAL_WORLD_ALIGNED` = base axes in a fixed-base model). IK (`inverse_kinematics.py:99-121` in the working tree) is used only in `test/test_robot_model.py`.

**Verdict: matches.** The IK line range cited in 02/02 is now `:99-121`. Foot angular velocity (used by the rolling term) has no equation in `02_robot_model/`. `compute_foot_angular_velocities_body` treats a joint missing from `JointState.velocity` as 0 rad/s (`:97`); an empty velocity array silently reduces the rolling term to the base rotation.

## 6. Evaluation, replay and test tools

These modules produce the numbers in REPORT.md and I1 "Results"; they are not in the diagrams. Each item was checked against the code.

- **Angle wrapping.** `evaluation.compute_wrapped_angle` documents $(-\pi, \pi]$ (`evaluation.py:150`) but `(a + π) mod 2π − π` (`:168`) returns $[-\pi, \pi)$. Only the boundary value differs; no metric changes in practice.
- **Attitude error metric.** `compute_error_series` (`evaluation.py:269-276`) reports wrapped differences of ZYX Euler angles, not the rotation error $\mathrm{Log}(\mathbf R_{\mathrm{gt}}^\top\hat{\mathbf R})$ of `00_foundations/01_notation_and_frames.md` "Rotation error". The two agree for small roll and pitch; the Euler difference couples axes at larger tilt and is not frame-invariant. `test/test_ekf_core.py` uses the rotation-vector form (`compute_attitude_errors`, `:103-105`), so tests and Gazebo metrics use different definitions.
- **Alignment.** `compute_aligned_trajectory` (`evaluation.py:206-232`) aligns translation and yaw at one instant (the window start), not by least squares over the trajectory. This is intentional (REPORT.md: "everything after that is drift"), but the metrics then include any error at that instant; a trajectory-wide fit would give smaller and differently defined numbers. State the convention wherever the metrics are compared with other estimators.
- **Stumble cut.** REPORT.md Phase 3 (`:288`) says the window ends before truth height drops below 0.25 m. `evaluation.get_evaluation_window` (`evaluation.py:395-432`) does not do this; `tools/evaluate_run.py` does (`:48` `STUMBLE_HEIGHT_M`, `:116`). Correct as a pipeline, but a caller of the library function alone gets uncut windows.
- **Replay variant initialization.** `bias_experiments.run_replay_variant` builds $\mathbf R_0$ with `compute_rotation_from_quaternion` directly (`bias_experiments.py:205`); `replay.run_replay` and the node fall back to $\mathbf I$ when the quaternion norm is below 0.5 (`replay.py:252`, `state_estimation_node.py:287`). An all-zero quaternion gives NaN in the variant. Similarly `replay.run_replay` builds the orientation measurement without the norm check (`replay.py:284`) that the node applies (`state_estimation_node.py:319-320`).
- **Gap after skipped samples (replay and node alike).** A sample skipped for stale forces returns before `last_time` is updated (`replay.py:238-240`; node `state_estimation_node.py:272-274` before `:294-295`), so the next accepted sample's $\Delta t$ spans the whole gap: one large prediction step if under `MAX_DT`, or the sample is dropped if over 0.1 s, after which the filter resumes from the pre-gap state with no covariance inflation. The replay faithfully reproduces the node; the behaviour itself is item A9.
- **Output convention against `03/03`.** Confirmed: the reference exports OCS2's 36-entry state with world-frame angular velocity; the code publishes `nav_msgs/Odometry` with base-frame twist by default (`config/state_estimation.yaml:21`) and world twist only with `twist_frame: world` (section 4.2).
- **Waypoint follower test tool.** `waypoint_follower.py` holds the start heading and strafes with body-frame forward/lateral commands (module docstring `:6-17`, `compute_body_velocity_command` `:138-174`, heading hold `:177-204`), unlike the unicycle steer-then-drive law of `07_navigation/03_trajectory_follower.md` (lateral speed zero). This is by design (the `unitree_guide_controller` loses control after 50–90° of turning, REPORT.md Phase 3), so it is a documented difference of a test tool, not a defect; waypoint results from it are not comparable with the navigation follower's.

## Where the current code is better than the references

1. **Rolling-foot term.** The target model holds stance anchors fixed (`01_inertial_prediction.md` "Foot anchors"), which leaves a systematic 5–7 % distance under-read on the Go2's 2 cm foot spheres. REPORT.md Task B tested seven hypotheses; only the rolling term (no fitted parameter, $r$ from the URDF) removes it: path-distance error −5.3…−6.9 % → −0.8…+1.0 % offline on 9 runs, +0.4 % and +0.7 % on two live boxes, velocity RMSE better in every walking run (`results/taskB_rolling_variants.csv`, `results/taskB_live_summary.md`). Cost: yaw RMS worse by more than 0.3° in 2 of 10 runs (see A6).
2. **Orientation as a measurement, with a tilt-only option.** The reference has only the full $\mathrm{Log}$ residual, and the running OCS2 filter overwrites the attitude (`implementation/02_ocs2_linear_kf.md`). The code folds the IMU orientation in through the Joseph update, so velocity, position and gyro bias are corrected through their correlations and $\mathbf P$ stays consistent; `imu_tilt` uses a rank-2 Jacobian so the heading stays unobserved, which is right for a real IMU whose yaw drifts. Evidence: `test/test_orientation_source.py` (finite-difference Jacobian, heading invariance, textbook variance, bit-identical `filter` default), REPORT.md Level 2 Phase 2 (`results/level2/orientation_source_replay.md`: roll/pitch RMS 1.12°/1.59° → 0.09°/0.06° with `imu_tilt`).
3. **Contact detection grounded in measurement, with a staleness policy.** The 15 N threshold sits between measured swing (0.5–8 N) and stance (33–100 N) forces (`results/phase1_foot_forces_stats.csv`) and stays valid on μ 0.4, μ 0.2 and bumps (REPORT.md Task C, diagonal agreement ≥ 0.94); the reference's quoted 4 N is the OCS2 configuration. The code also rejects stale or missing forces (`contact.py:91-95`, `state_estimation_node.py:417-427`), which neither the target file nor the current diagram has.
4. **No-contact handling that also stops velocity drift.** The reference "holds position and anchors" but says nothing about velocity, which integrates the accelerometer bias without any stance foot. The code rebuilds the state (zero velocity, IMU attitude) every sample; OCS2 stands up from this estimate, so the drift matters with `FromOdomTopic` (REPORT.md Phase 4; `test/test_replay.py::test_no_contact_hold_stops_drift_without_stance`).
5. **Numerically careful covariance handling.** Joseph form for every update, explicit symmetrization after prediction and injection (`ekf_core.py:611, 935`), SVD re-orthonormalization of $\mathbf R$ (`:282-286`), one generic update path reused by the kinematic and orientation measurements (`:1107-1112`). $\mathbf F$ and $\mathbf H$ agree with finite differences to $1.6\times10^{-6}$ and $1.5\times10^{-7}$ (this review's check).
6. **Output frames that match both consumers, verified live.** `twist_frame` gives REP 105 base twist or the world twist OCS2's `FromOdomTopic` assumes, with the velocity covariance rotated to match (`odometry_output.py:94-99`). REPORT.md Phase 5: each mode matches truth in its own frame (0.031 m/s base, 0.043 m/s world) over a 45° turn.
7. **Tuned and cross-validated noise.** 2-fold cross-validation after a rejected overfit round (REPORT.md Phase 4, `results/phase4_before_after.md`); the reference gives no values.
8. **Latency control.** `sensor_qos_depth` cut `/odom` latency from 30–57 ms to 3–4 ms p50 in the OCS2 loop and gave the first completed closed-loop squares (2 of 6, `results/level2/closed_loop/closed_loop_summary.md`); the reference does not consider transport latency.

## What can be improved

### (a) Code changes

**A1. Use every IMU sample (high).**
- Issue: samples with $\Delta t \le 0$ are dropped (`state_estimation_node.py:294-297`); REPORT.md Task B H4 / Task D found 21–23 % of IMU messages repeat the previous stamp, so about a quarter of the data is discarded. `imu_decimation` (`:276-278`) drops samples instead of integrating them, which REPORT.md links to aliasing of the OCS2 gait vibration (worse yaw and roll/pitch at decimation 2).
- Why: lost information and aliasing; also the reason the tuned set is "sensitive to dropped samples".
- Change: rebuild a 1 kHz time base for duplicate stamps, and accumulate (pre-integrate or average) the skipped samples when decimating.
- Risk/effort: low risk, small change in the node and `replay.py`.
- Verify: offline replay of the Phase 3 and OCS2 bags (yaw RMS, roll/pitch RMS), then one live box; REPORT.md already measured yaw RMS 0.47° → 0.39° with the rebuilt time base plus the rolling term.

**A2. Fix the published covariances (medium; high if any consumer reads them).**
- Issue: twist angular variance uses a density as a per-sample variance (1000× too small at 1 kHz) and omits $\mathbf P_{b_gb_g}$ (`odometry_output.py:156`); pose orientation block is in base axes and drops cross terms (`:122-124`); base-frame velocity covariance omits attitude uncertainty (`:99`).
- Why: anything that weights this odometry (a future fusion, elevation mapping, `robot_localization`) would be overconfident or use the wrong axes.
- Change: angular block $\sigma_g^2/\Delta t\,\mathbf I + \mathbf P_{b_gb_g}$ (rotated by $\hat{\mathbf R}$ in `world`); orientation block $\hat{\mathbf R}\mathbf P_{\theta\theta}\hat{\mathbf R}^\top$ with the $\mathbf P_{p\theta}\hat{\mathbf R}^\top$ cross terms; base velocity covariance from the Jacobian of $\hat{\mathbf R}^\top\hat{\mathbf v}$ with respect to $(\delta\mathbf v, \delta\boldsymbol\theta)$.
- Risk/effort: low; ROS-independent functions with existing tests.
- Verify: extend `test/test_odometry_output.py` with a Monte Carlo check of each block; no consumer behaviour changes today (`FromOdomTopic` ignores covariance).

**A3. Keep the height in the no-contact rebuild (medium).**
- Issue: `get_reinitialized_state` puts the feet at world $z = 0$ (`ekf_core.py:483-491`, via `:420-422`).
- Why: on steps or the multi-terrain world a lift or fall resets $z$ by the terrain height; elevation mapping and the planner would see a jump.
- Change: keep $\hat z$ (or the last stance-foot heights) and rebuild only velocity and attitude; or set the feet to the mean height of the last stance anchors.
- Risk/effort: low.
- Verify: unit test that starts the hold at $z \ne 0$; replay a bag with a stand-up on a raised slab.

**A4. Check joint-state freshness and alignment (medium).**
- Issue: only the forces have a staleness check; FK uses the latest joint state however old (`state_estimation_node.py:211-212, 283`), and its stamp is never compared with the IMU stamp.
- Why: if `/joint_states` stops, the filter keeps correcting with frozen kinematics and reports a confident, wrong state.
- Change: store the joint-state stamp and apply the same timeout and fallback as the forces.
- Risk/effort: low.
- Verify: unit test of the policy; replay with joint messages removed.

**A5. Slip gating on the stance-foot residual (medium).**
- Issue: no slip handling (`02_contact_and_kinematic_correction.md` slip test; I1 "None").
- Why: REPORT.md Task C: distance error −8.4 % (μ 0.4) and −10.2 % (μ 0.2) against −6.1 % on flat ground (rolling term off), from 7–8 % true slip.
- Change: per-foot Mahalanobis test on the 3-D kinematic residual using the existing $\mathbf S$ blocks; inflate $\sigma_{st}$ or drop the foot's measurement when $D_i^2$ exceeds a $\chi^2_3$ bound.
- Risk/effort: medium (threshold tuning; false rejections at touchdown).
- Verify: replay the Task C bags with the current config (rolling on), compare distance and velocity RMSE.

**A6. Put the rolling term into the covariance (medium).**
- Issue: the shift changes only the nominal anchors (`ekf_core.py:744-747`); the filter still believes the stance foot is fixed.
- Why: REPORT.md Task B: yaw RMS worse by more than 0.3° in 2 of 10 runs (box_roll_live_1: 0.93° → 3.01° offline).
- Change: add the Jacobian of $\hat{\mathbf R}\mathbf v_{c,i}\Delta t$ with respect to $\delta\boldsymbol\theta$ and $\delta\mathbf b_g$ to $\mathbf F$, and the joint-rate and gyro noise mapped through it to $\mathbf Q_{d_i}$; replace the flat-ground normal with the terrain normal when one is available.
- Risk/effort: medium (derivation plus tuning).
- Verify: the Task B offline set (distance must stay within ±1 %, yaw RMS on box_2 and box_roll_live_1 must improve), then live.

**A7. Robust $\mathrm{Log}$ near $\pi$ (low).**
- Issue: `compute_so3_log` (`ekf_core.py:253-259`).
- Change: for $\theta$ near $\pi$, take the axis from the eigenvector of $\mathbf R$ for eigenvalue 1 (as the comment at `:250` says).
- Risk/effort: low. Verify: extend `test_so3_log_inverts_exp` to angles up to $\pi$.

**A8. Contact flags out (low; medium if the MPC should use measured contact).**
- Issue: the diagram and `03/03` send $\mathbf c_{\mathrm{meas}}$ / $\mathrm{mode}_{\mathrm{meas}}$ to the MPC; the node publishes nothing.
- Change: publish the flags (e.g. a small message per IMU sample or at the output rate).
- Risk/effort: low. Verify: topic echo in a headless run.

**A9. Numerical hygiene (low).**
- `compute_kalman_gain` uses `np.linalg.inv` (`:869`); use `np.linalg.solve(S, H P).T`.
- The swing variance ratio $2.6\times10^{10}$ puts 10 m² next to $10^{-9}$ m² in $\mathbf P$; a $\sigma_{sw}$ of about 1 m/√s, or excluding swing feet and re-anchoring at touchdown as `02/02` specifies, would keep the same behaviour with better conditioning.
- No reset Jacobian $\mathbf G$ (`:928-935`); add $\mathbf G = \mathbf I - [\tfrac12\delta\hat{\boldsymbol\theta}]_\times$ on the rotation block (`00_foundations/04_estimation_basics.md`).
- A gap above `MAX_DT` (`state_estimation_node.py:79, 296`), including one created by stale-force skips that leave `last_imu_time` unchanged (`:272-274`), resumes from the old state with no covariance inflation; inflate $\mathbf P$ by the gap (or re-initialize) instead.
- Verify each with the existing tests plus a finite-difference test for $\mathbf F$ and $\mathbf H$ (none exists today).

**A10. Defaults and constants (low).**
- `EkfNoise` defaults (`ekf_core.py:118-133`) are the untuned values; the node uses them when started without the yaml. `DEFAULT_ROLLING_FOOT_RADIUS` is 0 (`state_estimation_node.py:96`) while yaml and launch use 0.02. The yaml comment "init_gyro_bias ... tuned (was 0.3)" (`config/state_estimation.yaml:59`) disagrees with the code default 0.01.
- Gravity 9.81 (`ekf_core.py:47`) against Gazebo's 9.8; make it a parameter.
- Measurement noise constant $\sigma_{kin}$ (`:965`); on hardware add $\mathbf J_{j,i}\boldsymbol\Sigma_q\mathbf J_{j,i}^\top$.

**A11. Evaluation consistency (low).**
- Issue: Euler-difference attitude metric, single-instant alignment, docstring range, stumble cut outside the library, missing quaternion-norm checks in `bias_experiments.py:205` and `replay.py:284` (section 6).
- Why: metrics are the evidence for every claim in REPORT.md and I1; tests and Gazebo runs use different attitude-error definitions.
- Change: report $\mathrm{Log}(\mathbf R_{\mathrm{gt}}^\top\hat{\mathbf R})$ (keep yaw as a separate column), move the stumble cut into `get_evaluation_window` or document it there, fix the docstring to $[-\pi, \pi)$, add the norm checks.
- Risk/effort: low; changes reported numbers slightly, so rerun `tools/summarize_results.py` and note the change in REPORT.md.
- Verify: unit tests for the metric at large tilt; replay one bag before and after.

### (b) Diagram changes

**B1. Fix implementation-status colours (high).**
- Issue: implemented blocks coloured proposed ("Compensate IMU Biases", "Compute World Acceleration", "Integrate Velocity & Position", "Propagate Contact Anchors", "Propagate Bias Random Walk", "Compute Innovation Covariance"); blocks coloured implemented that are not ("Update Covariance (Joseph) & Reset": no reset; "Convert Orientation & Rates | ZYX Euler angles": code outputs a quaternion; "Assemble Rigid-Body State" in the main diagram; "Export Covariance" $\boldsymbol\Sigma_b \in \mathbb R^{12\times12}$).
- Why: readers (and DATA_DICTIONARY's status column) are told the wrong thing about what exists.
- Change: recolour; for half-implemented blocks split the label (e.g. "Joseph update" implemented, "reset" proposed).
- Risk/effort: low. Verify: regenerate DATA_DICTIONARY and check its status column against section 2–4 above.

**B2. Draw what the code does (medium).**
- Add a "Rolling-Foot Shift" block (inputs: joint velocities, gyro, $\hat{\mathbf b}_g$, $\hat{\mathbf R}$, contacts, $r$; output: shifted anchors) before Inertial Prediction; restore the staleness check on contact detection.
- Add edges: `Device Orientation → Contact & Kinematic Correction` (main), `Base-Relative Foot Positions → Initialize Filter`, `Measured Contacts → Propagate Covariance`.
- Move "Update Orientation from IMU" after the kinematic update (fed by $\mathbf X'$, not $\mathbf X^-$); show "Reinitialize Without Contact" as a bypass of prediction and correction.
- Show the actual output route: `Odometry` (twist `world`) on `/odom` → OCS2 `FromOdomTopic`.
- Risk/effort: low to medium (generator inputs).

**B3. Make types and sizes consistent with the code and with each other (low).**
- Joint measurements: `sensor_msgs/msg/JointState`; device orientation: one type everywhere (it is a field of `sensor_msgs/msg/Imu`); measured contacts: `numpy.ndarray` (bool, 4); IMU angular velocity in the output diagram: not `ocs2::legged_robot::vector3_t`.
- Foot positions are $4\times3$ but foot velocities and world foot velocities are $3\times4$; $\mathbf r$ and $\mathbf R_{\mathrm{KF}}$ are sized $n$ while $\mathbf H$ and $\mathbf S$ are sized 12.
- Notation: $\mathrm{Exp}(\boldsymbol\omega_B\Delta t)$ instead of $\mathrm{Exp}([\boldsymbol\omega_B\Delta t]_\times)$.

**B4. Resynchronize the copies and the data dictionary (medium).**
- Issue: the NMPC `docs/diagrams/.../State_Estimation` copy is two commits behind (synced from `9c4ee51`); DATA_DICTIONARY shows superseded subtitles.
- Change: re-run the sync and `tools/diagram_gen/datadict.py` after B1–B3.
- Verify: `cmp` of all eight files; subtitles in DATA_DICTIONARY equal the drawio labels.

### (c) Equation-reference changes

**C1. Add the rolling-foot term to the target design (high).**
- Issue: `01_inertial_prediction.md` "Foot anchors" holds $\mathbf d_{i,k+1} = \mathbf d_{i,k}$; the term exists only in I1.
- Why: it is the largest accuracy gain measured (better item 1) and applies to every point-foot robot whose kinematics end at a sphere centre.
- Change: a subsection "Rolling contact" in 01 (velocity of the sphere centre, the nominal shift, and the proposed covariance treatment of A6), with the flat-ground assumption stated.
- Verify: equations cross-checked with `robot_model/rolling_contact.py:50-54` and `test/test_robot_model.py::test_rolling_centre_velocity_for_pure_pitch`.

**C2. Update the correction file to match the implemented choices (medium).**
- Orientation: add the tilt-only residual and Jacobian, the default (off), and the sequential order (`02_contact_and_kinematic_correction.md` "Orientation measurement").
- Contact: add the staleness rule and both fallbacks, and that the magnitude is used.
- Flight: replace "hold position and anchors" with the decision actually wanted (the code's rebuild, ideally with A3), and say what happens to velocity.
- Swing feet: state that measuring all four feet with a large swing noise is the implemented equivalent of stance-only stacking plus touchdown re-anchoring.

**C3. Correct the stated swing-noise range (low).**
- `01_inertial_prediction.md` "in practice $10^{2}$ to $10^{6}$ times larger"; the implementation uses $2.6\times10^{10}$ in variance. Either widen the range or recommend the smaller $\sigma_{sw}$ of A9.

**C4. Specify the output covariance (medium).**
- `03_odometry_fusion_and_output.md` has no covariance equations. Add: the fixed-axis orientation block $\hat{\mathbf R}\mathbf P_{\theta\theta}\hat{\mathbf R}^\top$, the twist blocks per frame, the density-to-variance conversion $\sigma_g^2/\Delta t$, and the $b_g$ term. Note that the implemented output is `nav_msgs/Odometry` consumed by `FromOdomTopic`, not $\mathbf x_{\mathrm{rbd}}$.

**C5. Refresh I1 after the working tree is committed (medium, low effort).**
- I1's `ekf_core.py` and `state_estimation_node.py` line numbers match HEAD `f408045` (e.g. initialization `:409-411`, gain `:858`, rolling call `:306-310`) but are 5–13 lines off in the working tree (now `:420-422`, `:869`, `:311-315`). The process-noise remark "no $\mathbf G$" should add that for isotropic noise this loses only discretization cross terms (section 2.3). The Task C numbers in "Results" (−6.1/−8.4/−10.2 %) were taken with the rolling term off; label them so.
- `02_robot_model/02_leg_kinematics_and_inverse_kinematics.md` cites `inverse_kinematics.py:94-117`; now `:99-121`.

**C6. Simulation constants and noise (low).**
- Gravity: `01_sensors/01_imu_model.md` and `00_foundations/01_notation_and_frames.md` use 9.81 m/s²; Gazebo runs 9.8.
- Noise: the tuned densities (`config/state_estimation.yaml:44-48`) are about 100× (gyro, 0.000625 against $6.3\times10^{-6}$ rad/s/√Hz) and 12× (accelerometer, 0.00625 against $5.4\times10^{-4}$ m/s²/√Hz) the Gazebo-equivalent values in `01_imu_model.md` Step 5, and bias random walks are set although the simulated bias is constant. Add a note that the tuned values absorb model error (rolling, slip, dropped samples) and are not sensor densities.
- Bias observability: state in 01 that $b_{a,x}$, $b_{a,y}$ cannot be told apart from roll and pitch (the observed 0.4–0.6° offset equals the simulated 0.1 m/s² bias, docs/overview.md "Results in simulation") and that $b_{g,z}$ is unobservable with `orientation_source: filter`.

## Open questions for the owner

1. Is the node meant to keep publishing `nav_msgs/Odometry` for `FromOdomTopic`, or should it (or a C++ `StateEstimateBase` port) produce $\mathbf x_{\mathrm{rbd}}$ and contact flags as the diagrams draw? This decides whether B1/B2 recolour the assembly block or A8 implements it.
2. Does any consumer read the odometry covariance today (elevation mapping, a future fusion)? If none, A2 drops to low priority.
3. Should the rolling term become part of the target design (C1), and on which terrain normal should it rely once the elevation map is available?
4. Which `orientation_source` is intended on hardware, where the IMU attitude comes from the onboard filter with time-correlated errors?
5. On the real Go2, the foot force is a raw `int16` (`01/02`, DATA_DICTIONARY `ff`); what threshold and units should replace 15 N, and is the IMU lever arm still zero?
6. Is the no-contact rebuild the wanted behaviour on terrain (A3), or should it hold the height?
7. Which diagram copy is authoritative for the NMPC repository, and should the sync be automatic?
8. Will the working-tree refactor be committed as is? The I1 line references (C5) depend on it.

Not determined here: whether DART's contact model makes the "feet at $z = 0$" assumption harmless in the multi-terrain world (no run was made), and whether elevation mapping in the running pipeline reads the odometry covariance (not checked).
