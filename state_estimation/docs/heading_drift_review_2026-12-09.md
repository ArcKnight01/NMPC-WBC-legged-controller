# State estimation: heading (yaw) drift review

**Correction (2026-12-09, later the same day): the cause in §3.2 and §5 is wrong; see [§9](#9-correction-the-cause-is-the-unlumped-imu_link-follow-up-2026-12-09).** The chatter did not appear with the 2026-12-07 sim merge. It comes from `<disableFixedJointLumping>` on `imu_joint` in Legubiao's `go2_description/xacro/gazebo.xacro`, present since the tree was vendored (2026-11-30). The 2026-12-06 bags fail the corrected chatter check too; the §3.2 table used a metric (median 1 ms half-jump) that misses the pattern.

**Status (2026-12-09): for review.** This review diagnoses the heading drift. No filter code has been changed. The fixes in §6 are proposals, and the decisions in §7 belong to the reviewer. The first fix is in the simulator, not the filter. Equation references are given by section ID (`03.01`, `03.02`, ...) and resolve under [`EECE555x_Project_Diagrams/equations_reference/`](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/tree/main/equations_reference). Audit findings (`H2`, `M3`, ...) refer to [`state_estimation_code_audit_2026-12-09.md`](state_estimation_code_audit_2026-12-09.md) §7.

## 1. Summary

The estimated heading of our MPC-WBC controller implementation diverges from the exact ground truth during walking: −35° after 40 s, −76° after 60 s and −80° after 80 s (bag `go2_sim_test_custom_planner_20261209_154937`). Roll and pitch stay within a few degrees.

The leading cause is in the simulated gyroscope, not in the filter equations.

- **Chatter at the Nyquist rate.** In every bag recorded since the 2026-12-07 sim merge, the gyro z channel of `/imu_sensor_broadcaster/imu` alternates sign on every 1 ms sample. The amplitude is about $\pm 1.3$ to $\pm 2.0$ rad/s, which is 500 Hz, the Nyquist frequency of the 1 kHz IMU. The chatter is present while the robot stands still and the true yaw rate is zero. The x and y channels do not show it.
- **Sensitivity to sample selection.** Over the full 1 kHz stream the alternation nearly cancels in the integral. Any process that keeps a subset of the samples aliases it into a slowly varying apparent yaw rate. Such processes include:
  - the estimator's decimation (L3);
  - executor drops under load (L8);
  - the lossy bag recording.
- **How small an imbalance is enough.** Because the chatter amplitude is about seven times the true yaw-rate rms (0.3 rad/s), a 1 % imbalance between kept positive and negative samples gives a false rate of about 0.02 rad/s, about 1.1°/s.
- **The filter has no defence.** Yaw is unobservable from legs and gravity (03.01 "State"). Nothing in the filter can reject this error, and the overconfident yaw covariance (H2) hides it.

The filter weaknesses already in the audit amplify the problem and must still be fixed, but they are secondary. Those findings are:

- the missing error reset (M3);
- the unconditioned four-foot kinematic update (M5);
- the no-contact rebuild (M6);
- decimation by discard (L3).

```mermaid
flowchart LR
    phys[Gazebo: 500 Hz yaw chatter on imu_link] --> imu[IMU 1 kHz, gyro z ±2 rad/s alternation]
    imu --> sel[sample selection: decimation L3, executor drops L8]
    sel --> alias[aliased false yaw rate]
    alias --> prop[gyro ZOH propagation 03.01]
    prop --> yaw[yaw error integrates]
    kin[kinematic innovations, slip M5] --> bias[gyro-bias and yaw corrections]
    bias --> yaw
    yaw --> cov[overconfident P_yaw H2]
```

## 2. What the filter does with the gyroscope (first principles)

The nominal attitude propagation of 03.01 "Nominal propagation" holds the bias-compensated gyro rate constant over the step (zero-order hold):

$$
\hat{\mathbf R}_{k+1} = \hat{\mathbf R}_k \operatorname{Exp}\!\big((\tilde{\boldsymbol\omega}_k - \hat{\mathbf b}_{g,k})\,\Delta t_k\big),
\qquad
\Delta\psi \approx \sum_k (\tilde\omega_{z,k} - \hat b_{g,z,k})\,\Delta t_k \quad\text{(level body)}.
$$

The IMU model of 01.01 Step 2 assumes that the measurement is the true rate plus white noise and a slowly varying bias:

$$
\tilde{\boldsymbol\omega} = \boldsymbol\omega + \mathbf b_g + \mathbf n_g, \qquad \mathbf n_g \sim \mathcal N(\mathbf 0, \sigma_g^2/\Delta t\,\mathbf I).
$$

The observed signal is not of this form. It contains a deterministic tone at the Nyquist frequency:

$$
\tilde\omega_{z,k} \approx \omega_{z}(t_k) + c + A\,(-1)^k, \qquad A \approx 1.3\text{–}2.0\ \text{rad/s},
$$

The offset $c$ and the amplitude $A$ vary slowly, and the measured alternation is asymmetric, for example $+1.8$ and $-2.3$. Summed over every sample with $\Delta t = 1$ ms, the tone contributes at most $A\,\Delta t$, about 2 mrad, in total. Summed over a subset $\mathcal K$ of the samples, it contributes

$$
\Delta\psi_{\text{alias}} = A \sum_{k\in\mathcal K} (-1)^k\,\Delta t_k ,
$$

and this sum grows without bound whenever the kept samples, weighted by their hold time $\Delta t_k$, favour one parity. Holding a sample over a gap weights it by the gap length, which is exactly what both decimation and dropped messages do. The white-noise assumption behind $\mathbf Q$ (03.01 "Covariance propagation", 01.01 Step 3) is therefore violated. The filter believes the gyro error grows like $\sigma_g\sqrt{t}$, which is a few tenths of a degree, while the actual error grows like $A\,\epsilon\,t$ for a parity imbalance $\epsilon$.

Yaw is not corrected by any measurement. In the error-state model of 03.01 and 03.02, the kinematic residual (`eq:se-foot-measurement`) depends on yaw only through the relative foot positions, and gravity fixes roll and pitch only. The yaw error and the yaw component of the gyro bias are therefore at best weakly observable. A false rate enters the yaw estimate directly and is not removed.

## 3. Evidence

### 3.1 The gyro z channel chatters at 500 Hz; x and y do not

Bag `..._20261209_154937`, IMU messages with unique stamps. The table gives the median half-jump $\tfrac12\lvert\tilde\omega_{k+1}-\tilde\omega_k\rvert$ over 1 ms steps for each 20 s window:

| Channel | 0 s | 20 s | 40 s | 60 s | 80 s | 100 s | 120 s | 140 s | 160 s |
|---|---|---|---|---|---|---|---|---|---|
| $\tilde\omega_x$ (rad/s) | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.01 | 0.00 | 0.00 |
| $\tilde\omega_y$ (rad/s) | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| $\tilde\omega_z$ (rad/s) | 1.33 | 1.39 | 1.59 | 2.04 | 1.26 | 1.40 | 1.81 | 1.32 | 0.74 |

A raw sequence at $t_0 + 60$ s, in rad/s, each value appearing twice because of duplicate messages:

`1.73 1.73 −2.44 −2.44 1.76 1.76 −2.41 −2.41 1.79 1.79 −2.38 −2.38 …`

Comparison against the exact ground-truth body rate (30–150 s, ground truth interpolated to IMU stamps):

| | $x$ | $y$ | $z$ |
|---|---|---|---|
| IMU rms (rad/s) | 0.44 | 0.25 | **1.90** |
| ground-truth rms (rad/s) | 0.42 | 0.24 | 0.31 |
| IMU − ground truth, rms (rad/s) | 0.07 | 0.04 | **1.88** |

- **Standing still.** In the first 3 s the ground-truth yaw rate is zero (median $\lvert\omega_z\rvert = 0.000$), but the gyro z half-jump is already 1.35 rad/s. The chatter does not come from walking.
- **The reported attitude.** The IMU orientation's yaw also shows a 1 ms second difference of about 2.3 mrad, which matches $A\,\Delta t$. In the legacy noise mode the orientation is the true Gazebo orientation (01.01 Step 6). The chatter is therefore most likely a real period-2 oscillation of `imu_link` in the physics. A defect in the sensor's rate output alone would not appear in the orientation. This has not been confirmed (§7, D1).
- **Joints.** Joint velocities show no comparable chatter: the half-jump is 0.01 rad/s.

### 3.2 It appeared with the 2026-12-07 sim merge

Median gyro half-jump over 1 ms steps (rad/s):

| Bag | Date | $x$ | $y$ | $z$ |
|---|---|---|---|---|
| `loop_bag_hybrid_hybrid_20261206_172741` | before merge | 0.00 | 0.00 | 0.00 |
| `go2_rough_trot_cupy_height_estimated_odom_custom_20261206_185350` | before merge | 0.00 | 0.00 | 0.00 |
| `go2_rough_trot_gt_height_estimated_odom_custom_20261208_135507` | after merge (EventsExecutor) | 0.00 | 0.00 | 0.88 |
| `go2_sim_test_custom_planner_20261209_154937` | after merge (bounded executor) | 0.00 | 0.00 | 1.3–2.0 |

The sim merge is traversability `48df81c` (2026-12-07 16:00). The surrounding commits are:

- `2756fef`: VN-100 noise;
- `4eb12aa`, `a1c31d3`: Go2 OCS2 speed, 0.5 s trot cycle;
- `3582722` "broken";
- `d8d6255` "partial-fix";
- `4c48266`: `IMU_NOISE` argument, default `legacy`.

What has and has not changed in the IMU path:

- **Noise settings.** The Go2 xacro now has a legacy gyro noise of $2\times10^{-4}$ rad/s and a VN-100 noise of $3.3\times10^{-3}$ rad/s. Both are three orders of magnitude below the chatter, so the noise settings are not the source.
- **Hardware plugin.** `gz_quadruped_hardware` has no source change between `48df81c^1` and `HEAD`.
- **The rest of the merge.** The merge brought world, launch, navigation and controller changes, and one of them excites the oscillation. The specific change is not yet isolated (§6.1).

This is also the first concrete link between the sim merge and the "shaking" issue listed in the roadmap.

### 3.3 Which samples are kept decides the heading

The gyro z signal from the bag was integrated with a zero-order hold over different sample subsets (30–150 s; true yaw change +219°). The estimator was not involved:

| Samples kept | Integrated yaw change | Error |
|---|---|---|
| all recorded (bag is lossy: 58 % 1 ms, 27 % 2 ms, 15 % ≥ 3 ms gaps) | +230° | +11° |
| every second sample, even | +260° | +41° |
| every second sample, odd | +213° | −6° |
| every third sample | +305° | +86° |

The only difference between rows is which samples survive. The live node processes 304 Hz out of 1 kHz, with 33 % of its gaps at 4 ms or more, a p99 of 11 ms and a maximum of 68 ms. Its sample set is decided by load, so the heading error is effectively random from run to run and grows linearly with time.

### 3.4 Offline replays of the estimator agree

The bag was replayed through the estimator. The table gives the yaw error from walking start, in degrees:

| Source | 10 s | 20 s | 40 s | 60 s | 80 s | 100 s |
|---|---|---|---|---|---|---|
| Live node | +1 | −11 | −35 | −76 | −80 | −68 |
| Replay, node configuration (decimation 2) | +8 | +11 | −4 | −7 | −4 | +20 |
| Replay, `imu_decimation = 1` | −0 | −0 | −25 | −83 | −85 | −70 |
| Replay, `foot_stance_walk = 0.01` | −4 | +0 | −12 | +1 | +6 | +21 |
| Replay, gyro bias frozen | −7 | −5 | −22 | −12 | −9 | +5 |
| Replay, `kinematics_noise = 0.05` | −3 | +1 | −11 | +1 | +8 | +21 |
| Gyro-only integration of bag IMU | −22 | −12 | +17 | +16 | +5 | +5 |

- **The live result can be reproduced.** Changing the decimation alone reproduces the live −83°. Before the chatter was found, this extreme sensitivity to the processed sample set was the puzzle. §3.3 explains it.
- **Parameter variants cannot be ranked on this run.** The noise and bias variants all stay within about 25°, but tuning on this run would fit the aliasing pattern, not the filter. While the input is aliased, a stance-noise or kinematic-noise change cannot be judged from one bag.
- **Freezing the gyro bias helps partially.** This is consistent with kinematic innovations moving $\hat b_{g,z}$, which is weakly observable, in response to a false rate. It is a secondary effect (§4.2).

### 3.5 Before the chatter existed

The archived traversability handoff [`terrain_waypoint_comparison.handoff.md`](https://gitlab.com/eece5554_rsn_project/traversability/-/blob/devel/docs/handoffs/archive/terrain_waypoint_comparison.handoff.md) recorded the pre-merge drift.

- **Flat ground (§4.3 A2).** The yaw error was +0.34 rad live against −0.06 rad in replay.
- **Stumbles.** The replay also lost yaw during stumbles.
- **Load (A3).** Live processing dropped to 417–440 Hz.
- **`sensor_qos_depth: 10` (§5).** This reduced the maximum yaw error to 0.06–0.19 rad, against 0.20–1.15 rad before. It was marked "Do not promote".

Those errors are an order of magnitude smaller than today's. They are the floor that the filter-side issues of §4 produce on a clean gyro.

## 4. Filter-side contributors (audit cross-reference)

These are real, already in the audit, and remain after the simulator is fixed.

### 4.1 Overconfident yaw covariance (H2)

$\mathbf P_{\theta_z\theta_z}$ reports 0.6–2° of standard deviation against 15–45° of error. A filter linearised at a changing estimate acquires spurious information along unobservable directions. The usual remedies are the observability-constrained or invariant EKF formulations. Because the covariance is wrong, no gate keyed on $\mathbf P$ can catch the drift. These gates include:

- the NIS of 03.04 `eq:se-normalized-innovation`;
- the chi-square gates;
- covariance intersection in 03.03.

### 4.2 Kinematic innovations reach yaw and the gyro bias (M5)

All four feet are measured with the residual of `eq:se-foot-measurement`. Swing feet are softened only by $\sigma_{\mathrm{sw}}$, and contact comes from a raw force threshold, without the slip test or confidence of 03.02 "Contact detection".

A slipping stance foot produces a residual that the gain `eq:se-kalman-gain` distributes over every correlated state. Those states include $\delta\theta_z$ and $\delta b_{g,z}$, through the cross-covariance built up during propagation. This is the mechanism recorded in A2 for stumbles.

### 4.3 No error reset (M3)

After each correction 03.02 "Kalman correction" calls for the reset

$$
\mathbf P^{+} \leftarrow \mathbf G\,\mathbf P^{+}\mathbf G^\top, \qquad \mathbf G = \operatorname{blkdiag}\!\big(\mathbf I - \tfrac12[\delta\boldsymbol\theta]_\times,\ \mathbf I,\dots\big).
$$

The reset is applied only in the covariance-intersection branch. Without it, the attitude block is expressed about the pre-correction attitude, a small, systematic inconsistency that adds up over thousands of updates. The proposed stubs from NMPC `0553df4` (`apply_error_reset` and the reset Jacobian) were written and never wired. They were not reverted by the sim merge. NMPC `40baad9` "broken" only touched the gait commands.

### 4.4 Decimation by discard and variable step (L3, L8)

`imu_decimation: 2` counts received messages, so the kept parity depends on the drops. Discarding samples is harmless for a white-noise gyro and harmful for one with Nyquist content (§2). Since `91778f6` the bounded executor drops samples under overload instead of queuing them. $\mathbf F(\Delta t)$ and $\mathbf Q(\Delta t)$ use the true step, so the covariance is consistent with the hold, but the hold itself is the aliasing mechanism. Every foot-force message is duplicated, so the four feet arrive at 2 kHz each, and this costs executor time.

### 4.5 No-contact rebuild (M6)

When no foot is in contact, the state is rebuilt with the initial covariance. This resets $\mathbf P$, including the yaw block, to a confident value after drift, and it compounds H2.

## 5. History: was a fix started and undone?

No estimator fix was reverted. The commit history shows:

| When | Where | What | Effect on yaw |
|---|---|---|---|
| ≤ 2026-12-06 | traversability archive handoff A2/A3, §5 | yaw drift on a clean gyro; `sensor_qos_depth: 10` experiment | experiment only, "Do not promote" |
| ≤ 2026-12-06 | NMPC `0553df4` | proposed `apply_error_reset`, reset Jacobian, covariance (M3) | stubs, never wired |
| 2026-12-07 | traversability `2756fef`, `48df81c`, `3582722`, `d8d6255`, `4c48266` | VN-100 IMU noise, sim merge, gait and speed changes | **the 500 Hz gyro z chatter appears from here** |
| 2026-12-07 | NMPC `40baad9` "broken" | gait commands only | none |
| 2026-12-09 | NMPC handoff `go2_estimation_and_integration_call_handoff_2026-12-09.md` | flags the missing covariance reset and the absence of an absolute heading source | analysis only |
| 2026-12-09 | NMPC handoff `state_estimation_filter_restoration_2026-12-09.md` | asks to identify the known-good filter revision and restore a verified regression | not started; this review shows the regression is in the simulated input, not the filter code |
| 2026-12-09 | NMPC `91778f6` | bounded executor (memory fix) | does not cause the drift (it is in the 2026-12-08 EventsExecutor bag); changes which samples are kept (L8) |

Other references:

- traversability `docs/audits/go2_sensor_state_estimation.audit.md`: the IMU orientation leaks ground-truth yaw to the Legubiao quadruped_ros2_control baseline in the legacy mode.
- traversability `src/traversability_gazebo/docs/simulated_imu_and_go2_specs_2026-12-07.md`.
- traversability `docs/audits/AUDIT.md` (Source CX-wbc; open rows in `state_estimation/docs/state_estimation.audit.md`).
- [`state_estimation_math_and_sensor_fusion_review_2026-12-09.md`](../../docs/handoffs/state_estimation_math_and_sensor_fusion_review_2026-12-09.md).
- [`inertial_prediction.md`](inertial_prediction.md) (unobservable states).
- [`state_estimation_reference_math_2026-12-09.md`](state_estimation_reference_math_2026-12-09.md) §5 (design decisions).

## 6. Suggested fixes, in order

### 6.1 Remove the chatter at its source (simulator; no filter change)

1. **Stationary test.** Spawn the Go2 on the flat world with the controllers inactive, then active in stand. Record the raw Gazebo topic `imu` (`gz topic -e -t imu`) and `/imu_sensor_broadcaster/imu`. This separates the physics from the ros2_control broadcaster.
2. **Bisect on the stationary test.** Build `premerge-bd487b0` (the worktree already exists) and rerun the same test. Then apply the merge's changes in groups: world and physics settings (`max_step_size`, solver, contact parameters, friction $\mu$ and torsional friction), robot description and inertias, gains and the gait change.
3. **Fix the cause.** A period-2 oscillation at the physics step is the signature of an explicit integration instability. Its usual causes are a stiff contact or joint gain against a small link inertia, or a light `imu_link` attached with a fixed joint that is not lumped. The remedy depends on the cause.
4. **Add a regression check.** Add a test, or an analysis script, that fails when the median 1 ms half-jump of any gyro channel exceeds, for example, 0.05 rad/s while the robot stands. Run it on every sim bag.

### 6.2 Make the estimator robust to sample loss (filter changes; need approval)

These change approved math and follow the five-pass workflow.

1. **Integrate every IMU sample.** Integrate every sample between estimator ticks (pre-integration, 03.01 "Nominal propagation" applied per sample) instead of discarding by count (L3). Decimation then reduces only the correction rate, not the inertial input.
2. **Stamp-based tick selection.** Select ticks by stamp (for example, every 2 ms of sensor time) instead of by received-message count, so drops do not change the kept parity.
3. **Optional low-pass filter.** A 2-tap average or a low-pass with its cutoff well below 500 Hz can be added before propagation, as a documented sensor model in 01.01. It is a fallback only, because the simulator fix is the real cure.
4. **Reduce executor load.** Deduplicate foot-force messages, or subscribe at a lower depth, so that fewer IMU samples are dropped (L8).

### 6.3 Filter consistency (audit items)

1. **Wire the error reset (M3).** Wire `apply_error_reset` and $\mathbf G$ after every correction (03.02 "Kalman correction").
2. **Condition the kinematic update on stance and slip (M5).** Use stance-only updates with the slip test and per-foot confidence of 03.02 "Contact detection", re-anchor feet explicitly at touchdown, and propagate the foot covariance through the leg Jacobian instead of a constant $\sigma$.
3. **Hold through flight (M6).** Hold position and anchors through flight instead of rebuilding.
4. **Log the innovations.** Log the NIS of every update (03.04 `eq:se-normalized-innovation`) and the NEES against ground truth for evaluation only, so that H2 is measured rather than inferred.
5. **Remedy the unobservable heading.** Use an observability-constrained or invariant EKF, or keep the yaw covariance from collapsing. This decision belongs to the filter refactor.

### 6.4 An absolute or slower-drifting heading source (design decision)

Legs and an IMU alone cannot hold heading indefinitely. The options are:

- **External odometry.** FAST-LIO or VIO yaw, fused correctly: shared-IMU correlation (M2), delay (M1), covariance blocks (M7) and the anchor degrees of freedom (M8).
- **The device orientation update** (`orientation_source`, S13) with the VN-100 noise mode. The legacy mode must stay out of the estimator in simulation, because its orientation is exact ground truth and would leak ground truth into the estimate. Only the VN-100 mode, with its simulated yaw drift (01.01 Step 7), is a realistic stand-in for the device.

## 7. Decisions for the reviewer

| ID | Decision | Conservative default meanwhile |
|---|---|---|
| D1 | Confirm whether the chatter is physical (`imu_link` motion) or an artefact of the sensor or broadcaster (§6.1 steps 1 and 2) before changing the simulator | treat as physical; change nothing in the filter |
| D2 | Should the estimator integrate every IMU sample (pre-integration) instead of decimating by count (§6.2)? | keep the current code; evaluate yaw only on runs after the simulator fix |
| D3 | Is a low-pass on the gyro an acceptable part of the sensor model (01.01) if the simulator cannot be fixed? | no; it would hide a simulator fault |
| D4 | Should the error reset, stance and slip conditioning, and flight hold (M3, M5, M6) be done in the planned filter refactor or ahead of it? | in the refactor, with the 24 design decisions of the reference-math document |
| D5 | Which absolute heading source should be used, if any, and with which fusion (sequential update or covariance intersection, 03.03)? | none; report heading drift as a known limitation |
| D6 | Should parameter tuning (stance noise, kinematic noise, bias random walk; M4) be paused until a chatter-free bag exists? | yes; results on aliased bags cannot be compared |

## 8. Reproduction

The scripts live in the session scratchpad and are not part of the package. They are described here so that they can be rewritten under `analysis/scripts/` if adopted. All of them use `analysis/scripts/read_bags.py`.

- **Chatter per channel and window.** Take the unique IMU stamps, select steps of $0.5 < \Delta t < 1.5$ ms, and compute the median of $\tfrac12\lvert\Delta\tilde\omega\rvert$ in 20 s windows.
- **Sample-subset integration.** Compute $\sum_{k\in\mathcal K} \tilde\omega_{z,k}\,(t_{k+1}-t_k)$ over the subsets of §3.3 and compare with the unwrapped ground-truth yaw.
- **Estimator replays.** Use `tools/replay_bag.py` helpers (`build_replay_inputs`, `run_replay`) with parameter overrides. Its evaluation path fails on goal-test bags (`KeyError: 'trot_in_place'`), so the replay result is compared against ground truth directly.

## 9. Correction: the cause is the unlumped imu_link (follow-up 2026-12-09)

**Cause.** Legubiao's `gazebo.xacro` sets `<disableFixedJointLumping>true</disableFixedJointLumping>` on `imu_joint`. Gazebo then keeps `imu_link` (1 g, $I_{zz} = 10^{-4}$ kg m²) as a separate body joined to the trunk by a constraint, which DART solves iteratively and therefore softly. The light link oscillates in yaw against the trunk at 250–500 Hz, and the Gazebo IMU sensor reads that link's angular velocity: gyro z $\pm 0.5$–$2$ rad/s while the true yaw rate is about 0.1 rad/s rms. With the joint lumped, the IMU sensor sits on the trunk at the same pose, and in a stationary test the gyro matched ground truth (integrated yaw $+1.3°$ against $+1.3°$ over 39 s). That made the bisection of §6.1 unnecessary.

**Why §3.2 was wrong.** Its table used the median 1 ms half-jump, which misses the 250 Hz held-pair pattern. The corrected check, [`analysis/scripts/check_gyro_chatter.py`](../../analysis/scripts/check_gyro_chatter.py) (rms of the gyro minus its ±5 ms local mean, per 5 s standing window, threshold 0.05 rad/s), fails the 2026-12-06 Legubiao bag (1.19 rad/s) as well as every later bag. Runs at the same commit can be clean or chattering, which also argues against a code change.

**Decision (owner, 2026-12-09): keep the simulation as is.** Legubiao's description is used unmodified. A lumping patch (traversability `6fbb4e2`) was tested and reverted (`6551229`); a launch-time override was offered and declined. The real Go2's IMU filters its output internally (its anti-alias filter acts before sampling), so the chatter is a property of this simulation only.

**Estimator changes made (NMPC `0805671`).**

| Change | Equation | Default |
|---|---|---|
| Every IMU sample propagates the state; `imu_decimation` sets only the correction rate | 03.01 eq:se-per-sample-step | `imu_propagation: every_sample` |
| Correction ticks chosen by stamp | 03.01 eq:se-correction-tick | `imu_decimation_mode: stamp` |
| Repeated foot-force stamps dropped before any work (L8) | — | always |
| NIS of every update on `/state_estimation/innovation`; NEES offline | 03.04 eq:se-normalized-innovation, eq:se-normalized-estimation-error | always |
| Stance and slip conditioning, touchdown re-anchor, Jacobian-propagated $\mathbf R_{\mathrm{KF}}$ (M5) | 03.02 | opt-in (`kinematic_update: stance`) |
| External odometry: covariance layout, scale, delay against the pose history, fused DOF (M1, M2, M7, M8) | 03.03 | `external_odometry_dof: position_yaw` |

**Results, ground truth for evaluation only.**

| Data | Path | Yaw error |
|---|---|---|
| Replay, chattering bag `..._20261209_160437`, 150 s | earlier (decimated by count, all feet) | −34.4° (max 38.1°) |
| Same | every sample, stamp ticks, all feet | −5.9° (max 17.5°) |
| Same | every sample, stance and slip | +10.7° (max 25.0°) |
| Live circle route, chatter present | every sample, all feet | within ±6° for 52 s (fell at waypoint 6, cause not isolated) |
| Live planner run, chatter present | every sample, all feet | rose to about 60° between 18 s and 40 s, while the chatter was strongest (±2 rad/s) |
| Replay, lumped-IMU walking bag | either path | within about 1° over 150 s |

**What the estimator cannot do.** The chatter sits at or near the Nyquist rate of the 1 kHz stream. When the node misses a sample, that half-period is lost, and no processing of the received samples, a digital anti-alias filter included, can recover it. Per-sample integration removes the aliasing caused by decimation, but not the aliasing caused by sample loss. In this simulation, heading from our estimator therefore stays unreliable whenever the chatter is strong. Runs that need good heading should use ground-truth odometry or an external heading source (§6.4).

**The stance and slip update is opt-in.** In the live circle run (2026-12-09) its slip test rejected every foot within 0.25 s of trot onset (with $\sigma_{\mathrm{slip}} = 0.15$ m/s and gate $\chi^2_3 = 7.81$). The filter then integrated the IMU alone, the estimate fell through the floor, and the robot fell. Open question for the reviewer: the slip test can reject every foot, and once the velocity estimate is wrong, the test (which uses $\hat{\mathbf v}$) keeps rejecting them.

**The RViz jitter.** During the stand (the first 10 s), Legubiao's controller (from `/odom`) and our `odom_to_tf` (from `/state_estimation/odom`) both broadcast `odom → base`. Their poses differ by centimetres, so RViz and the elevation mapper alternate between them. The circle run had 1,286 jumps larger than 5 mm and 212 stamps going backwards, all in 0–10 s. After the hand-off there are none. Proposed, not made: start the estimate's TF only at the hand-off.

**Consistency.** On the lumped-IMU bag the kinematic NIS per DOF is about 0.0 and the NEES/6 about 0.2, so the filter is conservative in simulation (Gazebo's forward kinematics are exact). On the chattering bag the NEES/6 is about 19: the yaw covariance is overconfident against the aliased gyro (H2).

