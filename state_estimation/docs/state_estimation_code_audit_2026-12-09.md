# state_estimation: code audit against the equation reference and diagrams (2026-12-09)

**Status (2026-12-09): audit only.** No code, parameter, diagram or equation was changed. Audited revision: `NMPC-WBC-legged-controller` branch `devel` at `e47ddec`, updated for the memory fix `91778f6` (executor `single_threaded` by default, `at_or_before` joint history capped at 512). That fix changes no equation; it changes which samples reach the filter under load (S1, finding L8). Line numbers refer to `state_estimation_node.py` after `91778f6`.py` lines after about 130 by up to 13 and changes no filter step audited here. Effective parameters: [`config/state_estimation.yaml`](../config/state_estimation.yaml); the only bringup overlay is `sim_blind_robust_foot_height`, which sets `foot_height_measurement: true` ([profile](../../legged_controller_bringup/config/profiles/sim_blind_robust_foot_height/state_estimation.yaml)). A LaTeX/PDF version is Appendix A of [`latex/state_estimation_math.pdf`](latex/state_estimation_math.pdf).

Companion reading: the [mathematics and sensor-fusion review](../../docs/handoffs/state_estimation_math_and_sensor_fusion_review_2026-12-09.md), the [filter-restoration handoff](../../docs/handoffs/state_estimation_filter_restoration_2026-12-09.md), the earlier [code-versus-design review](code_vs_design_review.md) and the [reference mathematics](state_estimation_reference_math_2026-12-09.md) written alongside this audit.

## 1. Purpose, method and verdict legend

This document writes out, in execution order, every formula that the live `state_estimation_node` evaluates, and compares each one with its design source. For each step it records:

- the equation as the code computes it, in the code's symbols;
- the equation label in `EECE555x_Project_Diagrams/equations_reference/` when one exists; otherwise **Gap** (the equation may be present in the reference as unlabelled text, which is stated);
- the algorithm or contract ID (`alg:se-*`, `contract:se-*`), which is the stable traceability key between the reference, the companion pseudocode ([`pseudocode/`](../pseudocode/ekf_core.md)) and the code;
- the diagram box as `view:node_id` from [`GO2_TRACEABILITY_BOXES.tsv`](../../../../../EECE555x_Project_Diagrams/docs/GO2_TRACEABILITY_BOXES.tsv) (views `se` p. 7, `se_pred` p. 8, `se_corr` p. 9, `se_fuse` p. 10);
- the code location `file:line` and function;
- a verdict.

Verdicts:

- **match**: symbols, signs, frames, indices and units agree with the reference equation (or, when the reference has no equation, with its `alg:` block).
- **mismatch**: the code computes something different from the reference equation; the reason is given.
- **gap**: the reference asks for a step that the live code does not perform (an unwired stub may exist).
- **undocumented**: the code performs a step that no equation, `alg:` or `contract:` block describes.

The lookup TSVs prove that names resolve; they do not prove agreement. Agreement below was established by re-deriving each expression (pass-3/pass-5 style), not by name matching. Paths are relative to `state_estimation/state_estimation/` unless stated.

## 2. Dataflow of the live estimator

The estimator has four asynchronous input streams. Only the IMU callback advances the filter; the other callbacks store data that the IMU tick later selects. External odometry, when configured, is a fifth stream that merges after the leg correction.

```mermaid
%%{init: {"flowchart": {"curve": "step"}}}%%
flowchart LR
    subgraph IN["Input streams (callbacks)"]
        IMU["IMU 1 kHz<br/>imu_callback"]
        JS["joint_states ~1 kHz<br/>joint_states_callback<br/>(store latest)"]
        FF["foot_force x4, 1 kHz<br/>foot_force_callback"]
        ODO["external odometry 10 Hz<br/>external_odometry_callback<br/>(store latest, optional)"]
    end
    FF --> CT["S0 contact flag:<br/>norm(f) > F_th (or hysteresis)<br/>contact history"]
    CT --> MC["publish MeasuredFootContact<br/>(to WBC)"]
    IMU --> GATE["S1 tick gates:<br/>freshness, decimation /2,<br/>joint selection, max_dt"]
    CT --> GATE
    JS --> GATE
    GATE --> FK["S2 forward kinematics<br/>z_i = FK_i(q)"]
    FK --> INIT{"S3 first tick?"}
    INIT -- yes --> X0["get_initial_state"]
    INIT -- no --> DT{"S4 dt valid and<br/>contact within 0.5 s?"}
    DT -- "no contact > 0.5 s" --> REIN["get_reinitialized_state"]
    DT -- yes --> ROLL["S5 rolling-foot shift<br/>(r_f = 0.02 m)"]
    ROLL --> PRED["S6-S9 inertial prediction<br/>x^-, P^- = F P F^T + Q"]
    PRED --> KIN["S10-S11 four-foot<br/>kinematic update"]
    KIN --> HGT["S12 stance-height update<br/>(off by default)"]
    HGT --> ORI["S13 IMU orientation update<br/>(off by default)"]
    ORI --> FUSE{"S14 odometry sample<br/>time-aligned?"}
    ODO --> FUSE
    FUSE -- "sequential (default)" --> SEQ["increment gate,<br/>EKF pose update"]
    FUSE -- covariance_intersection --> CI["chi2 gate, omega,<br/>CI update + reset"]
    FUSE -- "none / not aligned" --> OUT
    SEQ --> OUT["S15 output:<br/>nav_msgs/Odometry, TF"]
    CI --> OUT
    REIN --> OUT
```

Rates in the default profile: the IMU arrives at 1 kHz and every second **received** message is processed (`imu_decimation: 2`, mode `count`), so the filter ticks at a nominal 500 Hz with $\Delta t \approx 2$ ms; joint states arrive at about 1 kHz, and in simulation every foot-force message arrives twice (2 kHz per foot, duplicates rejected in S0), about 10 kHz of input in total. Since `91778f6` the node spins on a `SingleThreadedExecutor` with `sensor_qos_depth: 1`: when it cannot keep up, DDS overwrites the unserved samples, so the processed tick rate falls below 500 Hz and $\Delta t$ varies (bag replay: 180 to 310 Hz of output). Under the former `EventsExecutor` the same overload produced a growing queue of ever older samples and unbounded memory; FAST-LIO odometry at 10 Hz, 21 to 44 ms late (changelog `b1fe87a`). The odometry branch merges after the leg correction of the same tick; the measured-contact branch leaves the estimator directly for the WBC.

## 3. State, frames and units

**Nominal state** ([`ekf_core.py:142-169`](../state_estimation/ekf_core.py#L142), `EkfState`):

$$
X = \big(\mathbf p,\ \mathbf v,\ \mathbf R,\ \mathbf d_1,\dots,\mathbf d_4,\ \mathbf b_a,\ \mathbf b_g\big),\qquad \mathbf P \in \mathbb R^{27\times 27}
$$

- $\mathbf p \in \mathbb R^3$ (m) and $\mathbf v \in \mathbb R^3$ (m/s): base position and velocity in the world frame $W$ (published as `odom`, z up).
- $\mathbf R = \mathbf R_{WB} \in SO(3)$: rotation from the base frame $B$ (`base`, the URDF trunk; the IMU `imu_link` coincides with it) to $W$.
- $\mathbf d_i \in \mathbb R^3$ (m): world position of foot $i$ in the order FL, FR, RL, RR. The point is the **foot-sphere centre** (frames `<leg>_foot`, [`robot_model/go2_constants.py:21`](../state_estimation/robot_model/go2_constants.py#L21)), not the ground contact point.
- $\mathbf b_a$ (m/s²) and $\mathbf b_g$ (rad/s): accelerometer and gyroscope biases in $B$.

**Error state** (right perturbation, [`ekf_core.py:29-32, 50-56`](../state_estimation/ekf_core.py#L29)):

$$
\delta\mathbf x = \big[\delta\mathbf p,\ \delta\mathbf v,\ \delta\boldsymbol\theta,\ \delta\mathbf d_1,\dots,\delta\mathbf d_4,\ \delta\mathbf b_a,\ \delta\mathbf b_g\big] \in \mathbb R^{27},\qquad \mathbf R = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)
$$

Reference (03.01 "State"): same nominal state and right error, but the order is $(\delta\boldsymbol\theta, \delta\mathbf p, \delta\mathbf v, \delta\mathbf b_a, \delta\mathbf b_g, \delta\mathbf d_{1..4})$. **Verdict: match** up to a fixed permutation, which is documented in the 03 README "Comparison by step". All Jacobian comparisons below account for it.

## 4. Step-by-step formulas in execution order

### S0. Foot force to contact flag (foot-force callback, 4 x 1 kHz, each message duplicated in simulation)

Per foot $i$, on each `WrenchStamped` with force $\tilde{\mathbf f}_i$ (N):

$$
F_i = \lVert \tilde{\mathbf f}_i \rVert_2,\qquad c_i = \mathbb 1\big[F_i > F_{\mathrm{th}}\big],\quad F_{\mathrm{th}} = 15\ \mathrm N
$$

With `foot_force_release_threshold` set (off by default), the hysteresis rule replaces the threshold:

$$
c_{i,k} = \begin{cases} 1, & F_{i,k} > F_{\mathrm{on}} \\ 0, & F_{i,k} < F_{\mathrm{off}} \\ c_{i,k-1}, & \text{otherwise} \end{cases}
$$

A touchdown time is stored when $c_i$ goes from 0 to 1 over a continuous stream (gaps above `foot_force_timeout` = 0.05 s break continuity), and a `MeasuredFootContact` message is published on change or every `measured_contact_period` = 5 ms.

- Reference: 03.02 "Contact detection", $c_{\mathrm{meas},i} = \mathbb 1[\tilde F_i > F_{\mathrm{th}}]$ (unlabelled: **Gap** for the label); hysteresis: 01.02 "Step 6 B" (unlabelled: **Gap**).
- IDs: `alg:se-compute-force-magnitude`, `alg:se-is-foot-in-stance`, `alg:se-is-foot-in-stance-with-hysteresis`, `contract:se-foot-force-message`.
- Diagram: `se:cont`, `se_corr:ccl` (Classify Contacts), `se_corr:cmeas` (Measured Contacts).
- Code: [`contact.py:21`](../state_estimation/contact.py#L21) `compute_force_magnitude`, [`contact.py:46`](../state_estimation/contact.py#L46) `is_foot_in_stance`, [`contact.py:112`](../state_estimation/contact.py#L112) `is_foot_in_stance_with_hysteresis`; caller [`state_estimation_node.py:314-384`](../state_estimation/state_estimation_node.py#L314) `foot_force_callback`.
- **Verdict: match.** The reference's scalar $\tilde F_i$ is the magnitude the Gazebo hardware plugin reports; the code takes the norm of the bridged wrench, which is the same quantity. The 15 N value is a parameter (baseline uses 4 N); it is not a mathematical difference. The planned contact never gates the measured one, as 03.02 requires.

### S1. Tick gates (IMU callback)

On each IMU message with stamp $t$:

1. If the node clock moved backwards, all state is cleared (simulation reset).
2. Contact flags at $t$: for each foot, the newest history record with stamp $t_{c,i} \le t$ is used if $t - t_{c,i} \le 0.05$ s; if any foot has no such record, the tick is skipped (`assume_stance_without_force: false`).
3. Decimation (`count`): the tick runs only if the message counter $n$ satisfies $n \bmod 2 = 0$. In mode `stamp`: $t - t_{\mathrm{last}} \ge (N - \tfrac12)T_{\mathrm{IMU}}$.
4. Joint selection (`latest`): the most recently **received** joint state is used and assigned the IMU stamp $t$. In mode `at_or_before`, the newest buffered joint state with $t_q \le t$ is used, and the tick is skipped if $t - t_q > \Delta t_{\max} = 0.1$ s.

- Reference: no equation. `contract:se-force-freshness-gate`, `contract:se-imu-tick`; the code comments for decimation and joint matching read "missing in the index".
- Diagram: `se:imu`, `se:jm`, `se:ff` (inputs); no box for timing.
- Code: [`state_estimation_node.py:419-454`](../state_estimation/state_estimation_node.py#L419) `imu_callback`; [`:627-671`](../state_estimation/state_estimation_node.py#L627) `__get_contact_flags`; [`:674`](../state_estimation/state_estimation_node.py#L674) `is_imu_sample_due`; [`:705`](../state_estimation/state_estimation_node.py#L705) `select_joint_state_at_or_before`.
- **Verdict:** contact selection **match** (contract). Decimation and joint selection **undocumented**. In the default `latest` mode the tuple is `( stamp, positions, velocities )` with the IMU's own stamp ([`:441-444`](../state_estimation/state_estimation_node.py#L450)), so the age check `stamp - joints[0] > max_dt` is identically false: encoder data of any age is treated as simultaneous with the IMU sample (finding H3). Contacts are selected by source stamp while joints are selected by arrival order, so the two inputs of the same correction can come from different instants. Decimation discards the skipped sample rather than integrating it (finding L3).
- **Sample delivery (since `91778f6`):** with `executor: single_threaded` the callbacks see only the newest sample per topic when the node falls behind. The IMU counter $n$ then counts *received* messages, so the processed samples are no longer every second sensor sample and the tick spacing $\Delta t_k = t_k - t_{k-1}$ varies. The prediction (S4) is evaluated with the actual $\Delta t_k$: the Jacobian $\mathbf F(\Delta t_k)$ ([`ekf_core.py:552-558`](../state_estimation/ekf_core.py#L552)) and $\mathbf Q_k = \operatorname{diag}(\sigma^2)\,\Delta t_k$ ([`ekf_core.py:587-594`](../state_estimation/ekf_core.py#L587)) scale consistently, so the covariance stays correct to first order; only the zero-order-hold discretisation error (one IMU sample held over the longer step) grows. In `at_or_before` mode the joint history now holds at most $N_h = 512$ entries after the $T_h = 0.1$ s span trim, so with frozen stamps the selected joint state is among the 512 most recent. Verdict: **match** (no equation changed); the variable step is finding L8.

### S2. Forward kinematics

$$
\mathbf z_i = FK_i^{B}(\tilde{\mathbf q}_j) \in \mathbb R^3,\qquad i = 1..4
$$

Pinocchio forward kinematics of the URDF, translation of frame `<leg>_foot` in $B$.

- Reference: 03.02 "Measured foot position" (unlabelled: **Gap**); the analytic leg model is `eq:leg-foot-position` (02.02), which this code does not use.
- ID: `alg:se-compute-foot-positions-body` (02.01).
- Diagram: `se:fk`, `se:pb` (Base-Relative Foot Positions).
- Code: [`robot_model/forward_kinematics.py:21`](../state_estimation/robot_model/forward_kinematics.py#L21) `compute_foot_positions_body`; caller [`state_estimation_node.py:458`](../state_estimation/state_estimation_node.py#L458).
- **Verdict: match.** The point is the sphere centre, so $\mathbf d_i$ is the sphere centre too (see L5 for the datum consequence).

### S3. Initialization (first tick)

With $\mathbf R_0$ from the IMU quaternion (identity if its norm is below 0.5):

$$
\mathbf o_i = \mathbf R_0\,\mathbf z_i,\qquad \mathbf p_0 = \Big(0,\ 0,\ -\tfrac14\textstyle\sum_i o_{i,z}\Big),\qquad \mathbf d_{i,0} = \mathbf p_0 + \mathbf o_i
$$

$$
\mathbf v_0 = \mathbf 0,\quad \mathbf b_{a,0} = \mathbf b_{g,0} = \mathbf 0,\quad \mathbf P_0 = \mathrm{diag}\big(\sigma_{p}^2\mathbf I_3,\ \sigma_v^2\mathbf I_3,\ \sigma_{rp}^2,\sigma_{rp}^2,\sigma_{\psi}^2,\ \sigma_d^2\mathbf I_{12},\ \sigma_{ba}^2\mathbf I_3,\ \sigma_{bg}^2\mathbf I_3\big)
$$

with the YAML values $\sigma_p = 0.01$ m, $\sigma_v = 0.1$ m/s, $\sigma_{rp} = 0.1$ rad, $\sigma_\psi = 0.01$ rad, $\sigma_d = 0.02$ m, $\sigma_{ba} = 0.1$ m/s², $\sigma_{bg} = 0.0046875$ rad/s.

- Reference: 03.01 has no initialization equation (**Gap**); `alg:se-get-initial-state`.
- Diagram: `se_pred:init` (Initialize Filter), `se_pred:x0`, inputs `se_pred:ori` (Device Orientation) and `se_pred:pb`.
- Code: [`ekf_core.py:406-455`](../state_estimation/ekf_core.py#L406) `get_initial_state`; caller [`state_estimation_node.py:461-466`](../state_estimation/state_estimation_node.py#L461).
- **Verdict: match** with the `alg:` block. The world origin is placed so that the mean foot-sphere centre is at $z = 0$; the ground is therefore at $z \approx -0.02$ m in $W$ (finding L5). Initial yaw is the device yaw (in simulation since 2026-12-07 this includes the VN-100-derived orientation noise; on hardware it is the onboard filter's yaw).

### S4. Time step and the no-contact branch

$$
\Delta t = t - t_{\mathrm{last}};\qquad \text{skip the tick if } \Delta t \le 0 \text{ or } \Delta t > 0.1\ \mathrm s
$$

If no foot has been in contact for more than $T_{\mathrm{hold}} = 0.5$ s, the state is rebuilt every tick:

$$
X \leftarrow X_0(\mathbf R_{\mathrm{imu}}, \mathbf z) \oplus (p_x, p_y, 0),\qquad \mathbf b_a, \mathbf b_g \text{ kept},\qquad \mathbf P \leftarrow \mathbf P_0
$$

that is, S3 evaluated at the current horizontal position with zero velocity, feet at $z = 0$, and the **initial** covariance.

- Reference: 03.02 "Flight: if no foot has been in contact for 0.5 s, position and anchors are held, and they are re-initialized at the next touchdown" (unlabelled: **Gap**). IDs: `contract:se-imu-tick`, `alg:se-get-reinitialized-state`; the reference's hold is `alg:se-apply-flight-hold` (implemented, not wired).
- Diagram: `se_corr:rein` (Reinitialize Without Contact).
- Code: [`state_estimation_node.py:469-483`](../state_estimation/state_estimation_node.py#L469); [`ekf_core.py:458-508`](../state_estimation/ekf_core.py#L458) `get_reinitialized_state`.
- **Verdict: mismatch** with the 03.02 text (rebuild, not hold), **match** with the `alg:` block. Two consequences: the height datum is reset to "feet at $z = 0$" wherever the robot lies (on a step this is wrong by the step height), and $\mathbf P_{pp}$ is reset to $(0.01\ \mathrm m)^2$ although the horizontal position has drifted, so the covariance becomes overconfident after every no-contact interval (finding M6). The skipped tick on $\Delta t > 0.1$ s adds no process noise for the lost interval (finding L3).

### S5. Rolling-foot shift of stance anchors

With $\hat{\boldsymbol\omega}_B = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g$, the relative foot angular velocity $\boldsymbol\omega_{\mathrm{rel},i}$ from the leg kinematics, and $r_f = 0.02$ m:

$$
\mathbf u_B = \hat{\mathbf R}^\top \mathbf e_z,\qquad \mathbf v_{c,i} = (\hat{\boldsymbol\omega}_B + \boldsymbol\omega_{\mathrm{rel},i}) \times (r_f\,\mathbf u_B),\qquad \mathbf d_i \leftarrow \mathbf d_i + c_i\,\hat{\mathbf R}\,\mathbf v_{c,i}\,\Delta t
$$

- Reference: 03.01 "Foot anchors" states $\mathbf d_{i,k+1} = \mathbf d_{i,k}$ (unlabelled: **Gap**); the Diagram Description notes the optional rolling term. IDs: `contract:se-rolling-contact-centre`, `alg:se-compute-rolled-foot-positions`, `alg:se-apply-rolling-foot-motion`.
- Diagram: `se_pred:anc` (Propagate Contact Anchors).
- Code: [`robot_model/rolling_contact.py:21`](../state_estimation/robot_model/rolling_contact.py#L21); [`ekf_core.py:828-906`](../state_estimation/ekf_core.py#L828); caller [`state_estimation_node.py:486-490`](../state_estimation/state_estimation_node.py#L486).
- **Verdict: match** with the `alg:` blocks; **undocumented** as an equation in 03.01 (the anchor equation there omits it). Pure rolling of a sphere about its contact point moves the centre by $\boldsymbol\omega \times (\text{centre} - \text{contact})$, which is the expression used. Only the nominal state moves; no Jacobian or covariance term is added, which is consistent with treating it as a known deterministic input.

### S6. Bias compensation and nominal propagation

$$
\hat{\mathbf a}_B = \tilde{\mathbf a} - \hat{\mathbf b}_a,\qquad \hat{\boldsymbol\omega}_B = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g,\qquad \mathbf a_W = \hat{\mathbf R}\,\hat{\mathbf a}_B + \mathbf g,\quad \mathbf g = (0, 0, -9.81)\ \mathrm{m/s^2}
$$

$$
\mathbf p^- = \mathbf p + \mathbf v\,\Delta t + \tfrac12\mathbf a_W\,\Delta t^2,\qquad \mathbf v^- = \mathbf v + \mathbf a_W\,\Delta t,\qquad \mathbf R^- = \hat{\mathbf R}\,\mathrm{Exp}(\hat{\boldsymbol\omega}_B\,\Delta t)
$$

Feet and biases are unchanged.

- Reference: 03.01 "IMU model" and "Nominal propagation" (unlabelled: **Gap**); `alg:se-apply-imu-prediction`; rotation exponential `contract:se-rotation-exp`.
- Diagram: `se_pred:bias`, `se_pred:imuc`, `se_pred:rot`, `se_pred:acc`, `se_pred:vp`, `se_pred:brw`, `se_pred:nasm`; parent `se:pred`.
- Code: [`ekf_core.py:764-820`](../state_estimation/ekf_core.py#L764) `apply_imu_prediction`; [`ekf_core.py:203`](../state_estimation/ekf_core.py#L203) `compute_so3_exp`.
- **Verdict: match.** Signs: the accelerometer measures specific force $\mathbf R^\top(\mathbf a_W - \mathbf g)$, so $\mathbf a_W = \mathbf R\hat{\mathbf a}_B + \mathbf g$ with $\mathbf g$ pointing down: consistent. Frames: body to world by $\mathbf R_{WB}$. The zero-order hold uses $\mathbf R_k$ (not a midpoint), as in the reference. Gazebo's gravity is 9.80 m/s²; the 0.01 m/s² difference is left to $\hat b_{a,z}$ (L4).

### S7. Error-state transition matrix

The code builds a one-step $\mathbf F$ (identity except the blocks below), evaluated at the **pre-propagation** state:

$$
\mathbf F_{pv} = \Delta t\,\mathbf I,\quad \mathbf F_{p\theta} = -\tfrac12\hat{\mathbf R}[\hat{\mathbf a}_B]_\times\Delta t^2,\quad \mathbf F_{pb_a} = -\tfrac12\hat{\mathbf R}\,\Delta t^2
$$

$$
\mathbf F_{v\theta} = -\hat{\mathbf R}[\hat{\mathbf a}_B]_\times\Delta t,\quad \mathbf F_{vb_a} = -\hat{\mathbf R}\,\Delta t,\quad \mathbf F_{\theta\theta} = \mathrm{Exp}(\hat{\boldsymbol\omega}_B\Delta t)^\top,\quad \mathbf F_{\theta b_g} = -\Delta t\,\mathbf I
$$

Check against the reference's continuous error dynamics (03.01 "Linearized error dynamics"):

$$
\delta\dot{\mathbf p} = \delta\mathbf v,\qquad \delta\dot{\mathbf v} = -\mathbf R[\mathbf a_B]_\times\delta\boldsymbol\theta - \mathbf R\,\delta\mathbf b_a - \mathbf R\,\mathbf w_a,\qquad \delta\dot{\boldsymbol\theta} = -[\boldsymbol\omega_B]_\times\delta\boldsymbol\theta - \delta\mathbf b_g - \mathbf w_g
$$

With $\boldsymbol\Phi \approx \mathbf I + \mathbf F_c\Delta t + \tfrac12\mathbf F_c^2\Delta t^2$ (00.07 "Step 3"): the $v$ rows equal the first-order terms; the $p$ rows add the second-order terms $(\mathbf F_c^2)_{p\theta} = \mathbf F_{c,pv}\mathbf F_{c,v\theta} = -\mathbf R[\mathbf a_B]_\times$ and $(\mathbf F_c^2)_{pb_a} = -\mathbf R$; the rotation block is the exact $e^{-[\boldsymbol\omega]_\times\Delta t} = \mathrm{Exp}(\boldsymbol\omega\Delta t)^\top$.

- Reference: 03.01 "Linearized error dynamics" and 00.07 "Step 3" (unlabelled: **Gap**); `alg:se-compute-process-jacobian`.
- Diagram: `se_pred:lin` (Linearize Error Dynamics), `se_pred:FG` (Error Transition).
- Code: [`ekf_core.py:516-561`](../state_estimation/ekf_core.py#L516) `compute_process_jacobian`.
- **Verdict: match** in symbols, signs and frames (right error: $\mathbf R\mathbf a \approx \hat{\mathbf R}(\mathbf I + [\delta\boldsymbol\theta]_\times)\mathbf a = \hat{\mathbf R}\mathbf a - \hat{\mathbf R}[\mathbf a]_\times\delta\boldsymbol\theta$). The truncation order is mixed (second order in the $p$ rows, first order in the $v$ and $\theta b_g$ blocks); the omitted terms are $O(\Delta t^2)$, negligible at 2 ms. No finite-difference test of this matrix exists in `test/` (finding T2).

### S8. Process noise

$$
\mathbf Q = \mathrm{diag}\big(\sigma_{pw}^2\mathbf I_3,\ \sigma_a^2\mathbf I_3,\ \sigma_g^2\mathbf I_3,\ \sigma_{d,1}^2\mathbf I_3,\dots,\sigma_{d,4}^2\mathbf I_3,\ \sigma_{ba}^2\mathbf I_3,\ \sigma_{bg}^2\mathbf I_3\big)\,\Delta t,\qquad \sigma_{d,i} = \begin{cases}\sigma_{\mathrm{st}}, & c_i = 1\\ \sigma_{\mathrm{sw}}, & c_i = 0\end{cases}
$$

YAML values (continuous densities): $\sigma_a = 0.2$ m/s²/√Hz, $\sigma_g = 6.25\times10^{-4}$ rad/s/√Hz, $\sigma_{ba} = 0.008$ m/s³/√Hz, $\sigma_{bg} = 8\times10^{-4}$ rad/s²/√Hz, $\sigma_{\mathrm{st}} = 6.25\times10^{-4}$ m/√s, $\sigma_{\mathrm{sw}} = 100$ m/√s, $\sigma_{pw} = 10^{-4}$ m/√s.

Reference forms:

$$
\mathbf Q_d \approx \mathbf G_c\,\mathbf Q_c\,\mathbf G_c^\top\Delta t \quad(\text{00.07}),\qquad \Delta\mathbf P_b = \mathbf Q_{b,c}\,\Delta t \quad(\texttt{eq:se-bias-increment}),\qquad \mathbf Q_{d_i} = \begin{cases}\sigma_{\mathrm{foot}}^2\mathbf I_3\Delta t, & c_i = 1\\ 10^2\text{ to }10^6\times\text{larger}, & c_i = 0\end{cases}\quad(\text{03.01})
$$

- Reference labels: `eq:se-bias-increment` (03.04) for the bias blocks; the others are unlabelled (**Gap**). IDs: `alg:se-compute-process-noise`; the reference form is implemented but not wired as `alg:se-compute-noise-input-matrix`, `alg:se-compute-continuous-noise-covariance`, `alg:se-compute-discrete-process-noise`.
- Diagram: `se_pred:lin` ($\mathbf G_k\mathbf w_k$), `se_pred:brw`, `se_pred:anc`.
- Code: [`ekf_core.py:564-602`](../state_estimation/ekf_core.py#L564) `compute_process_noise`; stubs [`:638-761`](../state_estimation/ekf_core.py#L638).
- **Verdict: mismatch (minor, documented in the `alg:` block).**
  - With isotropic densities, $\mathbf G_c\mathbf Q_c\mathbf G_c^\top = \mathrm{diag}(\mathbf 0, \sigma_a^2\mathbf R\mathbf R^\top, \sigma_g^2\mathbf I, \dots) = \mathrm{diag}(\mathbf 0, \sigma_a^2\mathbf I, \sigma_g^2\mathbf I, \dots)$, so the diagonal equals the first-order reference except for the extra $\sigma_{pw}^2$ term, which has no column in $\mathbf G_c$.
  - The diagonal form omits the cross terms of the exact $\mathbf Q_d$ (for example $\mathbf Q_{pv} = \tfrac12\sigma_a^2\Delta t^2$, $\mathbf Q_{\theta b_g} = -\tfrac12\sigma_{bg}^2\Delta t^2$); the omission is the first-order approximation the reference itself calls "the common shortcut".
  - Bias blocks: **match** `eq:se-bias-increment`.
  - Stance/swing ratio $(\sigma_{\mathrm{sw}}/\sigma_{\mathrm{st}})^2 = 2.6\times10^{10}$, far above the reference's $10^2$ to $10^6$. Functionally this "forgets" swing anchors in one tick ($\sigma_{\mathrm{sw}}^2\Delta t = 20$ m²), which is the intent.
  - The densities are not traceable to the sensor model: $\sigma_a$ is about 70 times the VN-100 white-noise density now simulated ($N_a \approx 2.0$ to $2.9\times10^{-3}$ m/s²/√Hz, 01.01 Step 5) and $\sigma_g$ is 4 to 6 times $N_g$; they were tuned on 2026-12-06 against ground truth with the previous simulated IMU, and the simulated IMU changed on 2026-12-07 (finding M4).

### S9. Covariance propagation

$$
\mathbf P^- = \mathbf F\,\mathbf P^+\,\mathbf F^\top + \mathbf Q,\qquad \mathbf P^- \leftarrow \tfrac12\big(\mathbf P^- + \mathbf P^{-\top}\big)
$$

- Reference: 03.01 "Discrete covariance update" (unlabelled: **Gap**); `alg:se-compute-predicted-covariance`.
- Diagram: `se_pred:cov` (Propagate Covariance), `se_pred:Pm`.
- Code: [`ekf_core.py:605-634`](../state_estimation/ekf_core.py#L605) `compute_predicted_covariance`; called from `apply_imu_prediction` [`:811-813`](../state_estimation/ekf_core.py#L811).
- **Verdict: match.** The contact flags of the current tick select the anchor noise for the interval that ends at this tick.

### S10. Kinematic measurement: prediction, residual, Jacobian, noise

$$
\hat{\mathbf z}_i = \hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p}),\qquad \mathbf r = \big[\mathbf z_1 - \hat{\mathbf z}_1;\ \dots;\ \mathbf z_4 - \hat{\mathbf z}_4\big] \in \mathbb R^{12}
$$

$$
\mathbf H_i = \Big[\underbrace{-\hat{\mathbf R}^\top}_{\delta\mathbf p}\ \ \underbrace{\mathbf 0}_{\delta\mathbf v}\ \ \underbrace{[\hat{\mathbf z}_i]_\times}_{\delta\boldsymbol\theta}\ \ \cdots\ \underbrace{\hat{\mathbf R}^\top}_{\delta\mathbf d_i}\ \cdots\ \ \mathbf 0\ \ \mathbf 0\Big],\qquad \mathbf N = \sigma_{\mathrm{kin}}^2\,\mathbf I_{12},\ \ \sigma_{\mathrm{kin}} = 0.005\ \mathrm m
$$

Derivation check: $\mathbf R^\top(\mathbf d_i - \mathbf p) = \mathrm{Exp}(-\delta\boldsymbol\theta)\hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p} + \delta\mathbf d_i - \delta\mathbf p) \approx \hat{\mathbf z}_i + [\hat{\mathbf z}_i]_\times\delta\boldsymbol\theta - \hat{\mathbf R}^\top\delta\mathbf p + \hat{\mathbf R}^\top\delta\mathbf d_i$.

- Reference: `eq:se-foot-measurement` (predicted measurement); residual, Jacobian and $\mathbf R_{\mathrm{KF},i} = \mathbf R_s + \mathbf J_{j,i}\boldsymbol\Sigma_q\mathbf J_{j,i}^\top$ in 03.02 "Kinematic measurement" (unlabelled: **Gap**). IDs: `alg:se-compute-kinematics-residual`, `alg:se-compute-measurement-jacobian`; unwired `alg:se-compute-kinematics-measurement-noise`, `alg:se-get-stance-measurement-indices`, `alg:se-update-state-with-stance-kinematics`.
- Diagram: `se_corr:mp` (Predict Measurements), `se_corr:inn`, `se_corr:mj`, `se_corr:Rkf`, `se_corr:sr`; parent `se:kin`.
- Code: [`ekf_core.py:914-936`](../state_estimation/ekf_core.py#L914) `compute_predicted_foot_positions_body`; [`:939-974`](../state_estimation/ekf_core.py#L939) `compute_measurement_jacobian`; [`:977-1001`](../state_estimation/ekf_core.py#L977) `compute_kinematics_residual`; noise at [`:1138`](../state_estimation/ekf_core.py#L1138).
- **Verdicts:**
  - Predicted measurement: **match** `eq:se-foot-measurement`.
  - Jacobian: **match** (signs and frames re-derived above; block order permuted as in Section 3).
  - Residual: **mismatch**. 03.02 stacks the residual "over stance feet only"; the code stacks all four feet and relies on the swing anchor noise of S8 to decouple swing feet. With $\mathbf P_{d_id_i} \approx 20$ m² for a swing foot, the gain for that foot's rows goes almost entirely into $\delta\mathbf d_i$, which is also how the code re-anchors a foot at touchdown implicitly (03.02 asks for an explicit re-initialization, `alg:se-update-state-at-touchdown`, not wired). The contact flags come from the raw force threshold: the slip test and contact confidence of 03.02 (`se_corr:slip`, `se_corr:conf`, `se_corr:cv`) are not wired (finding M5).
  - Measurement noise: **mismatch**. $\sigma_{\mathrm{kin}}^2\mathbf I$ omits $\mathbf J_{j,i}\boldsymbol\Sigma_q\mathbf J_{j,i}^\top$; harmless in simulation (noise-free encoders), not on hardware.

### S11. Kalman gain, correction, Joseph covariance and injection

$$
\mathbf S = \mathbf H\,\mathbf P^-\mathbf H^\top + \mathbf N,\qquad \mathbf K = \mathbf P^-\mathbf H^\top\mathbf S^{-1},\qquad \delta\hat{\mathbf x} = \mathbf K\,\mathbf r
$$

$$
\mathbf P = (\mathbf I - \mathbf K\mathbf H)\,\mathbf P^-(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\,\mathbf N\,\mathbf K^\top
$$

$$
\mathbf p \mathrel{+}= \delta\hat{\mathbf p},\ \ \mathbf v \mathrel{+}= \delta\hat{\mathbf v},\ \ \mathbf R \leftarrow \mathrm{orth}\big(\hat{\mathbf R}\,\mathrm{Exp}(\delta\hat{\boldsymbol\theta})\big),\ \ \mathbf d_i \mathrel{+}= \delta\hat{\mathbf d}_i,\ \ \mathbf b \mathrel{+}= \delta\hat{\mathbf b},\qquad \mathbf P^+ = \tfrac12(\mathbf P + \mathbf P^\top)
$$

The reference adds the error reset after injection:

$$
\mathbf P^+ = \mathbf G\,\mathbf P\,\mathbf G^\top,\qquad \mathbf G = \mathrm{blockdiag}\big(\mathbf I,\ \mathbf I,\ \mathbf I_3 - [\tfrac12\delta\hat{\boldsymbol\theta}]_\times,\ \mathbf I, \dots\big)
$$

- Reference: `eq:se-kalman-gain`, `eq:se-joseph-covariance`; innovation covariance, error estimate, rotation injection and reset in 03.02 "Kalman correction" and 00.04 "Step 3" (unlabelled: **Gap**); orthonormalization `eq:foundation-rotation-orthonormalization`. IDs: `alg:se-update-state-with-kinematics`, `alg:se-update-state-with-error`; reset `alg:se-compute-reset-jacobian`, `alg:se-compute-reset-covariance`, `alg:se-apply-error-reset` (implemented, wired only in the covariance-intersection branch of S14).
- Diagram: `se_corr:isc`, `se_corr:S`, `se_corr:gain`, `se_corr:K`, `se_corr:inj` (Correct & Inject Error State), `se_corr:jos` (Update Covariance (Joseph) &), `se_corr:xk`.
- Code: [`ekf_core.py:1004-1036`](../state_estimation/ekf_core.py#L1004) `compute_kalman_gain`; [`:1039-1070`](../state_estimation/ekf_core.py#L1039) `compute_joseph_covariance`; [`:1073-1106`](../state_estimation/ekf_core.py#L1073) `update_state_with_error`; [`:1109-1146`](../state_estimation/ekf_core.py#L1109) `update_state_with_kinematics`; reset stubs [`:1292-1395`](../state_estimation/ekf_core.py#L1292).
- **Verdicts:** gain **match** `eq:se-kalman-gain` (explicit inverse; the robust `solve` is noted in the code, L6); Joseph **match** `eq:se-joseph-covariance`; injection **match**; reset **gap**: the live kinematic, height, orientation and sequential-odometry updates do not apply $\mathbf G$, while the covariance-intersection branch does. The effect per update is of order $\lVert\delta\hat{\boldsymbol\theta}\rVert$, small at 500 Hz, but the branches are inconsistent with each other and with 03.02 (finding M3).

### S12. Stance-foot height pseudo-measurement (off by default)

For each stance foot ($c_i = 1$), with plane height $h_0 = 0$:

$$
r_k = h_0 - \hat d_{i,z},\qquad H_{k,\,9+3i+2} = 1,\qquad \mathbf N_h = \sigma_h^2\mathbf I,\ \ \sigma_h = 0.1\ \mathrm m
$$

followed by the generic update of S11 (without reset).

- Reference: `eq:se-stance-height-residual`, `eq:se-stance-height-jacobian`, `contract:se-stance-height-update`.
- Diagram: no dedicated box; the lookup marks it **Partial** under `se_corr` (**Gap** for a box).
- Code: [`ekf_core.py:1547-1643`](../state_estimation/ekf_core.py#L1547); generic update [`:1511-1544`](../state_estimation/ekf_core.py#L1511) `update_state_with_measurement`; caller [`state_estimation_node.py:496-498`](../state_estimation/state_estimation_node.py#L496).
- **Verdict: match.** $h_0 = 0$ is the plane of the foot-sphere centres at start-up (S3), consistent with $\mathbf d_i$ being sphere centres. It assumes flat ground; on a slope or step the height is biased by the height climbed (documented in the YAML).

### S13. IMU device-orientation update (off by default)

With $\mathbf R_m$ the IMU's orientation output and $\sigma_o = 0.01$ rad:

$$
\text{imu\_tilt:}\quad \mathbf r = \mathbf R_m^\top\mathbf e_z - \hat{\mathbf R}^\top\mathbf e_z,\qquad \mathbf H_\theta = [\hat{\mathbf R}^\top\mathbf e_z]_\times
$$

$$
\text{imu\_full:}\quad \mathbf r = \mathrm{Log}\big(\hat{\mathbf R}^\top\mathbf R_m\big),\qquad \mathbf H_\theta = \mathbf I_3
$$

followed by the generic update with $\sigma_o^2\mathbf I_3$ (without reset).

- Reference: `eq:se-attitude-residual` (full form); the tilt form is `alg:se-compute-tilt-residual` and `alg:se-compute-tilt-jacobian` only (**Gap** for an equation label). IDs: `alg:se-update-state-with-imu-orientation`, `alg:se-compute-orientation-jacobian`.
- Diagram: `se_corr:oru` (Update Orientation from IMU), input `se_corr:ori`.
- Code: [`ekf_core.py:1403-1508, 1646-1692`](../state_estimation/ekf_core.py#L1403); caller [`state_estimation_node.py:494-498`](../state_estimation/state_estimation_node.py#L494).
- **Verdict: match** (re-derived: $\mathbf R^\top\mathbf e_z \approx \hat{\mathbf u} + [\hat{\mathbf u}]_\times\delta\boldsymbol\theta$; $\mathrm{Log}(\hat{\mathbf R}^\top\mathbf R_m) \approx \delta\boldsymbol\theta$). Modelling note: the device orientation is produced by the IMU's own filter from the same gyro and accelerometer that drive S6, so its error is correlated with the prediction; treating it as an independent measurement with a fixed 0.01 rad is a double-counting assumption (Decision 5 in the reference document).

### S14. External odometry fusion (when `external_odometry_topic` is set)

The callback stores the latest $(t_o, \mathbf p_o, \mathbf R_o, \boldsymbol\Sigma_{\mathrm{msg}})$ (FAST-LIO body = `imu_link`). At the end of each IMU tick with estimate time $t$:

1. **Time alignment.** Fuse only if $\lvert t_o - t\rvert \le \Delta t_{\max} = 0.05$ s; the sample is then consumed. No interpolation and no delay compensation.
2. **Anchor (first aligned sample).** $\mathbf T_{WO} = \hat{\mathbf T}_{WB}(t_0)\,\mathbf T_{\mathrm{body},B}^{-1}\,\mathbf T_{O,\mathrm{body}}(t_0)^{-1}$; nothing is fused on that sample.
3. **Pose in $W$ and base pose.** $\mathbf p_b^W = \mathbf R_{WO}\mathbf p_o + \mathbf t_{WO}$, $\mathbf R_b^W = \mathbf R_{WO}\mathbf R_o$; $\mathbf p_B = \mathbf p_b^W + \mathbf R_b^W\mathbf t_{bB}$, $\mathbf R_B = \mathbf R_b^W\mathbf R_{bB}$ ($\mathbf T_{\mathrm{body},B} = \mathbf I$ by default).
4. **Covariance.** $\boldsymbol\Sigma_o = \boldsymbol\Sigma_{\mathrm{msg}} + \mathrm{diag}(\sigma_p^2\mathbf I_3, \sigma_\theta^2\mathbf I_3)$ if $\boldsymbol\Sigma_{\mathrm{msg}} \succ 0$, else the diagonal alone ($\sigma_p = 0.05$ m, $\sigma_\theta = 0.02$ rad); then $\mathbf R_{\mathrm{odo}} = \mathbf A\boldsymbol\Sigma_o\mathbf A^\top$ with $\mathbf A = \mathrm{blockdiag}(\mathbf R_{WO}, \mathbf R_o^\top)$.
5. **Residual and Jacobian.**

$$
\mathbf r_{\mathrm{odo}} = \begin{bmatrix}\mathbf p_B - \hat{\mathbf p}\\ \mathrm{Log}(\hat{\mathbf R}^\top\mathbf R_B)\end{bmatrix},\qquad \mathbf H = \begin{bmatrix}\mathbf I_3 & \mathbf 0 & \mathbf 0 & \cdots\\ \mathbf 0 & \mathbf 0 & \mathbf I_3 & \cdots\end{bmatrix} \in \mathbb R^{6\times 27}
$$

6. **Branch `sequential` (default).** Increment gate, then an ordinary EKF update:

$$
\Delta\mathbf p_o = \mathbf R_{B,k-1}^\top(\mathbf p_{B,k} - \mathbf p_{B,k-1}),\ \ \Delta\mathbf R_o = \mathbf R_{B,k-1}^\top\mathbf R_{B,k},\ \ \Delta\hat{\mathbf p} = \hat{\mathbf R}_{k-1}^\top(\hat{\mathbf p}_k - \hat{\mathbf p}_{k-1}),\ \ \Delta\hat{\mathbf R} = \hat{\mathbf R}_{k-1}^\top\hat{\mathbf R}_k
$$

$$
\mathbf r_\Delta = \begin{bmatrix}\Delta\mathbf p_o - \Delta\hat{\mathbf p}\\ \mathrm{Log}(\Delta\hat{\mathbf R}^\top\Delta\mathbf R_o)\end{bmatrix},\qquad \text{accept} \iff \lVert\mathbf r_{\Delta,p}\rVert \le 0.05\ \mathrm m \ \wedge\ \lVert\mathbf r_{\Delta,\theta}\rVert \le 0.05\ \mathrm{rad}
$$

$$
\mathbf K = \mathbf P\mathbf H^\top(\mathbf H\mathbf P\mathbf H^\top + \mathbf R_{\mathrm{odo}})^{-1},\quad \delta\mathbf x = \mathbf K\mathbf r_{\mathrm{odo}},\quad \mathbf P^+ = (\mathbf I - \mathbf K\mathbf H)\mathbf P(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\mathbf R_{\mathrm{odo}}\mathbf K^\top
$$

7. **Branch `covariance_intersection`.** Gate $D^2 = \mathbf r_{\mathrm{odo}}^\top(\mathbf H\mathbf P\mathbf H^\top + \mathbf R_{\mathrm{odo}})^{-1}\mathbf r_{\mathrm{odo}} \le 22.46$; $\omega^* = \arg\min_{\omega\in[0,1]} -\log\det\boldsymbol\Lambda(\omega)$ by 40 golden-section steps; $\boldsymbol\Lambda = \omega\mathbf P^{-1} + (1-\omega)\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\mathbf H$; $\delta\mathbf x = \boldsymbol\Lambda^{-1}(1-\omega)\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\mathbf r_{\mathrm{odo}}$; $\mathbf P^+ = \boldsymbol\Lambda^{-1}$; inject; reset $\mathbf G$.
8. **Reference for the next sample.** $(\mathbf p_{B,k}, \mathbf R_{B,k}, \hat{\mathbf p}^+, \hat{\mathbf R}^+)$ is stored **whether or not the sample was accepted**.

- Reference: 03.03 "Odometry fusion (proposed)", "Covariance intersection from first principles", "Choosing ω" and "Validation on FAST-LIO (2026-12-07)" (all unlabelled: **Gap** for every equation label). IDs: `alg:se-is-odometry-time-aligned`, `alg:se-compute-odometry-anchor-transform`, `alg:se-compute-odometry-pose-in-world`, `alg:se-compute-base-pose-from-odometry-body`, `alg:se-select-external-odometry-covariance`, `alg:se-compute-odometry-covariance-in-world`, `alg:se-compute-odometry-residual`, `alg:se-compute-odometry-jacobian`, `alg:se-compute-odometry-increment-residual`, `alg:se-is-odometry-increment-consistent`, `alg:se-update-state-with-odometry-sequential`, `alg:se-compute-odometry-mahalanobis-distance`, `alg:se-is-odometry-accepted`, `alg:se-compute-covariance-intersection-weight`, `-information`, `-error`, `alg:se-update-state-with-odometry`; unwired `alg:se-compute-interpolated-odometry-pose`.
- Diagram: `se_fuse:ts` (Align Timestamps), `se_fuse:ft` (Transform Odometry Frame), `se_fuse:res` (Compute Pose Residual), `se_fuse:ci` (Fuse by Covariance Intersection), `se_fuse:gate` (Gate & Fall Back), `se_fuse:xpost`; parent `se:fuse`. There is **no box** for the sequential update or the increment gate (**Gap**: the diagram still draws covariance intersection as the fusion method).
- Code: [`state_estimation_node.py:503-551`](../state_estimation/state_estimation_node.py#L503) `external_odometry_callback`, `fuse_external_odometry`; [`odometry_fusion.py:50-824`](../state_estimation/odometry_fusion.py#L50).
- **Verdicts:**
  - Steps 2 to 5: **match** their `alg:` blocks. The orientation-covariance transform assumes the message's orientation covariance is about the fixed axes of the odometry frame (the `nav_msgs` convention); see L1 for the opposite convention on the output side. The pose covariance is carried from body to base without the lever-arm term (documented; exact for the identity default; L7).
  - Step 5 Jacobian: **match**. To first order $\mathrm{Log}(\hat{\mathbf R}^\top\mathbf R_B) \approx \delta\boldsymbol\theta + \mathbf n_\theta$ under the right error, so $\mathbf H_\theta = +\mathbf I$.
  - Step 6: **match** the 03.03 equations. The equations, however, do not say whether $k-1$ is the last *received* or the last *accepted* sample, and the code (step 8) uses the last received one. A jump at sample B is rejected, and sample C, which moves little relative to B, passes the gate and its absolute residual pulls the filter onto the jumped trajectory. The gate therefore only delays a jump by one sample (finding H1; also `F1` in the 2026-12-07 Codex review).
  - Step 1: **match** the `alg:` block; **gap** for delay handling: the residual compares a pose acquired at $t_o$ with the filter state at $t$, up to 50 ms later, with no state buffer, interpolation or delay model (finding M1).
  - Step 6 noise model: the sequential update assumes FAST-LIO's error is independent of the filter's, although FAST-LIO consumes the same `/imu_sensor_broadcaster/imu` topic ([`traversability/config/go2_fast_lio.yaml:19`](../../../../config/go2_fast_lio.yaml)); the covariance floor stands in for that correlation (documented as open; finding M2).
  - Step 7: **match** the 03.03 equations. Its failure in replay ($\omega^* = 1$) is caused by the overconfident $\mathbf P$ (finding H2), not by the intersection formula.
  - Step 4 input: FAST-LIO publishes its covariance **block-swapped and one scan stale**. Its state is ordered $(\mathbf p, \boldsymbol\theta, \dots)$ (`traversability/src/FAST_LIO/include/use-ikfom.hpp:12-21`), but `publish_odometry` maps message rows $i < 3$ to state rows $i + 3$ and takes columns 3 to 5 into message columns 0 to 2 (`src/laserMapping.cpp:636-645`), so the message's position block holds the rotation covariance and vice versa; and it fills the covariance after `publish` (`:634`), so message $k$ carries scan $k-1$'s covariance and the first message carries zeros. FAST-LIO's rotation error is a body-axis perturbation, whereas step 4 rotates it as a fixed-axis one. The floor usually dominates, so the effect is probably small but unmeasured (finding M7).
  - Step 2: the anchor is computed once and applied to all six degrees of freedom. FAST-LIO's frame `camera_init` is its initial IMU frame, not gravity-aligned (`src/IMU_Processing.hpp:193` estimates gravity in it), so the anchor's tilt is the filter's tilt estimate at $t_0$, error included. Every later update pulls roll and pitch toward that frozen offset and leaks horizontal travel $s$ into height as $\Delta z \approx \varepsilon_0 s$ (0.17 m for $0.5^\circ$ and 20 m) (finding M8).
  - Step 6 noise model, time correlation: FAST-LIO's error is a slowly varying drift, nearly the same in consecutive samples, but each 10 Hz sample is fused as independent white information, so the claimed position and yaw variances keep shrinking while the true error is bounded below by that drift (contributes to H2; derivation in the [reference mathematics](state_estimation_reference_math_2026-12-09.md), Section 1.4 and 1.9).

### S15. Output

$$
\text{twist\_frame base:}\quad \mathbf v_B = \hat{\mathbf R}^\top\hat{\mathbf v},\quad \boldsymbol\omega_B = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g;\qquad \text{world:}\quad \hat{\mathbf v},\quad \hat{\mathbf R}\,\boldsymbol\omega_B
$$

$$
\boldsymbol\Sigma_{\mathrm{pose}} = \mathrm{blockdiag}(\mathbf P_{pp},\ \mathbf P_{\theta\theta}),\qquad \boldsymbol\Sigma_{\mathrm{twist}} = \mathrm{blockdiag}\big(\hat{\mathbf R}^\top\mathbf P_{vv}\hat{\mathbf R}\ \text{or}\ \mathbf P_{vv},\ \ \sigma_g^2\mathbf I_3\big)
$$

The message is stamped with the IMU stamp, frame `odom`, child `base`; TF `odom -> base` is broadcast only with `publish_tf: true`.

- Reference: 03.03 "Output assembly": $\mathbf x_{\mathrm{rbd}} = (\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, \boldsymbol\omega_b, \mathbf v_b, \dot{\mathbf q}_j)$, $\boldsymbol\omega_b = \hat{\mathbf R}(\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g)$, and `eq:se-measured-contact-mode` $\mathrm{mode} = 8c_1 + 4c_2 + 2c_3 + c_4$. IDs: `alg:se-compute-twist`, `alg:se-compute-linear-velocity-covariance`, `alg:se-compute-pose-covariance`, `alg:se-compute-twist-covariance`, `alg:se-publish-odometry`, `alg:se-publish-transform`, `contract:se-odometry-message`, `contract:se-odometry-transform`; unwired `alg:se-build-rigid-body-state`, `alg:se-compute-base-state-covariance`.
- Diagram: `se_fuse:conv`, `se_fuse:base`, `se_fuse:pub`, `se_fuse:od`, `se_fuse:asm`, `se_fuse:xr`, `se_fuse:cexp`, `se_fuse:Pb`; parent `se:out`, `se:od`.
- Code: [`odometry_output.py:31-147`](../state_estimation/odometry_output.py#L31); [`ros_conversions.py:268-325`](../state_estimation/ros_conversions.py#L268) `convert_state_to_odometry_message`; [`state_estimation_node.py:554-606`](../state_estimation/state_estimation_node.py#L554).
- **Verdicts:**
  - Twist: **match** `alg:se-compute-twist`.
  - $\mathbf x_{\mathrm{rbd}}$ and contact mode: **gap** (not produced; the node publishes `nav_msgs/Odometry` and per-foot `MeasuredFootContact` instead; the MPC converts the odometry itself).
  - Pose covariance: **match** its `alg:` block, but the block is in right (base-axis) error coordinates, whereas `nav_msgs/Odometry` specifies rotation about the fixed axes of the parent frame; the input side (S14 step 4) assumes the fixed-axis convention. The fixed-axis form would be $\hat{\mathbf R}\mathbf P_{\theta\theta}\hat{\mathbf R}^\top$ (finding L1).
  - Twist covariance: **mismatch** in units: $\sigma_g$ is a density (rad/s/√Hz) used as a per-sample rate deviation, and $\mathbf P_{b_gb_g}$ is omitted (finding L2).

## 5. Building blocks present but not wired

These are implemented with tests in [`test/test_proposed_stubs.py`](../test/test_proposed_stubs.py) and are called by nothing in the node, replay or tools (status banner "PROPOSED (implemented 2026-12-06, not wired; review)"):

- Prediction: `compute_noise_input_matrix`, `compute_continuous_noise_covariance`, `compute_discrete_process_noise` ([`ekf_core.py:638-761`](../state_estimation/ekf_core.py#L638)).
- Correction: `compute_kinematics_measurement_noise`, `get_stance_measurement_indices`, `update_state_with_stance_kinematics` ([`:1150-1288`](../state_estimation/ekf_core.py#L1150)); `compute_reset_jacobian`, `compute_reset_covariance`, `apply_error_reset` ([`:1292-1395`](../state_estimation/ekf_core.py#L1292); `apply_error_reset` is wired only inside the covariance-intersection branch); `compute_touchdown_foot_position`, `compute_touchdown_covariance`, `update_state_at_touchdown`, `apply_flight_hold` ([`:1702-1885`](../state_estimation/ekf_core.py#L1702)).
- Contact: `compute_predicted_foot_velocities_world`, `compute_slip_statistics`, `is_foot_slipping`, `compute_contact_confidence`, `compute_terrain_adjusted_confidence`, `is_stance_contact_valid`, `is_foot_touching_down`, `compute_contact_mode` ([`contact.py:161-450`](../state_estimation/contact.py#L161)).
- Odometry: `compute_interpolated_odometry_pose` ([`odometry_fusion.py:86`](../state_estimation/odometry_fusion.py#L86)).
- Output: `build_rigid_body_state`, `compute_base_state_covariance` ([`odometry_output.py:180-260`](../state_estimation/odometry_output.py#L180)).

The header of `odometry_fusion.py` still reads "Proposed ... not wired; nothing in the node or the replay calls it", which is no longer true for the functions the node imports (status-word mismatch; documentation only).

## 6. Traceability state

- Only nine `eq:` labels exist in section 03 (`eq:se-foot-measurement`, `eq:se-attitude-residual`, `eq:se-kalman-gain`, `eq:se-joseph-covariance`, `eq:se-stance-height-residual`, `eq:se-stance-height-jacobian`, `eq:se-measured-contact-mode`, `eq:se-normalized-innovation`, `eq:se-bias-increment`). The IMU model, nominal propagation, error dynamics, discrete process noise, contact threshold, kinematic residual, Jacobian, measurement noise, reset, odometry residual, covariance intersection, the sequential update and the increment gate are written in the reference but unlabelled. Backward traceability for those steps runs through `alg:` IDs (the pseudocode blocks), not through equation labels.
- [`GO2_TRACEABILITY_EQUATIONS.tsv`](../../../../../EECE555x_Project_Diagrams/docs/GO2_TRACEABILITY_EQUATIONS.tsv) contains no `eq:se-*` row; the nine labels above are not indexed there.
- The diagrams have no box for the sequential odometry update, the increment gate, the rolling shift as a separate operation, the stance-height update, or the timing gates of S1.
- `eq:se-normalized-innovation` (03.04) describes an innovation-consistency diagnostic that would expose finding H2; it exists only as a reference candidate and is not computed or logged.

## 7. Findings ranked by severity

Severity reflects the effect on the published estimate in the default profile: **High** can move the estimate by decimetres or degrees or corrupt a downstream decision; **Medium** biases or mis-weights the estimate in identifiable conditions; **Low** affects reported covariances, edge cases or documentation.

| ID | Severity | Step | Finding | Kind | Evidence |
|---|---|---|---|---|---|
| H1 | High | S14 | Increment gate stores a rejected sample as the next reference, so an odometry jump is admitted one sample later and its absolute residual pulls the filter; slow divergence below 0.05 m and 0.05 rad per 0.1 s also passes. | design defect (code matches 03.03 literally; 03.03 is under-specified) | `state_estimation_node.py:543-551`; Codex review F1 |
| H2 | High | S7-S14 | Position and yaw covariance are overconfident (filter reports 0.6 to 2 degrees of yaw sigma against 15 to 45 degrees of error). Causes consistent with the code: yaw and position are unobservable, and a standard EKF linearized at changing estimates acquires spurious yaw information; the no-contact rebuild resets $\mathbf P_{pp}$; no reset $\mathbf G$. Every gate or weighting that trusts $\mathbf P$ (chi-square gate, covariance intersection) fails as a result. | consistency gap | changelog `b1fe87a`; 03.03 "Validation on FAST-LIO"; no NIS/NEES logging (03.04) |
| H3 | High | S1 | In `joint_state_matching: latest` the joint sample is given the IMU stamp, so the `max_dt` age test cannot fail and stale encoder data is treated as current; contacts are stamp-matched while joints are arrival-matched. | undocumented timing contract | `state_estimation_node.py:450-453` |
| H4 | High | S1, S6 | (Corrected 2026-12-09: the cause is the unlumped `imu_link` of Legubiao's `gazebo.xacro`, present since 2026-11-30, not the sim merge; the sim is kept as is by the owner's decision; review §9.) The simulated gyro z channel alternates sign every 1 ms (about ±1.3 to ±2.0 rad/s, also when standing; x and y clean). The white-noise model of 01.01 does not hold; decimation and executor drops (L3, L8) alias the tone into a false yaw rate, and the unobservable yaw (H2) cannot reject it. Live heading error −76° after 60 s of walking. | simulator input defect (not filter code) | [`heading_drift_review_2026-12-09.md`](heading_drift_review_2026-12-09.md) §3 |
| M1 | Medium | S14 | No delay handling: a pose acquired at $t_o$ is compared with the state at $t$ ($\lvert t - t_o\rvert$ up to 50 ms; FAST-LIO is 21 to 44 ms late). At 0.5 m/s this biases the position residual by 1 to 2 cm and the yaw residual by $\dot\psi\,\Delta t$. | gap | `state_estimation_node.py:525`; `odometry_fusion.py:50`; interpolation stub unwired |
| M2 | Medium | S14 | Sequential update treats FAST-LIO as independent although it uses the same IMU topic; the covariance floor is a heuristic stand-in. | modelling assumption (open) | `go2_fast_lio.yaml:19`; 03.03 side-by-side |
| M3 | Medium | S11-S14 | Error reset $\mathbf G$ applied in the covariance-intersection branch only; not in the kinematic, height, orientation or sequential-odometry updates. | gap vs 03.02 "Error reset" | `ekf_core.py:1146, 1544`; `odometry_fusion.py:691` |
| M4 | Medium | S8 | Process-noise densities are not traceable to the sensor model ($\sigma_a$ about 70 x, $\sigma_g$ 4 to 6 x the VN-100 densities), were tuned against ground truth on the pre-2026-12-07 simulated IMU, and were not re-tuned after the simulated IMU changed; the filter's bias model is a random walk while the simulator's is Gauss-Markov. | mismatch (parameters) | `config/state_estimation.yaml` noise block; 01.01 Step 5 |
| M5 | Medium | S10 | All four feet are measured; swing feet are decoupled only by $\sigma_{\mathrm{sw}}$, touchdown re-anchoring is implicit, and contacts come from the raw threshold without the slip test, confidence or validity of 03.02. | mismatch vs 03.02 | `ekf_core.py:1109-1146`; stubs unwired |
| M6 | Medium | S4 | No-contact branch rebuilds the state with the initial covariance and feet at $z = 0$, instead of holding position and anchors. Height datum is reset on terrain; $\mathbf P_{pp}$ shrinks after drift. | mismatch vs 03.02 "Flight" | `state_estimation_node.py:479-483`; `ekf_core.py:458` |
| M7 | Medium | S14 | FAST-LIO's published pose covariance is block-swapped (position and rotation blocks exchanged) and one scan stale (first message zero); our step 4 adds the floor to it and rotates its rotation block under the fixed-axis convention, while FAST-LIO's is body-axis. Probably dominated by the floor; unmeasured. | third-party defect plus convention mismatch | `FAST_LIO/src/laserMapping.cpp:634-645`; `use-ikfom.hpp:12-21`; `odometry_fusion.py:239-243, 288-331` |
| M8 | Medium | S14 | The odometry anchor $\mathbf T_{WO}$ freezes the filter's tilt at the first sample and all six degrees of freedom are fused; a tilt error $\varepsilon_0$ biases roll and pitch permanently and leaks travel into height ($\Delta z \approx \varepsilon_0 s$). | design gap (03.03 does not specify the anchor's degrees of freedom) | `state_estimation_node.py:528-532`; `odometry_fusion.py:131-174`; `FAST_LIO/src/IMU_Processing.hpp:193` |
| L1 | Low | S14, S15 | Orientation-covariance convention differs between input (fixed parent axes) and output (base-axis right error); output should be $\hat{\mathbf R}\mathbf P_{\theta\theta}\hat{\mathbf R}^\top$ under `nav_msgs`. | mismatch (convention) | `odometry_output.py:109-135`; `odometry_fusion.py:288-330` |
| L2 | Low | S15 | Angular twist covariance uses the density $\sigma_g^2$ as a rate variance and omits $\mathbf P_{b_gb_g}$; linear twist covariance ignores the rotation-error coupling. | mismatch (units) | `odometry_output.py:139-147` |
| L3 | Low | S1, S4 | Decimation discards every second IMU sample instead of integrating it; a gap above `max_dt` restarts time without inflating $\mathbf P$. | undocumented | `state_estimation_node.py:442-447, 460-463` |
| L4 | Low | S6 | $g = 9.81$ against Gazebo's 9.80; the difference is left to the weakly observable $\hat b_{a,z}$. | documented choice | YAML `gravity` |
| L5 | Low | S2, S3, S12 | World datum is the plane of the foot-sphere centres, about 0.02 m above the ground, whereas the baseline subtracts the foot radius; absolute heights differ by $r_f$ between estimators and against the map. | undocumented datum | `go2_constants.py:21`; `ekf_core.py:435-437` |
| L6 | Low | S11, S14 | Gains and CI use explicit inverses of $\mathbf S$, $\mathbf P$ and $\boldsymbol\Lambda$; the robust `solve` is noted but not used. | deferred robustness (permitted) | `ekf_core.py:1036`; `odometry_fusion.py:438, 480` |
| L7 | Low | S14 | Body-to-base transform not applied to the odometry covariance (rotation and lever arm) when $\mathbf T_{\mathrm{body},B} \ne \mathbf I$. | documented assumption | `odometry_fusion.py:177-208` |
| L8 | Low | S1, S4 | Since `91778f6` (bounded executor) an overloaded node processes fewer IMU samples with a variable $\Delta t$ (bag replay 180-310 Hz of output instead of 500 Hz); $\mathbf F$ and $\mathbf Q$ use the actual step, so the propagation is consistent, but the zero-order-hold error grows with $\Delta t$, and the duplicated foot forces (2 kHz per foot) waste executor time. | undocumented | `state_estimation_node.py` `main`, `imu_callback`; [`memory_leak_code_review.md`](memory_leak_code_review.md) §7 |
| T1 | Traceability | all | Most steps have no `eq:` label; the EQUATIONS TSV has no `eq:se-*` rows; no diagram box for the sequential update, increment gate, stance-height update or timing gates. | traceability gap | Section 6 |
| T2 | Verification | S7, S10, S11 | No finite-difference test of the live $\mathbf F$, $\mathbf H$ or the reset; no static gravity-cancellation, covariance-symmetry or yaw-invariance test; no NIS logging. | verification gap | `test/test_ekf_core.py` |
| T3 | Documentation | S14 | `odometry_fusion.py` header still says "not wired". | status-word mismatch | `odometry_fusion.py:4-11` |

Recommended order of investigation (no change is approved by this audit): replay-based reproduction of H1 with a controlled A/B/C jump; NIS logging per measurement type to quantify H2; recording joint-state age at each tick for H3; then M1 to M6 one at a time on the same replay, as the math review handoff prescribes.
