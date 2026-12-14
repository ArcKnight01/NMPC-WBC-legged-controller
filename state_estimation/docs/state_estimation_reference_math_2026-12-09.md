# State estimation reference mathematics: first-principles Kalman filtering, multi-sensor fusion, and three implementations compared (2026-12-09)

**Status (2026-12-09): reference and teaching document; no code, parameter or equation was changed.** It accompanies the [code audit](state_estimation_code_audit_2026-12-09.md) of the same date, which carries the step-by-step verdicts for our code. A LaTeX version with numbered equations, cross-references and a bibliography, with the audit as Appendix A, is [`latex/state_estimation_math.pdf`](latex/state_estimation_math.pdf) (source `latex/state_estimation_math.tex`, `latex/state_estimation_math.bib`). The PDF numbers every equation; this Markdown version does not.

Order: Section 1 derives the Kalman filter from Bayes' rule up to a filter that merges an inertial motion model with any number of sensors, applies it to our estimator, and checks whether the current FAST-LIO fusion is correct (1.9). Section 2 maps three implementations onto that derivation: our `state_estimation`, legged_control, and the Legubiao quadruped_ros2_control baseline (including why a linear filter suffices there). Section 3 gives the estimator specified by the diagrams and the equation reference alone, Section 4 compares all four, and Section 5 lists the design decisions for the owner.

Labels: an `eq:` label is cited only where it exists in `EECE555x_Project_Diagrams/equations_reference/`; otherwise the equation is marked **Gap**. Algorithm and contract IDs (`alg:se-*`, `contract:se-*`) are the stable keys to the companion pseudocode. Third-party line numbers were checked against the checked-out trees on this date: legged_control at `traversability/src/reference/legged_control`, quadruped_ros2_control at `traversability/src/quadruped_ros2_control`, FAST-LIO at `traversability/src/FAST_LIO` (commit `cc3c9e8`).

## 0. Notation

Section 1 uses the notation of the EECE 5550 lectures (D. Saha, Lectures 06 and 07, which follow *Probabilistic Robotics*). The two common conventions swap the letters $R$ and $Q$; this is the most frequent source of confusion when reading the code beside the lecture.

| Quantity | EECE 5550 (used here) | EECE 5554, equation reference | Our code (`ekf_core.py`) |
|---|---|---|---|
| State | $x_t$ | $x_k$ | `EkfState` |
| Posterior (mean, covariance) | $\mu_t,\ \Sigma_t$ | $\hat x^+,\ P^+$ | `state`, `state.covariance` |
| Prior after prediction | $\hat\mu_t,\ \hat\Sigma_t$ | $\hat x^-,\ P^-$ | output of `apply_imu_prediction` |
| Linear process and input matrices | $A_{t-1},\ B_{t-1}$ | $F,\ G$ | `compute_process_jacobian` ($F$) |
| Nonlinear process model, Jacobian | $g_t,\ G_t$ | $f,\ F$ | `apply_imu_prediction`, $F$ |
| **Process noise covariance** | $\epsilon_t \sim \mathcal N(0, R_t)$ | $w \sim \mathcal N(0, Q)$ | `compute_process_noise` ($Q$) |
| Linear measurement matrix | $C_t$ | $H$ | |
| Nonlinear measurement model, Jacobian | $h_t,\ H_t$ | $h,\ H$ | `compute_measurement_jacobian` |
| **Measurement noise covariance** | $\delta_t \sim \mathcal N(0, Q_t)$ | $v \sim \mathcal N(0, R)$ | $N$, `odometry_covariance` |
| Kalman gain | $K_t$ | $K$ | `compute_kalman_gain` |
| Noise input matrix, white-noise covariance (extension) | $L_t,\ M_t$ | $G_c,\ Q_c$ | `compute_noise_input_matrix` (unwired) |
| Error state (extension) | $\delta x$, $\mathrm{Exp}$ | $\delta\mathbf x$ | `update_state_with_error` |
| Reset Jacobian (extension) | $J_t$ | $\mathbf G$ | `compute_reset_jacobian` |
| Rotation $B \to W$ (extension) | $R_{WB}$ | $\mathbf R$ | `state.rotation` |

Extensions to the lecture's notation: the lecture's $R_t$ (process noise) collides with the robot's rotation, so a rotation here always carries frame subscripts ($R_{WB}$, $R_{WO}$) and a covariance a time subscript ($R_t$); the noise input $\epsilon_t = L_t w_t$, $w_t \sim \mathcal N(0, M_t)$, connects $R_t = L_t M_t L_t^\top$ with sensor noise densities; the lecture's $G_t$ is the process Jacobian, so the noise input matrix is $L_t$ and the reset Jacobian $J_t$. Vectors are not bold, as in the lecture. $W$ is the world frame (`odom`, z up), $B$ the base (URDF trunk, coincident with `imu_link`), $O$ the external odometry's frame; feet are FL, FR, RL, RR.

## 1. From Bayes' rule to multi-sensor fusion

### 1.1 Bayesian estimation

Bayes' rule (Lecture 06, slides 17 to 18) states how an observation $z$ changes a density over the state $x$:

$$
p(x \mid z) = \frac{p(z \mid x)\,p(x)}{p(z)} = \eta\,p(z \mid x)\,p(x)
$$

with prior $p(x)$, likelihood $p(z \mid x)$, evidence $p(z)$, posterior $p(x \mid z)$, and $\eta = 1/p(z)$ a normalizer. The belief at time $t$ is the posterior given all controls and measurements so far, $bel(x_t) = p(x_t \mid u_{0:t-1}, z_{1:t})$ (Lecture 07, slide 7). For a Markov state and measurements that depend only on the current state, it obeys a two-step recursion (slides 8 and 10):

$$
\overline{bel}(x_t) = \int p(x_t \mid x_{t-1}, u_{t-1})\,bel(x_{t-1})\,dx_{t-1}\ \ \text{(prediction; process model)},\qquad bel(x_t) = \eta\,p(z_t \mid x_t)\,\overline{bel}(x_t)\ \ \text{(update; measurement model)}
$$

Every filter in this document implements these two lines. "Update", "measurement update" and "correction" name the same operation. The Kalman filter restricts all densities to Gaussians,

$$
p(x) = (2\pi)^{-n/2}\det(\Sigma)^{-1/2}\exp\!\big(-\tfrac12(x - \mu)^\top\Sigma^{-1}(x - \mu)\big),\qquad x \sim \mathcal N(\mu, \Sigma) \Rightarrow Ax + b \sim \mathcal N(A\mu + b,\ A\Sigma A^\top)
$$

The affine property keeps the prediction Gaussian; the product of two Gaussian exponents is a Gaussian exponent, which keeps the update Gaussian (slides 11 to 14).

### 1.2 Scalar Kalman filter with one measurement

**Prediction.** Belief $x_{t-1} \sim \mathcal N(\mu_{t-1}, \Sigma_{t-1})$, process model $x_t = A_{t-1}x_{t-1} + B_{t-1}u_{t-1} + \epsilon_{t-1}$, $\epsilon_{t-1} \sim \mathcal N(0, R_{t-1})$ independent of $x_{t-1}$ (slide 13). Means and variances of independent terms add:

$$
\hat\mu_t = A_{t-1}\mu_{t-1} + B_{t-1}u_{t-1},\qquad \hat\Sigma_t = A_{t-1}^2\Sigma_{t-1} + R_{t-1}
$$

**Update.** A sensor reads $z_t = C_t x_t + \delta_t$, $\delta_t \sim \mathcal N(0, Q_t)$. Correct the prediction in proportion to the innovation $z_t - C_t\hat\mu_t$, the part of the reading the prediction did not explain: $\mu_t = \hat\mu_t + K_t(z_t - C_t\hat\mu_t)$. With prior error $\hat e_t = x_t - \hat\mu_t$, the posterior error and its variance are

$$
e_t = (1 - K_tC_t)\,\hat e_t - K_t\delta_t,\qquad \Sigma_t(K_t) = (1 - K_tC_t)^2\hat\Sigma_t + K_t^2Q_t
$$

The best gain minimizes the variance:

$$
\frac{d\Sigma_t}{dK_t} = -2C_t(1 - K_tC_t)\hat\Sigma_t + 2K_tQ_t = 0 \quad\Rightarrow\quad K_t = \frac{\hat\Sigma_tC_t}{C_t^2\hat\Sigma_t + Q_t},\qquad \Sigma_t = (1 - K_tC_t)\hat\Sigma_t \iff \Sigma_t^{-1} = \hat\Sigma_t^{-1} + C_t^2Q_t^{-1}
$$

The second derivative $2C_t^2\hat\Sigma_t + 2Q_t > 0$ confirms a minimum. The right-hand form is the information form of slide 17: inverse variances of prior and measurement add. Bayes' rule gives the same result: the product of likelihood and prior is a Gaussian whose curvature is $C_t^2/Q_t + 1/\hat\Sigma_t$ (slides 14 to 16). For Gaussian noise the minimum-variance linear estimate and the Bayesian posterior mean coincide.

Example (slides 21 to 23): prior $\mathcal N(0, 2^2)$, $C_t = 1$, $Q_t = 1$, $z_t = 5$ gives $K_t = 4/5 = 0.8$, $\mu_t = 4$, $\Sigma_t = 0.8$.

### 1.3 Scalar state, two measurements

Two sensors read the same $x_t$ at the same instant, $z_j = C_jx_t + \delta_j$, $\delta_j \sim \mathcal N(0, Q_j)$, independent.

**Batch (stacked).** $z_t = (z_1, z_2)$, $C_t = (C_1, C_2)^\top$, $Q_t = \mathrm{diag}(Q_1, Q_2)$. The posterior has three Gaussian factors:

$$
\Sigma_t^{-1} = \hat\Sigma_t^{-1} + \frac{C_1^2}{Q_1} + \frac{C_2^2}{Q_2},\qquad \mu_t = \Sigma_t\Big(\frac{\hat\mu_t}{\hat\Sigma_t} + \frac{C_1z_1}{Q_1} + \frac{C_2z_2}{Q_2}\Big)
$$

**Inverse-variance weighting.** With $C_j = 1$ and a flat prior: $\mu_t = (z_1/Q_1 + z_2/Q_2)/(1/Q_1 + 1/Q_2)$, $\Sigma_t = (1/Q_1 + 1/Q_2)^{-1}$. Each sensor is weighted by its information $1/Q_j$.

**Sequential.** Update with $z_1$, then use that posterior as the prior for $z_2$: $\Sigma^{(1)} = (\hat\Sigma_t^{-1} + C_1^2/Q_1)^{-1}$, then $\Sigma_t = ((\Sigma^{(1)})^{-1} + C_2^2/Q_2)^{-1}$, which is the batch result. The order does not matter, and the first reading is not overwritten: it is carried in the prior of the second update.

Example: continue 1.2 with $z_2 = 3$, $Q_2 = 1$. Sequential: $K^{(2)} = 0.8/1.8 = 0.444$, $\mu_t = 4 + 0.444(3 - 4) = 3.556$, $\Sigma_t = 0.556 \cdot 0.8 = 0.444$. Batch: $\Sigma_t^{-1} = 1/4 + 1 + 1 = 2.25$, $\mu_t = (0 + 5 + 3)/2.25 = 3.556$.

### 1.4 Scalar state, $N$ measurements

By induction, $N$ independent readings give

$$
\Sigma_t^{-1} = \hat\Sigma_t^{-1} + \sum_{j=1}^N\frac{C_j^2}{Q_j},\qquad \mu_t = \Sigma_t\Big(\frac{\hat\mu_t}{\hat\Sigma_t} + \sum_{j=1}^N\frac{C_jz_j}{Q_j}\Big)
$$

so equal sensors and a flat prior give $\Sigma_t = Q/N$. This rests entirely on independence. If all readings share a common error $b$ (two estimators using the same IMU, or one slowly drifting sensor read $N$ times), $z_j = x_t + b + \delta_j$ with $b \sim \mathcal N(0, Q_b)$:

$$
\Sigma_{\text{claimed}} = \frac{Q}{N},\qquad \Sigma_{\text{true}} = \mathbb E\Big[\Big(\tfrac1N\textstyle\sum_j z_j - x_t\Big)^2\Big] = Q_b + \frac{Q}{N}
$$

With $Q_b = Q = 1$, $N = 2$: claimed 0.5, true 1.5; as $N \to \infty$ the filter claims zero against a floor $Q_b$. It is **overconfident**: later gains are too small, and tests that compare residuals with $\Sigma_t$ reject good data.

### 1.5 Vector state with matrix noise

Process model $x_t = A_{t-1}x_{t-1} + B_{t-1}u_{t-1} + \epsilon_{t-1}$, $\epsilon_{t-1} = L_{t-1}w_{t-1}$, $w_{t-1} \sim \mathcal N(0, M_{t-1})$, so $R_{t-1} = L_{t-1}M_{t-1}L_{t-1}^\top$. With $\hat e_t = A_{t-1}e_{t-1} + \epsilon_{t-1}$:

$$
\hat\mu_t = A_{t-1}\mu_{t-1} + B_{t-1}u_{t-1},\qquad \hat\Sigma_t = \mathbb E[\hat e_t\hat e_t^\top] = A_{t-1}\Sigma_{t-1}A_{t-1}^\top + R_{t-1}
$$

The off-diagonal entries matter: $A_{t-1}$ couples components (position integrates velocity), so after prediction their errors are correlated, and that correlation later lets a position reading correct velocity.

**Discretization.** For $\dot x = F_cx + L_cw$ with white-noise density $M_c$: $A_{t-1} \approx I + F_c\Delta t$, $R_{t-1} \approx L_cM_cL_c^\top\Delta t$ (first order; exact by Van Loan). A per-sample standard deviation enters as $\sigma^2$ without $\Delta t$ (equation reference 00.07 "Units").

**Matrix measurement noise.** $z_t = C_tx_t + \delta_t$, $\delta_t \sim \mathcal N(0, Q_t)$, $Q_t \in \mathbb R^{m\times m}$ symmetric positive definite. Example: a 3D position sensor $z_t = p_t + \delta_t$ that is noisier along its line of sight, $Q_S = \mathrm{diag}(\sigma_\parallel^2, \sigma_\perp^2, \sigma_\perp^2)$ in its own axes, has in the world frame the full matrix

$$
Q_t = R_{WS}\,Q_S\,R_{WS}^\top
$$

whose off-diagonal entries correlate the $x$ and $y$ errors. A covariance is always attached to a frame and an error convention.

**Gain.** For any gain, $e_t = (I - K_tC_t)\hat e_t - K_t\delta_t$ gives the Joseph form (`eq:se-joseph-covariance`); minimizing $\mathrm{tr}\,\Sigma_t$ gives the gain (`eq:se-kalman-gain`, slide 20):

$$
\Sigma_t = (I - K_tC_t)\hat\Sigma_t(I - K_tC_t)^\top + K_tQ_tK_t^\top,\qquad \frac{\partial\,\mathrm{tr}\,\Sigma_t}{\partial K_t} = -2(I - K_tC_t)\hat\Sigma_tC_t^\top + 2K_tQ_t = 0
$$

$$
S_t = C_t\hat\Sigma_tC_t^\top + Q_t,\qquad K_t = \hat\Sigma_tC_t^\top S_t^{-1},\qquad \Sigma_t = (I - K_tC_t)\hat\Sigma_t \iff \Sigma_t^{-1} = \hat\Sigma_t^{-1} + C_t^\top Q_t^{-1}C_t
$$

$S_t$ is the innovation covariance. The short form is exact only for the optimal gain; the Joseph form stays symmetric positive semidefinite for any gain and under rounding, which is why our code uses it.

**Worked two-state model: gyro as input, accelerometer angle as measurement.** The EECE 5554 attitude example (`lab4_formulas.md` 4.10 to 4.12, IMU Part IV p. 12 to 13) is this filter with $x_t = (\theta_t, \omega_{b,t})$, input the gyro rate $u_t = \omega_{M,t}$ and measurement the accelerometer tilt $z_t = \theta_{M,t}$:

$$
A = \begin{bmatrix}1 & -t_s\\ 0 & 1\end{bmatrix},\quad B = \begin{bmatrix}t_s\\ 0\end{bmatrix},\quad R_t = t_s^2\,\mathrm{diag}(\sigma_\omega^2, \sigma_\alpha^2),\qquad C = \begin{bmatrix}1 & 0\end{bmatrix},\quad Q_t = \sigma_\theta^2
$$

This is every inertial estimator here in miniature: the rate sensor is the **input** of the motion model, its noise is **process** noise, its bias is a state, and an independent sensor of the integrated quantity is the **measurement**. The complementary filter (`lab4_formulas.md` 2.5, "prediction plus correction") is the same structure with the gain frozen.

### 1.6 Nonlinear models: EKF and error-state filtering

For $x_{t+1} = g_t(x_t, u_t) + \epsilon_t$ and $z_t = h_t(x_t) + \delta_t$ (slides 24 to 32), the EKF linearizes about the current mean, $G_t = \partial g_t/\partial x\,(\mu_t, u_t)$, $H_t = \partial h_t/\partial x\,(\hat\mu_t)$, propagates the mean through the exact model and the covariance through the linearization:

$$
\hat\mu_{t+1} = g_t(\mu_t, u_t),\quad \hat\Sigma_{t+1} = G_t\Sigma_tG_t^\top + R_t;\qquad K_t = \hat\Sigma_tH_t^\top(H_t\hat\Sigma_tH_t^\top + Q_t)^{-1},\quad \mu_t = \hat\mu_t + K_t(z_t - h_t(\hat\mu_t)),\quad \Sigma_t = (I - K_tH_t)\hat\Sigma_t
$$

Linearization is accurate only while the uncertainty is small relative to the curvature (slide 28). Two consequences matter later: Jacobians evaluated at a changing estimate can create information in physically unobservable directions (yaw), and sequential updates relinearize at the partly corrected state, so they no longer equal a batch update exactly.

**Orientation (extension).** A rotation has three degrees of freedom but nine entries, and adding a correction to it does not give a rotation. The error-state EKF keeps the nominal rotation and estimates a 3-vector error with the right perturbation, additive errors for vectors, and a covariance $\Sigma_t$ of the error state:

$$
R_{WB} = \hat R_{WB}\,\mathrm{Exp}(\delta\theta),\qquad \delta x_{t+1} \approx G_t\,\delta x_t + L_tw_t,\qquad r_t = z_t \ominus h_t(\hat\mu_t) \approx H_t\,\delta x_t + \delta_t,\qquad \delta\hat x_t = K_t r_t
$$

where $\ominus$ is subtraction for vectors and $\mathrm{Log}(\hat R^\top R_z)$ for rotations. The estimated error is injected and zeroed, and the covariance re-expressed about the new nominal rotation (00.04 "Step 3"; **Gap** for a label):

$$
\hat p \leftarrow \hat p + \delta\hat p,\quad \hat R_{WB} \leftarrow \hat R_{WB}\mathrm{Exp}(\delta\hat\theta),\quad \delta\hat x \leftarrow 0,\qquad \Sigma_t \leftarrow J_t\Sigma_tJ_t^\top,\quad J_t \approx \mathrm{blockdiag}\big(I, \dots, I_3 - [\tfrac12\delta\hat\theta]_\times, \dots, I\big)
$$

### 1.7 Multi-sensor fusion with one motion model

**One belief, many sensors.** The filter holds one belief $(\mu_t, \Sigma_t)$. The motion model moves it forward; each sensor $j = 1..M$ has its own model $z_{j,t} = h_j(x_t) + \delta_{j,t}$, $\delta_{j,t} \sim \mathcal N(0, Q_j)$, $H_j = \partial h_j/\partial x$, and contributes rows to an update of that one belief, not another copy of the state. Each sensor adds its information $H_j^\top Q_j^{-1}H_j$ to the same matrix.

**Stacked.** Readings at one instant can be stacked, $z_t = (z_{1,t}; \dots; z_{M,t})$, $H_t = (H_1; \dots; H_M)$, $Q_t = [Q_{jk}]$. With independent errors ($Q_{jk} = 0$ for $j \ne k$):

$$
\Sigma_t^{-1} = \hat\Sigma_t^{-1} + \sum_{j=1}^M H_j^\top Q_j^{-1}H_j
$$

**Sequential.** $\Sigma^{(j)\,-1} = \Sigma^{(j-1)\,-1} + H_j^\top Q_j^{-1}H_j$ telescopes to the same sum. Three conditions make sequential and stacked identical: linear models, a common timestamp, block-diagonal $Q_t$. In an EKF the first fails mildly (relinearization, usually a small improvement). If $Q_{jk} \ne 0$, stack with the full $Q_t$; sequential updates as if independent count the shared error twice (1.4).

**Different rates.** Between readings the filter only predicts; at a reading's time $t_j$ it predicts to $t_j$ and applies the reading once. A fast sensor does not outweigh a slow one by being fast; an old slow reading is not forgotten (its effect is in the propagated belief and decays only through the process noise); a slow reading must not be re-applied at the fast rate.

**Asynchronous and delayed readings.** A reading acquired at $t_o$ and available at $t > t_o$ measures $x_{t_o}$: $z_o = h(x_{t_o}) + \delta_o$, not $h(x_t) + \delta_o$. Using the latter biases the residual by the motion over $t - t_o$. Exact remedies: buffer and replay (roll back, update, re-predict), or stochastic cloning (keep a copy of the pose at $t_o$ in the state, as in MSCKF). Approximate: shift the reading by the filter's own motion since $t_o$, or reject readings older than a bound.

**Correlated sources: covariance intersection.** When cross-correlations are unknown, covariance intersection (Julier and Uhlmann 1997) fuses estimates $(a, P_a)$, $(b, P_b)$ as

$$
P_c^{-1} = \omega P_a^{-1} + (1 - \omega)P_b^{-1},\qquad P_c^{-1}c = \omega P_a^{-1}a + (1 - \omega)P_b^{-1}b,\qquad \omega \in [0, 1]
$$

consistent for any correlation provided each input is consistent. With $P_a = P_b = 1$ it reports $P_c = 1$ for every $\omega$, where the Kalman update would claim 0.5. Equivalently a Kalman update with $P_a/\omega$ and $P_b/(1 - \omega)$.

**Gating and consistency.** Mahalanobis gate $D_t^2 = r_t^\top S_t^{-1}r_t$, $S_t = H_t\hat\Sigma_tH_t^\top + Q_t$, accept if $D_t^2 \le \chi^2_{m,1-\alpha}$. Valid only if $\hat\Sigma_t$ is consistent; with an overconfident filter it rejects precisely the readings that would correct the drift. A relative (increment) gate compares the sensor's motion between samples with the filter's and does not trust $\hat\Sigma_t$, but needs a rule for the reference after a rejection. Consistency is measured, not guessed, by the time-averaged normalized innovation (`eq:se-normalized-innovation`), which should be close to the residual dimension $m$:

$$
\overline{D^2} = \frac1T\sum_{t=1}^T r_t^\top S_t^{-1}r_t \approx m
$$

**General algorithm for $M$ sensors.** For each event in time order: an input sample triggers a prediction; a reading of sensor $j$ triggers prediction to its acquisition time, an optional gate, an update with $(h_j, H_j, Q_j)$, injection and reset. Readings with known correlation are stacked; sources with unknown correlation are fused by covariance intersection or given inflated $Q_j$.

```mermaid
%%{init: {"flowchart": {"curve": "step"}}}%%
flowchart LR
    IMU["IMU (1 kHz):<br/>input u_t"] --> P["PREDICT<br/>mu^ = g(mu, u)<br/>Sigma^ = G Sigma G^T + R_t"]
    P --> B["one belief<br/>(mu_t, Sigma_t)"]
    LEG["legs + contact (500 Hz):<br/>h = R_WB^T (d_i - p), Q_kin"] --> U1["UPDATE 1"]
    B --> U1
    U1 --> U2["UPDATE 2 (optional):<br/>height, attitude"]
    LIO["FAST-LIO / VIO (10 Hz, late):<br/>h = (p, R_WB), Q_odo"] --> G{"gate"}
    U2 --> G
    G -- accept --> U3["UPDATE 3"]
    G -- reject --> NB["posterior"]
    U3 --> NB
    NB --> P
```

### 1.8 Our case: IMU-driven prediction, leg kinematics and external odometry

**State** (`ekf_core.py:142`, code order): $x_t = (p, v, R_{WB}, d_1..d_4, b_a, b_g)$, error $\delta x_t = (\delta p, \delta v, \delta\theta, \delta d_{1..4}, \delta b_a, \delta b_g) \in \mathbb R^{27}$; $d_i$ is the foot-sphere centre in $W$.

**Input: the IMU.** In simulation the IMU is the Gazebo IMU sensor exposed through ros2_control's `imu_sensor_broadcaster` (`/imu_sensor_broadcaster/imu`, 1 kHz), standing in for the Go2's onboard IMU; since 2026-12-07 its noise follows the VN-100 Allan model (01.01 Step 5). Its readings are the motion model's input:

$$
u_t = (\tilde a_t, \tilde\omega_t),\qquad \tilde a = R_{WB}^\top(a_W - g) + b_a + w_a,\qquad \tilde\omega = \omega_B + b_g + w_g
$$

**Process model $g_t$** (`apply_imu_prediction`, `ekf_core.py:764`; 03.01 "Nominal propagation", **Gap**), the rigid-body kinematics $\dot p = v$, $\dot v = a_W$, $\dot R_{WB} = R_{WB}[\omega_B]_\times$ with the IMU supplying $a_W$ and $\omega_B$:

$$
a_W = \hat R_{WB}(\tilde a - \hat b_a) + g,\quad \hat p_{t+1} = \hat p_t + \hat v_t\Delta t + \tfrac12 a_W\Delta t^2,\quad \hat v_{t+1} = \hat v_t + a_W\Delta t,\quad \hat R_{WB,t+1} = \hat R_{WB,t}\,\mathrm{Exp}((\tilde\omega - \hat b_g)\Delta t),\quad \hat d_{i,t+1} = \hat d_{i,t}
$$

with Jacobian blocks (`ekf_core.py:516`) $G_{pv} = \Delta t I$, $G_{v\theta} = -\hat R_{WB}[\hat a_B]_\times\Delta t$, $G_{vb_a} = -\hat R_{WB}\Delta t$, $G_{\theta\theta} = \mathrm{Exp}(\hat\omega_B\Delta t)^\top$, $G_{\theta b_g} = -\Delta t I$.

**Foot contact forces.** $c_i = \mathbb 1[\lVert\tilde f_i\rVert > F_{\mathrm{th}}]$, $F_{\mathrm{th}} = 15$ N (`contact.py:46`). The flag is not a measurement in our filter: it selects the anchor's process noise, so it enters the **prediction** through $R_t$ (`ekf_core.py:564`):

$$
R_t = \mathrm{diag}\big(\sigma_{pw}^2I_3,\ \sigma_a^2I_3,\ \sigma_g^2I_3,\ \sigma_{d,1}^2I_3, \dots, \sigma_{d,4}^2I_3,\ \sigma_{ba}^2I_3,\ \sigma_{bg}^2I_3\big)\Delta t,\qquad \sigma_{d,i} = \sigma_{\mathrm{st}}\ (c_i = 1),\ \ \sigma_{\mathrm{sw}}\ (c_i = 0)
$$

**Leg kinematics: what Pinocchio provides.** Pinocchio evaluates the forward kinematics of the URDF with a fixed base (`robot_model/forward_kinematics.py:21`): measured joint angles to foot positions in the base frame, $z_{i,t} = FK_i^B(\tilde q_t)$. The hips are intermediate frames of the same chain; their positions in $B$ are constant offsets of the rigid trunk (`robot_model/inverse_kinematics.py:45`) and carry no information about base motion, so only the feet are used. The measurement model (`eq:se-foot-measurement`; `ekf_core.py:914, 939, 1138`):

$$
h_{\mathrm{kin},i}(x_t) = R_{WB}^\top(d_i - p),\qquad H_{\mathrm{kin},i} = \big[-\hat R_{WB}^\top\ \ 0\ \ [\hat z_i]_\times\ \cdots\ \hat R_{WB}^\top\ (\text{at } \delta d_i)\ \cdots\ 0\ \ 0\big],\qquad Q_{\mathrm{kin}} = \sigma_{\mathrm{kin}}^2 I_{12},\ \ \sigma_{\mathrm{kin}} = 0.005\ \mathrm m
$$

Legs give velocity through the anchors and the correlations of 1.5: a stance anchor is nearly fixed; if the prediction moved $p$ wrongly, $z_i - \hat z_i$ shows it, and because $\hat\Sigma_t$ correlates $\delta p$ with $\delta v$, the gain also corrects $v$, tilt and biases. Legs cannot give absolute position or yaw: translating $p$ and all $d_i$ together, or rotating them together about the vertical, leaves every $h_{\mathrm{kin},i}$ and every IMU reading unchanged (03.01 "What is observable").

**External odometry (FAST-LIO, swappable).** FAST-LIO publishes its body pose in its frame $O$ (`camera_init`). The first time-aligned sample fixes $T_{WO}$ (`odometry_fusion.py:131`); later samples become pose measurements in $W$ (`odometry_fusion.py:247, 177, 334, 374, 212, 288`):

$$
T_{WO} = \hat T_{WB}(t_0)\,T_{\mathrm{body},B}^{-1}\,T_{O,\mathrm{body}}(t_0)^{-1},\qquad r_{\mathrm{odo}} = \begin{bmatrix}p_B^W - \hat p\\ \mathrm{Log}(\hat R_{WB}^\top R_B^W)\end{bmatrix},\qquad H_{\mathrm{odo}} = \begin{bmatrix}I_3 & 0 & 0 & \cdots\\ 0 & 0 & I_3 & \cdots\end{bmatrix}
$$

$$
Q_{\mathrm{odo}} = A\big(\Sigma_{\mathrm{msg}} + \mathrm{diag}(\sigma_p^2I_3, \sigma_\theta^2I_3)\big)A^\top,\quad A = \mathrm{blockdiag}(R_{WO}, R_{O,\mathrm{body}}^\top),\quad \sigma_p = 0.05\ \mathrm m,\ \sigma_\theta = 0.02\ \mathrm{rad}
$$

In the default `sequential` mode this is an ordinary EKF update in Joseph form after an increment gate (`state_estimation_node.py:541-547`).

```mermaid
%%{init: {"flowchart": {"curve": "step"}}}%%
flowchart LR
    IMU["IMU a~, w~"] --> PRED["PREDICT g_t<br/>input u = (a~, w~)<br/>noise R_t(c)"]
    FF["foot forces f_i"] --> CT["c_i = 1[norm(f_i) > F_th]"]
    CT --> PRED
    JS["joint angles q~"] --> FK["Pinocchio FK<br/>z_i = FK_i^B(q~)"]
    PRED --> KIN["UPDATE: legs<br/>h = R_WB^T (d_i - p)"]
    FK --> KIN
    LIO["FAST-LIO pose, 10 Hz"] --> ANC["anchor T_WO,<br/>pose in W"]
    KIN --> ODO["UPDATE: odometry<br/>h = (p, R_WB)"]
    ANC --> ODO
    KIN --> OUT["(mu_t, Sigma_t)<br/>Odometry"]
    ODO --> OUT
```

**"The motion model comes from Pinocchio": a gentle correction.** In our filter the motion (process) model is $g_t$ above, rigid-body kinematics driven by the IMU. Pinocchio is used only for $z_i = FK_i^B(\tilde q)$, the feet relative to the base, which is the **measurement**. Forward kinematics is a configuration-to-geometry map, not a time integrator; its output says where the feet are now, which is what a measurement does. Pinocchio could supply a motion model in two other designs, neither ours: (i) a dynamics model (contact forces and torques through RNEA or ABA) predicting accelerations instead of reading them from the IMU; (ii) contact-kinematic odometry, using the change of $p = d_i - R_{WB}z_i$ between ticks as a displacement input, in which case the encoders could no longer also serve as an independent correction.

**The owner's written understanding, confirmed or corrected.** Quoted from the review handoff (2026-12-09), the call handoff, and the owner's lecture transcriptions:

1. "**Correct and update mean the same step.**" Confirmed: only $(\mu_t, \Sigma_t)$ changes.
2. "Each sensor supplies rows, **not another copy of the state**." Confirmed. A per-sensor copy fused afterwards is a different architecture (track-to-track fusion), which needs covariance intersection or cross-covariance bookkeeping.
3. "The measurement variances sit on the diagonal of $R$; **they do not go in $Q$**." Confirmed for every sensor that enters as a measurement (our $Q_t$, the lecture's notation). The IMU is the exception: it is an input, so its noise goes into the process covariance, as the handoff itself says ("In our current architecture IMU noise enters $Q$ because the raw readings are used in prediction").
4. "A fast sensor does not automatically outweigh a slow one. Nor is an old slow reading forgotten." Confirmed (1.3, 1.7); the propagated influence decays through the process noise, so too small a process noise keeps trusting an old reading too long.
5. "Do not keep reapplying the last slow reading." Confirmed; our node consumes each FAST-LIO sample once (`state_estimation_node.py:527`).
6. "Independent linear measurements can be applied jointly or sequentially with equivalent results at the same timestamp. In an EKF, sequential relinearization can change the result; correlated observations are not ordinary independent sequential updates." Confirmed (1.7).
7. "The IMU is a measured input to a motion model, not a substitute for the model." Confirmed; the EECE 5554 attitude example in 1.5 is the one-dimensional version.
8. "**Forward kinematics itself is a configuration-to-geometry map, not a time integrator.**" Confirmed; see the Pinocchio paragraph above.
9. "Do not feed map height into forward kinematics." Confirmed: map height would be a separate measurement of $d_{i,z}$ with its own uncertainty, and correlated with our pose because the map is built from it.
10. "External odometry built from the same IMU and a map made from the current pose estimate must not be assumed independent of the estimator." Confirmed (1.4, 1.9). The current sequential update does make that assumption, mitigated only by the floor.
11. "**Linear does not mean planar.**" Confirmed: the baselines are linear because attitude is removed from the state (2.2.11); they estimate full 3D position and velocity.
12. Lecture: "Every observation reduces the posterior uncertainty, however noisy it is." Confirmed for the claimed uncertainty; the actual error shrinks only if $Q_t$ and the independence assumption are right (1.4), which is the overconfidence of audit finding H2.
13. The lecture and EECE 5554 name the process and measurement covariances "the other way round": confirmed (Section 0).
14. The complementary filter as "prediction plus correction": confirmed as a Kalman filter with its gain frozen; the Kalman filter computes the gain each step, which is what lets it weight sensors that come and go (contacts, odometry).

Where the confusion about "merging two sensors" most likely comes from: two different things are both called fusion. **(a)** Raw sensors inside one filter (IMU as input, legs as measurement): one belief, one update per reading. **(b)** The outputs of two estimators (our EKF and FAST-LIO, each built partly from the same IMU): their errors are correlated, so a plain Kalman update overcounts. IMU plus legs is case (a); our EKF plus FAST-LIO is case (b), currently treated with a case-(a) update and a heuristic floor.

### 1.9 Is external odometry fused correctly? A check of the FAST-LIO path

Applied to the code that runs when `external_odometry_topic` is set (`state_estimation_node.py:503-551`, `odometry_fusion.py:50-824`) and to FAST-LIO's publisher. Defaults: `sequential`, floor 0.05 m and 0.02 rad, increment gate 0.05 m and 0.05 rad per sample, alignment tolerance 0.05 s (`state_estimation_node.py:213-224`).

- **F1. Measurement model, Jacobian, sign: correct.** With $R_{WB} = \hat R_{WB}\mathrm{Exp}(\delta\theta)$, $\mathrm{Log}(\hat R_{WB}^\top R_B^W) \approx \delta\theta + n_\theta$ and $p_B^W - \hat p = \delta p + n_p$, so $H_{\mathrm{odo}}$ is as built (`odometry_fusion.py:374-403`); Joseph update (`:777-824`); each sample consumed once (`state_estimation_node.py:527`); frame chain correct; $T_{\mathrm{body},B} = I$ is right because FAST-LIO's body is `imu_link`, coincident with the trunk (`config/go2_fast_lio.yaml` header).
- **F2. Time-correlated absolute poses treated as white: incorrect.** FAST-LIO's error is a filter drift, nearly constant over 0.1 s, so each sample carries largely the same error $b$: the model of 1.4 with $N$ growing at 10 Hz. Each sample is fused as new information, so the claimed position and yaw variances keep shrinking while the true error is bounded below by the drift. This contributes directly to audit finding H2. Increments are much closer to independent, but alone they do not bound absolute drift.
- **F3. Shared IMU: double counting.** FAST-LIO uses the same `/imu_sensor_broadcaster/imu` (`config/go2_fast_lio.yaml:19`); prior and measurement are correlated; the floor is a heuristic stand-in (03.03 lists it as open).
- **F4. FAST-LIO's published covariance is block-swapped and one scan stale.** Its state is ordered $(p, \theta, \dots)$ (`FAST_LIO/include/use-ikfom.hpp:12-21`), but `publish_odometry` maps message rows $i < 3$ to state rows $i + 3$ and takes state columns 3 to 5 into message columns 0 to 2 (`src/laserMapping.cpp:636-645`): the message's position block holds the rotation covariance and its rotation block the position covariance. It fills the covariance after `publish` (`:634`), so message $k$ carries scan $k-1$'s covariance and the first message zeros. Our code adds the floor when the matrix is positive definite (`odometry_fusion.py:239-243`) and rotates the rotation block as a fixed-axis covariance (`:288-331`), whereas FAST-LIO's rotation error is body-axis. The floor usually dominates, so the effect is likely small; it is unmeasured, and FAST-LIO's position variance (m²) placed in the rotation block is the term most likely to matter.
- **F5. No latency compensation.** FAST-LIO stamps the scan end and publishes 21 to 44 ms later (changelog `b1fe87a`); our node compares it with the state at the current tick (`state_estimation_node.py:525`, `odometry_fusion.py:50`). With delay $\tau$: $\mathbb E[r_p] \approx -v\tau$, $\mathbb E[r_\psi] \approx -\dot\psi\tau$, i.e. 0.02 m and 0.02 rad at 0.5 m/s, 0.5 rad/s and 40 ms. The yaw bias equals the floor, so it matters during turns; each accepted sample pulls the estimate back toward where the robot was and, through the $v$ to $p$ correlation, lowers the velocity estimate.
- **F6. The anchor freezes the initial tilt and all six degrees of freedom are fused.** $T_{WO}$ is set once (`state_estimation_node.py:528-532`). FAST-LIO's `camera_init` is its initial IMU frame, not gravity-aligned (`FAST_LIO/src/IMU_Processing.hpp:193`), so the anchor's tilt is the filter's tilt estimate at $t_0$, error $\varepsilon_0$ included. Later updates pull roll and pitch toward that offset, and horizontal travel $s$ leaks into height as $\Delta z \approx \varepsilon_0 s$ (0.17 m for $0.5^\circ$ over 20 m). A yaw offset is harmless (gauge); a tilt offset is not. Fusing position and yaw only (4 degrees of freedom) avoids it.
- **F7. Gates.** The increment gate stores every sample, accepted or not, as the next reference (`state_estimation_node.py:551`; audit H1): a jump at B is rejected, C passes, and its absolute residual pulls the filter onto the jumped trajectory. The chi-square gate of the CI branch trusts the overconfident covariance; in the 2026-12-07 replay it rejected 552 of 643 samples and CI chose $\omega^* = 1$ (03.03 "Validation on FAST-LIO"). The CI formula is correct; its input is not consistent.
- **F8. No error reset after the sequential update** (`odometry_fusion.py:691` applies it in the CI branch only; audit M3). Odometry yaw corrections are the largest rotation corrections the filter makes.
- **F9. The source.** `lidar_type: 5` gives no per-point time, so scans are not de-skewed (`config/go2_fast_lio.yaml`); on a walking, turning robot this degrades FAST-LIO and makes jumps more likely, which is the case F7 lets through.

**Verdict.** The FAST-LIO update is algebraically correct (F1) and statistically incorrect: it treats time-correlated poses (F2) that share our IMU (F3) as independent white measurements, with a covariance that FAST-LIO publishes swapped and stale (F4), without latency compensation (F5), through an anchor that freezes the initial tilt (F6), behind a gate that admits jumps one sample late (F7), and without the error reset (F8). On the 2026-12-07 replay its net effect was beneficial (unfused 0.64 m and 13.8° final error; sequential with increment gate 0.22 m and 3.8°), so FAST-LIO is not the cause of the large errors seen without it. It can, however, cause estimator problems: steps in the published pose when a FAST-LIO jump is admitted, a lag bias during turns, slow height drift on long runs, and an overconfident covariance that defeats every covariance-based gate or weight. Diagnostic order (no change approved here): A/B replay with `external_odometry:=none` against `lio`; per-sensor normalized-innovation logging; the A/B/C jump test of the gate.

## 2. The three implementations

Sections 2.2 to 4 keep the bold notation of the equation reference: $\mathbf R = R_{WB}$, $\mathbf Q$ the process-noise covariance (the lecture's $R_t$) and $\mathbf R_{\mathrm{KF}}$ the measurement-noise covariance (the lecture's $Q_t$); $\mathbf d_i$ foot positions in $W$, $c_i$ contact flags, $\mathbf g = (0, 0, -9.81)$ m/s².

### 2.1 Implementation 1: our `state_estimation` package

Section 1.8 maps our filter onto the derivation, and the [code audit](state_estimation_code_audit_2026-12-09.md) checks every step. Error-state EKF on the 27-dimensional error, ticking at half the IMU rate (`imu_decimation: 2`), with sequential updates in the order legs, optional stance height, optional device attitude, optional external odometry (`ekf_core.py:1893`, `state_estimation_node.py:496-499`).

| Derivation (1.5 to 1.7) | Our filter | Code |
|---|---|---|
| $g_t$ | IMU-driven propagation (1.8) | `ekf_core.py:764` `apply_imu_prediction` |
| $G_t$ | error Jacobian (code name $F$) | `ekf_core.py:516` |
| $R_t$ (process noise) | contact-dependent diagonal (code name $Q$) | `ekf_core.py:564` |
| $\hat\Sigma_t = G\Sigma G^\top + R_t$ | covariance propagation | `ekf_core.py:605` |
| $h_{\mathrm{kin}}, H_{\mathrm{kin}}, Q_{\mathrm{kin}}$ | four feet stacked | `ekf_core.py:914, 939, 1138` |
| $K_t$ | explicit inverse | `ekf_core.py:1004` |
| Joseph form | all updates | `ekf_core.py:1039` |
| Injection | right perturbation | `ekf_core.py:1073` |
| Reset $J_t$ | CI branch only | `ekf_core.py:1292-1395` (stubs) |
| Stance height $h = d_{i,z}$ | optional, off | `ekf_core.py:1547-1643` |
| Device attitude $h = R_{WB}$ | optional, off | `ekf_core.py:1403-1508` |
| $h_{\mathrm{odo}}$ | sequential (default) or CI | `odometry_fusion.py:777, 629` |
| Gate | increment gate, or chi-square | `odometry_fusion.py:695-773, 554-625` |

### 2.2 Implementation 2: legged_control (Qiayuan Liao, ROS 1) `KalmanFilterEstimate`

Source: [`legged_estimation/src/LinearKalmanFilter.cpp`](../../../reference/legged_control/legged_estimation/src/LinearKalmanFilter.cpp) (abbreviated `LKF.cpp`), [`StateEstimateBase.cpp`](../../../reference/legged_control/legged_estimation/src/StateEstimateBase.cpp) (`SEB.cpp`). Reference write-up: 03.I3. Called once per controller tick by `LeggedController::updateStateEstimation` (`legged_controllers/src/LeggedController.cpp:146-177`), which reads joints, a boolean contact per foot (`:158-160`) and the IMU quaternion, gyro, accelerometer and their covariances.

```mermaid
%%{init: {"flowchart": {"curve": "step"}}}%%
flowchart LR
    IMUQ["IMU quaternion"] --> ZYX["theta = zyx(q) - offset<br/>(pass-through)"]
    GYR["gyro"] --> ZYX
    ACC["accelerometer"] --> U["u = R a + g"]
    ZYX --> U
    ZYX --> FK["FK with base at origin:<br/>r_i, r_dot_i (world-aligned)"]
    JS["joints q, q_dot"] --> FK
    CB["contact booleans<br/>(hardware layer)"] --> KAP["kappa_i = 1 or 100"]
    U --> PRED["predict:<br/>x = A x + B u,<br/>P = A P A^T + Q"]
    KAP --> PRED
    FK --> Y["y = (-r_i + r_f e_z, -r_dot_i, h_i)"]
    KAP --> UPD["update (LU solve),<br/>standard P form"]
    PRED --> UPD
    Y --> UPD
    UPD --> TOP{"external odometry<br/>arrived?"}
    EXT["/tracking_camera/odom/sample"] --> TOP
    TOP -- yes --> RST["hard reset of p and d_i,<br/>h_i = d_iz (stance)"]
    TOP -- no --> OUT["x_rbd, odom, pose"]
    RST --> OUT
    ZYX --> OUT
```

**2.2.1 State.** Eighteen entries (`LKF.cpp:18-21, 24`); attitude is not a state.

$$
\mathbf x = (\mathbf p,\ \mathbf v,\ \mathbf d_1,\dots,\mathbf d_4) \in \mathbb R^{18},\qquad \mathbf P_0 = 100\,\mathbf I_{18}\ \ (\texttt{LKF.cpp:41})
$$

**2.2.2 Orientation pass-through.** The IMU quaternion is converted to ZYX angles and written into the rigid-body state; the gyro is converted to a world angular velocity (`SEB.cpp:31-45`). The filter then treats $\mathbf R(\mathrm{zyx}(\tilde{\mathbf q}))$ as known and exact. **Gap** (no label; 03.I3 "Orientation passed through").

$$
\boldsymbol\theta_b = \mathrm{zyx}(\tilde{\mathbf q}) - \boldsymbol\theta_{\mathrm{offset}}
$$

**2.2.3 Process model: the IMU is the input.** Constant-acceleration kinematics with the world acceleration as input (`LKF.cpp:53-55, 114-115, 119`). **Gap**.

$$
\mathbf u = \mathbf R\,\tilde{\mathbf a} + \mathbf g,\qquad \mathbf A = \begin{bmatrix}\mathbf I_3 & \Delta t\,\mathbf I_3 & \mathbf 0\\ \mathbf 0 & \mathbf I_3 & \mathbf 0\\ \mathbf 0 & \mathbf 0 & \mathbf I_{12}\end{bmatrix},\qquad \mathbf B = \begin{bmatrix}\tfrac12\Delta t^2\,\mathbf I_3\\ \Delta t\,\mathbf I_3\\ \mathbf 0_{12\times3}\end{bmatrix}
$$

$$
\hat{\mathbf x}^- = \mathbf A\hat{\mathbf x} + \mathbf B\mathbf u,\qquad \mathbf P^- = \mathbf A\mathbf P\mathbf A^\top + \mathbf Q\quad(\texttt{LKF.cpp:119-121})
$$

No accelerometer bias is estimated; any bias integrates into $\mathbf v$ until the leg measurements remove it.

**2.2.4 Process noise** (`LKF.cpp:56-58, 82-85, 94-104`). Diagonal; the `task.info` numbers act as variance scales:

$$
\mathbf Q = \mathrm{diag}\Big(\tfrac{\Delta t}{20}q_p\mathbf I_3,\ \tfrac{9.81\,\Delta t}{20}q_v\mathbf I_3,\ \kappa_1 q_d\Delta t\,\mathbf I_3,\dots,\kappa_4 q_d\Delta t\,\mathbf I_3\Big),\qquad \kappa_i = \begin{cases}1, & c_i = 1\\ 100, & c_i = 0\end{cases}
$$

with $q_p = q_v = 0.02$, $q_d = 0.002$ (`legged_controllers/config/a1/task.info:310-319`, identical for the Go2 in Legubiao). The factors $1/20$ and $9.81/20$ are heuristic; they are not derived from an accelerometer noise density.

**2.2.5 Foot kinematics relative to the base.** Pinocchio forward kinematics with the base **position set to zero**, the IMU orientation, the base linear velocity zero and the world angular velocity (`LKF.cpp:64-80`). The outputs are world-aligned vectors from base to foot-sphere centre and their rates:

$$
{}^{W}\mathbf r_i = \mathbf R\,{}^{B}\mathbf r_i(\mathbf q),\qquad \dot{\mathbf r}_i = \boldsymbol\omega_W \times {}^{W}\mathbf r_i + \mathbf R\,\mathbf J_i(\mathbf q)\,\dot{\mathbf q}_i
$$

**2.2.6 Measurement model.** 28 rows: base-minus-foot position (12), base velocity from each foot (12), foot height (4). Observation matrix $\mathbf C$ (`LKF.cpp:29-38`) and data $\mathbf y$ (`LKF.cpp:109-111, 117-118`). **Gap**.

$$
\mathbf C\mathbf x = \Big(\big(\mathbf p - \mathbf d_i\big)_{i=1..4},\ \big(\mathbf v\big)_{i=1..4},\ \big(d_{i,z}\big)_{i=1..4}\Big),\qquad \mathbf y = \Big(\big(-{}^{W}\mathbf r_i + r_f\mathbf e_z\big),\ \big(-\dot{\mathbf r}_i\big),\ \big(h_i\big)\Big)
$$

Read row by row: the foot state is the **ground contact point** $\mathbf d_i = \mathbf p + {}^{W}\mathbf r_i - r_f\mathbf e_z$ ($r_f = 0.02$ m); a stance foot does not move, so $\mathbf v = -\dot{\mathbf r}_i$; and the foot sits at a remembered height $h_i$ (zero unless an external reset set it, 2.2.9).

**2.2.7 Measurement noise and contact handling** (`LKF.cpp:87-108`):

$$
\mathbf R_{\mathrm{KF}} = \mathrm{diag}\big(\kappa_i r_p\mathbf I_3\ (\times 4),\ \kappa_i r_v\mathbf I_3\ (\times 4),\ \kappa_i r_h\ (\times 4)\big),\qquad r_p = 0.005,\ r_v = 0.1,\ r_h = 0.01
$$

A swing foot is still measured; its process noise and all three of its measurement blocks are multiplied by 100. The contact boolean comes from the hardware layer, not from a force threshold inside the estimator: in Gazebo any contact on the foot link at the previous step (`legged_gazebo/src/LeggedHWSim.cpp:114-131`); on Unitree hardware $\tilde F_i > 40$ raw units (`legged_unitree_hw/src/UnitreeHW.cpp:81-83`).

**2.2.8 Update** (`LKF.cpp:122-134`). Innovation covariance, LU solve instead of an explicit inverse, standard (not Joseph) covariance form, then symmetrization:

$$
\mathbf S = \mathbf C\mathbf P^-\mathbf C^\top + \mathbf R_{\mathrm{KF}},\qquad \hat{\mathbf x} = \hat{\mathbf x}^- + \mathbf P^-\mathbf C^\top\mathbf S^{-1}(\mathbf y - \mathbf C\hat{\mathbf x}^-),\qquad \mathbf P = (\mathbf I - \mathbf P^-\mathbf C^\top\mathbf S^{-1}\mathbf C)\mathbf P^-
$$

This is the generic linear Kalman update; `eq:se-kalman-gain` is its gain, and the standard covariance form differs from `eq:se-joseph-covariance` only in numerical robustness.

**2.2.9 External odometry: hard reset, not fusion** (`LKF.cpp:142-145, 158-212, 214-217`). When a `nav_msgs/Odometry` from `/tracking_camera/odom/sample` has arrived since the last tick, it is applied after the Kalman update:

$$
\mathbf T_{VO} = \mathbf T_{VS}\,\mathbf T_{OS}^{-1}\ \ (\text{first message, via TF}),\qquad \mathbf T_{OB} = \mathbf T_{VO}^{-1}\,\mathbf T_{VS}\,\mathbf T_{BS}^{-1}
$$

$$
\hat{\mathbf p} \leftarrow \mathrm{trans}(\mathbf T_{OB}),\qquad \hat{\mathbf d}_i \leftarrow \mathbf p_i^{FK}(\hat{\mathbf p}, \mathbf R, \mathbf q) - r_f\mathbf e_z,\qquad h_i \leftarrow \hat d_{i,z}\ \text{if } c_i = 1
$$

$\hat{\mathbf v}$ and $\mathbf P$ are kept; the message covariance is ignored. The external source therefore **replaces** position rather than being weighted against it, and the remembered $h_i$ turn the following foot-height rows into a "stay at the height the camera last reported" constraint.

**2.2.10 Output** (`LKF.cpp:147-153`). $(\hat{\mathbf p}, \hat{\mathbf v})$ into $\mathbf x_{\mathrm{rbd}}$, together with the passed-through angles and world angular velocity; `odom` carries $\hat{\mathbf p}$, the IMU quaternion, the base-frame twist $\mathbf R^\top\hat{\mathbf v}$, the raw gyro, $\mathbf P_{pp}$, $\mathbf P_{vv}$ and the IMU covariances from the hardware handle.

**Mapping to the derivation (Section 1).** In the lecture's notation: $x_t = (p, v, d_{1..4})$; $A_{t-1} = \mathbf A$, $B_{t-1} = \mathbf B$, $u_{t-1} = R_{WB}\tilde a + g$ (2.2.3); process noise $R_t = \mathbf Q$ (2.2.4); $C_t = \mathbf C$ and $z_t = \mathbf y$ (2.2.6); measurement noise $Q_t = \mathbf R_{\mathrm{KF}}$ (2.2.7); the update is the linear filter of 1.5 in its short form (2.2.8). The external-odometry "update" of 2.2.9 is, in the language of 1.7, not fusion but replacement: position is overwritten (as if $Q_{\mathrm{odo}} = 0$) and the covariance is not updated.

**2.2.11 Why a linear Kalman filter suffices here.** The full problem is nonlinear because of orientation: $a_W = R_{WB}\tilde a + g$ and $p - d_i = -R_{WB}FK_i^B(q)$ multiply the unknown rotation by other quantities. legged_control and Legubiao remove the nonlinearity by **not estimating the rotation**: the IMU's internal attitude filter provides $R_{WB}$, and the estimator treats it as known and exact. With $R_{WB}$ fixed as data:

- the input $u_{t-1} = R_{WB}\tilde a + g$ is a known vector, so the process model is linear in $x_t$ with constant $A$ and $B$ (`LKF.cpp:53-55` depends on $\Delta t$ only);
- the measurement data $-R_{WB}FK_i^B(\tilde q) + r_f e_z$ is computed from known quantities, so the measurement is linear in $x_t$ with a constant $C$, built once in the constructor (`LKF.cpp:29-38`);
- all noises are additive Gaussians, so the problem is linear-Gaussian, and the Kalman filter of 1.5 is exact **conditional on $R_{WB}$ being exact**; no Jacobian, linearization point or error reset is needed.

The code confirms this: $R_{WB}$ appears only in $u$ (`LKF.cpp:114-115`) and in the measurement data through FK with the IMU orientation (`LKF.cpp:64-80`), never in $A$, $B$ or $C$.

What it costs:

1. **Attitude errors are neither corrected nor represented.** A tilt error $\varepsilon$ leaks gravity into the input, $\lVert\Delta u\rVert \approx g\varepsilon$ (0.1 m/s² for $\varepsilon = 0.01$ rad), which integrates into velocity until the leg rows pull it back; nothing in $\Sigma_t$ accounts for it. The leg kinematics contain attitude information (the $[\hat z_i]_\times$ column of $H_{\mathrm{kin}}$ in 1.8) but cannot use it to correct the IMU attitude.
2. **Correlated errors through the shared rotation are ignored.** The same $R_{WB}$ error enters $u$ and every row of $z_t$, so process and measurement errors are correlated, contrary to the filter's assumption.
3. **No biases.** An accelerometer bias is absorbed by the velocity rows as a persistent residual; yaw is whatever the IMU reports (magnetometer-aided or drifting).
4. **Heuristic noise.** The process noise of 2.2.4 is not derived from sensor densities.

What it buys: global convergence and a covariance that does not depend on the estimate, so there is no spurious yaw information of the kind that makes our EKF overconfident (audit H2); yaw is simply not estimated. This is also why the baselines run robustly with little tuning.

### 2.3 Implementation 3: Legubiao quadruped_ros2_control baseline `KalmanFilterEstimate` (OCS2 controller)

The Legubiao quadruped_ros2_control baseline (Legubiao's OCS2 MPC and WBC) selects `estimator_type: linear_kalman` by default ([`Ocs2QuadrupedController.h:99`](../../../quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/Ocs2QuadrupedController.h), created in `src/control/CtrlComponent.cpp:78-90`). Source: [`src/estimator/LinearKalmanFilter.cpp`](../../../quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/estimator/LinearKalmanFilter.cpp) (`QLKF.cpp`) and [`StateEstimateBase.cpp`](../../../quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/estimator/StateEstimateBase.cpp) (`QSEB.cpp`). Reference write-up: 03.I2. It is a line-for-line port of 2.2 with three changes; the mapping to the derivation and the argument of 2.2.11 apply unchanged.

```mermaid
%%{init: {"flowchart": {"curve": "step"}}}%%
flowchart LR
    SI["ros2_control state interfaces<br/>(read each 5 ms tick)"] --> JST["updateJointStates"]
    SI --> CON["updateContact:<br/>F_i > 4.0"]
    SI --> IMU["updateImu:<br/>zyx(q), omega_W"]
    IMU --> U["u = R a + g"]
    IMU --> FK["FK, base at origin"]
    JST --> FK
    CON --> KAP["kappa_i"]
    U --> PRED["predict"]
    KAP --> PRED
    FK --> Y["y (28), h_i = 0 always"]
    PRED --> UPD["update"]
    KAP --> UPD
    Y --> UPD
    UPD --> OUT["x_rbd, odom, pose<br/>(every tick)"]
    IMU --> OUT
```

**2.3.1 Same state, model, noise and update.** State dimensions `QLKF.cpp:25-29`; $\mathbf C$ `:35-44`; $\mathbf P_0 = 100\mathbf I$ `:47`; $\mathbf A$, $\mathbf B$, base $\mathbf Q$ `:60-66`; forward kinematics `:72-89`; $\mathbf Q$ scaling `:91-95`; $\mathbf R_{\mathrm{KF}}$ `:97-103`; swing inflation by 100 `:105-118`; measurement data `:120-122`; input $\mathbf u = \mathbf R\tilde{\mathbf a} + \mathbf g$ `:125-126`; prediction `:130-132`; update and symmetrization `:133-145`. All equations of 2.2.3 to 2.2.8 hold unchanged. Parameters: `go2_description/config/ocs2/task.info:236-245` ($r_f = 0.02$, $q_p = q_v = 0.02$, $q_d = 0.002$, $r_p = 0.005$, $r_v = 0.1$, $r_h = 0.01$).

**2.3.2 Change 1: contact from a force threshold inside the estimator** (`QSEB.cpp:23-24, 42-50`):

$$
c_i = \mathbb 1\big[\tilde F_i > F_{\mathrm{th}}\big],\qquad F_{\mathrm{th}} = 4.0\ \ (\texttt{go2\_description/config/gazebo.yaml:32})
$$

matching 03.02 "Contact detection" (unlabelled: **Gap**). The foot-force interfaces are declared in a different leg order from the contact flags (FL, RL, FR, RR against FL, FR, RL, RR; recorded in [`state_output_review.md`](state_output_review.md)); a trot hides the swap.

**2.3.3 Change 2: the foot height is always zero.** `feet_heights_` is set to zero (`QLKF.cpp:49`) and never written, because the external-odometry reset of 2.2.9 was removed. Every foot, stance or swing, is therefore pulled toward the plane $z = 0$ with variance $r_h = 0.01$ m² (swing: 1 m²):

$$
\mathbf y_{h,i} = 0 \quad\Longleftrightarrow\quad d_{i,z} \approx 0
$$

This is the cause of the documented odometry-height error on stairs and ramps (`locomotion_reference/docs/known_issue_odom_height.md`).

**2.3.4 Change 3: output and rate.** The filter runs at the controller rate, 200 Hz in Gazebo (`gazebo.yaml:29`), and publishes `odom` and `pose` every tick (`QSEB.cpp:86-87, 102-111`). The IMU orientation and gyro covariance assignments are commented out (`QSEB.cpp:73-75`), so those blocks of `odom` are uninitialized (`QLKF.cpp:176, 190`).

**2.3.5 What the baseline's attitude is.** Orientation is the device quaternion passed through (`QSEB.cpp:52-82`). In Gazebo before 2026-12-07 this was the true orientation; since then the simulated orientation carries the VN-100-derived drift and white noise (01.01 Step 7), which this filter cannot correct because attitude is not a state.

**2.3.6 Other estimators in the same repository.** `unitree_guide_controller` has its own linear KF ([`src/control/Estimator.cpp`](../../../quadruped_ros2_control/controllers/unitree_guide_controller/src/control/Estimator.cpp)): the same 18 states, $\mathbf u = \mathbf R\tilde{\mathbf a} + \mathbf g$ (`:199`), a full measured $\mathbf R_{\mathrm{KF}}$ (`:54-133`), process noise including $\mathbf B\mathbf C_u\mathbf B^\top$ (`:135-139`), contact taken from the **planned** gait with a phase window "trust" (`:161-179`), a Joseph-form update (`:207-219`) and a low-pass filter on velocity (`:221-227`). Its foot positions come from `getFeet2BPositions()`, which returns body-frame vectors with the rotation discarded (`src/robot/QuadrupedRobot.cpp:71-79`), whereas $\mathbf C$ expects world-aligned vectors; this appears to be a frame inconsistency of the port and is noted for completeness only, since the baseline used in this project is the OCS2 controller.

## 3. The estimator as specified by the diagrams and the equation reference alone

Sources: diagrams `se` (p. 7), `se_pred` (p. 8), `se_corr` (p. 9), `se_fuse` (p. 10); equation reference 00.04, 00.07, 01.01, 01.02, 03.01, 03.02, 03.03, 03.04. No code is consulted in this section. Where the reference leaves a quantity unspecified, it is marked **unspecified**.

```mermaid
%%{init: {"flowchart": {"curve": "step"}}}%%
flowchart LR
    FF["Scalar Foot Forces"] --> CCL["Classify Contacts<br/>c_meas = 1[F > F_th]"]
    CCL --> FVP["Predict Foot Velocity"]
    XP["Predicted Filter State"] --> FVP
    FVP --> SLIP["Test for Slip<br/>D_i^2 vs chi2"]
    SLIP --> CONF["Contact Confidence<br/>gamma_i"]
    CONF --> TCONF["Adjust for Terrain"]
    TCONF --> CV["Valid Stance Contacts"]
    IMU["IMU rate, specific force"] --> BIAS["Compensate Biases"]
    ORI["Device Orientation"] --> INIT["Initialize Filter"]
    BIAS --> PROP["Integrate R, v, p;<br/>anchors, bias walk"]
    CV --> LIN["Linearize Error Dynamics,<br/>contact-dependent Q_d"]
    PROP --> LIN
    LIN --> COV["P^- = F P F^T + Q_d"]
    COV --> XP
    JM["Joint Measurements"] --> FK["Foot Kinematics z_i"]
    FK --> TD["touchdown: re-anchor d_i"]
    CV --> TD
    TD --> STK["stack residuals<br/>(stance feet only)"]
    ORI --> ORU["orientation residual"]
    ORU --> STK
    XP --> STK
    STK --> KF["S, K, dx, inject,<br/>Joseph, reset G"]
    KF --> XK["Kinematically Corrected State"]
    ODO["External Odometry"] --> TS["Align Timestamps,<br/>Transform Frame"]
    TS --> RES["Pose Residual"]
    XK --> RES
    RES --> GATE["Mahalanobis gate"]
    GATE --> CI["Covariance Intersection"]
    CI --> XPOST["Posterior Filter State"]
    GATE -- reject --> XPOST
    XPOST --> OUT["x_rbd (36), contact mode,<br/>Odometry and TF, covariance"]
```

### 3.1 State and error state (03.01 "State")

$$
X = (\mathbf R_{WB},\ \mathbf p,\ \mathbf v,\ \mathbf b_a,\ \mathbf b_g,\ \mathbf d_1,\dots,\mathbf d_4),\qquad \delta\mathbf x = (\delta\boldsymbol\theta, \delta\mathbf p, \delta\mathbf v, \delta\mathbf b_a, \delta\mathbf b_g, \delta\mathbf d_{1..4}) \in \mathbb R^{27},\qquad \mathbf R = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)
$$

Labels: **Gap**. Initial values: **unspecified** (diagram box `se_pred:init` takes device orientation and base-relative foot positions).

### 3.2 IMU model (03.01 "IMU model"; 01.01)

$$
\tilde{\boldsymbol\omega} = {}^{B}\boldsymbol\omega + \mathbf b_g + \mathbf w_g,\qquad \tilde{\mathbf a} = \mathbf R^\top(\mathbf a_W - \mathbf g) + \mathbf b_a + \mathbf w_a,\qquad \dot{\mathbf b}_g = \mathbf w_{bg},\quad \dot{\mathbf b}_a = \mathbf w_{ba}
$$

Labels: **Gap**. Noise densities: **unspecified** in 03; 01.01 Step 5 gives the VN-100 values used by the simulator ($N_g \approx 1.05$ to $1.43\times10^{-4}$ rad/s/√Hz, $N_a \approx 1.9$ to $2.9\times10^{-3}$ m/s²/√Hz; bias as Gauss-Markov, `eq:sens-imu-gauss-markov-from-allan`).

### 3.3 Contact classification and validity (03.02 "Contact detection"; `se_corr` p. 9)

$$
c_{\mathrm{meas},i} = \mathbb 1\big[\tilde F_i > F_{\mathrm{th}}\big],\qquad \mathbf r_{\mathrm{slip},i} = \dot{\mathbf p}_i,\qquad D_i^2 = \mathbf r_{\mathrm{slip},i}^\top\mathbf S_i^{-1}\mathbf r_{\mathrm{slip},i}
$$

Then contact confidence, terrain adjustment and the valid stance set (`alg:se-compute-contact-confidence`, `alg:se-compute-terrain-adjusted-confidence`, `alg:se-is-stance-contact-valid`). Labels: **Gap**. $\mathbf S_i$, the gate level and $\gamma_{\min}$ are **unspecified**. Planned contact never overrides measured contact.

### 3.4 Nominal propagation (03.01 "Nominal propagation")

$$
\boldsymbol\omega_B = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g,\quad \mathbf a_B = \tilde{\mathbf a} - \hat{\mathbf b}_a,\quad \mathbf R_{k+1} = \mathbf R_k\mathrm{Exp}(\boldsymbol\omega_B\Delta t),\quad \mathbf a_W = \mathbf R_k\mathbf a_B + \mathbf g
$$

$$
\mathbf v_{k+1} = \mathbf v_k + \mathbf a_W\Delta t,\qquad \mathbf p_{k+1} = \mathbf p_k + \mathbf v_k\Delta t + \tfrac12\mathbf a_W\Delta t^2,\qquad \mathbf d_{i,k+1} = \mathbf d_{i,k}
$$

Labels: **Gap**. `alg:se-apply-imu-prediction`.

### 3.5 Error dynamics, discretization and covariance (03.01 "Covariance propagation"; 00.07 "Step 3")

$$
\delta\dot{\mathbf v} = -\mathbf R[\mathbf a_B]_\times\delta\boldsymbol\theta - \mathbf R\,\delta\mathbf b_a - \mathbf R\,\mathbf w_a,\qquad \delta\dot{\boldsymbol\theta} = -[\boldsymbol\omega_B]_\times\delta\boldsymbol\theta - \delta\mathbf b_g - \mathbf w_g,\qquad \delta\dot{\mathbf p} = \delta\mathbf v
$$

$$
\boldsymbol\Phi = e^{\mathbf F_c\Delta t}\approx \mathbf I + \mathbf F_c\Delta t,\qquad \mathbf Q_d \approx \mathbf G_c\mathbf Q_c\mathbf G_c^\top\Delta t\ \ (\text{or Van Loan}),\qquad \mathbf P^- = \mathbf F_k\mathbf P^+\mathbf F_k^\top + \mathbf Q_{d,k}
$$

$$
\mathbf Q_{d_i} = \begin{cases}\sigma_{\mathrm{foot}}^2\mathbf I_3\Delta t, & c_i = 1\\ 10^2\text{ to }10^6\text{ times larger}, & c_i = 0\end{cases},\qquad \Delta\mathbf P_b = \mathbf Q_{b,c}\Delta t\ \ (\texttt{eq:se-bias-increment})
$$

Labels: **Gap** except `eq:se-bias-increment`. The diagram's anchor noise takes the **valid** stance contacts of 3.3 (box `se_pred:cv`), not the raw flags.

### 3.6 Touchdown and flight (03.02 "Touchdown and flight handling")

$$
\text{touchdown } (c_i: 0 \to 1):\quad \hat{\mathbf d}_i = \hat{\mathbf p} + \hat{\mathbf R}\,\mathbf z_i,\ \text{ with its rows and columns of } \mathbf P \text{ rebuilt}
$$

Flight (no contact for 0.5 s): position and anchors held, re-initialized at the next touchdown. Labels: **Gap**. The covariance rebuild formula, and what happens to $\mathbf v$ during flight, are **unspecified** (the implemented stub derives $\mathbf P_{d_id_i} = \mathbf A_i\mathbf P\mathbf A_i^\top + \mathbf R\mathbf R_{\mathrm{KF},i}\mathbf R^\top$ itself, `alg:se-compute-touchdown-covariance`).

### 3.7 Kinematic and orientation measurements (03.02)

$$
\mathbf z_i = FK_i^B(\tilde{\mathbf q}_j),\qquad \hat{\mathbf z}_i = \hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p})\ \ (\texttt{eq:se-foot-measurement}),\qquad \mathbf r_i = \mathbf z_i - \hat{\mathbf z}_i\ \ \text{(stance feet only)}
$$

$$
\mathbf H_i = \big[\,[\hat{\mathbf z}_i]_\times\ \ -\hat{\mathbf R}^\top\ \ \mathbf 0\ \ \mathbf 0\ \ \mathbf 0\ \cdots\ \hat{\mathbf R}^\top\ \cdots\big],\qquad \mathbf R_{\mathrm{KF},i} = \mathbf R_s + \mathbf J_{j,i}\boldsymbol\Sigma_q\mathbf J_{j,i}^\top
$$

$$
\mathbf r_{\mathrm{ori}} = \mathrm{Log}\big(\hat{\mathbf R}^\top\mathbf R_{\mathrm{imu}}\big)\ \ (\texttt{eq:se-attitude-residual}),\ \text{added "if enabled"}
$$

No zero-height assumption is made about the feet. $\mathbf R_s$, $\boldsymbol\Sigma_q$ and the orientation noise are **unspecified**.

### 3.8 Kalman correction and reset (03.02 "Kalman correction"; 00.04 "Step 3")

$$
\mathbf S = \mathbf H\mathbf P^-\mathbf H^\top + \mathbf R_{\mathrm{KF}},\qquad \mathbf K = \mathbf P^-\mathbf H^\top\mathbf S^{-1}\ \ (\texttt{eq:se-kalman-gain}),\qquad \delta\hat{\mathbf x} = \mathbf K\mathbf r,\qquad \hat{\mathbf R}^+ = \hat{\mathbf R}^-\mathrm{Exp}(\delta\hat{\boldsymbol\theta})
$$

$$
\mathbf P = (\mathbf I - \mathbf K\mathbf H)\mathbf P^-(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\mathbf R_{\mathrm{KF}}\mathbf K^\top\ \ (\texttt{eq:se-joseph-covariance}),\qquad \mathbf P^+ = \mathbf G\mathbf P\mathbf G^\top,\ \ \mathbf G \approx \mathbf I - [\tfrac12\delta\hat{\boldsymbol\theta}]_\times \text{ on the rotation block}
$$

### 3.9 Odometry fusion (03.03, proposed in the diagram)

$$
\mathbf r_{\mathrm{odo}} = \begin{bmatrix}\mathbf p_{\mathrm{odo}} - \hat{\mathbf p}\\ \mathrm{Log}(\hat{\mathbf R}^\top\mathbf R_{\mathrm{odo}})\end{bmatrix},\qquad \boldsymbol\Lambda = \omega\mathbf P^{-1} + (1-\omega)\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\mathbf H,\qquad \delta\mathbf x = \boldsymbol\Lambda^{-1}(1-\omega)\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\mathbf r_{\mathrm{odo}},\qquad \mathbf P^+ = \boldsymbol\Lambda^{-1}
$$

with $\omega^*$ minimizing $-\log\det\boldsymbol\Lambda$ or $\mathrm{tr}\,\boldsymbol\Lambda^{-1}$, and a Mahalanobis gate before fusion. Labels: **Gap**. The 03.03 section "Validation on FAST-LIO (2026-12-07)" then records that this form gave FAST-LIO zero weight and adds the sequential update with the increment gate as a validated fallback (Section 1.7 and 1.9). The diagram still draws covariance intersection. Time alignment and the frame transform are boxes (`se_fuse:ts`, `se_fuse:ft`) whose equations are **unspecified** beyond the `alg:` blocks.

### 3.10 Output (03.03 "Output assembly")

$$
\mathbf x_{\mathrm{rbd}} = (\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, \boldsymbol\omega_b, \mathbf v_b, \dot{\mathbf q}_j) \in \mathbb R^{36},\quad \boldsymbol\theta_b = \mathrm{zyx}(\hat{\mathbf R}),\quad \boldsymbol\omega_b = \hat{\mathbf R}(\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g),\quad \mathrm{mode} = 8c_1 + 4c_2 + 2c_3 + c_4\ \ (\texttt{eq:se-measured-contact-mode})
$$

plus `nav_msgs/Odometry`, the `odom -> base` transform and an exported covariance (`se_fuse:cexp`, formula **unspecified** in 03; `alg:se-compute-base-state-covariance`).

### 3.11 What the reference leaves open

Noise values and units for $\mathbf Q_c$, $\mathbf R_s$, $\boldsymbol\Sigma_q$ and orientation; slip-test covariance and gate; touchdown covariance; flight velocity; how measurements of different timestamps are aligned (only the box exists); the shared-IMU correlation of the sequential update ("open question to the owner", 03.03); consistency monitoring (03.04 offers `eq:se-normalized-innovation` as a diagnostic only). Each of these is a decision in Section 5.

## 4. Comparison across the four estimators

"Ours" is `devel` at `e47ddec` plus the memory fix `91778f6` (bounded executor and joint history; no equation changed) with [`config/state_estimation.yaml`](../config/state_estimation.yaml); the full audit is in the [code audit](state_estimation_code_audit_2026-12-09.md).

| Aspect | legged_control `KalmanFilterEstimate` | Legubiao OCS2 `KalmanFilterEstimate` | Reference design (diagrams + equations) | Ours (`state_estimation`) |
|---|---|---|---|---|
| Filter type | Linear KF | Linear KF | Error-state EKF on $SO(3)$ | Error-state EKF on $SO(3)$ |
| State | $\mathbf p, \mathbf v, \mathbf d_{1..4}$ (18) | same (18) | $\mathbf R, \mathbf p, \mathbf v, \mathbf b_a, \mathbf b_g, \mathbf d_{1..4}$ (27 error) | same 27, order $p, v, \theta, d, b_a, b_g$ |
| Attitude | IMU quaternion passed through | IMU quaternion passed through | estimated (gyro + kinematics), optional IMU attitude measurement | estimated; IMU attitude used at start-up and in the no-contact rebuild; measurement update optional (off) |
| Biases | none | none | $\mathbf b_a, \mathbf b_g$ random walk | $\mathbf b_a, \mathbf b_g$ random walk |
| IMU role | input $\mathbf u = \mathbf R\tilde{\mathbf a} + \mathbf g$ | input | input (prediction) | input (prediction) |
| Discretization, $\mathbf Q$ | Euler; heuristic diagonal ($\Delta t/20$, $9.81\Delta t/20$) | same | $\mathbf G_c\mathbf Q_c\mathbf G_c^\top\Delta t$ or Van Loan | one-step $\mathbf F$ (second order in $p$); diagonal densities times $\Delta t$ |
| Foot point | ground contact (sphere centre minus $r_f\mathbf e_z$) | same | not stated | sphere centre |
| Kinematic measurement | $\mathbf p - \mathbf d_i$ world-aligned, rotation known | same | $\hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p})$ in $B$, rotation Jacobian | same as reference, all four feet |
| Velocity measurement | $\mathbf v = -\dot{\mathbf r}_i$ per foot | same | none | none |
| Height measurement | $d_{i,z} = h_i$ (last external reset, else 0) | $d_{i,z} = 0$ always | none ("no zero-height assumption") | optional $d_{i,z} = 0$ for stance feet (off; on in one profile) |
| Contact source | boolean from hardware (Gazebo contact; Unitree force > 40) | $\tilde F_i > 4.0$ | $\tilde F_i > F_{\mathrm{th}}$, then slip test and confidence | $\lVert\tilde{\mathbf f}_i\rVert > 15$ N, freshness gate, optional hysteresis |
| Swing feet | $\mathbf Q$ and $\mathbf R$ times 100, still measured | same | anchor noise very large, stance-only residual | anchor noise $\sigma_{\mathrm{sw}} = 100$ m/√s, still measured |
| Touchdown | implicit | implicit | explicit re-anchoring with covariance rebuild | implicit (stub unwired) |
| No contact | nothing special | nothing special | hold position and anchors | rebuild state and covariance every tick after 0.5 s |
| Covariance update | standard form, symmetrized | same | Joseph form, then reset $\mathbf G$ | Joseph form, no reset (reset only in CI branch) |
| Extra sensors | external pose: hard reset of $\mathbf p$ and feet, covariance ignored | none | external pose by covariance intersection with Mahalanobis gate | external pose by sequential EKF update with increment gate (default) or CI with chi-square gate |
| Latency handling | none | none | "Align Timestamps" box, no equation | nearest IMU tick within 50 ms, no compensation |
| Rate | controller rate (1 kHz Gazebo) | 200 Hz | unspecified | IMU rate / 2 (500 Hz) |
| Output | $\mathbf x_{\mathrm{rbd}}$, `odom`, `pose` (at most 200 Hz) | $\mathbf x_{\mathrm{rbd}}$, `odom`, `pose` every tick | $\mathbf x_{\mathrm{rbd}}$, contact mode, `Odometry`, TF, covariance | `Odometry` (base or world twist), optional TF, per-foot measured contact |

## 5. Design decisions for the owner

Each decision lists the options, the trade-offs, what the references do, and the most conservative default, meaning the choice that changes current behaviour least and does not increase the filter's claimed confidence. The defaults are the state of `devel` unless stated, and they hold until the owner decides. No decision is taken here.

1. **Filter family.** (a) Error-state EKF on $SO(3)$ (current); (b) linear KF with IMU attitude passed through (both baselines, 2.2.11); (c) contact-aided invariant EKF (03.A1; Hartley et al. 2020); (d) UKF (03.A3); (e) sliding-window smoother or factor graph (03.A4). (b) is simple and robust but inherits every device-attitude error and cannot estimate biases; (c) has estimate-independent error dynamics, which removes the spurious yaw information of (a); (e) handles delayed data and correlations best but is a larger change. References: both baselines use (b); the design specifies (a). Default: (a); the restoration handoff forbids replacing it with (b) by inference.
2. **Rotation error convention and the reset.** Right error with no reset (current live path); right error with the reset after every update (03.02); left or invariant error. Omitting the reset in some branches and applying it in others (current) is inconsistent. Default: keep until a finite-difference test of $G_t$, $H_t$ and $J_t$ exists; then apply the reset uniformly as one approved change.
3. **State vector contents.** Keep 27 states; replace the anchors by velocity rows $v = -(\omega \times r_i + R_{WB}J_i\dot q_i)$; add terrain height, an IMU-to-base extrinsic or an odometry time offset. Baselines use anchors and velocity rows; the design uses anchors only. Default: 27 states.
4. **IMU as process input or as measurement** (1.5, 1.8). Input (current, all references, FAST-LIO itself) or measurement with $\omega$ and $a$ in the state. Default: input.
5. **Use of the device orientation** (Go2 onboard attitude, or the VN-100 in the lab). Start-up only (`filter`, current); tilt update (`imu_tilt`); full update (`imu_full`); pass-through (baselines). As a measurement it double-counts the gyro and accelerometer (1.4). Default: `filter`; if enabled later, inflate `noise.orientation_noise` well above 0.01 rad and prefer `imu_tilt`.
6. **Kinematic update: all four feet or stance only, and touchdown re-anchoring.** Four feet with large swing noise and implicit re-anchoring (current, baselines); stance-only residual with explicit re-anchoring and covariance rebuild (03.02; stubs implemented, unwired). Default: four feet; compare both on the same replay first.
7. **Contact detection source and threshold.** Force threshold 15 N (current); hysteresis; slip test and confidence (03.02 stubs); planned-gait fusion (unitree_guide); probabilistic contact. Go2 hardware foot force is a raw `int16` needing calibration; legged_control uses 40 raw units. Default: 15 N, hysteresis off, planned contact never overriding measured contact.
8. **Kinematic measurement noise.** $\sigma_{\mathrm{kin}}^2I$ (current) or $R_s + J\Sigma_qJ^\top$ (03.02, stub). Default: current in simulation (noise-free encoders); the Jacobian form before hardware.
9. **Process-noise values and provenance.** (a) Keep the 2026-12-06 values tuned against ground truth on the previous simulated IMU; (b) set densities from the sensor model (VN-100 now, later the Go2 IMU) plus a documented inflation for impacts; (c) re-tune on on-robot data. $\sigma_a = 0.2$ is about 70 times the VN-100 density, presumably absorbing impacts and model error; the reason should be documented, not hidden in the number. Policy question: the project reserves ground truth for evaluation, and past tuning (`tools/tune_noise.py`) used Gazebo ground truth. Default: (a) until a replay comparison with (b) exists.
10. **Bias model.** Random walk (current, design) or first-order Gauss-Markov (what the simulator injects, 01.01 Step 5). Default: random walk; record the mismatch.
11. **Discrete process-noise form.** Diagonal $\sigma^2\Delta t$ (current); $L_cM_cL_c^\top\Delta t$ (stub, identical for isotropic noise); Van Loan. Default: current; the difference is second order at 2 ms.
12. **Absolute height.** None (design); flat-plane stance height (optional, one profile); map height as a measurement with its own uncertainty and correlation; external odometry height only. Default: off.
13. **No-contact behaviour.** Rebuild every tick with the initial covariance (current); hold position and anchors (03.02, stub); IMU-only propagation with inflated covariance. Default: current; not resetting $P_{pp}$ would be a separate decision.
14. **External odometry fusion method** (1.9). Sequential EKF update with floor (current); covariance intersection; relative-pose increments; position-and-yaw (4-DOF) fusion; tightly coupled lidar or visual factors; no fusion. References: legged_control hard-resets position, Legubiao has no fusion, the design specifies CI, 03.03 validated the sequential update. Default: sequential with the current floor.
15. **Shared-IMU and time correlation** (F2, F3). Floor (current: 0.05 m, 0.02 rad); CI; a correlation model; an odometry source that does not use our IMU. Default: the floor, recorded as an open assumption (03.03).
16. **Which FAST-LIO covariance to trust** (F4). The message covariance as published (swapped, one scan stale); the floor alone; a corrected mapping (a FAST-LIO patch, which would go in `patches/`). Default: unchanged, since the floor dominates; measure FAST-LIO's published variances first.
17. **Odometry gate and reference policy** (F7). Last received sample as reference (current, admits a jump one sample later); last accepted sample; re-anchor after $n$ consecutive rejections; chi-square once the covariance is consistent; robust weighting. Default: current behaviour until approved; the last accepted sample is the conservative change (rejects more, never admits a jump).
18. **Anchor degrees of freedom** (F6). Six (current) or four (position and yaw; tilt left to gravity). Default: unchanged; first measure the tilt offset between the anchored FAST-LIO pose and the filter.
19. **Timing: joint matching, IMU decimation, odometry delay** (F5; audit H3, L3). Joints `latest` (current) or `at_or_before`; IMU `count` decimation (current), `stamp`, or pre-integration; odometry nearest tick (current), interpolation (stub), buffer and replay, stochastic cloning. Default: current, plus logging of joint age and odometry age at each tick.
20. **Frames, datums and covariance conventions.** Datum at the foot-sphere centres (current) or the ground; twist frame `base` (current) or `world`; rotation covariance in body axes (current output) or fixed parent axes (`nav_msgs`, current input assumption). Default: current; document the 0.02 m datum and choose one convention for input and output.
21. **Covariance consistency remedies for yaw and position.** Accept and avoid covariance-based gates (current); first-estimates Jacobians (Huang et al. 2010); invariant EKF; inflated yaw process noise; NIS-based adaptive noise. Default: no filter change; add per-sensor normalized-innovation logging (03.04) and do not rely on $P_{\psi\psi}$ or $P_{pp}$ in gates.
22. **Output contract.** `nav_msgs/Odometry` plus per-foot measured contact (current); also $x_{\mathrm{rbd}}$ and contact mode as the diagram draws; a corrected covariance export. Default: current.
23. **Verification protocol before any filter change.** Frozen replay set, one change at a time, ground truth for evaluation only; finite-difference tests of $G_t$, $H_t$, $J_t$; gravity-cancellation and yaw-invariance tests; NIS and NEES per sensor; the A/B/C jump test of the gate. Default: require at least the finite-difference tests, the A/B/C test and NIS logging before approving Decisions 2, 6, 13, 14, 17 or 18.
24. **Known-good revision for the restoration.** Identify a revision and launch profile to restore (restoration handoff, step 1), or declare the current `devel` the baseline. Default: none can be inferred; the owner must name it.

## Sources

- Equation reference: `EECE555x_Project_Diagrams/equations_reference/` 00.04, 00.07, 01.01, 01.02, 03 README, 03.01, 03.02, 03.03, 03.04, 03.I2, 03.I3; lookup [`GO2_TRACEABILITY_LOOKUP.md`](../../../../../EECE555x_Project_Diagrams/docs/GO2_TRACEABILITY_LOOKUP.md) and its TSVs.
- Handoffs: [math and sensor-fusion review](../../docs/handoffs/state_estimation_math_and_sensor_fusion_review_2026-12-09.md), [filter restoration](../../docs/handoffs/state_estimation_filter_restoration_2026-12-09.md), [call handoff](../../docs/handoffs/go2_estimation_and_integration_call_handoff_2026-12-09.md); changelog `b1fe87a`, `7940a7e`, `98cbe95`; traversability `src/traversability_gazebo/docs/simulated_imu_and_go2_specs_2026-12-07.md` and traversability `docs/audits/AUDIT.md` (Source CX-wbc; open rows in `state_estimation/docs/state_estimation.audit.md`).
- D. Saha, EECE 5550 Lectures 06 (Probabilistic Robotics) and 07 (Bayes Filter Implementations), `traversability/docs/references/lecture_notes/eece5550/`.
- W. Xu and F. Zhang, "FAST-LIO," IEEE RA-L 6(2), 2021; W. Xu et al., "FAST-LIO2," IEEE T-RO 38(4), 2022; checked-out tree `traversability/src/FAST_LIO` (`cc3c9e8`).
- J. Carpentier et al., "The Pinocchio C++ library," IEEE/SICE SII 2019.
- G. P. Huang, A. I. Mourikis, S. I. Roumeliotis, "Observability-based rules for designing consistent EKF SLAM estimators," IJRR 29(5), 2010; A. I. Mourikis and S. I. Roumeliotis, "A multi-state constraint Kalman filter," ICRA 2007.
- R. E. Kalman, "A new approach to linear filtering and prediction problems," J. Basic Eng. 82(1), 1960.
- Lecture notes: traversability `docs/references/lecture_notes/eece5550/kalman_filter_algorithm.md` (EECE 5550 Lecture 07, slides 15 to 23) and `docs/references/lecture_notes/eece5554/lab4_formulas.md` (IMU Parts III and IV).
- M. Bloesch et al., "State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU," RSS 2012.
- R. Hartley et al., "Contact-Aided Invariant Extended Kalman Filtering for Robot State Estimation," IJRR 39(4), 2020.
- J. Solà, "Quaternion kinematics for the error-state Kalman filter," arXiv:1711.02508, 2017.
- S. J. Julier and J. K. Uhlmann, "A non-divergent estimation algorithm in the presence of unknown correlations," ACC 1997.
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005, Sections 3.2 and 3.3.
