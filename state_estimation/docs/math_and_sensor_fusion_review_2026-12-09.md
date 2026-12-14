# Go2 state estimation: motion models, Kalman fusion, and validation

> **Status (2026-12-14):** record, moved here from `docs/handoffs/` when the handoffs were consolidated per package. Kept for §4 (from Allan coefficients to Q and R) and the §3 candidate architectures. Open work from it is now in [`state_estimation.handoff.md`](state_estimation.handoff.md); §1-2 duplicate the reference math; §5 is the code audit's M3 and T2.

**Status (2026-12-09): design and mathematics review; no architecture approved or changed here.** Use this alongside the [filter-restoration handoff](state_estimation.handoff.md). Validate the intended equations before refactoring. The current code and diagrams are evidence of different things; neither proves a mathematical model is correct.

## 1. Predict and correct: what each model owns

Let $x_{k-1}$ denote the previous state, $u_k$ an input over the next interval, and $z_{i,k}$ the reading from sensor $i$ at time $t_k$. In an additive model,

$$
x_k=f(x_{k-1},u_k)+w_k,\qquad z_{i,k}=h_i(x_k)+v_{i,k}.
$$

Here $w_k$ has process covariance $Q_k$ and $v_{i,k}$ has measurement covariance $R_{i,k}$. For attitude, use a rotation and a local three-dimensional error rather than adding a vector to a rotation matrix. The functions $f$ and $h_i$ describe nominal behavior. Together with their noise models they define the conditional probability distributions. **Correct and update mean the same step.** The update changes the state belief, not the sensor reading or the motion-model equation.

In an extended Kalman filter (EKF), evaluate the nominal nonlinear maps and linearize **both** maps when needed: $F$ is the motion Jacobian and $H_i$ is the measurement Jacobian, with respect to the local state error. $P^-=F P^+ F^\top+Q$ propagates the previous posterior covariance $P^+$ to the next prior covariance $P^-$. Superscripts $-$ and $+$ mean before and after that timestamp's correction, respectively.

## 2. Two sensors, one belief

Bayes' rule multiplies the prior by the likelihood of the new reading, then normalizes. If two measurements at the same time are conditionally independent given the state, their likelihoods multiply. Applying them in sequence carries the evidence from the first update into the second. A fast sensor does not automatically outweigh a slow one. Nor is an old slow reading forgotten: its influence is already in the posterior being propagated forward.

For measurements at the same timestamp with predicted state $\hat x^-$, form residuals $r_i=z_i-h_i(\hat x^-)$ and stack:

$$
r=\begin{bmatrix}r_1\\r_2\end{bmatrix},\qquad
H=\begin{bmatrix}H_1\\H_2\end{bmatrix},\qquad
R=\begin{bmatrix}R_1&R_{12}\\R_{12}^{\top}&R_2\end{bmatrix}.
$$

Each sensor supplies rows, **not another copy of the state**. If their measurement errors are conditionally independent, $R_{12}=0$. For two scalar sensors that both measure the same scalar position, $H=[1,\ 1]^\top$ and the residual has two entries. The measurement variances sit on the diagonal of $R$; **they do not go in $Q$**. Even with diagonal $R$, the innovation covariance $S=H P^- H^\top+R$ need not be diagonal: both residuals depend on the same uncertain state.

$$
K=P^-H^\top S^{-1},\qquad \delta\hat x=Kr.
$$

$K$ is the Kalman gain and $\delta\hat x$ is one correction to the state. For example, a position residual can change velocity when their errors are correlated in $P^-$. In implementation, solve the system rather than explicitly inverting $S$. Independent linear measurements can be applied jointly or sequentially with equivalent results at the same timestamp. In an EKF, sequential relinearization can change the result; correlated observations are not ordinary independent sequential updates.

**Different rates:** predict to the timestamp of each new reading, then apply only its residual and covariance. Between slow readings, apply the fast updates as usual. Do not keep reapplying the last slow reading. If a measurement arrives late, distinguish arrival time from acquisition time: update the appropriate historical belief and replay forward, use an explicit delayed-measurement method, or reject it under a documented policy. Do not silently treat it as current.

## 3. Candidate Go2 architectures

The [system estimator diagram](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/blob/main/high%20level/components/State_Estimation/state_estimation.drawio), [§3.01 inertial prediction](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/blob/main/equations_reference/03_state_estimation/01_inertial_prediction.md), and [§3.02 contact correction](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/blob/main/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md) put raw IMU data on the prediction path and Pinocchio forward kinematics on the contact-correction path. That is a candidate design, not a requirement to preserve it unchanged.

- **Inertial prediction, contact correction (recommended reference).** Propagate base position, velocity and attitude from the last belief and bias-corrected IMU over the elapsed interval. The IMU is a measured input to a motion model, not a substitute for the model. The prediction can continue through flight, with drift while support is unavailable.
- **Contact-kinematic prediction.** If foot $i$ stays fixed in the world, base position is $\mathbf p=\mathbf d_i-C_{WB}\mathbf s_i$, where $\mathbf d_i,\mathbf p\in\mathbb R^3$ are world-frame foot and base positions, $\mathbf s_i\in\mathbb R^3$ is the body-frame foot vector from forward kinematics, and $C_{WB}\in SO(3)$ rotates body vectors into world. The change between timestamps gives a displacement estimate under that collision-free no-slip contact assumption. It needs reliable contact, attitude or sufficient contact geometry, and a fallback in flight. Treat it as a comparison, not automatically as independent evidence if those encoders were already used in correction.
- **Independent motion model, IMU and contact correction.** A constant-motion model or a rigid-body dynamics model predicts the state without consuming the current IMU reading. A gyro can then correct estimated angular rate plus bias; an accelerometer can correct predicted body-frame specific force, requiring a model of acceleration, attitude, gravity and bias. Pinocchio can help compute rigid-body accelerations, but a dynamics prediction needs applied actuation and contact forces or a contact solver. **Forward kinematics itself is a configuration-to-geometry map, not a time integrator.**

Do not feed map height into forward kinematics. The encoder-derived foot vector already includes its vertical component **relative to the body**. For contact correction compare it with $C_{WB}^\top(\mathbf d_i-\mathbf p)$. Absolute terrain height, if trusted, is a separate observation of the world-frame contact, with its own uncertainty, frame, timing, and any foot-radius/contact-point offset. A fixed zero-height observation can be wrong on a board or slope. A comparison run used ground-truth **height at the selected footholds**, not ground-truth horizontal placement; this is a diagnostic bypass, not an estimator input to deploy.

A contact-aided EKF tracks foot anchors as temporary landmarks, but that is not a persistent map or conventional EKF SLAM. With only relative leg measurements and inertial sensing, absolute translation and yaw are unobservable without an external reference or prior. A factor graph can represent the same IMU, contact/kinematic and external odometry constraints and may help revisit delayed data, but does not eliminate uncertainty or shared-information issues. External odometry built from the same IMU and a map made from the current pose estimate must not be assumed independent of the estimator.

### Upstream comparator

[Qiayuan Liao's upstream linear Kalman filter](https://github.com/qiayuanl/legged_control/blob/master/legged_estimation/src/LinearKalmanFilter.cpp#L12-L139) estimates three-dimensional position and velocity and four three-dimensional foot positions (18 states). It takes attitude from the IMU as an input, rather than estimating it and IMU biases inside that filter. **Linear does not mean planar.** It uses foot position, velocity and height observation rows and inflates swing-foot measurement and process covariances. Verify the specific estimator selected by the Legubiao launch before attributing baseline behavior to this upstream implementation.

## 4. From Allan coefficients to Q and R

For one gyro axis, $\omega_m=\omega+b+n$: measured rate $\omega_m$, true rate $\omega$ and bias $b$ are in radians per second; $n$ is white rate noise. The angle predictor integrates $\omega_m-\hat b$. Let $N$ be the continuous white-rate noise density and $\sigma_b$ the bias random-walk density. In a simple diagonal approximation, with time step $\Delta t$:

- **White noise** (Allan-deviation slope $-1/2$): $Q_{\theta\theta}=N^2\Delta t$. If the starting value is a standard deviation $\sigma_{\omega,\mathrm{sample}}$ per rate sample held over the step, its angle variance contribution is $\sigma_{\omega,\mathrm{sample}}^2\Delta t^2$ for one independent sample. These are different parameter conventions. Check sample rate, sensor filtering, subsampling and units before converting.
- **Brown noise** (slope $+1/2$, under the bias-random-walk model): $Q_{bb}=\sigma_b^2\Delta t$. If the fitted Allan-deviation curve is $C\sqrt{\tau}$ for averaging time $\tau$, then $\sigma_b=\sqrt{3}\,C$ under the Kalibr convention. Do not multiply a density already supplied by a datasheet by that factor.
- **Pink noise** (flat bias-instability region): not a separate term in the live Go2 filter. A correlated bias model such as a first-order Gauss–Markov state can approximate it over a chosen band. With fitted correlation time $T_c$ and stationary variance $s_b^2$, use $\phi=\exp(-\Delta t/T_c)$, $b_{k+1}=\phi b_k+\eta_k$, and $\operatorname{Var}(\eta_k)=s_b^2(1-\phi^2)$. The flat coefficient alone does not determine both parameters; a single Gauss–Markov state is not exact flicker noise.

An exact discrete example for the linear local error pair $(\delta\theta,\delta b)$, with $\dot{\delta\theta}=-\delta b$ plus white rate noise and independent bias driving noise, shows the terms that the diagonal approximation omits:

$$
Q_d=\begin{bmatrix}
N^2\Delta t+\sigma_b^2\Delta t^3/3 & -\sigma_b^2\Delta t^2/2\\
-\sigma_b^2\Delta t^2/2 & \sigma_b^2\Delta t
\end{bmatrix}.
$$

This is a checkable one-axis example, not a proposed replacement for the full Go2 covariance. Accelerometer white noise similarly affects velocity and, through integration, position and their cross-covariance. In our current architecture IMU noise enters $Q$ because the raw readings are used in prediction. In an architecture that uses raw gyro rate as a correction, its per-reading noise enters that measurement's $R$; bias evolution still belongs in $Q$. Optional device attitude is a different observation and can share errors with the raw IMU inputs.

For foot measurements, propagate encoder covariance $\Sigma_q$ through the foot Jacobian $J_i$ and add a modeled contact error covariance: $R_i\approx J_i\Sigma_q J_i^\top+R_{\mathrm{contact},i}$. Treat slip, compliance and contact transitions separately from encoder noise. Estimate initial covariance $P_0$ independently. A stationary startup helps estimate initial gyro bias and check gravity alignment; one orientation cannot separate all accelerometer biases from attitude error or identify absolute yaw. Use multiple known stationary orientations for accelerometer calibration and longer logs for Allan analysis. URDF and simulator noise parameters describe injected noise, not the actual hardware.

## 5. Review and verification order

1. **Freeze a reference profile and replay.** Use the same timestamped IMU, joints and forces. Record ground truth for evaluation only. Log actual encoder age, contact transitions, innovations, and published odometry timestamps. Change one input at a time: stationary gyro bias, accelerometer bias, drift, then contact transitions and dropout. Distinguish fixed bias, bias random walk and attitude-output drift.
2. **Check the math independently.** Finite-difference the process and foot-measurement Jacobians and the attitude error reset using the same perturbation convention. Check static gravity cancellation, covariance symmetry/positive semidefiniteness, and translation/yaw invariance with external absolute observations disabled. Unit-check continuous versus discrete noise and test behavior at differing update rates.
3. **Reconcile observed code with design.** In the audited [live callback](../state_estimation/state_estimation_node.py#L428-L491), the default matching path can assign the current IMU stamp to cached joint data. In the [EKF core](../state_estimation/ekf_core.py), the live correction injects attitude error without the covariance-coordinate reset used by the unwired stance-only helper. The live four-foot measurement and diagonal process covariance also differ from some documented alternatives. Check each discrepancy; do not switch all alternatives on together.
4. **Choose architecture only after comparison.** Compare inertial and contact-kinematic prediction on the same replay. Review touchdown anchoring, swing weighting, optional height observations, asynchronous updates and correlated odometry separately. Keep the history memory patch independent of estimator mathematics. Follow equations → pseudocode → comparison → implementation → verification before changing runtime behavior.

Primary references: [Bloesch et al., contact-aided EKF and observability](https://roboticsproceedings.org/rss08/p03.pdf); [Solà, error-state attitude and reset](https://arxiv.org/abs/1711.02508); [ETH Kalibr IMU noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model).
