# Go2 Terrain-Aware Locomotion: Diagram Description

Revision of 2026-12-02. The previous description, generator and diagrams are archived in `archive/pre_mobile_robotics_revision_2026-12-01/`.

This document holds what the diagrams deliberately leave out:
- derivations
- the comparison with the running baseline
- evidence
- open decisions

The data objects, symbols and statuses are in `components/DATA_DICTIONARY.md`. The diagram index and the old-to-new mapping are in `components/README.md`.

**Evidence base:**
- `traversability` devel 98ff9e9 (vendored ocs2, quadruped_ros2_control and elevation_mapping_cupy)
- `NMPC-WBC-legged-controller` main e726ea9
- the runtime record `traversability/docs/diagrams/rosgraph/rosgraph.svg`. It was captured in the default world during the planner test; Baylands uses the same launch graph.

## Equation and function citations

Use the [canonical Diagram Description index](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/blob/main/Diagram%20Description.md#equation-and-function-index) for the current per-process mapping, stable equation/contract IDs, code and companion links, and verified runtime status. Do not duplicate that index here. See [diagram-format.md](../coding-standards/diagram-format.md#14-equation-citations-and-diagram-descriptions) for the optional detail-box citation line. The evidence and derivations below are a historical snapshot.

## 1. Scope and reading principle

- **One intended controller architecture.** The diagrams show the EECE5550 terrain-aware NMPC + WBC controller integrated with the EECE5554 perception and navigation stack.
- **The running controller is a reference, not the design.** The controller running today (legubiao `ocs2_quadruped_controller`, a ROS 2 port of qiayuanl `legged_control`) is an implementation reference only. §4 lists where the target differs from it.
- **Reading order.** Read each diagram like a page: entry points on the left, terminal consumers on the right, rows from top to bottom (Formatting Requirements §1, §9).
- **Shannon framing.** Each box is one symbol of a shared codebook:
  - the same name, type and notation in every diagram;
  - colour encodes ownership only;
  - dashed boxes encode hierarchy only;
  - arrows encode data dependency only.
- **Mathematical foundation.**
  - Tedrake, *Underactuated Robotics*: multibody dynamics, simple legged models, highly-articulated legged robots, trajectory optimization, planning through contact.
  - Supplementary sources: Raibert (1986); Dai, Valenzuela & Tedrake (2014); Di Carlo et al. (2018); Bloesch et al. (2012); Hartley et al. (2018); Grandia et al. (2023); Fankhauser et al. (2014, 2018); Miki et al. (2022); Li, Zhang & Goldman (2013); Zhang & Goldman (2014). All of these are in `tex/references.bib`.
  - Where an equation is our simplified adaptation rather than the source's exact formulation, this document says so.

## 2. High-level architecture (`high_level/go2_highlevel_grouped`)

| Group | Owner | Role | Key interface data |
|---|---|---|---|
| Sensors | third-party | RGB-D / stereo camera, IMU, encoders, foot-force sensors | RGB-D Point Cloud (`/rgbd_d435/points`), Stereo IR Images (proposed), IMU Measurements, Joint Measurements, Scalar Foot Forces |
| Elevation Mapping | EECE5554 | registration → probabilistic height fusion → traversability; drawn as our proposed implementation; the alternatives are the Fankhauser reference design and elevation_mapping_cupy (as implemented) | Elevation GridMap (`grid_map_msgs/msg/GridMap`; layers elevation, variance, traversability) |
| Localization | EECE5554 (proposed) | visual-inertial odometry | External Odometry (`nav_msgs/msg/Odometry`) |
| Terrain Processing | tentative | geometry and steppability from the GridMap; RFT granular contact model | Terrain Geometry, Contact Model Parameters |
| Path Planner | EECE5554 (running) | traversability-aware A* | Planned Path (`/path`) |
| Trajectory Follower | EECE5554 (running in `pd` mode; `feedforward_pd` implemented, not the default) | path → body velocity: feedforward + PD | Desired Twist (`/cmd_vel`) |
| State Estimation | EECE5550 (implemented in draft PR, not merged) | 27-state error-state EKF; `odom_to_tf_ros2` (third-party) turns the odometry into TF | Odometry (`nav_msgs/msg/Odometry`), Base Transform (TF odom → base), Estimated Rigid-Body State (36), Measured Contacts |
| Robot Model | Pinocchio | shared kinematic and dynamic model | Robot Model (`pinocchio::Model`) |
| Locomotion Reference | EECE5550 (stubs) | gait (when), footholds (where), swing (how) | Planned Contact Schedule, Nominal Footholds, Foothold Plan, Swing References |
| MPC (`terrain_aware_legged_mpc`) | EECE5550 formulation + OCS2 | references, observation, OCP, SQP/HPIPM, MRT | Optimized State, Input & Mode (24 + 24 + mode) |
| WBC (`terrain_aware_legged_wbc`) | EECE5550 + qpOASES | instantaneous inverse-dynamics QP | Feedforward Joint Torques (12) |
| Execution Interface | third-party execution | hybrid command; joint PD applied once in hardware | Hybrid Joint Commands, Applied Joint Torques |

**System level** (`system_level/go2_system_level`). One level above the high-level diagram, each group in the table is a single box, and the four sensors stay separate. Only data passed between groups is drawn. Each box carries the status of its least mature part. Terrain Processing sits in the control row beside its consumers (Locomotion Reference, MPC, WBC).

**Print size.** Diagrams use 16 px labels and are compacted and wrapped into bands; most component diagrams are 2400–3800 px wide. `main.pdf` scales each diagram to its own landscape letter page, which leaves labels at about 3–5 pt (about 2.6 pt on the high-level diagram, 4500 × 2620 px). Use the `.svg`, or a tabloid / A3 / poster print, for comfortable reading.

## 3. Mathematical dataflow by subsystem

Key equations are shown one per line. Symbols are defined in `components/DATA_DICTIONARY.md`.

### 3.1 Robot Model and Forward Kinematics

The generalized coordinates use the OCS2 Euler form. Pinocchio uses a free-flyer quaternion form for the same physical configuration:

$$\mathbf{q} = (\mathbf{p}_b, \boldsymbol{\theta}_b, \mathbf{q}_j) \in \mathbb{R}^{18}$$

$$\mathbf{q}_{\mathrm{pin}} \in \mathbb{R}^{19}, \quad \mathbf{v} \in \mathbb{R}^{18}$$

Euler-angle derivatives are not the body angular velocity, so the conversion is explicit.

Kinematics, with the translational foot Jacobian $\mathbf{J}_i \in \mathbb{R}^{3 \times 18}$ (not the $6 \times 18$ spatial Jacobian, and not the $3 \times 3$ joint-space leg Jacobian $\mathbf{J}_{j,i}$):

$$\mathbf{p}_i = FK_i(\mathbf{q})$$

$$\dot{\mathbf{p}}_i = \mathbf{J}_i(\mathbf{q})\,\mathbf{v}$$

$$\ddot{\mathbf{p}}_i = \mathbf{J}_i\dot{\mathbf{v}} + \dot{\mathbf{J}}_i\mathbf{v}$$

Rigid-body dynamics (manipulator equation):

$$\mathbf{M}(\mathbf{q})\dot{\mathbf{v}} + \mathbf{b}(\mathbf{q}, \mathbf{v}) = \mathbf{S}^{\top}\boldsymbol{\tau} + \mathbf{J}^{\top}\mathbf{f}$$

Centroidal momentum:

$$\mathbf{h}_G = \mathbf{A}_G(\mathbf{q})\,\mathbf{v} = \begin{bmatrix}\mathbf{l}_G \\ \mathbf{k}_G\end{bmatrix}$$

World-frame foot kinematics and encoder-noise propagation (Forward Kinematics):

$$\mathbf{p}_i^W = \mathbf{p}_b + \mathbf{R}_{WB}\,\mathbf{r}_i^B$$

$$\dot{\mathbf{p}}_i^W = \mathbf{v}_b + \mathbf{R}_{WB}\left(\boldsymbol{\omega}_b \times \mathbf{r}_i^B + \dot{\mathbf{r}}_i^B\right)$$

$$\boldsymbol{\Sigma}_{r,i} = \mathbf{J}_{j,i}\,\boldsymbol{\Sigma}_q\,\mathbf{J}_{j,i}^{\top}$$

Each consumer evaluates the model at its own state. The WBC evaluates it at both the measured and the desired state.

### 3.2 State Estimation: contact-aided error-state EKF (after Bloesch 2012 and Hartley 2018)

The nominal state is $X = (\mathbf{R}_{WB}, \mathbf{p}, \mathbf{v}, \mathbf{b}_a, \mathbf{b}_g, \mathbf{d}_{1..4})$. The error state and its covariance are:

$$\delta\mathbf{x} \in \mathbb{R}^{27}, \quad \mathbf{P} \in \mathbb{R}^{27 \times 27}$$

**Prediction (Inertial Prediction).** Bias compensation:

$$\boldsymbol{\omega}_B = \boldsymbol{\omega}_m - \mathbf{b}_g$$

$$\mathbf{a}_B = \mathbf{a}_m - \mathbf{b}_a$$

Nominal propagation:

$$\mathbf{R}_{k+1} = \mathbf{R}_k\,\mathrm{Exp}([\boldsymbol{\omega}_B\Delta t]_{\times})$$

$$\mathbf{a}_W = \mathbf{R}_{WB}\mathbf{a}_B + \mathbf{g}_W$$

$$\mathbf{v}_{k+1} = \mathbf{v}_k + \mathbf{a}_W\Delta t$$

$$\mathbf{p}_{k+1} = \mathbf{p}_k + \mathbf{v}_k\Delta t + \tfrac{1}{2}\mathbf{a}_W\Delta t^2$$

$$\dot{\mathbf{d}}_i \approx \mathbf{0}$$

Covariance propagation:

$$\mathbf{P}^{-} = \mathbf{F}_k\mathbf{P}^{+}\mathbf{F}_k^{\top} + \mathbf{Q}_{d,k}$$

- The biases follow a random walk.
- The anchor process noise depends on contact. At touchdown, each anchor is re-initialized from FK together with its cross-covariance.
- The anchor propagation optionally adds a rolling-foot motion term (`state_estimation`).

**Contact and slip (Contact & Kinematic Correction).**

$$c_{\mathrm{meas},i} = \mathbb{1}[F_i > F_{\mathrm{th}}]$$

$$\mathbf{r}_{\mathrm{slip},i} = \dot{\mathbf{p}}_i^W$$

$$D_i^2 = \mathbf{r}_{\mathrm{slip},i}^{\top}\mathbf{S}_i^{-1}\mathbf{r}_{\mathrm{slip},i}$$

Planned contacts never gate measured contacts. In `state_estimation` (draft PR), $F_{\mathrm{th}} = 15$ N. Slip detection is not implemented there yet.

**Orientation update and reinitialization (Contact & Kinematic Correction).** The IMU device orientation corrects tilt (or the full attitude, by configuration):

$$\mathbf{r}_{\mathrm{ori}} = \mathrm{Log}(\mathbf{R}_{WB}^{\top}\mathbf{R}_{\mathrm{imu}})$$

When no foot has been in contact for 0.5 s, the position and anchor states are held and reinitialized at the next touchdown.

**Kinematic measurement (Contact & Kinematic Correction).** No zero-foot-height assumption is made.

$$\mathbf{z}_i = FK_i(\mathbf{q}_j)$$

$$\hat{\mathbf{z}}_i = \mathbf{R}_{WB}^{\top}(\mathbf{d}_i - \mathbf{p}_b)$$

$$\mathbf{r} = \mathbf{z} - \hat{\mathbf{z}}$$

**Kalman correction (Contact & Kinematic Correction).**

$$\mathbf{S} = \mathbf{H}\mathbf{P}^{-}\mathbf{H}^{\top} + \mathbf{R}_{\mathrm{KF}}$$

$$\mathbf{K} = \mathbf{P}^{-}\mathbf{H}^{\top}\mathbf{S}^{-1}$$

$$\delta\hat{\mathbf{x}} = \mathbf{K}\mathbf{r}$$

$$\mathbf{R}^{+} = \mathbf{R}^{-}\,\mathrm{Exp}([\delta\hat{\boldsymbol{\theta}}]_{\times})$$

$$\mathbf{P} = (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}^{-}(\mathbf{I} - \mathbf{K}\mathbf{H})^{\top} + \mathbf{K}\mathbf{R}_{\mathrm{KF}}\mathbf{K}^{\top}$$

$$\mathbf{P}^{+} = \mathbf{G}\mathbf{P}\mathbf{G}^{\top}$$

**Odometry fusion (Odometry Fusion & Output).** Covariance intersection is used because the cross-correlation through the shared IMU is unknown. This is our local-linearized adaptation; validate it before implementation.

$$\mathbf{r}_{\mathrm{odo}} = \begin{bmatrix}\mathbf{p}_{\mathrm{odo}} - \mathbf{p} \\ \mathrm{Log}(\mathbf{R}^{\top}\mathbf{R}_{\mathrm{odo}})\end{bmatrix} \in \mathbb{R}^6$$

$$\boldsymbol{\Lambda} = \omega\mathbf{P}^{-1} + (1 - \omega)\mathbf{H}^{\top}\mathbf{R}_{\mathrm{odo}}^{-1}\mathbf{H}$$

$$\delta\mathbf{x} = \boldsymbol{\Lambda}^{-1}(1 - \omega)\mathbf{H}^{\top}\mathbf{R}_{\mathrm{odo}}^{-1}\mathbf{r}_{\mathrm{odo}}$$

If odometry is missing or rejected, the filter keeps the kinematic state. External odometry fusion is not implemented in `state_estimation` yet; it publishes `/state_estimation/odom`.

**Assembly (Odometry Fusion & Output).** The exported state is not the filter state. The posterior $(X^{+}, \mathbf{P}^{+})$ feeds the next prediction.

$$\mathbf{x}_{\mathrm{rbd}} = (\boldsymbol{\theta}_b, \mathbf{p}_b, \mathbf{q}_j, \boldsymbol{\omega}_b, \mathbf{v}_b, \dot{\mathbf{q}}_j) \in \mathbb{R}^{36}$$

### 3.3 Elevation Mapping and Terrain Processing

**Reference design (Reference Design), after Fankhauser et al. (2018).** The map frame M follows the robot's yaw with its z-axis aligned to gravity.

Range measurement and its variance. $\Sigma_{\Phi_{IS}}$ is the sensor-rotation covariance; sensor position and yaw uncertainty are excluded by design.

$$\tilde{p} = \mathbf{P}\left(\Phi_{SM}^{-1}({}_{S}\mathbf{r}_{SP}) - {}_{M}\mathbf{r}_{SM}\right)$$

$$\sigma_p^2 = \mathbf{J}_S\boldsymbol{\Sigma}_S\mathbf{J}_S^{\top} + \mathbf{J}_{\Phi}\boldsymbol{\Sigma}_{\Phi_{IS}}\mathbf{J}_{\Phi}^{\top}$$

Per-cell Kalman fusion. The Mahalanobis rule applies only when several heights fall in one cell: it keeps the highest and drops lower ones beyond the threshold.

$$\hat{h}^{+} = \frac{\sigma_p^2\hat{h}^{-} + \sigma_h^{2-}\tilde{p}}{\sigma_p^2 + \sigma_h^{2-}}$$

$$\sigma_h^{2+} = \frac{\sigma_h^{2-}\sigma_p^2}{\sigma_h^{2-} + \sigma_p^2}$$

Spatial covariance initialization ($\sigma_{\min}^2 = (d/2)^2$) and robot-motion update. The motion update propagates position and yaw uncertainty; the map data itself is not moved.

$$\boldsymbol{\Sigma}_{P} = \mathrm{diag}(\sigma_{x,\min}^2, \sigma_{y,\min}^2, \sigma_h^2)$$

$$\boldsymbol{\Sigma}_P^{+} = \boldsymbol{\Sigma}_P + \mathbf{J}_r\boldsymbol{\Sigma}_r\mathbf{J}_r^{\top} + \mathbf{J}_{\Phi}\boldsymbol{\Sigma}_{\Phi}\mathbf{J}_{\Phi}^{\top}$$

- **Dynamic environments:** inflate the noise of cells with lower measurements, $\sigma_h^{2+} = \sigma_h^{2-} + \bar{\sigma}^2$, and remove cells that fail a ray-traced visibility check.
- **Map fusion on request:** a weighted mean inside the 2σ ellipse, with 95% bounds $h_{\min}$ and $h_{\max}$.
- **Traversability:** $T = 1 - \sum_k w_k c_k / c_{k,\mathrm{crit}}$. This comes from the separate `traversability_estimation` package (Wermelinger et al.), not from the mapping papers.

**elevation_mapping_cupy (elevation_mapping_cupy).** It uses a range-squared noise model and averages its per-point updates. See `components/Elevation_Mapping/README_cupy.md`.

$$\sigma^2 = k_s\|\mathbf{p}_S\|^2$$

**The proposed design** keeps the same GridMap interface. From Fankhauser it takes the Jacobian measurement variance, the spatial-covariance motion update and the optional fusion bounds. From Miki (2022) and the cupy code it takes the rolling grid, time variance, drift compensation, visibility cleanup with an upper bound, and learned traversability.

**Terrain geometry (Terrain Geometry).** Plane fit. Steppability follows Grandia et al. (2023): $\sigma_n \leq 0.02$ and $n_z \geq 0.82$ over $N = 9$ cells.

$$\bar{\mathbf{p}} = \tfrac{1}{N}\textstyle\sum_j \mathbf{p}_j$$

$$\mathbf{C} = \textstyle\sum_j (\mathbf{p}_j - \bar{\mathbf{p}})(\mathbf{p}_j - \bar{\mathbf{p}})^{\top}$$

$$\mathbf{n} = \mathbf{v}_{\min}(\mathbf{C})$$

Slope, roughness and step height:

$$\theta = \arccos(\mathbf{n}^{\top}\mathbf{e}_z)$$

$$\rho = \mathrm{std}_j\left(\mathbf{n}^{\top}(\mathbf{p}_j - \bar{\mathbf{p}})\right)$$

$$\Delta h = h_{\max} - h_{\min}$$

Contact frame:

$$\mathbf{R}_{WC,i} = [\mathbf{t}_{1,i}\ \mathbf{t}_{2,i}\ \mathbf{n}_i]$$

$$\mathbf{f}^C = \mathbf{R}_{WC}^{\top}\mathbf{f}^W$$

- Foot steppability is distinct from body traversability.
- Current and future contact geometry are separate data objects.
- Friction is configured, not measured.

**Granular contact (Granular Contact Model).** Calibrated coefficients only. The model supplies $\mathbf{f}_i \in \mathcal{F}_{\mathrm{terrain},i}$, contact validity and a covariance scale. It never adds a second ground-reaction force to the balance equations.

$$d\mathbf{F} = \boldsymbol{\sigma}_{\mathrm{RFT}}(|z|, \beta, \gamma;\ \mathrm{material})\,dA$$

$$\mathbf{F}_{\mathrm{RFT}} = \int d\mathbf{F}$$

### 3.4 Locomotion Reference

**Gait (Gait Scheduler).**

$$\phi(t) = \frac{(t - t_{\mathrm{start}}) \bmod T}{T}$$

$$\phi_i = (\phi - \delta_i) \bmod 1$$

$$c_i = \mathbb{1}[\phi_i < \beta_i]$$

$$\mathrm{mode} = 8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}$$

For a trot, the event times $\{0.3, 0.6, 0.9\}$ give the modes $\{9, 6, 9, 6\}$; there is always one more mode than there are event times. The schedule branches directly to the foothold planner, the swing planner and the NMPC.

**Footholds (Foothold Planner).** The nominal body prediction is shared with the NMPC body reference.

$$\mathbf{p}_{\mathrm{hip},i} = \mathbf{p}_b^{\mathrm{pred}}(t_{\mathrm{td}}) + \mathbf{R}^{\mathrm{pred}}_{WB}\,\mathbf{r}^B_{\mathrm{hip},i}$$

$$\mathbf{p}_{\mathrm{nom},i} = \mathbf{p}_{\mathrm{hip},i,xy} + \frac{T_{\mathrm{st},i}}{2}\mathbf{v}_{xy} + \mathbf{K}_v(\mathbf{v}_{xy} - \mathbf{v}_{xy}^{\mathrm{ref}})$$

$$\mathcal{F}_i = \mathrm{Reachable}_i \cap \mathrm{Observed} \cap \mathrm{Steppable}$$

$$C_i(\mathbf{p}) = w_d\|\mathbf{p} - \mathbf{p}_{\mathrm{nom},i}\|^2 + w_T(1 - T_{\mathrm{foot}}) + w_\sigma\sigma_h^2$$

$$\mathbf{p}_{\mathrm{td},i} = (x, y, h(x, y))$$

An empty feasible set is reported as a plan failure.

**Swing (Swing Trajectory Planner).** The vertical motion uses two cubic Hermite segments (lift-off → apex → touchdown), continuous in position and velocity at the apex. There is no inverse kinematics.

$$s = \frac{t - t_{\mathrm{lo}}}{t_{\mathrm{td}} - t_{\mathrm{lo}}}$$

$$\alpha(s) = 3s^2 - 2s^3$$

$$\mathbf{p}_{xy}^{\mathrm{ref}} = (1 - \alpha)\,\mathbf{p}_{\mathrm{lo},xy} + \alpha\,\mathbf{p}_{\mathrm{td},xy}$$

$$p_z(s) = a_0 + a_1 s + a_2 s^2 + a_3 s^3$$

### 3.5 MPC (`terrain_aware_legged_mpc`)

**State and input (References & Observation).**

$$\mathbf{x} = (\mathbf{l}_G/m,\ \mathbf{k}_G/m,\ \mathbf{p}_b,\ \boldsymbol{\theta}_b,\ \mathbf{q}_j) \in \mathbb{R}^{24}$$

$$\mathbf{u} = (\mathbf{f}_{FL}, \mathbf{f}_{FR}, \mathbf{f}_{RL}, \mathbf{f}_{RR}, \dot{\mathbf{q}}_j) \in \mathbb{R}^{24}$$

**References (References & Observation).** The body reference is the integrated command, with a tentative terrain-relative height. Each solve uses one terrain snapshot.

$$z_b^{\mathrm{ref}} = h_{\mathrm{support}} + z_{\mathrm{nom}}$$

$$\mathbf{f}_{\mathrm{ref},i} = -m\mathbf{g}/N_{\mathrm{st}} \ \ \text{(stance)}, \qquad \mathbf{0}\ \ \text{(swing)}$$

**Prediction dynamics (Optimal Control Problem).** The momentum state is divided by mass exactly once.

$$\dot{\mathbf{l}}_G = m\mathbf{g} + \textstyle\sum_i \mathbf{f}_i$$

$$\dot{\mathbf{k}}_G = \textstyle\sum_i (\mathbf{p}_i - \mathbf{p}_G) \times \mathbf{f}_i$$

$$\mathbf{v}_b = \mathbf{A}_b^{-1}(\mathbf{h}_G - \mathbf{A}_j\dot{\mathbf{q}}_j)$$

$$\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x}, \mathbf{u})$$

**Running cost (Optimal Control Problem).**

$$\ell = \tfrac{1}{2}\|\mathbf{x} - \mathbf{x}_{\mathrm{ref}}\|_{\mathbf{Q}}^2 + \tfrac{1}{2}\|\mathbf{u} - \mathbf{u}_{\mathrm{ref}}\|_{\mathbf{R}}^2 + \tfrac{1}{2}\textstyle\sum_{\mathrm{swing}}\mathbf{e}_i^{\top}\mathbf{W}_i\mathbf{e}_i$$

$$\mathbf{e}_i = FK_i(\mathbf{q}) - \mathbf{p}_i^{\mathrm{ref}}(t)$$

**Constraints (Optimal Control Problem),** activated by the mode schedule:

$$\mathbf{J}_i\mathbf{v} = \mathbf{0} \ \ \text{(stance)}$$

$$\mathbf{f}_i = \mathbf{0} \ \ \text{(swing)}$$

$$\|\mathbf{f}^C_{i,xy}\| \leq \mu_i f^C_{i,z}$$

$$\mathbf{p}_i(\mathbf{x}(t_{\mathrm{td}})) = \mathbf{p}_{\mathrm{td},i}$$

$$p_{i,z} - h(\mathbf{p}_{i,xy}) \geq d(t)$$

**OCP (Optimal Control Problem).** `ocs2::OptimalControlProblem`:

$$\min_{\mathbf{x}(\cdot), \mathbf{u}(\cdot)} \int_{t_0}^{t_0 + T_h} \ell\,dt$$

$$\text{s.t.}\ \ \mathbf{x}(t_0) = \mathbf{x}_{\mathrm{est}}, \ \ \dot{\mathbf{x}} = \mathbf{f}(\mathbf{x}, \mathbf{u}), \ \ \mathbf{g}_{\mathrm{eq}} = \mathbf{0}, \ \ \mathbf{h}_{\mathrm{ineq}} \geq \mathbf{0}$$

**OCS2 numerics (SQP & HPIPM).** RK2 integration on an event-aligned mesh; Gauss-Newton Hessian; HPIPM on BLASFEO. The baseline runs one iteration per MPC call.

$$\mathbf{x}_{k+1} = \mathbf{F}_k(\mathbf{x}_k, \mathbf{u}_k)$$

$$\mathbf{r}_k = \mathbf{x}_{k+1} - \mathbf{F}_k(\mathbf{x}_k, \mathbf{u}_k) = \mathbf{0}$$

$$\Delta\mathbf{x}_{k+1} - \mathbf{A}_k\Delta\mathbf{x}_k - \mathbf{B}_k\Delta\mathbf{u}_k = -\mathbf{r}_k$$

$$\mathbf{Z}_{j+1} = \mathbf{Z}_j + \alpha\,\Delta\mathbf{Z}_j$$

**MPC–MRT (MPC–MRT Execution).** `advanceMpc()` runs on the worker thread at 100 Hz. The control update calls `updatePolicy()` and `evaluatePolicy()` and never waits for a solve. Modes are piecewise constant.

$$\mathbf{x}^{*}(t) = (1 - \alpha)\,\mathbf{x}^{*}_k + \alpha\,\mathbf{x}^{*}_{k+1}$$

### 3.6 WBC (`terrain_aware_legged_wbc`)

**Decision vector.**

$$\mathbf{z} = (\dot{\mathbf{v}}, \mathbf{f}, \boldsymbol{\tau}) \in \mathbb{R}^{18 + 12 + 12}$$

**Hard constraints (Model Evaluation & Constraints).** The planned mode fixes the active set; measured contacts are used for a consistency check.

$$[\mathbf{M}\ \ {-\mathbf{J}^{\top}}\ \ {-\mathbf{S}^{\top}}]\,\mathbf{z} = -\mathbf{b}$$

$$[\mathbf{J}_i\ \ \mathbf{0}\ \ \mathbf{0}]\,\mathbf{z} = -\dot{\mathbf{J}}_i\mathbf{v}$$

$$\mathbf{D}_i\mathbf{R}_{WC,i}^{\top}\mathbf{f}_i \leq \mathbf{0}, \quad \tilde{\mu} = \mu/\sqrt{2}$$

$$\boldsymbol{\tau}_{\min} \leq \boldsymbol{\tau} \leq \boldsymbol{\tau}_{\max}$$

**Tasks (Tasks & Weighted QP).** The swing task tracks the *optimized* MPC foot motion, not the nominal spline.

$$\dot{\mathbf{v}}_b^{*} = \mathbf{A}_b^{-1}\left[\dot{\mathbf{h}}_G^{*} - \dot{\mathbf{A}}_G\mathbf{v}^{*} - \mathbf{A}_j\dot{\mathbf{v}}_j^{*}\right]$$

$$\mathbf{a}_i^{\mathrm{cmd}} = \mathbf{K}_p(\mathbf{p}_i^{*} - \mathbf{p}_i) + \mathbf{K}_d(\dot{\mathbf{p}}_i^{*} - \dot{\mathbf{p}}_i)$$

$$[\mathbf{J}_i\ \ \mathbf{0}\ \ \mathbf{0}]\,\mathbf{z} \approx \mathbf{a}_i^{\mathrm{cmd}} - \dot{\mathbf{J}}_i\mathbf{v}$$

$$[\mathbf{0}\ \ \mathbf{I}_{12}\ \ \mathbf{0}]\,\mathbf{z} \approx \mathbf{f}^{*}$$

**QP and solution (Tasks & Weighted QP).** Solved by qpOASES; failed solves are rejected.

$$\mathbf{A}_w = \mathrm{stack}_i\sqrt{w_i}\,\mathbf{A}_i$$

$$\mathbf{H} = \mathbf{A}_w^{\top}\mathbf{A}_w + \epsilon\mathbf{I}$$

$$\mathbf{g} = -\mathbf{A}_w^{\top}\mathbf{b}_w$$

$$\boldsymbol{\tau}_{\mathrm{ff}} = \mathbf{z}^{*}[30{:}42]$$

### 3.7 Execution Interface

$$\mathbf{q}_{\mathrm{des}} = \mathbf{x}^{*}[12{:}24]$$

$$\dot{\mathbf{q}}_{\mathrm{des}} = \mathbf{u}^{*}[12{:}24]$$

$$\boldsymbol{\tau} = \boldsymbol{\tau}_{\mathrm{ff}} + \mathbf{k}_p(\mathbf{q}_{\mathrm{des}} - \mathbf{q}) + \mathbf{k}_d(\dot{\mathbf{q}}_{\mathrm{des}} - \dot{\mathbf{q}})$$

- **PD is applied once**: in `gz_quadruped_hardware` (simulation, $k_p = 0$, $k_d = 5.5$) or in the motor driver through LowCmd_ (hardware).
- **Rates**: `controller_manager` is configured at 1 kHz and the hosted controller at 200 Hz. Confirm the effective rate at runtime.

## 4. Differences between the running baseline and the target

| Topic | Running baseline (legubiao / legged_control) | Target design |
|---|---|---|
| State estimator | Linear KF, 18 states; IMU orientation passed through; contact = force > 4.0 | Error-state EKF, 27 error states, with biases, slip/confidence, Joseph update and covariance-intersection odometry fusion |
| Footholds | Implicit: the NMPC optimizes horizontal foot motion; no Raibert | Raibert nominal plus terrain-aware selection; touchdown constraint |
| Swing | OCS2 SwingTrajectoryPlanner vertical z-spline (0.08 m) as a normal-velocity equality constraint | Cartesian cubic swing references tracked by a soft cost, plus clearance constraints |
| Gait | GaitManager templates from `gait.info`, selected by `/control_input` command (2 = stance, 3 = trot) | Gait scheduler component (package TBD) producing the mode schedule |
| Body reference | TargetManager: two knots from `/cmd_vel`, CoM height 0.35 m, flat | Shared nominal body prediction; terrain-relative height (tentative) |
| NMPC costs / constraints | Quadratic tracking (no terminal cost); soft relaxed-barrier friction (μ = 0.3); zero force, zero velocity, normal-velocity equalities; soft self-collision; flat terrain; perceptive mode disabled | Same core plus swing tracking cost, terrain contact frames, touchdown and clearance constraints |
| Solver | SqpMpc, 1 iteration, dt 0.015 s, horizon 1 s, 3 threads, HPIPM, no feedback policy | Unchanged (OCS2) |
| WBC | WeightedWbc with weights applied to rows directly (effective weight w²); base task from the centroidal momentum rate; cold-started QProblem, nWSR 20, return code unchecked | √w weighting; terrain-oriented conservative pyramid; solver-status check |
| Joint PD | kp = 0, kd = 5.5 in the Gazebo plugin | Unchanged placement; gains to be tuned |
| Mapping | elevation_mapping_cupy, D435 cloud only | Own package (proposed design) with the same GridMap interface |

## 5. Verified facts used by the diagrams

- **Running ROS graph** (planner test):
  - `/rgbd_d435/points` → elevation_mapping_node
  - `/elevation_mapping_node/elevation_map_raw` → path_planner
  - `/goal_pose` → path_planner → `/path` → waypoint_follower and path_markers
  - `/cmd_vel` → ocs2_quadruped_controller and command_adapter
  - `/control_input` (FSM / gait command) → controller
  - `/odom` from the controller's estimator (OCS2 `LinearKalmanFilter`); TF odom → base from the controller's `QuadrupedVisualizer::publishBaseTransform`. `odom_to_tf_ros2` is not started by the Go2 planner launch; it runs only with `path_planner.launch.py use_odom_to_tf:=true` (default false). The high-level diagram keeps it as the intended TF source.
  - `/joint_states` → robot_state_publisher
- **Unused topics:** LiDAR (`/scan/points`) is bridged but has no consumer.
- **A\*:** 8-connected with no corner cutting. Cells are unknown (NaN), lethal (T ≤ 0) or traversable (0 < T ≤ 1); unknown and lethal starts and goals are refused. The step cost is $D_{\mathrm{octile}}(n, n')\,[1 + w_T(1 - T(n'))]$ with $w_T = 10$ and an octile heuristic; ties break by lowest flat index. The path is reconstructed from parents, then collinear cells are pruned, the end cells are replaced by the exact start and goal poses, and the waypoints are oriented. Obstacles are not inflated. Replans at 1 Hz on the `traversability` layer. Sources: `TraversabilityAStar.cpp`, `path_planner/docs/notes/homework4_comparison.md`.
- **Follower:** runs at 20 Hz. Three controllers: `pd` (the Go2 default in `go2.yaml`), `feedforward_pd` (curvature feedforward plus braking; drawn) and `bang_bang` (not drawn). Acceleration rate limits apply in every mode. The minimum forward speed is off by default (0 m/s). Sources: `waypoint_follower.py`, `trajectory_follower/config/go2.yaml`.
- **Contact-mode encoding** is verified in `ocs2_legged_robot/gait/MotionPhaseDefinition.h` ({LF, RF, LH, RH} = {FL, FR, RL, RR}).

## 6. Open decisions (recorded, not decided)

1. **Gait / foothold packaging:** independent `gait_scheduler` + `foothold_planner` + `swing_leg_controller`, or a combined contact or locomotion planner. The interfaces stay independent either way.
2. **Terrain processing location:** elevation-mapping plugins, a shared terrain-query library, or a separate package.
3. **Controller orchestration:** adapt the legubiao plugin or write a new controller plugin. There is no `legged_controller` package yet.
4. **ROS vs in-process boundaries** between the gait, foothold, swing, MPC and WBC components.
5. **State estimator details:** owned by a teammate; the EKF design here is the proposed reference.
6. **Whether to rename `swing_leg_controller`.** The NMPC repository README uses `swing-leg-controller`; the directory and package are `swing_leg_controller`.
7. **WBC options:** hierarchical vs weighted (weighted is drawn), acceleration feedforward, warm start, regularization.
8. **Staging of terrain constraints:** a flat-ground baseline first, then terrain height and normals, touchdown, clearance and granular feasibility.
9. **Terrain features computed twice.** Elevation Mapping's Traversability Estimation derives slope, roughness and step height, and Terrain Processing's Terrain Analysis computes them again from the same GridMap. Options: Terrain Processing reads the mapping's feature layers, or Elevation Mapping publishes only elevation and traversability.
10. **Traversability cost map.** `traversability_costmap` is implemented but not wired; `path_planner` plans on the raw `traversability` layer. Decide whether the planner should consume the cost map.
11. **Odometry → TF owner.** Today the OCS2 controller's `QuadrupedVisualizer` broadcasts TF odom → base; the diagram shows `odom_to_tf_ros2` broadcasting it from `/odom`. Whether `odom_to_tf_ros2` or `state_estimation` should own it is open (draft PR question).

## 7. Known issues and risks

- **Foot-force order:** possible FL/RL/FR/RR vs FL/FR/RL/RR mismatch between the foot-force interfaces and the feet. If real, the FR and RL contact flags swap in the baseline KF. Not confirmed at runtime.
- **Touchdown feasibility:** a hard selected-touchdown equality combined with stationary-stance and swing constraints makes the OCP infeasible when the selected foothold is unreachable. Plan validity in the Foothold Planner must gate it.
- **Differentiability:** clearance and touchdown constraints need a local differentiable terrain model. A raw GridMap lookup is not suitable inside SQP.
- **Diagram gaps:**
  - ChatGPT's spec quoted a 500 Hz controller rate; the source configures 200 Hz.
  - The rosgraph was not captured in Baylands itself.
- **Print legibility:** the high-level diagram is too large for 9 pt labels on a letter page (§2).

## 8. Parameters and configuration (not drawn)

Configuration values are left out of the diagrams so the data flow stays readable. Only inputs with physical meaning are drawn: robot description, desired gait, goal pose, material parameters, foot geometry and time. Baseline values come from `go2_description/config/ocs2/task.info`, `gazebo.yaml`, and the elevation-mapping and planner YAML files. TBD marks values still to be chosen for the target design.

| Diagram | Parameters | Baseline / current value |
|---|---|---|
| State Estimation | IMU noise and bias random-walk densities, IMU extrinsics, contact force threshold, slip gate, kinematic noise, covariance-intersection weight ω, odom → world transform | stance threshold 15 N (`state_estimation`), 4.0 (baseline); no-contact reinitialization after 0.5 s; others TBD |
| Forward Kinematics | encoder noise covariance Σ_q | TBD |
| elevation_mapping_cupy | resolution, map length, sensor noise factor, Mahalanobis threshold, outlier variance, initial / max variance, time variance | 0.05 m, 8 m, 0.05, 2.0, 0.01, 1000 / 100, 1e-4 at 5 Hz |
| Elevation Mapping (reference, proposed) | sensor noise model, map extent and resolution, gates | TBD (proposed design) |
| Path Planner | traversability layer, validity layers, traversability weight w_T, planning rate | `traversability`, `[elevation]`, 10, 1 Hz |
| Trajectory Follower | controller mode, PD gains, forward / turn speed, distance tolerance, acceleration limits, braking deceleration, minimum forward speed, rate | `pd`; 0.5 m/s, 0.15 rad/s, 0.2 m; 0.05 m/s², 0.1 rad/s²; 0.05 m/s²; 0 (off); 20 Hz |
| Gait Scheduler | gait period, duty factors, phase offsets, horizon | baseline trot 0.6 s period; horizon 1.0 s |
| Foothold Planner | Raibert gain K_v, candidate cost weights, search radius, reachability bounds | TBD |
| Swing Trajectory Planner | clearance margin, foot radius, sampling | TBD (baseline swing height 0.08 m) |
| Optimal Control Problem | Q, R, swing weights W_i, friction μ, joint and input limits | task.info Q / R; μ = 0.3 |
| SQP & HPIPM | time step, integrator, SQP iterations, threads, horizon | 0.015 s, RK2, 1, 3, 1.0 s |
| MPC–MRT Execution | MPC rate, controller rate | 100 Hz; 200 Hz (controller_manager 1 kHz) |
| WBC | torque limits, friction μ, task weights, swing PD gains, regularization ε | 23.7 / 23.7 / 35.5 N·m; 0.3; 100 / 1 / 0.05; 350 / 37 |
| Joint-Level Control | joint PD gains k_p, k_d | 0 / 5.5 (simulation) |
| ROS 2 Control | controller YAML (update rates, interfaces) | `gazebo.yaml` |
| Terrain Geometry | neighbourhood radius, foot radius, steppability thresholds, configured μ | TBD |

