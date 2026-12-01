# legged_control Architecture

How [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control) (master, `a7f381c`, ROS 1 Noetic) is put together, the mathematics it runs, how it compares with the EECE555x Go2 architecture in `traversability/docs/diagrams/`, and which parts of `quadruped_ros2_control` to reuse.

These documents live in `NMPC-WBC-legged-controller/docs/references/legged_control/`, which mirrors the upstream package layout; links to source files go to the pinned commit on GitHub.

Symbol-level documentation is in the per-package `design.md` files linked from the [repository design.md](../design.md). Diagrams are in [`diagrams/`](diagrams/) (generator copied from EECE555x_Project_Diagrams; see [diagrams/README.md](diagrams/README.md)).

![High-level architecture](diagrams/exports/lc_highlevel.png)

## 1. What the stack does

One `ros_control` controller plugin, `legged/LeggedController`, closes the whole loop inside the hardware thread at 500 Hz:

1. Reads joint positions/velocities, the IMU and four contact flags through `ros_control` handles.
2. Estimates the base pose and velocity with a linear Kalman filter.
3. Converts the rigid-body state to the 24-dimensional centroidal state and hands it to OCS2's MPC.
4. A second thread inside the same plugin re-solves a nonlinear MPC (SQP, one iteration, HPIPM) at 100 Hz.
5. Each tick, the controller evaluates the latest MPC policy at the current time, giving an optimized state $\mathbf{x}^*$ and input $\mathbf{u}^*$.
6. A weighted whole-body QP (qpOASES) turns $\mathbf{x}^*, \mathbf{u}^*$ into 12 joint torques.
7. It sends a hybrid command per joint: $q_d$ from $\mathbf{x}^*$, $\dot q_d$ from $\mathbf{u}^*$, $K_p = 0$, $K_d = 3$, $\tau_{ff}$ from the WBC.

Two small extra nodes supply references: `legged_target_trajectories_publisher` turns `/cmd_vel` or an RViz goal into OCS2 target trajectories, and OCS2's `legged_robot_gait_command` sends the gait chosen in the terminal.

The stack has no perception, mapping or path planning (the author's `legged_perceptive` adds that), and it does not use foot-force magnitudes, only contact booleans.

## 2. Packages

| Package | Role | Builds | Runs as |
|---|---|---|---|
| [`legged_common`](../legged_common/design.md) | `HybridJointInterface` (q, q̇, kp, kd, τ_ff command) and `ContactSensorInterface`; `generate_urdf.sh` | header-only + script | — |
| [`legged_hw`](../legged_hw/design.md) | `LeggedHW` (a `RobotHW` that registers the four interfaces) and `LeggedHWLoop` (SCHED_FIFO read → update → write thread) | library | used by `legged_unitree_hw` |
| [`legged_unitree_hw`](../legged_examples/legged_unitree/legged_unitree_hw/design.md) | `UnitreeHW`: UDP `LowState`/`LowCmd` via unitree_legged_sdk 3.3.1 (A1, Aliengo) or 3.8.0 (Go1); contact = `footForce > contact_threshold`; SDK safety | node `legged_unitree_hw` | real robot |
| [`legged_gazebo`](../legged_gazebo/design.md) | `LeggedHWSim`: Gazebo-classic `RobotHWSim` plugin; hybrid joints as PD + ff on effort joints with a 9 ms command delay; IMU from link pose; contacts from the ContactManager | Gazebo plugin | simulation |
| [`legged_unitree_description`](../legged_examples/legged_unitree/legged_unitree_description/design.md) | xacro URDF for A1 / Aliengo / Go1, meshes, `empty_world.launch` | data | — |
| [`legged_interface`](../legged_interface/design.md) | `LeggedInterface`: builds the OCS2 optimal control problem (centroidal dynamics, tracking cost, friction cone, zero force, zero velocity, swing normal velocity, self-collision), gait schedule, swing-height planner, initializer. Mostly adapted from `ocs2_legged_robot` | library | inside the controller |
| [`legged_estimation`](../legged_estimation/design.md) | `StateEstimateBase`, `KalmanFilterEstimate` (linear KF), `FromTopicStateEstimate` (ground-truth "cheater") | library | inside the controller |
| [`legged_wbc`](../legged_wbc/design.md) | `WbcBase` (task formulation), `WeightedWbc` (one QP, used), `HierarchicalWbc` + `HoQp` (null-space hierarchy, unused) | library | inside the controller |
| [`legged_controllers`](../legged_controllers/design.md) | `LeggedController` / `LeggedCheaterController` plugins, `SafetyChecker`, `TargetTrajectoriesPublisher`, per-robot `task.info` / `reference.info` / `gait.info`, `load_controller.launch` | plugin + node | — |
| `legged_control` | metapackage | — | — |
| `qpoases_catkin` | catkin wrapper that fetches and builds qpOASES | library | — |

### 2.1 Processes, threads and rates

| Thread | Owner | Rate | Work |
|---|---|---|---|
| Hardware loop | `LeggedHWLoop` (real) or Gazebo update (sim) | 500 Hz (`loop_frequency`) | `read()` → `controller_manager.update()` → `write()` |
| Controller update | `LeggedController::update` | hardware loop rate | estimation, MRT policy evaluation, WBC, joint commands |
| MPC | `LeggedController::mpcThread_` | 100 Hz (`mpcDesiredFrequency`) | `SqpMpc::run` |
| Target publisher | `legged_target_trajectories_publisher` node | on message | `/cmd_vel`, `/move_base_simple/goal` → target trajectories |
| Gait command | `legged_robot_gait_command` node (OCS2) | on keyboard input | gait name → mode sequence template |

### 2.2 ROS interfaces

| Topic | Type | Direction (from the controller's view) |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | in (target publisher) |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | in (target publisher) |
| `legged_robot_mpc_target` | `ocs2_msgs/mpc_target_trajectories` | in |
| `legged_robot_mpc_mode_schedule` | `ocs2_msgs/mode_schedule` | in |
| `legged_robot_mpc_observation` | `ocs2_msgs/mpc_observation` | out (read by the target publisher) |
| `/odom`, `/pose` | `nav_msgs/Odometry`, `geometry_msgs/PoseWithCovarianceStamped` | out (200 Hz) |
| `/tracking_camera/odom/sample` | `nav_msgs/Odometry` | in, optional (resets the KF position) |
| `/ground_truth/state` | `nav_msgs/Odometry` | in, cheater controller only |
| `/joy`, `/contact` | `sensor_msgs/Joy`, `std_msgs/Int16MultiArray` | out from `UnitreeHW` (50 Hz) |

Parameters: `/urdfFile`, `/taskFile`, `/referenceFile`, `/gaitCommandFile` (set by `load_controller.launch` from `$ROBOT_TYPE`), and `legged_robot_description` (xacro output).

## 3. Mathematics

Notation: base position $\mathbf{p}_b$, ZYX Euler angles $\boldsymbol{\theta}_b = (\psi, \theta, \phi)$, joint angles $\mathbf{q}_j \in \mathbb{R}^{12}$, generalized coordinates $\mathbf{q} = [\mathbf{p}_b; \boldsymbol{\theta}_b; \mathbf{q}_j] \in \mathbb{R}^{18}$, robot mass $m$, contact forces $\mathbf{f}_i \in \mathbb{R}^3$ in the world frame, contact flag $c_i \in \{0, 1\}$ from the planned mode.

### 3.1 Optimal control problem (`legged_interface`)

**State** (`CentroidalModelInfo::stateDim` = 24)

$$
\mathbf{x} = \begin{bmatrix} \mathbf{h}_{com}/m \\ \mathbf{p}_b \\ \boldsymbol{\theta}_b \\ \mathbf{q}_j \end{bmatrix} \in \mathbb{R}^{24}
$$

**Input** (`inputDim` = 24)

$$
\mathbf{u} = \begin{bmatrix} \mathbf{f}_1 \\ \vdots \\ \mathbf{f}_4 \\ \mathbf{v}_j \end{bmatrix} \in \mathbb{R}^{24}
$$

- $\mathbf{h}_{com} \in \mathbb{R}^6$: centroidal momentum (linear, angular), normalized by $m$.
- $\mathbf{v}_j = \dot{\mathbf{q}}_j$: joint velocities. The joints are kinematic inputs, so the MPC plans whole-body posture as well as forces (kinodynamic model).

**Centroidal dynamics** (`LeggedRobotDynamicsAD`, `centroidalModelType` 0)

$$
\dot{\mathbf{h}}_{com} = \begin{bmatrix} \sum_i \mathbf{f}_i + m\mathbf{g} \\ \sum_i (\mathbf{p}_{c,i} - \mathbf{p}_{com}) \times \mathbf{f}_i \end{bmatrix}
$$

$$
\dot{\mathbf{q}}_b = \mathbf{A}_b^{-1}(\mathbf{q})\left(\mathbf{h}_{com} - \mathbf{A}_j(\mathbf{q})\,\mathbf{v}_j\right)
$$

$$
\dot{\mathbf{q}}_j = \mathbf{v}_j
$$

- $\mathbf{A} = [\mathbf{A}_b\ \mathbf{A}_j]$: centroidal momentum matrix from pinocchio; $\mathbf{p}_{c,i}$: foot position from forward kinematics. Derivatives are generated with CppAD and cached in `modelFolderCppAd`.

**Cost** (`LeggedRobotStateInputQuadraticCost`)

$$
J = \int_{t_0}^{t_0 + T} \left\| \mathbf{x} - \mathbf{x}_{ref}(t) \right\|_{\mathbf{Q}}^2 + \left\| \mathbf{u} - \mathbf{u}_{wc}(t) \right\|_{\mathbf{R}}^2 \, dt
$$

- $T$ = `mpc.timeHorizon` = 1 s; there is no terminal cost (`LeggedRobotStateQuadraticCost` is declared but not added).
- $\mathbf{u}_{wc}$: weight-compensating input, $\mathbf{f}_i = m\mathbf{g}/n_{stance}$ on stance feet, zero joint velocity.
- The joint-velocity block of $\mathbf{R}$ is mapped from task space with the base-to-foot Jacobian at the initial state:

$$
\mathbf{R}_{v_j} = \mathbf{J}_{foot}^{\top} \mathbf{R}_{task} \mathbf{J}_{foot}
$$

**Constraints** (per foot $i$, active according to the planned mode)

| Term | Active when | Form | Type |
|---|---|---|---|
| Friction cone | stance | $\mu f_{z,i} - \sqrt{f_{x,i}^2 + f_{y,i}^2 + \epsilon} \ge 0$, $\mu = 0.3$ | soft, relaxed log barrier (hard version available, off) |
| Zero force | swing | $\mathbf{f}_i = \mathbf{0}$ | equality |
| Zero velocity | stance | $\mathbf{v}_{foot,i} = \mathbf{0}$ | equality (CppAD) |
| Normal velocity | swing | $v_{z,i} = \dot z_{ref,i}(t)$ (+ $k_p(z - z_{ref})$ if `positionErrorGain` ≠ 0; 0 in the shipped configs) | equality (CppAD) |
| Self-collision | always | distance between calf and foot pairs ≥ 0.05 m | soft, relaxed barrier |

The friction cone assumes flat ground: the terrain rotation is identity and `setSurfaceNormalInWorld` throws.

**Relaxed barrier penalty** used for the soft constraints

$$
\beta(h) = \begin{cases} -\mu \ln h & h > \delta \\ \mu\left(\tfrac{1}{2}\left(\left(\tfrac{h - 2\delta}{\delta}\right)^2 - 1\right) - \ln \delta\right) & h \le \delta \end{cases}
$$

**Swing height reference** (`SwingTrajectoryPlanner`): for each swing phase of foot $i$ between lift-off $t_{lo}$ and touch-down $t_{td}$, a two-segment cubic spline (OCS2 `SplineCpg`) passes through

$$
z(t_{lo}) = 0, \quad z\!\left(\tfrac{t_{lo} + t_{td}}{2}\right) = s\,h_{sw}, \quad z(t_{td}) = 0
$$

with lift-off and touch-down velocities $s\,v_{lo}$, $s\,v_{td}$, apex $h_{sw}$ = `swingHeight` (0.08 m for Go1) and short-swing scaling

$$
s = \min\!\left(1, \frac{t_{td} - t_{lo}}{T_{scale}}\right)
$$

Terrain height is fixed at 0. Only $z$ is constrained; the horizontal foothold is whatever the MPC finds optimal under the zero-velocity stance constraint, so there is no Raibert heuristic anywhere in the stack.

**Transcription and solver** (OCS2 `SqpMpc`, settings in `task.info`): multiple shooting with $\Delta t$ = 0.015 s and RK2, so about 67 nodes over the 1 s horizon. Each MPC call runs **one** SQP iteration (`sqpIteration 1`, a real-time iteration warm-started from the previous solution). Equality constraints are projected out (`projectStateInputEqualityConstraints`), the QP is solved with HPIPM, and a filter line search accepts the step.

### 3.2 Controller tick (`LeggedController::update`)

```text
read joint q, dq, contact flags, IMU from the ros_control handles
x_rbd = stateEstimate_->update(time, period)          // 36-vector
x = computeCentroidalStateFromRbdModel(x_rbd)
x.yaw = yaw_prev + shortest_angular_distance(yaw_prev, x.yaw)   // keep yaw continuous
observation = (t += period, x, u_prev, mode from measured contacts)

mpcMrtInterface_.setCurrentObservation(observation)   // consumed by the MPC thread
mpcMrtInterface_.updatePolicy()                       // swap in the newest solution, if any
x*, u*, plannedMode = evaluatePolicy(t, x)            // interpolation at the current time

z = wbc_->update(x*, u*, x_rbd, plannedMode, period)  // WeightedWbc
tau = z[30:42]
q_d = joint angles of x*,  dq_d = joint velocities of u*

if SafetyChecker fails (|roll| > pi/2)
    stopRequest(time)                                 // this tick's command is still written

foreach joint j
    setCommand(q_d[j], dq_d[j], kp = 0, kd = 3, tau[j])

publish visualization and the observation message
```

On the hardware or in Gazebo this produces, per joint,

$$
\tau_{motor} = K_p (q_d - q) + K_d (\dot q_d - \dot q) + \tau_{ff}
$$

with $K_p = 0$ and $K_d = 3$, i.e. WBC torque plus velocity damping toward the MPC joint velocity. The README's "low-gain position and velocity PD" does not match the code: the position gain is zero.

### 3.3 Whole-body QP (`WeightedWbc`)

Decision variables (`numDecisionVars_` = 18 + 12 + 12 = 42)

$$
\mathbf{z} = \begin{bmatrix} \ddot{\mathbf{q}} \\ \mathbf{f} \\ \boldsymbol{\tau} \end{bmatrix} \in \mathbb{R}^{42}
$$

**Hard constraints** (measured state, pinocchio `crba`, `nonLinearEffects`, frame Jacobians in `LOCAL_WORLD_ALIGNED`)

$$
\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{h}(\mathbf{q}, \dot{\mathbf{q}}) = \mathbf{J}^{\top}\mathbf{f} + \mathbf{S}^{\top}\boldsymbol{\tau}
$$

$$
-\boldsymbol{\tau}_{max} \le \boldsymbol{\tau} \le \boldsymbol{\tau}_{max}
$$

$$
\mathbf{J}_{c}\ddot{\mathbf{q}} + \dot{\mathbf{J}}_{c}\dot{\mathbf{q}} = \mathbf{0} \quad \text{(stance feet)}
$$

$$
f_{z,i} \ge 0, \quad |f_{x,i}| \le \mu f_{z,i}, \quad |f_{y,i}| \le \mu f_{z,i} \quad \text{(stance)}, \qquad \mathbf{f}_i = \mathbf{0} \quad \text{(swing)}
$$

**Weighted tasks** (weights 100, 1, 0.01)

Swing feet track the foot motion implied by $\mathbf{x}^*, \mathbf{u}^*$ (forward kinematics of the desired state):

$$
\mathbf{J}_{i}\ddot{\mathbf{q}} = k_p(\mathbf{p}^*_i - \mathbf{p}_i) + k_d(\mathbf{v}^*_i - \mathbf{v}_i) - \dot{\mathbf{J}}_{i}\dot{\mathbf{q}}, \quad k_p = 350,\ k_d = 37
$$

Base acceleration follows the MPC's centroidal momentum rate:

$$
\ddot{\mathbf{q}}_b = \mathbf{A}_b^{-1}\left(m\,\dot{\mathbf{h}}^*_{com} - \dot{\mathbf{A}}\mathbf{v}^* - \mathbf{A}_j \ddot{\mathbf{q}}_j^*\right), \quad \ddot{\mathbf{q}}_j^* \approx \frac{\mathbf{v}_j^*(t) - \mathbf{v}_j^*(t - \Delta t)}{\Delta t}
$$

Contact forces stay near the MPC forces:

$$
\mathbf{f} = \mathbf{f}^*
$$

**QP** (qpOASES, a new `QProblem` every tick, nWSR = 20), where $\mathbf{A}, \mathbf{b}$ stack the weighted task rows:

$$
\min_{\mathbf{z}} \tfrac{1}{2}\mathbf{z}^{\top}\mathbf{A}^{\top}\mathbf{A}\,\mathbf{z} - \mathbf{b}^{\top}\mathbf{A}\,\mathbf{z} \quad \text{s.t. the hard constraints}
$$

The weights multiply the rows before $\mathbf{A}^{\top}\mathbf{A}$, so they act squared. The base task has no feedback on the measured base pose: base feedback comes only through the MPC re-solving from the estimated state. `HierarchicalWbc` solves the same tasks as three strict priority levels (constraints; swing + base; forces) with `HoQp`, using null-space projection $\mathbf{Z}_k = \mathbf{Z}_{k-1}\,\ker(\mathbf{A}_k\mathbf{Z}_{k-1})$ and slack variables for inequalities. The controller does not use it.

### 3.4 Linear Kalman filter (`KalmanFilterEstimate`)

Orientation and angular velocity are taken straight from the IMU (not filtered). The filter estimates

$$
\hat{\mathbf{x}} = \begin{bmatrix} \mathbf{p}_b \\ \mathbf{v}_b \\ \mathbf{p}_{f,1} \\ \vdots \\ \mathbf{p}_{f,4} \end{bmatrix} \in \mathbb{R}^{18}
$$

**Prediction** with the world-frame acceleration $\mathbf{a}_W = \mathbf{R}(\boldsymbol{\theta})\mathbf{a}_B + \mathbf{g}$:

$$
\hat{\mathbf{x}}^- = \mathbf{A}\hat{\mathbf{x}} + \mathbf{B}\mathbf{a}_W, \quad \mathbf{A} = \begin{bmatrix} \mathbf{I} & \Delta t\,\mathbf{I} & \mathbf{0} \\ \mathbf{0} & \mathbf{I} & \mathbf{0} \\ \mathbf{0} & \mathbf{0} & \mathbf{I}_{12} \end{bmatrix}, \quad \mathbf{B} = \begin{bmatrix} \tfrac{1}{2}\Delta t^2\mathbf{I} \\ \Delta t\,\mathbf{I} \\ \mathbf{0} \end{bmatrix}
$$

$$
\mathbf{P}^- = \mathbf{A}\mathbf{P}\mathbf{A}^{\top} + \mathbf{Q}
$$

**Measurement** (28 rows): base-relative foot positions and velocities from pinocchio forward kinematics with the base at the origin, plus foot heights:

$$
\mathbf{y} = \begin{bmatrix} \mathbf{p}_b - \mathbf{p}_{f,i} \\ \mathbf{v}_b \\ z_{f,i} \end{bmatrix}_{i = 1..4} = \begin{bmatrix} -\mathrm{FK}_i(\mathbf{q}) + r_{foot}\,\mathbf{e}_z \\ -\mathbf{J}_i\dot{\mathbf{q}} \\ z_{f,i}^{0} \end{bmatrix}
$$

**Update**

$$
\mathbf{S} = \mathbf{C}\mathbf{P}^-\mathbf{C}^{\top} + \mathbf{R}
$$

$$
\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{P}^-\mathbf{C}^{\top}\mathbf{S}^{-1}\left(\mathbf{y} - \mathbf{C}\hat{\mathbf{x}}^-\right)
$$

$$
\mathbf{P} = \left(\mathbf{I} - \mathbf{P}^-\mathbf{C}^{\top}\mathbf{S}^{-1}\mathbf{C}\right)\mathbf{P}^-, \quad \mathbf{P} \leftarrow \tfrac{1}{2}(\mathbf{P} + \mathbf{P}^{\top})
$$

Swing feet (measured contact flag false) get their foot process noise and all their measurement noise multiplied by 100, so a swinging foot neither anchors the base nor is anchored to the ground. $z^0_{f,i}$ stays 0 unless an external pose on `/tracking_camera/odom/sample` arrives; then `updateFromTopic` overwrites the base position and foot states (a reset, not a fused measurement).

## 4. Comparison with the EECE555x Go2 diagrams

Reference: `traversability/docs/diagrams/` (high-level `go2_highlevel_grouped`, components 01–13, `diagram_description.md`).

| Our component | legged_control counterpart | Match | Main differences |
|---|---|---|---|
| 01 Sensor Interfaces | `ImuSensorInterface`, `HybridJointInterface` state, `ContactSensorInterface` | partial | No camera / LiDAR. Foot force is thresholded to a boolean in the HW layer; the controller never sees the force value. |
| 02 Robot Model (Pinocchio) | OCS2 `PinocchioInterface` + `CentroidalModelInfo` (from `LeggedInterface::setupModel`) | yes | One model object is shared by MPC, WBC and KF; derivatives come from CppAD code generation, not hand-written Jacobians. |
| 03 Odometry / SLAM | optional `/tracking_camera/odom/sample` | weak | Used only to reset the KF position (a hard reset), not fused. Our design fuses VIO odometry as a measurement. |
| 04 Forward Kinematics | inside `KalmanFilterEstimate::update` and `WbcBase::updateMeasured` | yes | Not a separate component; FK is evaluated inside each consumer. |
| 05 Contact-Aided KF | `KalmanFilterEstimate` | close | Same idea: IMU prediction, stance-foot kinematic correction, swing feet down-weighted. Differences: linear KF on position/velocity only (orientation passes through from the IMU); measured contact booleans, no slip check; no IMU bias states. |
| 06 Elevation Mapping, 07 A*, 08 Trajectory Follower | none | — | legged_control is blind. The `/cmd_vel` or goal input is where our follower's twist would enter. |
| 09 Swing Leg Controller (Gait Scheduler, Raibert, Numerical IK) | `GaitSchedule` + `SwingTrajectoryPlanner` (z only) inside the MPC; swing task inside the WBC | **different** | No Raibert heuristic and no IK: footholds come out of the MPC, which optimizes joint angles directly ($\mathbf{q}_j$ is MPC state, $\mathbf{v}_j$ MPC input). The swing apex height is an MPC constraint. Joint references for the PD come from $\mathbf{x}^*$, not from IK. |
| 10 MPC | `LeggedInterface` OCP + OCS2 `SqpMpc` | close | Our "Reference Generation" = `TargetTrajectoriesPublisher` (two-knot target, not an integrated reference). Our OPEN state choice is resolved here as the 24-dim centroidal state with joint velocities as inputs. Extra constraints: stance zero velocity, swing normal velocity, self-collision. No explicit normal-force bounds (the cone implies $f_z \ge 0$). One SQP iteration per solve, HPIPM. |
| 11 Whole-Body Control | `WeightedWbc` | close | Same 42 decision variables, EoM, no-slip, friction pyramid, torque limits, contact-force task. Differences: the swing task is in foot (Cartesian) space from MPC kinematics, not joint space from IK; the base task has no measured-pose PD term; QP is cold-started each tick (ours says warm start). Weighted chosen over hierarchical. |
| 12 Joint PD Controller | `LeggedController` → `setCommand(q_d, q̇_d, 0, 3, τ)` | resolves our OPEN choice | Option B (motor-firmware PD through a hybrid command). Kp = 0, Kd = 3: no software PD. |
| 13 ROS 2 Control | ROS 1 `ros_control` + `LeggedHW` / `UnitreeHW` / `LeggedHWSim` | close | Our "Hybrid Interface (custom plugin, TBD)" exists here as `HybridJointInterface`. In ROS 2, `quadruped_ros2_control` already exports per-joint position, velocity, effort, kp, kd command interfaces. |

### 4.1 Suggestions for our diagrams

1. **Swing Leg Controller.** Decide whether it plans in the MPC (as here) or before it (Raibert + IK, as drawn). If the MPC keeps joints in its state, the IK box and the "Desired Joint Positions → WBC / PD" path are redundant: the PD reference comes from $\mathbf{x}^*$ and $\mathbf{u}^*$. If we keep Raibert, it should feed foothold targets into the MPC (as a cost or constraint) rather than run in parallel to it.
2. **MPC output.** Our "Optimized Motion" box should split into $\mathbf{x}^*$ and $\mathbf{u}^*$ (24 + 24) and a *planned mode*. The planned mode, not the measured contact, decides the WBC contact set here.
3. **Policy evaluation.** Add an MRT step between the MPC and the WBC: the MPC runs at 100 Hz in its own thread, the WBC at 500 Hz evaluates the newest policy at the current time. Our diagram implies one rate.
4. **State estimation inputs.** legged_control's KF needs only contact booleans, joint states, the IMU and the pinocchio model. Mark VIO odometry as optional, and say whether it is fused or used as a reset.
5. **WBC base task.** Ours has $K_p e + K_d \dot e$ on the base; legged_control has none. Either is defensible: keep ours, but note it adds a second feedback path on top of the MPC.
6. **Joint Control.** Mark Option B as the reference implementation (Kp = 0, Kd ≈ 3, τ_ff from the WBC) and keep Option A as the alternative.
7. **Data types.** The data dictionary can now fill several TBDs: MPC state (24,), input (24,), WBC solution (42,), RBD state (36,), KF state (18,), KF measurement (28,).

## 5. Relation to `quadruped_ros2_control`

`quadruped_ros2_control/controllers/ocs2_quadruped_controller` is a ROS 2 port of this repository. The file names match one to one, and the token similarity of the core sources is high:

| Port file | Original | Token similarity |
|---|---|---|
| `wbc/HoQp.cpp`, `wbc/WeightedWbc.cpp`, `wbc/WbcBase.cpp` | `legged_wbc/src/*` | 0.99, 0.96, 0.95 |
| `interface/constraint/FrictionConeConstraint.cpp`, `SwingTrajectoryPlanner.cpp` | `legged_interface/src/constraint/*` | 1.00, 0.99 |
| `interface/LeggedInterface.cpp` | `legged_interface/src/LeggedInterface.cpp` | 0.88 |
| `estimator/LinearKalmanFilter.cpp` | `legged_estimation/src/LinearKalmanFilter.cpp` | 0.83 |
| `estimator/StateEstimateBase.cpp` | `legged_estimation/src/StateEstimateBase.cpp` | 0.47 (ROS 2 rewrite) |
| `Ocs2QuadrupedController.cpp` + `FSM/StateOCS2.cpp` + `control/CtrlComponent.cpp` | `legged_controllers/src/LeggedController.cpp` | 0.14 (restructured into an FSM) |

The port adds an FSM (passive → fixed stand → OCS2), `TargetManager` / `GaitManager` driven by `control_input_msgs/Inputs` instead of `/cmd_vel` and the gait terminal, `default_kp` / `default_kd` parameters instead of the hard-coded 0 / 3, and a `perceptive/` extension (foot placement in convex regions, sphere SDF collision). The current Go2 simulation in this workspace already runs it.

So studying `legged_control` is studying the controller we already run, in a smaller, single-plugin form that is easier to read.

### 5.1 What to take from `quadruped_ros2_control`

**Take as-is** (no control logic, Go2-specific, already working here):

| Package | Why |
|---|---|
| `descriptions/unitree/go2_description` | Go2 URDF/xacro, meshes, `ros2_control.xacro`, `gazebo.xacro`, controller YAMLs, and `config/ocs2/{task,reference,gait}.info` (Go2 values for the same parameters this repo uses for Go1). Joint and link names follow the `LF_HAA … RH_KFE` convention our controller would expect. |
| `hardwares/hardware_unitree_sdk2` | Real Go2 over unitree_sdk2 DDS. Exports position, velocity, effort, kp, kd per joint, i.e. the hybrid command our Joint Control option B needs; IMU and foot-force state interfaces. |
| `hardwares/gz_quadruped_hardware` | Gazebo (gz-sim) system plugin with the same interfaces, IMU and foot force: the ROS 2 equivalent of `LeggedHWSim`. |
| `libraries/gz_quadruped_playground` | Worlds and launch files for Gazebo. |
| `libraries/qpoases_colcon` | qpOASES packaged for colcon (equivalent of `qpoases_catkin`). |
| `commands/control_input_msgs`, `keyboard_input`, `joystick_input`, `unitree_joystick_input` | Operator input. Keep if our controller uses the same FSM inputs; otherwise our own `/cmd_vel` from the trajectory follower replaces them. |

**Take and modify**:

| Package | Change |
|---|---|
| `libraries/controller_common` | `CtrlInterfaces` (typed handles to the hardware interfaces) and the passive / fixed-stand / fixed-down FSM states are useful for safe start-up of our controller. Replace the OCS2 state with our MPC/WBC state. |
| `hardware_unitree_sdk2` (later) | Only if we choose software PD (Option A): send kp = kd = 0 and effort only. Also check the foot-force units and the threshold once on the real robot. |
| `go2_description/config/*.yaml` | Add our controller and its parameters next to the existing ones. |
| `controllers/leg_pd_controller` | Chainable PD that turns hybrid commands into effort for effort-only hardware. Use if we want software PD with the same controller interface (Option A). |

**Write ourselves (EECE5550 scope), using `ocs2_quadruped_controller` / legged_control as the baseline to compare against**: state estimation, MPC formulation and solver interface, WBC, swing-leg / gait logic, and the controller loop. Keep `ocs2_quadruped_controller` runnable side by side as the reference result for the same world and commands.

**Not needed for the project**: `unitree_guide_controller` and `rl_quadruped_controller` (alternative controllers), the other robots' descriptions.

## 6. Known discrepancies and limitations in the source

Collected from the package `design.md` files (details there).

- `LeggedController` sends $K_p = 0$; the README describes position PD. `SafetyChecker` checks roll (`pose(5)`), and the failing tick's command is still written.
- `TargetTrajectoriesPublisher`: the goal and `/cmd_vel` callbacks read `latestObservation_` without the mutex; goal yaw uses an XYZ Euler decomposition; yaw difference is not wrapped; goal height, pitch and roll are ignored.
- `stopping()` only clears `mpcRunning_`; the MPC thread runs until the controller is destroyed.
- No terminal cost; flat terrain hard-coded in the friction cone and the swing planner; the soft friction-cone coefficient defaults differ between functions (0.7 / 1.0) but the configs set 0.3.
- WBC: weights act squared; qpOASES return codes are not checked; no warm start; `HierarchicalWbc` cannot be selected without code changes.
- KF: `orientation.x` assigned twice in `getOdomMsg`; world-frame velocity covariance reported in the base-frame twist; foot heights stay 0 without an external pose; `zyxOffset_` never set; `quatToZyx` clamps `asin` only from above; `topicUpdated_` is a plain `bool` shared between threads.
- `UnitreeHW`: `main` ignores a failed `init()` (null `safety_` for an unknown robot type) and catches only `ros::Exception`.
- Gazebo: the simulated IMU has no noise; its covariances are only reported.
