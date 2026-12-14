# WBC Handoff: `terrain_aware_legged_wbc` (Unitree Go2)

> **Status (2026-12-14):** record, moved here from `docs/handoffs/` when the handoffs were consolidated per package. Kept for §3 (floating-base tutorial with the one-leg hopper example), §4.9 (the alternative decision vector) and the §9.13 disagreement table. Open work from it is now in [`terrain_aware_legged_wbc.handoff.md`](terrain_aware_legged_wbc.handoff.md); it was written when the package was a stub, so §2 and most §9 decisions are settled in the code (42-variable weighted QP, pyramid and frame options, torque bounds, `rejected_tick_response`).

> **Status (2026-12-07):** resolved — historical teaching handoff; terrain_aware_legged_wbc implemented.

This document is a self-contained briefing for a ChatGPT voice agent ("Jarvis") who will talk the WBC through with the project owner, Aidan. Aidan is strong on MPC and weaker on whole-body control, in particular on where the constraints come from and how the rigid-body dynamics enter the QP. The goals of the conversation are, in order:

1. Aidan understands the WBC mathematically well enough to write it himself.
2. He reviews the proposed stub function names, the file split and the groupings, and renames what he wants.
3. He makes the design, math and pseudocode decisions (Section 9) before the pseudocode is turned into code under the team's engineering workflow.

You cannot open the repository; everything you need is in this file. File paths are collected in Section 12. Labels used throughout:

- **Existing (third-party, running)**: code that runs in the Go2 simulation today (legubiao's `ocs2_quadruped_controller`, a ROS 2 port of qiayuanl's `legged_control`).
- **Existing (ours)**: code in Aidan's repository that is implemented.
- **Proposed (stub)**: declarations and pseudocode in `terrain_aware_legged_wbc`, not implemented.
- **Option**: something the sources discuss or that is standard practice but no source in the project implements; it is offered only as a decision.

Index convention: 0-based, half-open slices, as in the stubs: $\mathbf z_{30:42}$ means entries 30 to 41.

---

## 1. Purpose and Scope; Implemented vs Stub

**What the WBC does.** The MPC plans with a reduced centroidal model over a 1 s horizon at 100 Hz. At every control tick (200 Hz in the Gazebo setup) the WBC takes the MPC's plan at the current instant (optimized state $\mathbf x^*$, optimized input $\mathbf u^*$, planned contact mode) and the measured robot state, and solves one small quadratic program (QP) for the generalized accelerations, the contact forces and the joint torques that satisfy the full rigid-body dynamics, keep stance feet on the ground, respect friction and torque limits, and track the plan as closely as possible. Its output is 12 feedforward joint torques $\boldsymbol\tau_{\mathrm{ff}}$.

| Part | Status | Where |
|---|---|---|
| `WbcNode` ROS 2 component: subscriptions `mpc_policy`, `odom`, `joint_states`; publisher `ctrl_msgs/torque_output`; 200 Hz timer | **Existing (ours)**, scaffold only: all callbacks and `controlTimerCallback()` are empty | `src/WbcNode.cpp`, `include/.../WbcNode.hpp` |
| Constraints: model evaluation, dynamics, stance, swing, friction pyramid, torque bounds | **Proposed (stub)**: declarations with pseudocode in Doxygen, no `.cpp` | `WbcConstraints.hpp`, `pseudocode/WbcConstraints.md` |
| Cost: desired model from the policy, three tasks, weighting | **Proposed (stub)** | `WbcCost.hpp`, `pseudocode/WbcCost.md` |
| QP assembly and qpOASES solve, validity check, torque extraction | **Proposed (stub)** | `WbcQpAssembly.hpp`, `pseudocode/WbcQpAssembly.md` |
| Overview drafts | **Proposed**, older than the headers, partly inconsistent with them (Section 9.13) | `pseudocode/wbc_pseudo.md`, `pseudocode/wbc_pseudo.py` |
| The WBC that actually runs on the simulated Go2 | **Existing (third-party, running)**: legubiao `WeightedWbc`, line-for-line the same as legged_control `WeightedWbc` | `ocs2_quadruped_controller/src/wbc/` |
| `HierarchicalWbc` / `HoQp` (strict priorities) | **Existing (third-party)**, compiled but never constructed in either codebase | same folder |

The package links Eigen and Pinocchio and depends on `qpoases_colcon`; nothing computes yet.

---

## 2. Where the WBC Sits in the Pipeline

```mermaid
flowchart LR
    GZ["Gazebo + ros2_control<br/>joint_state_broadcaster"]
    SE["state_estimation<br/>(EKF, ours)"]
    LR["locomotion_reference<br/>gait_scheduler, foothold_planner,<br/>swing_leg_controller (ours)"]
    MPC["terrain_aware_legged_mpc<br/>MpcNode, 100 Hz (stub)"]
    WBC["terrain_aware_legged_wbc<br/>WbcNode, 200 Hz (stub)"]
    EI["execution_interface<br/>(ours, forwards torques)"]
    EC["effort_controller<br/>(JointGroupEffortController)"]

    GZ -->|"/joint_states (JointState, ~1 kHz)"| SE
    GZ -->|"/joint_states"| MPC
    GZ -->|"/joint_states"| WBC
    SE -->|"/state_estimation/odom (Odometry, ~1 kHz)"| MPC
    SE -->|"odom (remap needed)"| WBC
    LR -->|"gait_schedule, footholds, foothold_plan"| MPC
    LR -.->|"/swing_leg_controller/joint_positions<br/>(declared reader: WBC; not subscribed)"| WBC
    LR -.->|"foothold_plan normals<br/>(not subscribed)"| WBC
    MPC -->|"mpc_policy (ocs2_msgs/MpcFlattenedController)"| WBC
    WBC -->|"ctrl_msgs/torque_output (Float64MultiArray, 12)"| EI
    EI -->|"/effort_controller/commands"| EC
    EC --> GZ
```

Dashed arrows exist on the publisher side but `WbcNode` does not subscribe to them (Section 9).

### 2.1 Topics, messages and frames at the WBC boundary

| Direction | Topic (as in `WbcNode`) | Type | QoS | Content and frame |
|---|---|---|---|---|
| In | `mpc_policy` | `ocs2_msgs/msg/MpcFlattenedController` | reliable, transient local, depth 1 (matches `MpcNode`) | The whole MPC solution over the horizon: time grid, $\mathbf x_k^*$, $\mathbf u_k^*$, mode schedule, plus `reset_epoch` / `policy_sequence` (proposed by the MPC stubs, for stale-policy rejection). Built by `ocs2::MPC_ROS_Interface::createMpcPolicyMsg`. |
| In | `odom` (relative) | `nav_msgs/msg/Odometry` | `SensorDataQoS` | Our EKF publishes on `/state_estimation/odom`, so a remap is needed. Pose in `odom` (= world $W$), twist in the **base** frame by default (`twist_frame: base`, REP 105). |
| In | `joint_states` | `sensor_msgs/msg/JointState` | `SensorDataQoS` | About 1 kHz. Joints are in **alphabetical** order (`FL_calf, FL_hip, FL_thigh, ...`): match by name, never by index. |
| Out | `ctrl_msgs/torque_output` | `std_msgs/msg/Float64MultiArray` | best effort, depth 1 (matches `execution_interface`) | 12 torques, N·m, order FL, FR, RL, RR; hip, thigh, calf. `execution_interface` checks the length, forwards finite values to `/effort_controller/commands`, and sends zero torques once if the WBC is silent longer than `command_timeout`. |

Deferred inputs (TODOs in `WbcNode.cpp` and in the component diagram): terrain contact geometry per foot $(\mathbf n_i, \mathbf R_{WC,i}, \mu_i)$ from terrain processing, and measured contact flags $\mathbf c_{\mathrm{meas}} \in \{0,1\}^4$ for a consistency check. Our state estimator computes contact flags (stance above 15 N) but does **not publish** them yet.

### 2.2 Rates

| Loop | Rate | Source |
|---|---|---|
| MPC solve (`MpcNode` timer, `mpc_rate`) | 100 Hz | `MpcNode`; `mpcDesiredFrequency 100` in Go2 `task.info` |
| WBC tick (`control_rate`) | 200 Hz default ($\Delta t$ = 5 ms) | `WbcNode.cpp`; Gazebo controller `update_rate: 200` in `gazebo.yaml` |
| `controller_manager` / Gazebo PD plugin | 1 kHz | `gazebo.yaml` line 4 |
| legged_control (reference) | 1 kHz in Gazebo; 500 Hz (A1, Go1) or 800 Hz (Aliengo) on hardware | 10_wbc/proposed/02 |

The WBC runs about twice per MPC solve. Each WBC tick evaluates the most recent policy at the current time by linear interpolation between MPC nodes (MPC time step 0.015 s); the mode is piecewise constant and never interpolated:

$$
\alpha = \frac{t - t_k}{t_{k+1} - t_k}, \qquad \mathbf x^*(t) = (1-\alpha)\,\mathbf x_k^* + \alpha\,\mathbf x_{k+1}^*, \qquad \mathbf u^*(t) = (1-\alpha)\,\mathbf u_k^* + \alpha\,\mathbf u_{k+1}^*
$$

- $t$ (s): current ROS time (sim time in Gazebo); $t_k \le t < t_{k+1}$: bracketing node times of the policy.
- $\mathbf x^* \in \mathbb R^{24}$: $(\mathbf h_G/m\ [\text{6; linear m/s, then angular m}^2\text{/s}],\ \mathbf p_b\ [\text{3, m, } W],\ \boldsymbol\theta_b\ [\text{3, rad, ZYX: yaw, pitch, roll}],\ \mathbf q_j\ [\text{12, rad}])$.
- $\mathbf u^* \in \mathbb R^{24}$: $(\mathbf f_1, \dots, \mathbf f_4\ [\text{N, } W],\ \dot{\mathbf q}_j\ [\text{12, rad/s}])$.

In the running third-party code this evaluation is `MPC_MRT_Interface::evaluatePolicy` inside the controller. In our two-node design the WBC node must decode the message (`ocs2::MRT_ROS_Interface::readPolicyMsg` exists in OCS2) and interpolate itself; **no stub declares this yet** (Section 9.11).

---

## 3. Background Tutorial: Floating-Base Dynamics for the WBC

This section builds every ingredient from scratch. Read it with Aidan step by step; the toy example in 3.8 is the best place to check understanding.

### 3.1 Generalized coordinates: which convention this project uses

There are two common ways to describe a floating base.

**OCS2 Euler form (used here, by the MPC, by the running WBC and by the stubs).** OCS2 builds the Pinocchio model with a composite root joint: a 3-DoF translation joint followed by a 3-DoF spherical ZYX joint, then the 12 revolute leg joints. Configuration and velocity have the same size:

$$
\mathbf q = (\mathbf p_b,\ \boldsymbol\theta_b,\ \mathbf q_j) \in \mathbb R^{18}, \qquad \dot{\mathbf q} = (\dot{\mathbf p}_b,\ \dot{\boldsymbol\theta}_b,\ \dot{\mathbf q}_j) \in \mathbb R^{18}
$$

- $\mathbf p_b \in \mathbb R^3$ (m): base position in the world (odom) frame $W$.
- $\boldsymbol\theta_b = (\psi, \theta, \phi)$ (rad): ZYX Euler angles (yaw, pitch, roll), $\mathbf R_{WB} = \mathbf R_z(\psi)\mathbf R_y(\theta)\mathbf R_x(\phi)$.
- $\mathbf q_j \in \mathbb R^{12}$ (rad): joint angles, FL, FR, RL, RR, each hip, thigh, calf.
- $\dot{\mathbf p}_b$ (m/s): base linear velocity **in $W$**; $\dot{\boldsymbol\theta}_b$ (rad/s): **Euler-angle rates**, not an angular velocity.

The stubs follow this form: `getDesiredConfigurationFromPlannedState` returns $\mathbf q^* = \mathbf x^*_{6:24} \in \mathbb R^{18}$, and `MeasuredModelTerms::massMatrix` is $18\times18$. The stubs write $\ddot{\mathbf q}$, $\dot{\mathbf q}$; the diagrams and `wbc_pseudo.md` write $\dot{\mathbf v}$, $\mathbf v$. In the Euler form they are the same vector.

**Pinocchio free-flyer form (not used here).** $\mathbf q_{\mathrm{pin}} = (\mathbf p_b, \mathbf Q_{WB}, \mathbf q_j) \in \mathbb R^{19}$ with a unit quaternion, and $\mathbf v = ({}^{B}\mathbf v_b, {}^{B}\boldsymbol\omega_b, \dot{\mathbf q}_j) \in \mathbb R^{18}$ in body coordinates; $\dot{\mathbf q}_{\mathrm{pin}} \ne \mathbf v$. It avoids the Euler singularity at pitch $\pm 90^\circ$, but every quantity from the MPC would then need converting. Keep the Euler form unless Aidan decides otherwise.

**Converting the measured state.** The estimator's rigid-body state in OCS2 order is $\mathbf x_{\mathrm{rbd}} = (\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, {}^{W}\boldsymbol\omega_b, {}^{W}\mathbf v_b, \dot{\mathbf q}_j) \in \mathbb R^{36}$. The running WBC (`WbcBase::updateMeasured`) builds:

$$
\mathbf q = (\mathbf p_b,\ \boldsymbol\theta_b,\ \mathbf q_j), \qquad \dot{\mathbf q} = \big({}^{W}\mathbf v_b,\ \mathbf T(\boldsymbol\theta_b)^{-1}\,{}^{W}\boldsymbol\omega_b,\ \dot{\mathbf q}_j\big)
$$

- $\mathbf T(\boldsymbol\theta_b) \in \mathbb R^{3\times3}$ maps ZYX Euler rates to the world angular velocity, ${}^{W}\boldsymbol\omega = \mathbf T\,\dot{\boldsymbol\theta}$. Derived from $\boldsymbol\omega = \dot\psi\,\mathbf e_z + \dot\theta\,\mathbf R_z\mathbf e_y + \dot\phi\,\mathbf R_z\mathbf R_y\mathbf e_x$:

$$
\mathbf T(\boldsymbol\theta) = \begin{bmatrix} 0 & -\sin\psi & \cos\theta\cos\psi \\ 0 & \cos\psi & \cos\theta\sin\psi \\ 1 & 0 & -\sin\theta \end{bmatrix}
$$

OCS2 implements the inverse map as `getEulerAnglesZyxDerivativesFromGlobalAngularVelocity`. Our odometry gives the twist in the base frame, so the WBC must first rotate it: ${}^{W}\mathbf v_b = \mathbf R_{WB}\,{}^{B}\mathbf v_b$, ${}^{W}\boldsymbol\omega_b = \mathbf R_{WB}\,{}^{B}\boldsymbol\omega_b$. **No WBC stub declares this conversion yet**; the MPC stubs have `buildRigidBodyState` for the same job.

### 3.2 The equations of motion

For any tree of rigid bodies, Lagrange's equations give the manipulator equation. Kinetic energy is quadratic in velocity, $T = \tfrac12\dot{\mathbf q}^\top\mathbf M(\mathbf q)\dot{\mathbf q}$, and the result is

$$
\mathbf M(\mathbf q)\,\ddot{\mathbf q} + \mathbf b(\mathbf q, \dot{\mathbf q}) = \mathbf S^\top\boldsymbol\tau + \sum_{i=1}^{4}\mathbf J_i(\mathbf q)^\top\mathbf f_i
$$

| Symbol | Size | Units | Meaning |
|---|---|---|---|
| $\mathbf M(\mathbf q)$ | $18\times18$, symmetric positive definite | mixed: kg (translation rows/cols), kg·m (cross), kg·m² (angles) | Joint-space mass matrix |
| $\mathbf b(\mathbf q, \dot{\mathbf q})$ | 18 | N (translation rows), N·m (angle rows) | Coriolis, centrifugal and gravity terms, $\mathbf b = \mathbf C\dot{\mathbf q} - \boldsymbol\tau_g$; Pinocchio's `nonLinearEffects`. The prompt's $\mathbf h$ is this $\mathbf b$. |
| $\mathbf S$ | $12\times18$ | — | Actuation selector $[\mathbf 0_{12\times6}\ \ \mathbf I_{12}]$ |
| $\boldsymbol\tau$ | 12 | N·m | Joint torques |
| $\mathbf J_i(\mathbf q)$ | $3\times18$ | m/m and m/rad (maps $\dot{\mathbf q}$ to m/s) | Translational Jacobian of foot $i$, world-aligned |
| $\mathbf f_i$ | 3 | N | Ground reaction force **on** foot $i$, components in $W$ (the prompt's $\boldsymbol\lambda_i$) |

**Why contact forces enter as $\mathbf J_i^\top\mathbf f_i$ (virtual work).** A force $\mathbf f_i$ applied at a point that moves with velocity $\dot{\mathbf p}_i = \mathbf J_i\dot{\mathbf q}$ does power $\mathbf f_i^\top\dot{\mathbf p}_i = (\mathbf J_i^\top\mathbf f_i)^\top\dot{\mathbf q}$. The generalized force is whatever vector, dotted with $\dot{\mathbf q}$, gives the same power: $\mathbf J_i^\top\mathbf f_i$. Torques do power $\boldsymbol\tau^\top\dot{\mathbf q}_j = (\mathbf S^\top\boldsymbol\tau)^\top\dot{\mathbf q}$, hence $\mathbf S^\top\boldsymbol\tau$.

Stacking the four feet, $\mathbf J = [\mathbf J_1^\top\ \cdots\ \mathbf J_4^\top]^\top \in \mathbb R^{12\times18}$ and $\mathbf f = (\mathbf f_1, \dots, \mathbf f_4) \in \mathbb R^{12}$, so $\sum_i\mathbf J_i^\top\mathbf f_i = \mathbf J^\top\mathbf f$.

### 3.3 Why the first six rows are unactuated

Split the 18 rows into base rows (0:6) and joint rows (6:18):

$$
\underbrace{\mathbf M_{b}\,\ddot{\mathbf q} + \mathbf b_b}_{6\text{ rows}} = \mathbf J_{\cdot,b}^\top\,\mathbf f, \qquad \underbrace{\mathbf M_{j}\,\ddot{\mathbf q} + \mathbf b_j}_{12\text{ rows}} = \boldsymbol\tau + \mathbf J_{\cdot,j}^\top\,\mathbf f
$$

- $\mathbf M_b = \mathbf M_{0:6,\,:} \in \mathbb R^{6\times18}$, $\mathbf M_j = \mathbf M_{6:18,\,:} \in \mathbb R^{12\times18}$; same split for $\mathbf b$.
- $\mathbf J_{\cdot,b} = \mathbf J_{:,\,0:6} \in \mathbb R^{12\times6}$ (base columns), $\mathbf J_{\cdot,j} = \mathbf J_{:,\,6:18} \in \mathbb R^{12\times12}$ (joint columns).

The base has no motor. $\mathbf S^\top\boldsymbol\tau$ has zeros in its first six entries, so **the base rows contain no torque**: the only things that can accelerate the trunk are gravity (inside $\mathbf b_b$) and the contact forces. These six rows are exactly the Newton–Euler (centroidal) equations of the whole robot, written in joint space; they are the same physics the MPC uses ($\dot{\mathbf l}_G = m\mathbf g + \sum\mathbf f_i$, $\dot{\mathbf k}_G = \sum(\mathbf p_i - \mathbf p_G)\times\mathbf f_i$). This is the link to Aidan's MPC knowledge: the MPC chose $\mathbf f^*$ so that the momentum evolves as planned; the WBC base rows make sure that the forces it actually commands are consistent with the base acceleration it asks for.

The twelve joint rows always have a solution for $\boldsymbol\tau$ once $\ddot{\mathbf q}$ and $\mathbf f$ are known:

$$
\boldsymbol\tau = \mathbf M_j\,\ddot{\mathbf q} + \mathbf b_j - \mathbf J_{\cdot,j}^\top\,\mathbf f
$$

This is the key structural fact: **the base rows are the real dynamic constraint; the joint rows only define the torque.** It is why one may drop $\boldsymbol\tau$ from the decision vector (Section 4.9).

### 3.4 Contact Jacobians for point feet

The foot position in $W$ is $\mathbf p_i(\mathbf q) = \mathbf p_b + \mathbf R_{WB}(\boldsymbol\theta_b)\,\mathbf r_i^B(\mathbf q_{j,i})$, where $\mathbf r_i^B$ (m) is the foot position relative to the base in base coordinates, a function of that leg's three joints only. Differentiating:

$$
\dot{\mathbf p}_i = \dot{\mathbf p}_b + {}^{W}\boldsymbol\omega_b \times (\mathbf p_i - \mathbf p_b) + \mathbf R_{WB}\,\mathbf J_{\mathrm{leg},i}^B\,\dot{\mathbf q}_{j,i}
$$

With ${}^{W}\boldsymbol\omega_b = \mathbf T\dot{\boldsymbol\theta}_b$ and $\mathbf a\times\mathbf b = -[\mathbf b]_\times\mathbf a$, this is $\dot{\mathbf p}_i = \mathbf J_i\dot{\mathbf q}$ with the block structure

$$
\mathbf J_i = \Big[\ \underbrace{\mathbf I_3}_{\dot{\mathbf p}_b}\ \ \underbrace{-[\mathbf p_i - \mathbf p_b]_\times\mathbf T(\boldsymbol\theta_b)}_{\dot{\boldsymbol\theta}_b}\ \ \underbrace{\mathbf 0\ \cdots\ \mathbf R_{WB}\mathbf J^B_{\mathrm{leg},i}\ \cdots\ \mathbf 0}_{\dot{\mathbf q}_j:\ \text{only leg } i\text{'s 3 columns}}\ \Big] \in \mathbb R^{3\times18}
$$

- $[\mathbf a]_\times$: skew matrix, $[\mathbf a]_\times\mathbf b = \mathbf a\times\mathbf b$.
- $\mathbf J^B_{\mathrm{leg},i} = \partial\mathbf r_i^B/\partial\mathbf q_{j,i} \in \mathbb R^{3\times3}$ (m/rad): the ordinary leg Jacobian in base coordinates.

Consequences worth saying out loud:

- $\mathbf J_{\cdot,j}$ is block diagonal (one $3\times3$ block per leg), so in the torque equation of 3.3 each leg's torque depends only on its own force: $\boldsymbol\tau_{\mathrm{leg},i} = (\mathbf M_j\ddot{\mathbf q} + \mathbf b_j)_{\mathrm{leg},i} - (\mathbf R_{WB}\mathbf J^B_{\mathrm{leg},i})^\top\mathbf f_i$. In a static stance this reduces to the familiar $\boldsymbol\tau = -\mathbf J^\top\mathbf f$ plus gravity compensation of the leg.
- The base columns of $\mathbf J_i^\top$ turn a foot force into a net force ($\mathbf I_3^\top\mathbf f_i$) and a moment about the base ($[\mathbf p_i - \mathbf p_b]_\times\mathbf f_i$, mapped by $\mathbf T^\top$ into Euler coordinates). That is how foot forces push and twist the trunk in the base rows.

Pinocchio computes $\mathbf J_i$ as the top three rows of `getFrameJacobian(model, data, footFrame_i, LOCAL_WORLD_ALIGNED)`.

### 3.5 The contact acceleration constraint $\mathbf J_i\ddot{\mathbf q} + \dot{\mathbf J}_i\dot{\mathbf q} = \mathbf 0$

A stance foot is assumed to stay at a fixed world point (firm, non-slipping contact):

$$
\mathbf p_i = \text{const} \;\Rightarrow\; \dot{\mathbf p}_i = \mathbf J_i\dot{\mathbf q} = \mathbf 0 \;\Rightarrow\; \ddot{\mathbf p}_i = \mathbf J_i\ddot{\mathbf q} + \dot{\mathbf J}_i\dot{\mathbf q} = \mathbf 0
$$

Why the acceleration form: the QP's unknown is $\ddot{\mathbf q}$, and at the current instant $\mathbf q$ and $\dot{\mathbf q}$ are measured and fixed. So $\mathbf J_i$ is a known $3\times18$ matrix and $\dot{\mathbf J}_i\dot{\mathbf q} \in \mathbb R^3$ (m/s²) is a known vector. The condition is therefore **linear in the decision variable**:

$$
\mathbf J_i\,\ddot{\mathbf q} = -\dot{\mathbf J}_i\dot{\mathbf q}
$$

$\dot{\mathbf J}_i\dot{\mathbf q}$ is "the acceleration the foot would have if all generalized accelerations were zero": the centripetal and Coriolis accelerations of the moving chain. Physically it contains ${}^{W}\boldsymbol\omega\times({}^{W}\boldsymbol\omega\times\mathbf r)$, $2\,{}^{W}\boldsymbol\omega\times(\mathbf R\,\mathbf J^B_{\mathrm{leg}}\dot{\mathbf q}_{\mathrm{leg}})$, the leg's own $\dot{\mathbf J}^B_{\mathrm{leg}}\dot{\mathbf q}_{\mathrm{leg}}$ term, and the effect of Euler-rate coupling through $\dot{\mathbf T}$.

Two remarks from the sources:

- Only the acceleration is constrained, so a foot velocity that already exists (slip, estimator error) is kept, not removed. A damped variant $\mathbf J_i\ddot{\mathbf q} = -\dot{\mathbf J}_i\dot{\mathbf q} - k_v\mathbf J_i\dot{\mathbf q}$, $k_v > 0$ (1/s), would drive it to zero; neither the target nor the running code uses it (Option).
- It is not an impact model; touchdown is handled only by the planned mode switching the foot from the swing rows to the stance rows.

### 3.6 How Pinocchio computes each term

| Quantity | Pinocchio call (as in the running code and the stubs) | Algorithm |
|---|---|---|
| Kinematics | `forwardKinematics(model, data, q, qdot)`, `computeJointJacobians`, `updateFramePlacements` | Recursive pass base → feet |
| $\mathbf M$ | `crba(model, data, q)`; **fills only the upper triangle**: copy it to the lower (`data.M.triangularView<StrictlyLower>() = data.M.transpose()...`) | Composite rigid-body algorithm, $O(nd)$ |
| $\mathbf b$ | `nonLinearEffects(model, data, q, qdot)` → `data.nle` | RNEA with $\ddot{\mathbf q} = \mathbf 0$: $\mathbf b = \mathrm{ID}(\mathbf q, \dot{\mathbf q}, \mathbf 0)$ |
| $\mathbf J_i$ | `getFrameJacobian(model, data, frame_i, LOCAL_WORLD_ALIGNED, J6)`, top 3 rows (Pinocchio stores linear rows first) | Columns ${}^{0}\mathbf X_k\mathbf S_k$ along the path, shifted to the frame origin |
| $\dot{\mathbf J}_i\dot{\mathbf q}$ | `computeJointJacobiansTimeVariation(model, data, q, qdot)`, then `getFrameJacobianTimeVariation(..., LOCAL_WORLD_ALIGNED, dJ6)`, top 3 rows times $\dot{\mathbf q}$ | Equivalent alternative: `forwardKinematics(q, qdot, 0)` then `getFrameClassicalAcceleration(..., LOCAL_WORLD_ALIGNED)`, which returns $\ddot{\mathbf p}_i|_{\ddot{\mathbf q}=0}$ |
| $\mathbf A_G$, $\dot{\mathbf A}_G$ | `computeCentroidalMap(model, data, q)` → `data.Ag`; `dccrba(model, data, q, qdot)` → `data.dAg` (also `Ag`) | Centroidal composite inertia |
| $\mathbf p_G$, $m$ | `centerOfMass(model, data, q)`, `computeTotalMass(model)` | |

**Frames, carefully.** Pinocchio offers three reference frames for a frame Jacobian:

| `ReferenceFrame` | Velocity of which point | Expressed in | Use |
|---|---|---|---|
| `WORLD` | The point of the body currently at the world origin | $W$ axes | Spatial algebra; not a foot velocity |
| `LOCAL` | The frame origin | The frame's own (rotating) axes | Body-fixed quantities |
| `LOCAL_WORLD_ALIGNED` | The frame origin (the foot) | $W$ axes | **This one.** Foot velocity $\dot{\mathbf p}_i$ in world coordinates, matching $\mathbf f_i$ in $W$ |

Using `LOCAL_WORLD_ALIGNED` means $\mathbf J_i$, $\dot{\mathbf J}_i\dot{\mathbf q}$, $\mathbf f_i$, $\mathbf p_i$ and the MPC's $\mathbf f^*$ are all in $W$ (the odom frame), so $\mathbf J_i^\top\mathbf f_i$ is consistent. The friction pyramid is the only place a different frame (the contact frame $C_i$) enters.

**Two Pinocchio data objects.** The model is evaluated twice per tick: at the measured state (for the constraints) and at the desired state from the MPC (for the tasks). Each needs its own `pinocchio::Data` so one never overwrites the other (`WbcBase` keeps `pinocchioInterfaceMeasured_` and `pinocchioInterfaceDesired_`; the stubs pass separate `data` arguments).

### 3.7 Centroidal momentum matrix (needed for the base task)

$$
\mathbf h_G = \mathbf A_G(\mathbf q)\,\dot{\mathbf q}, \qquad \dot{\mathbf h}_G = \mathbf A_G\ddot{\mathbf q} + \dot{\mathbf A}_G\dot{\mathbf q}, \qquad \mathbf A_G = [\mathbf A_b\ \ \mathbf A_j]
$$

- $\mathbf h_G = (\mathbf l_G, \mathbf k_G) \in \mathbb R^6$: linear momentum (kg·m/s) then angular momentum about the CoM (kg·m²/s), in $W$.
- $\mathbf A_G \in \mathbb R^{6\times18}$; $\mathbf A_b \in \mathbb R^{6\times6}$ (base columns) is invertible; $\mathbf A_j \in \mathbb R^{6\times12}$.
- In OCS2's coordinates $\mathbf A_b = \begin{bmatrix} m\mathbf I_3 & \mathbf A_{12} \\ \mathbf 0 & \mathbf A_{22}\end{bmatrix}$, so $\mathbf A_b^{-1} = \begin{bmatrix} \tfrac1m\mathbf I_3 & -\tfrac1m\mathbf A_{12}\mathbf A_{22}^{-1} \\ \mathbf 0 & \mathbf A_{22}^{-1}\end{bmatrix}$ (`computeFloatingBaseCentroidalMomentumMatrixInverse`).

The MPC state holds $\mathbf h_G/m$ rather than a base velocity; the base velocity is recovered as $\dot{\mathbf q}_b = \mathbf A_b^{-1}(\mathbf h_G - \mathbf A_j\dot{\mathbf q}_j)$. The WBC uses this to rebuild $\dot{\mathbf q}^*$ (Section 5.2).

### 3.8 Worked toy example: a one-leg vertical hopper

The whole WBC in four unknowns. A trunk of mass $m_b$ slides vertically (1 unactuated DoF, height $z_b$, m). A massless-hinge prismatic leg of length $l$ (m, actuated by force $\tau$, N) carries a foot of mass $m_f$ at height $z_f = z_b - l$. Gravity $g = 9.81$ m/s².

**Coordinates.** $\mathbf q = (z_b, l) \in \mathbb R^2$: one "base" coordinate and one "joint".

**Energies.** $T = \tfrac12 m_b\dot z_b^2 + \tfrac12 m_f(\dot z_b - \dot l)^2$, $V = m_b g z_b + m_f g(z_b - l)$.

**Mass matrix, bias, selector, contact Jacobian.**

$$
\mathbf M = \begin{bmatrix} m_b + m_f & -m_f \\ -m_f & m_f\end{bmatrix}, \quad \mathbf b = \begin{bmatrix} (m_b + m_f)\,g \\ -m_f\,g\end{bmatrix}, \quad \mathbf S = [0\ \ 1], \quad \mathbf J = \frac{\partial z_f}{\partial\mathbf q} = [1\ \ {-1}], \quad \dot{\mathbf J} = \mathbf 0
$$

**Equations of motion** $\mathbf M\ddot{\mathbf q} + \mathbf b = \mathbf S^\top\tau + \mathbf J^\top\lambda$, with $\lambda$ (N) the upward ground force:

$$
\text{row 0 (base, no } \tau\text{):}\quad (m_b + m_f)\ddot z_b - m_f\ddot l + (m_b + m_f)g = \lambda
$$

$$
\text{row 1 (joint):}\quad -m_f\ddot z_b + m_f\ddot l - m_f g = \tau - \lambda
$$

**Stance constraint** $\mathbf J\ddot{\mathbf q} = -\dot{\mathbf J}\dot{\mathbf q} = 0$: $\ddot z_b = \ddot l$ (the foot does not move, so the trunk rises exactly as the leg extends).

Substituting: row 0 gives $\lambda = m_b\ddot z_b + (m_b + m_f)g$; row 1 gives $\tau = \lambda - m_f g = m_b(\ddot z_b + g)$. To hold still: $\lambda = (m_b + m_f)g$, $\tau = m_b g$. Row 0 alone already shows that only the ground force can accelerate the trunk.

**As a WBC QP.** Decision $\mathbf z = (\ddot z_b, \ddot l, \lambda, \tau) \in \mathbb R^4$. Hard rows:

$$
\underbrace{\begin{bmatrix} m_b + m_f & -m_f & -1 & 0 \\ -m_f & m_f & 1 & -1 \\ 1 & -1 & 0 & 0 \end{bmatrix}}_{[\mathbf M\ \ -\mathbf J^\top\ \ -\mathbf S^\top]\ \text{and}\ [\mathbf J\ \ 0\ \ 0]}\mathbf z = \begin{bmatrix} -(m_b + m_f)g \\ m_f g \\ 0 \end{bmatrix}, \qquad -\lambda \le 0, \qquad -\tau_{\max} \le \tau \le \tau_{\max}
$$

Task: $[1\ 0\ 0\ 0]\,\mathbf z \approx \ddot z_b^*$ (base acceleration from the "MPC").

Numbers: $m_b = 10$ kg, $m_f = 1$ kg, $\ddot z_b^* = 2$ m/s² gives $\lambda = 127.9$ N, $\tau = 118.1$ N. If $\tau_{\max} = 100$ N, the task cannot be met; the QP keeps the hard rows and returns the closest base acceleration, $\ddot z_b = \tau_{\max}/m_b - g = 0.19$ m/s². This is the essential behaviour of the real WBC: **physics and limits are hard, tracking is soft**.

**Reduced decision vector for the toy.** Drop $\tau$: keep $\mathbf z' = (\ddot z_b, \ddot l, \lambda)$, impose only row 0 and the stance row as equalities, and turn the torque limit into rows on $\mathbf z'$ using row 1: $-\tau_{\max} \le -m_f\ddot z_b + m_f\ddot l - m_f g + \lambda \le \tau_{\max}$. Same solution, one fewer variable and one fewer equality (Section 4.9).

---

## 4. Constraints, Each in Linear Form

### 4.0 Decision vector and the generic forms

The stubs (and the running code) use

$$
\mathbf z = \begin{bmatrix}\ddot{\mathbf q}\\ \mathbf f\\ \boldsymbol\tau\end{bmatrix} \in \mathbb R^{18 + 12 + 12 = 42}
$$

| Slice | Content | Units |
|---|---|---|
| $\mathbf z_{0:3}$ | $\ddot{\mathbf p}_b$, base linear acceleration in $W$ | m/s² |
| $\mathbf z_{3:6}$ | $\ddot{\boldsymbol\theta}_b$, ZYX Euler-angle accelerations | rad/s² |
| $\mathbf z_{6:18}$ | $\ddot{\mathbf q}_j$, FL, FR, RL, RR × (hip, thigh, calf) | rad/s² |
| $\mathbf z_{18 + 3i : 21 + 3i}$ | $\mathbf f_i$, foot $i = 0..3$ (FL, FR, RL, RR), in $W$ | N |
| $\mathbf z_{30:42}$ | $\boldsymbol\tau$, same joint order | N·m |

Every constraint below is put in one of two forms (the legged_control `Task` holds exactly $(\mathbf A, \mathbf b, \mathbf D, \mathbf f)$; the stubs hold equalities in `Task{A, b}` and inequalities in `InequalityTask{A, b}` meaning $\mathbf A\mathbf z \le \mathbf b$):

$$
\mathbf A\,\mathbf z = \mathbf b \quad\text{(equality)}, \qquad \mathbf D\,\mathbf z \le \mathbf f \quad\text{(inequality)}
$$

Why everything is linear: $\mathbf M$, $\mathbf b$, $\mathbf J_i$, $\dot{\mathbf J}_i\dot{\mathbf q}$, $\mathbf R_{WC,i}$ are evaluated numerically at the current measured state before the QP is built. Inside one tick they are constants; only $\mathbf z$ is unknown.

Notation: $\mathbf E_i \in \mathbb R^{3\times12}$ selects foot $i$'s force from $\mathbf f$ ($\mathbf E_i\mathbf f = \mathbf f_i$; it is $\mathbf I_3$ in columns $3i:3i+3$). $c_i \in \{0,1\}$ is the planned contact flag of foot $i$ (1 = stance), $N_{\mathrm{st}} = \sum_i c_i$.

### 4.1 Floating-base dynamics (18 equality rows)

Move every unknown to the left of 3.2:

$$
\mathbf M\ddot{\mathbf q} + \mathbf b = \mathbf S^\top\boldsymbol\tau + \mathbf J^\top\mathbf f \;\Longleftrightarrow\; \underbrace{\begin{bmatrix}\mathbf M & -\mathbf J^\top & -\mathbf S^\top\end{bmatrix}}_{18\times42}\mathbf z = \underbrace{-\mathbf b}_{18}
$$

Block positions (stub `buildRigidBodyDynamicsConstraint`): columns 0:18 $= \mathbf M$; columns 18:30 $= -\mathbf J^\top$ (all four feet; swing forces are zeroed by 4.3); rows 6:18, columns 30:42 $= -\mathbf I_{12}$; rows 0:6, columns 30:42 $= \mathbf 0$ (this is $-\mathbf S^\top$: the unactuated base). All three sources agree.

### 4.2 Stance feet do not accelerate ($3N_{\mathrm{st}}$ equality rows)

For each foot with $c_i = 1$ (3.5):

$$
\begin{bmatrix}\mathbf J_i & \mathbf 0_{3\times12} & \mathbf 0_{3\times12}\end{bmatrix}\mathbf z = -\dot{\mathbf J}_i\dot{\mathbf q}
$$

Stub `buildPlannedStanceZeroAccelerationConstraint`. Units: m/s² both sides.

### 4.3 Swing feet carry no force ($3(4 - N_{\mathrm{st}})$ equality rows)

For each foot with $c_i = 0$:

$$
\begin{bmatrix}\mathbf 0_{3\times18} & \mathbf E_i & \mathbf 0_{3\times12}\end{bmatrix}\mathbf z = \mathbf 0
$$

Stub `buildPlannedSwingZeroForceConstraint`. Together with 4.1 and 4.2: $18 + 3N_{\mathrm{st}} + 3(4 - N_{\mathrm{st}}) = 30$ equality rows in **every** mode, a useful check. (In legged_control these rows live inside `formulateFrictionConeTask`; the stubs give them their own function.)

### 4.4 Friction: from cone to pyramid

**Force in the contact frame.** $\mathbf R_{WC,i} = [\mathbf t_1\ \mathbf t_2\ \mathbf n] \in SO(3)$: columns are two unit tangents and the unit surface normal at foot $i$, in $W$. The force components along them are

$$
\mathbf f_i^C = (f_{t_1}, f_{t_2}, f_n) = \mathbf R_{WC,i}^\top\,\mathbf f_i \quad\text{(N)}
$$

**Coulomb cone and unilaterality.**

$$
f_n \ge 0, \qquad \sqrt{f_{t_1}^2 + f_{t_2}^2} \le \mu\,f_n
$$

$\mu$ (dimensionless) is configured, not measured: $\mu = 0.3$ on the Go2 (`frictionConeTask.frictionCoefficient` in `task.info`; the same value is used by the MPC's soft cone). The cone is a second-order-cone constraint, not linear, so a QP replaces it by a pyramid of planes through the origin.

**Worked 2-D example (a point foot in the sagittal plane).** $\mathbf f = (f_t, f_n)$. The 2-D "cone" is a wedge, $|f_t| \le \mu f_n$, which is exactly two half-planes plus unilaterality:

$$
\begin{bmatrix} 1 & -\mu \\ -1 & -\mu \\ 0 & -1\end{bmatrix}\begin{bmatrix} f_t \\ f_n\end{bmatrix} \le \mathbf 0
$$

With $\mu = 0.3$ and $f_n = 50$ N: $\mathbf f = (10, 50)$ gives rows $(-5, -25, -50)$, feasible; $\mathbf f = (20, 50)$ gives first row $+5 > 0$, the foot would slip. In 2-D the linearisation is exact.

**3-D: four faces.** Each face is $\pm f_{t_k} - \tilde\mu f_n \le 0$:

$$
\mathbf D(\tilde\mu) = \begin{bmatrix}1&0&-\tilde\mu\\-1&0&-\tilde\mu\\0&1&-\tilde\mu\\0&-1&-\tilde\mu\\0&0&-1\end{bmatrix} \in \mathbb R^{5\times3}, \qquad \mathbf D\,\mathbf f_i^C \le \mathbf 0
$$

Which $\tilde\mu$:

- **Inner (inscribed) pyramid, $\tilde\mu = \mu/\sqrt2$** (target, stubs): the pyramid's corners touch the cone, so every accepted force is inside the true cone. Conservative: loses up to 29 % of the friction along the tangent axes.
- **Outer (circumscribed) pyramid, $\tilde\mu = \mu$** (running code): the faces touch the cone, the corners stick out; a diagonal tangential force up to $\sqrt2\,\mu f_n$ is accepted.

Numeric check, flat ground, $\mu = 0.3$, $f_n = 50$ N (cone radius 15 N): $\mathbf f = (14, 14, 50)$ has tangential magnitude 19.8 N, outside the cone. The outer pyramid accepts it ($14 - 15 < 0$); the inner pyramid ($\tilde\mu = 0.212$, bound 10.6 N per axis) rejects it.

**Into $\mathbf z$ (5 inequality rows per stance foot).** Substitute $\mathbf f_i^C = \mathbf R_{WC,i}^\top\mathbf E_i\mathbf f$:

$$
\begin{bmatrix}\mathbf 0_{5\times18} & \mathbf D\,\mathbf R_{WC,i}^\top\,\mathbf E_i & \mathbf 0_{5\times12}\end{bmatrix}\mathbf z \le \mathbf 0_5
$$

Row by row this is easy to read in world terms: $(\mathbf t_1 - \tilde\mu\,\mathbf n)^\top\mathbf f_i \le 0$, $(-\mathbf t_1 - \tilde\mu\,\mathbf n)^\top\mathbf f_i \le 0$, $(\mathbf t_2 - \tilde\mu\,\mathbf n)^\top\mathbf f_i \le 0$, $(-\mathbf t_2 - \tilde\mu\,\mathbf n)^\top\mathbf f_i \le 0$, $-\mathbf n^\top\mathbf f_i \le 0$.

With $\mathbf R_{WC,i} = \mathbf I$ this is the world-aligned pyramid of the running code. Stubs: `computeFrictionPyramidMatrix(mu)` returns $\mathbf D(\mu/\sqrt2)$; `buildPlannedStanceFrictionPyramidConstraint(D, contactFrames, contactFlags)` places $\mathbf D\mathbf R_{WC,i}^\top$ in columns $18 + 3i$.

**Building $\mathbf R_{WC,i}$ from a normal (Option; no stub yet).** Given a unit normal $\mathbf n$ in $W$, one choice is $\mathbf t_1 = \mathrm{normalize}(\mathbf e_x - (\mathbf e_x^\top\mathbf n)\mathbf n)$ (or the base heading instead of $\mathbf e_x$), $\mathbf t_2 = \mathbf n\times\mathbf t_1$. A normal source now exists: `foothold_planner` publishes `/foothold_planner/foothold_plan` (`traversability_aware_legged_interfaces/msg/FootholdPlan`): per leg the touchdown position, the unit terrain normal from central differences of the elevation map, and `is_valid` (false means the flat-ground fallback, normal $+z$), odom frame. It is the normal at the **planned** touchdown; for a foot already in stance it is the normal at the foothold it landed on, provided the WBC keeps the last value per leg.

**Running-code quirk.** legged_control and legubiao size the pyramid matrix $5N_{\mathrm{st}} + 3(4 - N_{\mathrm{st}})$ rows, so $3(4 - N_{\mathrm{st}})$ all-zero rows ($0 \le 0$) go to the solver. The stubs drop them.

### 4.5 Normal-force bounds (Option)

Not in any source's WBC. If wanted: $f_{\min} \le \mathbf n^\top\mathbf f_i \le f_{\max}$ (N), as two rows $[\mathbf 0\ \ {-\mathbf n^\top\mathbf E_i}\ \ \mathbf 0]\mathbf z \le -f_{\min}$ and $[\mathbf 0\ \ \mathbf n^\top\mathbf E_i\ \ \mathbf 0]\mathbf z \le f_{\max}$. A small $f_{\min} > 0$ keeps stance feet loaded; it can make the QP infeasible at lift-off if the plan unloads the foot first.

### 4.6 Torque limits

**With $\boldsymbol\tau$ in $\mathbf z$ (stubs, running code).** $-\boldsymbol\tau_{\max} \le \boldsymbol\tau \le \boldsymbol\tau_{\max}$, $\boldsymbol\tau_{\max} = (23.7, 23.7, 35.5)$ N·m per leg (hip, thigh, calf), from `torqueLimitsTask` in the Go2 `task.info`. Two ways to hand it to qpOASES:

- **Variable bounds** $\mathbf l \le \mathbf z \le \mathbf u$ with $\mathbf l_{30:42} = -\boldsymbol\tau_{\max}$, $\mathbf u_{30:42} = \boldsymbol\tau_{\max}$, $\pm$`qpOASES::INFTY` elsewhere (stub `buildTorqueLimitBounds`). Bounds are cheaper than constraint rows in an active-set solver.
- **24 inequality rows** $\begin{bmatrix}\mathbf 0 & \mathbf 0 & \mathbf I_{12}\\ \mathbf 0 & \mathbf 0 & -\mathbf I_{12}\end{bmatrix}\mathbf z \le \begin{bmatrix}\boldsymbol\tau_{\max}\\ \boldsymbol\tau_{\max}\end{bmatrix}$ (running code; also how `10_wbc/01` writes the target).

**Without $\boldsymbol\tau$ in $\mathbf z$:** from the actuated rows, Section 4.9.

### 4.7 Joint position and velocity limits (Option)

Not in any source's WBC. The usual acceleration-level form over one tick $\Delta t$: $\mathbf q_{j,\min} \le \mathbf q_j + \dot{\mathbf q}_j\Delta t + \tfrac12\ddot{\mathbf q}_j\Delta t^2 \le \mathbf q_{j,\max}$, i.e. 24 rows on $\mathbf z_{6:18}$, or as bounds on $\mathbf z_{6:18}$. The MPC already keeps the plan inside joint limits, so this is a safety net only.

### 4.8 Row counts and the full block picture

With torque limits as bounds (stubs): $n_c = 30 + 5N_{\mathrm{st}}$ constraint rows (40 in a trot, 50 standing) plus 42 bounds. With torque limits as rows (running code): 30 equalities and $24 + 5N_{\mathrm{st}} + 3(4 - N_{\mathrm{st}})$ inequalities.

Trot, FL and RR in stance ($c = (1,0,0,1)$), columns $[\ddot{\mathbf q}_b\ |\ \ddot{\mathbf q}_j\ |\ \mathbf f_{FL}\ \mathbf f_{FR}\ \mathbf f_{RL}\ \mathbf f_{RR}\ |\ \boldsymbol\tau]$ (6, 12, 3+3+3+3, 12):

```text
rows                      q̈_b(6)   q̈_j(12)   f_FL   f_FR   f_RL   f_RR   τ(12)      rhs
EoM base       (6)        M_bb     M_bj      -J_FLb^T -J_FRb^T -J_RLb^T -J_RRb^T  0    = -b_b
EoM joints    (12)        M_jb     M_jj      -J_FLj^T -J_FRj^T -J_RLj^T -J_RRj^T -I   = -b_j
stance FL      (3)        J_FL,b   J_FL,j     0      0      0      0      0         = -J̇_FL q̇
stance RR      (3)        J_RR,b   J_RR,j     0      0      0      0      0         = -J̇_RR q̇
swing FR       (3)        0        0          0      I      0      0      0         = 0
swing RL       (3)        0        0          0      0      I      0      0         = 0
pyramid FL     (5)        0        0          D R^T  0      0      0      0        <= 0
pyramid RR     (5)        0        0          0      0      0      D R^T  0        <= 0
bounds                                                                -τmax <= τ <= τmax
```

$\mathbf J_{i,j}^\top$ here has nonzeros only in leg $i$'s three joint rows (3.4); $\mathbf J_{i,j}$ likewise only in leg $i$'s three columns.

### 4.9 Alternative decision vector $\mathbf x = (\ddot{\mathbf q}, \mathbf f) \in \mathbb R^{30}$ with $\boldsymbol\tau$ recovered

From 3.3 the joint rows only define $\boldsymbol\tau$. So:

- Keep only the **6 base rows** as equalities: $[\mathbf M_b\ \ {-\mathbf J_{\cdot,b}^\top}]\,\mathbf x = -\mathbf b_b$.
- Stance (4.2), swing (4.3) and friction (4.4) rows lose their last 12 columns; otherwise unchanged.
- Torque limits become 24 **general inequality rows** (no longer simple bounds):

$$
-\boldsymbol\tau_{\max} - \mathbf b_j \le \begin{bmatrix}\mathbf M_j & -\mathbf J_{\cdot,j}^\top\end{bmatrix}\mathbf x \le \boldsymbol\tau_{\max} - \mathbf b_j
$$

- After the solve: $\boldsymbol\tau = \mathbf M_j\ddot{\mathbf q}^* + \mathbf b_j - \mathbf J_{\cdot,j}^\top\mathbf f^*$.

Trade-off: 30 instead of 42 variables and 18 instead of 30 equality rows, and $\mathbf H$ no longer has 12 directions with no cost (Section 5.5). In exchange, torque limits cost 24 rows instead of 12 cheap bounds, a torque-regularisation task (if wanted) becomes a dense row block, and the code departs from the reference implementation line by line. The stubs choose $\mathbf z \in \mathbb R^{42}$ (Decision 9.1).

---

## 5. Tasks, Costs and the QP

### 5.1 How a task becomes a least-squares term

A **task** is a linear equation in $\mathbf z$ that we would like to hold but may give up: $\mathbf A_r\mathbf z \approx \mathbf b_r$, $\mathbf A_r \in \mathbb R^{m_r\times42}$. It contributes $w_r\|\mathbf A_r\mathbf z - \mathbf b_r\|^2$ to the cost, $w_r > 0$. Expanding,

$$
\|\mathbf A_r\mathbf z - \mathbf b_r\|^2 = \mathbf z^\top\mathbf A_r^\top\mathbf A_r\mathbf z - 2\,\mathbf b_r^\top\mathbf A_r\mathbf z + \mathbf b_r^\top\mathbf b_r = 2\big(\tfrac12\mathbf z^\top\mathbf H_r\mathbf z + \mathbf g_r^\top\mathbf z\big) + \text{const}, \quad \mathbf H_r = \mathbf A_r^\top\mathbf A_r,\ \mathbf g_r = -\mathbf A_r^\top\mathbf b_r
$$

The factor 2 and the constant do not move the minimizer. Each task below is an acceleration-level or force-level target, which is why they are linear in $\mathbf z$ (same reason as 4.0).

### 5.2 Task 1: base acceleration (6 rows)

The MPC plans a momentum rate, not a base acceleration. The steps (stubs `getDesiredConfigurationFromPlannedState`, `computeDesiredGeneralizedVelocity`, `computeDesiredModelTerms`, `computeDesiredCentroidalMomentumRateFromPlannedContactForces`, `computeDesiredJointAcceleration`, `computeDesiredBaseAcceleration`; legged_control `formulateBaseAccelTask`):

1. **Desired configuration**: $\mathbf q^* = \mathbf x^*_{6:24} = (\mathbf p_b^*, \boldsymbol\theta_b^*, \mathbf q_j^*) \in \mathbb R^{18}$.
2. **Desired velocity** (base velocity from momentum, joints from the input), with $\mathbf A_G(\mathbf q^*) = [\mathbf A_b\ \mathbf A_j]$ and $m$ (kg) the total mass:

$$
\dot{\mathbf q}^* = \Big(\mathbf A_b^{-1}\big(m\,\mathbf x^*_{0:6} - \mathbf A_j\,\mathbf u^*_{12:24}\big),\ \ \mathbf u^*_{12:24}\Big) \in \mathbb R^{18}
$$

3. **Desired model terms** at $(\mathbf q^*, \dot{\mathbf q}^*)$ on the second Pinocchio data: $\mathbf A_G$, $\dot{\mathbf A}_G$ (`dccrba`), $\mathbf p_G^*$ (m), $\mathbf p_i^* = FK_i(\mathbf q^*)$ (m), $\dot{\mathbf p}_i^* = \mathbf J_i(\mathbf q^*)\dot{\mathbf q}^*$ (m/s).
4. **Desired momentum rate** from the planned forces, by the centroidal Newton–Euler equations (unnormalized; OCS2 `getNormalizedCentroidalMomentumRate` times $m$), with $\mathbf g = (0, 0, -9.81)$ m/s² and $\mathbf f_i^* = \mathbf u^*_{3i:3i+3}$ (a swing foot has $\mathbf f_i^* = \mathbf 0$ in the plan):

$$
\dot{\mathbf h}_G^* = \begin{bmatrix} m\,\mathbf g + \sum_i\mathbf f_i^* \\ \sum_i(\mathbf p_i^* - \mathbf p_G^*)\times\mathbf f_i^*\end{bmatrix} \in \mathbb R^6 \quad (\text{N; N·m})
$$

5. **Desired joint acceleration.** The MPC outputs joint velocities, not accelerations, so it is a backward difference over the WBC tick ($\Delta t$ = 5 ms at 200 Hz):

$$
\ddot{\mathbf q}_j^* \approx \frac{\dot{\mathbf q}_j^*(t) - \dot{\mathbf q}_j^*(t - \Delta t)}{\Delta t} \quad (\text{rad/s}^2)
$$

   A new policy arriving between ticks makes a jump in $\dot{\mathbf q}_j^*$, so a shorter $\Delta t$ gives a larger spike. The running code starts the history at zero (spike on the first tick); the stub resets it to the current value at start-up and on a new reset epoch.

6. **Desired base acceleration.** Differentiate $\mathbf h_G = \mathbf A_G\dot{\mathbf q}$, set $\dot{\mathbf h}_G = \dot{\mathbf h}_G^*$ at the planned state, and solve for the base part:

$$
\dot{\mathbf h}_G = \mathbf A_b\ddot{\mathbf q}_b + \mathbf A_j\ddot{\mathbf q}_j + \dot{\mathbf A}_G\dot{\mathbf q} \;\Rightarrow\; \ddot{\mathbf q}_b^* = \mathbf A_b^{-1}\big(\dot{\mathbf h}_G^* - \dot{\mathbf A}_G\dot{\mathbf q}^* - \mathbf A_j\ddot{\mathbf q}_j^*\big) \in \mathbb R^6
$$

7. **Task** (stub `buildBaseAccelerationTrackingTask`):

$$
\begin{bmatrix}\mathbf I_6 & \mathbf 0_{6\times36}\end{bmatrix}\mathbf z = \ddot{\mathbf q}_b^* \qquad (\text{m/s}^2 \text{ and rad/s}^2\text{, Euler accelerations})
$$

So the desired base acceleration comes from **centroidal dynamics** (momentum rate from the planned forces) plus a **finite difference of the planned joint velocity**; the base state itself is not finite-differenced. This is how the momentum the MPC optimized reaches the torques. Note that there is no feedback on base position or velocity error in this task: base feedback lives in the MPC (re-planned from the measured state every 10 ms).

### 5.3 Task 2: swing-foot tracking (3 rows per swing foot)

Desired foot motion comes from the desired model (FK at the MPC's $\mathbf q^*$, 5.2 step 3); measured foot motion from the measured model. A Cartesian PD law gives a commanded foot acceleration (stub `computeSwingFootAccelerationCommand`):

$$
\mathbf a_i^{\mathrm{cmd}} = k_p\,(\mathbf p_i^* - \mathbf p_i) + k_d\,(\dot{\mathbf p}_i^* - \dot{\mathbf p}_i) \quad (\text{m/s}^2,\ W)
$$

$k_p = 350$ s⁻², $k_d = 37$ s⁻¹ (`swingLegTask` in `task.info`, same in legged_control). There is **no feedforward** $\ddot{\mathbf p}_i^*$ in any source WBC; the general form is $\mathbf a_i^{\mathrm{cmd}} = \ddot{\mathbf p}_i^{\mathrm{ref}} + k_p\mathbf e + k_d\dot{\mathbf e}$ (Decision 9.6). Then, from $\ddot{\mathbf p}_i = \mathbf J_i\ddot{\mathbf q} + \dot{\mathbf J}_i\dot{\mathbf q}$ (stub `buildSwingFootAccelerationTrackingTask`, for $c_i = 0$):

$$
\begin{bmatrix}\mathbf J_i & \mathbf 0 & \mathbf 0\end{bmatrix}\mathbf z = \mathbf a_i^{\mathrm{cmd}} - \dot{\mathbf J}_i\dot{\mathbf q}
$$

If the task holds exactly, the foot error obeys $\ddot{\mathbf e}_i + k_d\dot{\mathbf e}_i + k_p\mathbf e_i = \ddot{\mathbf p}_i^*$: $\omega_n = \sqrt{k_p} \approx 18.7$ rad/s, $\zeta = k_d/(2\sqrt{k_p}) \approx 0.99$, driven by the missing feedforward. Stance feet get no task: they are held by the hard constraint 4.2.

### 5.4 Task 3: contact-force tracking (12 rows)

$$
\begin{bmatrix}\mathbf 0_{12\times18} & \mathbf I_{12} & \mathbf 0_{12\times12}\end{bmatrix}\mathbf z = \mathbf f^* = \mathbf u^*_{0:12} \quad (\text{N},\ W)
$$

All four feet (a swing foot's target is zero, consistent with 4.3). A small weight keeps forces near the plan without overriding the motion tasks; the friction and dynamics constraints decide when they must differ. With the inner pyramid ($\mu/\sqrt2$) in the WBC and a full cone ($\mu$) in the MPC, a planned force near the cone edge can lie outside the WBC pyramid, so this task cannot then be met exactly.

### 5.5 Regularisation

No task touches $\boldsymbol\tau$, so $\mathbf H$ has a 12-dimensional null space and is only positive semidefinite; the equality rows (4.1) pin $\boldsymbol\tau$ down. Options: let qpOASES regularise (`setToMPC()` enables it; when $\mathbf H$ is found semidefinite it adds $\epsilon\|\mathbf H\|\mathbf I$ with $\epsilon = 10^3\times$ machine epsilon), tell it `HST_SEMIDEF` (proposed in `wbc_pseudo.md`), add $\epsilon\mathbf I$ yourself ($\mathbf H = \mathbf A_w^\top\mathbf A_w + \epsilon\mathbf I$, drawn in the diagram, not in the header pseudocode), or add a small torque or joint-acceleration task. `HoQp` adds $10^{-12}\mathbf I$.

### 5.6 Weights and the two conventions

| Task | legubiao (Go2), rows scaled by $w$ | Effective cost weight $w^2$ | legged_control (A1/Go1) | Stub headers, rows scaled by $\sqrt w$ |
|---|---|---|---|---|
| Swing foot | 100 | $10^4$ | 100 → $10^4$ | $w = 10^4$ |
| Base acceleration | 1 | 1 | 1 → 1 | $w = 1$ |
| Contact force | 0.05 | 0.0025 | 0.01 → $10^{-4}$ | $w = 0.0025$ |

`Task::operator*(w)` in the running code multiplies both $\mathbf A_r$ and $\mathbf b_r$ by $w$, so the cost is $\sum_r w_r^2\|\mathbf A_r\mathbf z - \mathbf b_r\|^2$. The stubs scale by $\sqrt{w_r}$ (cost $\sum_r w_r\|\cdot\|^2$) and quote $10^4$, 1, 0.0025 to reproduce the running behaviour. Weights are **not interchangeable** between conventions. Rough reading: swing errors are $10^4$ times more expensive than base-acceleration errors per (m/s²)², so swing tracking dominates; force tracking is a gentle pull.

### 5.7 Weighted QP assembly

Stack the weighted tasks (stubs `computeWeightedTask`, `buildStackedTask`, `computeQpHessian`, `computeQpGradient`):

$$
\mathbf A_w = \operatorname{col}_r\big(\sqrt{w_r}\,\mathbf A_r\big) \in \mathbb R^{n_t\times42}, \quad \mathbf b_w = \operatorname{col}_r\big(\sqrt{w_r}\,\mathbf b_r\big), \quad n_t = 6 + 3(4 - N_{\mathrm{st}}) + 12
$$

$$
\mathbf H = \mathbf A_w^\top\mathbf A_w = \sum_r w_r\mathbf A_r^\top\mathbf A_r \in \mathbb R^{42\times42}, \qquad \mathbf g = -\mathbf A_w^\top\mathbf b_w = -\sum_r w_r\mathbf A_r^\top\mathbf b_r \in \mathbb R^{42}
$$

Constraints in qpOASES form (stub `buildQpConstraintRows`): qpOASES has no separate equality block; an equality is a row with equal lower and upper bounds:

$$
\min_{\mathbf z}\ \tfrac12\mathbf z^\top\mathbf H\mathbf z + \mathbf g^\top\mathbf z \quad\text{s.t.}\quad \begin{bmatrix}\mathbf b_{\mathrm{eq}}\\ -\boldsymbol\infty\end{bmatrix} \le \begin{bmatrix}\mathbf A_{\mathrm{eq}}\\ \mathbf A_{\mathrm{in}}\end{bmatrix}\mathbf z \le \begin{bmatrix}\mathbf b_{\mathrm{eq}}\\ \mathbf b_{\mathrm{in}}\end{bmatrix}, \qquad \mathbf l \le \mathbf z \le \mathbf u
$$

Block structure of $\mathbf H$ for the three tasks: the base task puts $w_{\mathrm{base}}\mathbf I_6$ in the top-left $6\times6$; each swing foot adds $w_{\mathrm{sw}}\mathbf J_i^\top\mathbf J_i$ to the $18\times18$ acceleration block; the force task puts $w_f\mathbf I_{12}$ on the force block; the $\boldsymbol\tau$ block is zero.

### 5.8 The hierarchical alternative (strict priorities)

A weighted QP lets every task pull; a big weight only pulls harder. A hierarchical QP solves tasks in priority order: each level is optimized only over solutions that leave every higher level exactly as good as it was.

**Equality tasks by null-space projection.** Level 1 least-squares solution and its null-space projector ($(\cdot)^+$: pseudo-inverse):

$$
\mathbf z_1^* = \mathbf A_1^+\mathbf b_1, \qquad \mathbf N_1 = \mathbf I - \mathbf A_1^+\mathbf A_1, \qquad \mathbf z_k^* = \mathbf z_{k-1}^* + (\mathbf A_k\mathbf N_{k-1})^+(\mathbf b_k - \mathbf A_k\mathbf z_{k-1}^*)
$$

Any step $\mathbf N_1\boldsymbol\delta$ leaves $\mathbf A_1\mathbf z$ unchanged, which is the geometry: level 2 may only move inside the subspace level 1 does not see. Pseudo-inverses cannot handle inequalities (friction, torque limits), so a QP per level is needed.

**Worked 2-D example.** $\mathbf z \in \mathbb R^2$. Level 1: $z_1 + z_2 = 1$. Level 2 (conflicting): $z_1 = 2$, $z_2 = 0$.

- Hierarchical: $\mathbf A_1^+ = (0.5, 0.5)^\top$, $\mathbf z_1^* = (0.5, 0.5)$, null-space direction $(1, -1)$; minimize $(0.5 + s - 2)^2 + (0.5 - s)^2$ → $s = 1$, $\mathbf z^* = (1.5, -0.5)$, level 1 exact.
- Weighted, $w_1 = w_2 = 1$: normal equations give $\mathbf z^* = (5/3, -1/3)$, $z_1 + z_2 = 1.33$: level 1 violated.
- Weighted, $w_1 = 100$: $\mathbf z^* = (302/201, -100/201) \approx (1.502, -0.498)$, $z_1 + z_2 = 1.005$: approaches the hierarchy as the weight ratio grows. In the real WBC the physics rows are hard constraints anyway; weights only trade the tasks among themselves.

**As implemented in `HoQp` (legged_control, legubiao; compiled, unused).** Each level reparameterizes $\mathbf z = \mathbf z_p + \mathbf Z_p\boldsymbol\xi$ ($\mathbf z_p$: higher solution; $\mathbf Z_p$: basis of the higher null space; $\mathbf 0$ and $\mathbf I$ at the top), adds slacks $\mathbf v \ge \mathbf 0$ for this level's inequalities, and solves

$$
\min_{\boldsymbol\xi, \mathbf v}\ \tfrac12\|\mathbf A(\mathbf z_p + \mathbf Z_p\boldsymbol\xi) - \mathbf b\|^2 + \tfrac12\|\mathbf v\|^2 \ \ \text{s.t.}\ \ \mathbf D(\mathbf z_p + \mathbf Z_p\boldsymbol\xi) - \mathbf f \le \mathbf v,\ \ \mathbf v \ge \mathbf 0,\ \ \text{higher inequalities with their slacks frozen}
$$

with $\mathbf H = \mathrm{blkdiag}(\mathbf Z_p^\top\mathbf A^\top\mathbf A\mathbf Z_p + 10^{-12}\mathbf I,\ \mathbf I)$; next basis $\mathbf Z_k = \mathbf Z_p\ker(\mathbf A\mathbf Z_p)$ by full-pivot LU. Levels in `HierarchicalWbc`: level 0 = dynamics + torque limits + friction/zero force + stance no-acceleration; level 1 = base acceleration + swing (unweighted); level 2 = contact force. Caveat: equalities are least squares even at level 0, so the dynamics are not exactly enforced; rank decisions by threshold can make the solution jump; three QPs per tick, shrinking.

**Which one the stubs propose:** the weighted QP, one qpOASES solve per tick. Hierarchical is recorded as an open decision (Diagram Description §6 item 7).

### 5.9 QP solver

- **legged_control / legubiao (running):** a new `qpOASES::QProblem(42, nCon)` every tick (cold start), `setToMPC()`, `enableEqualities = BT_TRUE`, `printLevel = PL_LOW`, `nWSR = 20`, no variable bounds (`nullptr`), torque limits as rows, **return code ignored**.
- **Stubs (proposed):** same class and options, torque limits as bounds, `getSimpleStatus` checked (0 solved, 1 nWSR reached, −1 internal error, −2 infeasible, −3 unbounded), plus finiteness and residual checks in `isQpSolutionValid`; on failure the node holds the last valid torques. `wbc_pseudo.md` also proposes `HST_SEMIDEF`, a CPU-time limit (0.002 s), and a later warm start with `qpOASES::SQProblem::hotstart` (which accepts new $\mathbf H$, $\mathbf A$; `QProblem::hotstart` does not). A hot start needs a fixed row count, so either pad the friction rows or fall back to `init` on mode changes.
- **Gotcha:** qpOASES reads $\mathbf H$ and $\mathbf A$ as dense **row-major** arrays; passing a column-major `Eigen::MatrixXd` silently transposes $\mathbf A$ (stub `convertMatrixToRowMajor`). qpOASES shallow-copies $\mathbf H$ and $\mathbf A$: keep them alive until `init` returns.

---

## 6. Output Computation

**Torque.** $\boldsymbol\tau_{\mathrm{ff}} = \mathbf z^*_{30:42} \in \mathbb R^{12}$ (N·m), order FL, FR, RL, RR × (hip, thigh, calf) (stub `getFeedforwardTorque`). With the reduced vector of 4.9, $\boldsymbol\tau_{\mathrm{ff}} = \mathbf M_j\ddot{\mathbf q}^* + \mathbf b_j - \mathbf J_{\cdot,j}^\top\mathbf f^*$.

**Joint targets and gains in the running code (legubiao `StateOCS2::run`).** Each tick it writes five ros2_control command interfaces per joint:

$$
\boldsymbol\tau_{\mathrm{ff}} = \mathbf z^*_{30:42}, \qquad \mathbf q_{j,\mathrm{des}} = \mathbf x^*_{12:24}, \qquad \dot{\mathbf q}_{j,\mathrm{des}} = \mathbf u^*_{12:24}, \qquad k_p = 0, \qquad k_d = 5.5\ \text{N·m·s/rad}
$$

($k_d$ = `default_kd` in Go2 `gazebo.yaml`; code default 6; legged_control uses $k_p = 0$, $k_d = 3$.) The Gazebo plugin (or the Unitree motor driver on hardware) applies, at 1 kHz with the 200 Hz command held,

$$
\boldsymbol\tau = \boldsymbol\tau_{\mathrm{ff}} + k_p(\mathbf q_{j,\mathrm{des}} - \mathbf q_j) + k_d(\dot{\mathbf q}_{j,\mathrm{des}} - \dot{\mathbf q}_j)
$$

Note $\mathbf x^*_{12:24}$ is the joint angles $\mathbf q_j^*$ (state layout of 2.2). The target design adds a clip to $\pm\boldsymbol\tau_{\max}$ after the PD; the running code does not clip. Any PD term or clip after the WBC changes the torque the WBC planned, $\Delta\boldsymbol\tau = \boldsymbol\tau_{\mathrm{applied}} - \boldsymbol\tau_{\mathrm{ff}}$, which acts as an unmodelled joint torque in the WBC's dynamics.

**What our path does today.** `WbcNode` is declared to publish only $\boldsymbol\tau_{\mathrm{ff}}$; `execution_interface` forwards it to an effort controller with **no PD** ($k_p = k_d = 0$, "pure torque control"). The joint damping the running controller relies on ($k_d = 5.5$) is therefore absent in our path unless added (Decision 9.8).

---

## 7. Architecture: Proposed Functions per Header

All names are the stubs' as they stand; alternatives only appear in Section 9. Shapes: Eigen fixed sizes where the stub uses them.

### 7.1 `WbcConstraints.hpp` (namespace `terrain_aware_legged_wbc`)

Shared types declared here:

| Type | Fields | Meaning |
|---|---|---|
| `ContactFlags` | `std::array<bool, 4>` | Planned contact, FL, FR, RL, RR; true = stance |
| `Task` | `A (rows×42)`, `b (rows)` | $\mathbf A\mathbf z = \mathbf b$, or a task to minimize |
| `InequalityTask` | `A`, `b` | $\mathbf A\mathbf z \le \mathbf b$ |
| `VariableBounds` | `lower`, `upper` (42 each) | $\mathbf l \le \mathbf z \le \mathbf u$ |
| `MeasuredModelTerms` | `massMatrix (18×18)`, `nonlinearEffects (18)`, `footJacobian (12×18)`, `footJacobianRateTimesVelocity (12)`, `footPositions[4]`, `footVelocities[4]` | Block-1 outputs at the measured state, all world-aligned |

| # | Function | Signature (abridged) | Purpose | Equation |
|---|---|---|---|---|
| 1 | `computeMeasuredModelTerms` | `(const pinocchio::Model&, pinocchio::Data&, const VectorXd& q, const VectorXd& qdot) → MeasuredModelTerms` | Pinocchio calls of 3.6 at the measured state | $\mathbf M$, $\mathbf b$, $\mathbf J_i$, $\dot{\mathbf J}_i\dot{\mathbf q}$, $\mathbf p_i$, $\dot{\mathbf p}_i = \mathbf J_i\dot{\mathbf q}$ |
| 2 | `buildRigidBodyDynamicsConstraint` | `(const MeasuredModelTerms&) → Task` | 18 rows | 4.1 |
| 3 | `buildPlannedStanceZeroAccelerationConstraint` | `(const MeasuredModelTerms&, const ContactFlags&) → Task` | $3N_{\mathrm{st}}$ rows | 4.2 |
| 4 | `buildPlannedSwingZeroForceConstraint` | `(const ContactFlags&) → Task` | $3(4-N_{\mathrm{st}})$ rows | 4.3 |
| 5 | `computeFrictionPyramidMatrix` | `(double frictionCoefficient) → Matrix<5,3>` | $\mathbf D(\mu/\sqrt2)$, faces then unilateral row | 4.4 |
| 6 | `buildPlannedStanceFrictionPyramidConstraint` | `(const Matrix<5,3>& D, const array<Matrix3d,4>& contactFrames, const ContactFlags&) → InequalityTask` | $5N_{\mathrm{st}}$ rows $\mathbf D\mathbf R_{WC,i}^\top\mathbf f_i \le 0$ | 4.4 |
| 7 | `buildTorqueLimitBounds` | `(const Matrix<12,1>& torqueLimits) → VariableBounds` | Bounds on $\mathbf z_{30:42}$, $\pm$INFTY elsewhere | 4.6 |

### 7.2 `WbcCost.hpp`

Type: `DesiredModelTerms { centroidalMomentumMatrix (6×18), centroidalMomentumMatrixRate (6×18), comPosition, footPositions[4], footVelocities[4] }` at $(\mathbf q^*, \dot{\mathbf q}^*)$.

| # | Function | Signature (abridged) | Purpose | Equation |
|---|---|---|---|---|
| 1 | `getDesiredConfigurationFromPlannedState` | `(const VectorXd& plannedState) → VectorXd(18)` | Slice $\mathbf x^*_{6:24}$ | 5.2 step 1 |
| 2 | `computeDesiredGeneralizedVelocity` | `(plannedState, plannedInput, const Matrix<6,18>& A_G, double totalMass) → VectorXd(18)` | Base velocity from momentum | 5.2 step 2 |
| 3 | `computeDesiredModelTerms` | `(model, data (desired copy), qStar, qdotStar) → DesiredModelTerms` | `dccrba`, `centerOfMass`, desired foot motion | 5.2 step 3 |
| 4 | `computeDesiredCentroidalMomentumRateFromPlannedContactForces` | `(plannedInput, desiredFootPositions, desiredComPosition, totalMass) → Matrix<6,1>` | $\dot{\mathbf h}_G^*$ | 5.2 step 4 |
| 5 | `computeDesiredJointAcceleration` | `(desiredJointVelocity, Matrix<12,1>& previousDesiredJointVelocity, double period) → Matrix<12,1>` | Backward difference; updates the history in place | 5.2 step 5 |
| 6 | `computeDesiredBaseAcceleration` | `(desiredMomentumRate, A_G, Adot_G, desiredVelocity, desiredJointAcceleration) → Matrix<6,1>` | $\ddot{\mathbf q}_b^*$ | 5.2 step 6 |
| 7 | `buildBaseAccelerationTrackingTask` | `(desiredBaseAcceleration) → Task` | 6 rows | 5.2 step 7 |
| 8 | `computeSwingFootAccelerationCommand` | `(p*, pdot*, p, pdot, kp, kd) → Vector3d` | Cartesian PD, no feedforward | 5.3 |
| 9 | `buildSwingFootAccelerationTrackingTask` | `(const MeasuredModelTerms&, const array<Vector3d,4>& accelerationCommands, const ContactFlags&) → Task` | $3(4-N_{\mathrm{st}})$ rows | 5.3 |
| 10 | `buildContactForceTrackingTask` | `(plannedInput) → Task` | 12 rows | 5.4 |
| 11 | `computeWeightedTask` | `(const Task&, double weight) → Task` | Scale both sides by $\sqrt w$ | 5.6 |

### 7.3 `WbcQpAssembly.hpp`

Types: `ConstraintRows { A (n_c×42), lowerA, upperA }`, `QpSolution { int status; Matrix<42,1> solution }`.

| # | Function | Signature (abridged) | Purpose | Equation |
|---|---|---|---|---|
| 1 | `buildStackedTask` | `(const vector<Task>&) → Task` | Vertical concatenation (also reused for the equality blocks) | 5.7 |
| 2 | `computeQpHessian` | `(const Task& stacked) → MatrixXd(42×42)` | $\mathbf H = \mathbf A_w^\top\mathbf A_w$ | 5.7 |
| 3 | `computeQpGradient` | `(const Task& stacked) → VectorXd(42)` | $\mathbf g = -\mathbf A_w^\top\mathbf b_w$ | 5.7 |
| 4 | `buildQpConstraintRows` | `(const vector<Task>& equalities, const vector<InequalityTask>& inequalities) → ConstraintRows` | $[\mathbf A_{\mathrm{eq}}; \mathbf A_{\mathrm{in}}]$, equal bounds for equalities, $-\infty$ lower for inequalities | 5.7 |
| 5 | `convertMatrixToRowMajor` | `(const MatrixXd&) → Matrix<Dynamic,Dynamic,RowMajor>` | Storage order for qpOASES | 5.9 |
| 6 | `solveWeightedQp` | `(H, g, const VariableBounds&, const ConstraintRows&, int maxWorkingSetRecalculations) → QpSolution` | qpOASES `QProblem`, `setToMPC`, `init`, `getPrimalSolution` | 5.7, 5.9 |
| 7 | `isQpSolutionValid` | `(const QpSolution&, const ConstraintRows&, double equalityTolerance, double inequalityTolerance) → bool` | Status, finiteness, residuals | 5.9 |
| 8 | `getFeedforwardTorque` | `(const VectorXd& solution) → Matrix<12,1>` | $\mathbf z^*_{30:42}$ | 6 |

### 7.4 `WbcNode.hpp` (existing scaffold)

| Member | Kind | Notes |
|---|---|---|
| `WbcNode(const rclcpp::NodeOptions&)` | constructor | Declares `control_rate` (200 Hz), creates subscriptions, publisher, timer |
| `policyCallback(MpcFlattenedController::ConstSharedPtr)` | subscription callback, topic `mpc_policy` | Empty |
| `odometryCallback(Odometry::ConstSharedPtr)` | subscription callback, topic `odom` | Empty |
| `jointStatesCallback(JointState::ConstSharedPtr)` | subscription callback, topic `joint_states` | Empty |
| `controlTimerCallback()` | timer callback | Empty; one WBC tick (Section 8) |
| `policySubscription`, `odometrySubscription`, `jointStatesSubscription`, `torquePublisher`, `controlTimer` | members | |

### 7.5 Groupings, file split and naming conventions

- **File split by role:** constraints (measured model + hard rows + shared types) / cost (desired model + tasks + weighting) / QP assembly (stacking, qpOASES, validity, torque extraction) / node (ROS wiring). It mirrors the two diagram subcomponents (Model Evaluation & Constraints; Tasks & Weighted QP) except that the desired model is grouped with the cost in the headers but with model evaluation in the diagram.
- **Numbered sections inside each header:** 1 model, 2 equalities / tasks, 3 inequalities / weighting.
- **Prefix rules** (`traversability/docs/coding-standards/code_format.md` §2), in C++ camelCase:
  - `compute` = one mathematical calculation returning a value (single prefix for calculations).
  - `get` = extraction without calculation (slice, field).
  - `convert` = same data in another type, `convertXToY`.
  - `build` = construct a new structure by composing calls (a matrix, a task).
  - `solve` = run a solver to completion. `update` = one recursive step that folds new information into a state. `apply` = apply a defined operation to supplied data. `run` = an end-to-end pipeline entry point.
  - `is`/`has`/`can`/`should` = predicates. `initialize`, `configure`, `publish`, `receive`, `parse`, `load`, `set` as defined there.
  - Callbacks take the suffix `Callback`, named after the triggering event or topic (`goalPoseCallback`, `controlTimerCallback`).
  - Building blocks contain exactly one calculation; higher-level functions are sequences of named calls. No assertions or extra helpers; never rename existing variables without the owner.
- **Variable naming in the stubs:** full words (`massMatrix`, `footJacobianRateTimesVelocity`, `plannedState`, `plannedInput`), math symbols in comments ($\mathbf q^*$ = `qStar`).

---

## 8. Process Flow (Pseudocode with the Stub Names)

Names in `[brackets]` have **no stub yet** (Section 9.11 and 9.14 list them).

### 8.1 Initialisation (node constructor)

```text
declare parameters: control_rate (200 Hz), friction coefficient mu (0.3), torque limits (23.7, 23.7, 35.5) x 4,
                    swing kp (350), kd (37), weights (swing, base, force), nWSR (20), tolerances eps_eq, eps_ineq
load the Go2 Pinocchio model the MPC uses (OCS2 composite root: translation + spherical ZYX, 12 joints)
    -> model, dataMeasured, dataDesired (two separate pinocchio::Data)
    confirm joint order (FL, FR, RL, RR; hip, thigh, calf) and foot frames against the MPC and execution_interface
m = pinocchio::computeTotalMass( model )
D = computeFrictionPyramidMatrix( mu )
bounds = buildTorqueLimitBounds( torqueLimits )
previousDesiredJointVelocity = unset         (reset to the first qdot_j* received, and on a new reset epoch)
lastValidTorque = zeros( 12 )
create subscriptions (mpc_policy, odom, joint_states), publisher (ctrl_msgs/torque_output), timer (1 / control_rate)
```

### 8.2 One WBC tick (`controlTimerCallback`, every $\Delta t$ = 5 ms)

```text
if no policy, odometry or joint states yet, or any is stale: return            (hold / let execution_interface zero torques)

# Inputs
x_star, u_star, mode = [evaluatePolicyAtTime]( policy, t )                       (interpolate; mode piecewise constant)
contactFlags         = [convertModeToContactFlags]( mode )                       (bit 3 FL ... bit 0 RR)
q, qdot              = [convertOdometryAndJointStatesToGeneralizedState]( odom, jointStates )
                                                                                  (rotate twist to W, omega -> Euler rates, joints by name)
contactFrames        = [buildContactFrames]( normals )  or identity              (terrain-aware or flat)

# Measured model -> constraints
measured   = computeMeasuredModelTerms( model, dataMeasured, q, qdot )
eqDynamics = buildRigidBodyDynamicsConstraint( measured )
eqStance   = buildPlannedStanceZeroAccelerationConstraint( measured, contactFlags )
eqSwing    = buildPlannedSwingZeroForceConstraint( contactFlags )
inFriction = buildPlannedStanceFrictionPyramidConstraint( D, contactFrames, contactFlags )

# Desired model -> tasks
qStar    = getDesiredConfigurationFromPlannedState( x_star )
A_G      = (centroidal map at qStar)                                             (computeDesiredGeneralizedVelocity needs A_G first)
qdotStar = computeDesiredGeneralizedVelocity( x_star, u_star, A_G, m )
desired  = computeDesiredModelTerms( model, dataDesired, qStar, qdotStar )
hdotStar = computeDesiredCentroidalMomentumRateFromPlannedContactForces( u_star, desired.footPositions, desired.comPosition, m )
qddotJ   = computeDesiredJointAcceleration( u_star[12:24], previousDesiredJointVelocity, dt )
qddotB   = computeDesiredBaseAcceleration( hdotStar, desired.A_G, desired.Adot_G, qdotStar, qddotJ )

baseTask = buildBaseAccelerationTrackingTask( qddotB )
for each foot i: a_cmd[i] = computeSwingFootAccelerationCommand( desired.p[i], desired.pdot[i],
                                                                 measured.p[i], measured.pdot[i], kp, kd )
swingTask = buildSwingFootAccelerationTrackingTask( measured, a_cmd, contactFlags )
forceTask = buildContactForceTrackingTask( u_star )

# QP
stacked     = buildStackedTask( { computeWeightedTask( swingTask, w_sw ),
                                  computeWeightedTask( baseTask, w_base ),
                                  computeWeightedTask( forceTask, w_f ) } )
H           = computeQpHessian( stacked )
g           = computeQpGradient( stacked )
constraints = buildQpConstraintRows( { eqDynamics, eqStance, eqSwing }, { inFriction } )
solution    = solveWeightedQp( H, g, bounds, constraints, nWSR )

# Output
if isQpSolutionValid( solution, constraints, eps_eq, eps_ineq ):
    lastValidTorque = getFeedforwardTorque( solution.solution )
else:
    count the failure; keep lastValidTorque
[publishFeedforwardTorque]( lastValidTorque )                                    (ctrl_msgs/torque_output)
```

Timeline of one tick for a figure: read latest inputs → evaluate policy → measured Pinocchio pass → desired Pinocchio pass → build 4 constraint blocks → build 3 tasks → $\mathbf H$, $\mathbf g$, constraint rows → qpOASES → validity check → publish; the MPC solve runs asynchronously in its own node, delivering a new policy about every second tick.

---

## 9. Decisions for Aidan

Each item: options, trade-offs, and what the sources currently say.

### 9.1 Decision vector

- **A. $\mathbf z = (\ddot{\mathbf q}, \mathbf f, \boldsymbol\tau) \in \mathbb R^{42}$** (stubs, running code, diagrams). Simple block matrices, torque limits as bounds, matches the reference line by line. $\mathbf H$ semidefinite (needs regularisation).
- **B. $\mathbf x = (\ddot{\mathbf q}, \mathbf f) \in \mathbb R^{30}$**, $\boldsymbol\tau$ recovered (4.9). Smaller QP, only 6 dynamics equalities; torque limits become 24 dense rows; departs from the reference.

### 9.2 Weighted vs hierarchical

- **Weighted** (stubs, running): one QP, tuned by weights; tasks can degrade each other.
- **Hierarchical** (`HoQp` exists, unused): strict order, no weights; 3 QPs per tick, null-space bases, rank thresholds; level-0 equalities are least squares in that implementation. Swapping is a one-line change in the reference controller; timing at 200 Hz unverified.

### 9.3 Weight convention and values

- $\sqrt w$ rows (stubs, diagrams) vs $w$ rows (running). With $\sqrt w$, the running behaviour needs $10^4$, 1, 0.0025. **Conflict:** `wbc_pseudo.md`/`.py` say "swing 100, base acceleration 1, contact force 0.05" with $\sqrt w$, which is a different cost from the headers' $10^4$, 1, 0.0025. legged_control uses contact force 0.01 (cost $10^{-4}$, 25 times weaker than the Go2 value).

### 9.4 Friction model

- **Hard pyramid** (all sources) vs **soft** (penalise violation via slack in the cost; Option, not in sources): soft never makes the QP infeasible, but allows slip.
- **$\mu/\sqrt2$ inner** (target, stubs) vs **$\mu$ outer** (running): inner is safe, outer allows $\sqrt2\mu$ diagonally. Consistency with the MPC: the MPC uses a smoothed cone with $\mu = 0.3$ (soft, relaxed barrier), so its forces may sit outside the WBC's inner pyramid; then the force task cannot be met. Options: plan with $\mu/\sqrt2$ in the MPC too, use more pyramid faces (8 instead of 4) in the WBC, or accept it.
- **World-aligned vs terrain frame**: terrain frame needs a per-foot normal source (now available from `foothold_plan`, not subscribed) and a rule for the tangents; which normal applies to a stance foot (last touchdown's) must be decided; the message contract for `WbcNode` is still a TODO.
- Per-foot $\mu_i$ from terrain processing (diagram data object `Current Contact Geometry` carries $\mu_i$) or one global $\mu$.

### 9.5 Torque limits

- Bounds (stubs) vs 24 rows (running, `10_wbc/01` text); downstream clipping after the PD (target design in 11) or none (running). Units N·m; values 23.7 / 23.7 / 35.5.

### 9.6 Where swing references come from

- **A. FK of the MPC's planned configuration** $\mathbf p_i^* = FK_i(\mathbf q^*)$, $\dot{\mathbf p}_i^* = \mathbf J_i(\mathbf q^*)\dot{\mathbf q}^*$ (running code, stubs, diagram: "tracks the optimized MPC foot motion, not the nominal spline"). Consistent with the plan the forces were computed for; no acceleration feedforward available.
- **B. `swing_leg_controller` (existing, ours, implemented)**: publishes `/swing_leg_controller/joint_positions` (12 joint angles, rad, from `SwingTrajectory` + Pinocchio IK; stance legs hold the touchdown point; 200 Hz). `ros_topics.md` lists the WBC as its reader, but `WbcNode` does not subscribe. It publishes **positions only**, no velocities or accelerations; its library also has `FootReference {position, velocity, acceleration}` and a joint-space law $\ddot{\mathbf q} = \ddot{\mathbf q}_{\mathrm{ref}} + k_p(\mathbf q_{\mathrm{ref}} - \mathbf q) + k_d(\dot{\mathbf q}_{\mathrm{ref}} - \dot{\mathbf q})$ (`PdSwingLegController::computeJointAcceleration`). Using it would make the swing task joint-space ($[\mathbf 0\ \mathbf S_{\mathrm{leg}}\ \ldots]\mathbf z \approx \ddot{\mathbf q}^{\mathrm{cmd}}_{\mathrm{leg}}$) or require Cartesian references; it may disagree with what the MPC planned.
- **C. Cartesian foot references with feedforward** $\mathbf a^{\mathrm{cmd}} = \ddot{\mathbf p}^{\mathrm{ref}} + k_p\mathbf e + k_d\dot{\mathbf e}$, from `SwingTrajectory` (would need a new topic) or from the MPC's swing planner.
- `locomotion_reference/docs/code_vs_design_review.md` suggests moving swing into the MPC once it has a reference manager, which would favour A.

### 9.7 Active contact set

- Planned mode only (running code, stubs) vs planned + measured with a consistency check (diagram block "Determine Active Contact Set" outputs $(\mathbf c_{\mathrm{st}}, k)$). Measured flags are not published by `state_estimation` yet (state output review recommends publishing them). Policy on mismatch (early touchdown, late lift-off) is undecided.

### 9.8 Output: torque only vs hybrid command

- **Torque only** (`WbcNode` today, `execution_interface` today): pure torque control, no joint damping; all feedback inside the WBC, which then needs a faster rate and good velocity estimates.
- **Hybrid** (running code): $\boldsymbol\tau_{\mathrm{ff}}$ + $\mathbf q_j^*$, $\dot{\mathbf q}_j^*$, $k_p = 0$, $k_d = 5.5$ applied at 1 kHz by the plugin/driver. Needs a message that carries five values per joint and an execution path that applies them (the user's plan mentions an effort-output `JointTrajectoryController`). The `10_wbc/README` says joint targets "pass through" to the execution interface, but `WbcNode` has no publisher for them.

### 9.9 Solver

- qpOASES `QProblem` cold start (running, stubs) vs `SQProblem` hot start (later, `wbc_pseudo.md`); `HST_SEMIDEF` and explicit $\epsilon\mathbf I$ (diagram, `wbc_pseudo.md`) vs neither (header pseudocode); CPU-time limit. Other QP solvers (OSQP, HPIPM, ProxQP) are Options not used in any source here. Failure policy: hold last valid torques (stubs) vs zero torques (what `execution_interface` does after `command_timeout`) vs report to a supervisor (diagram text).

### 9.10 Rate

- 200 Hz (current `control_rate`, matches the running Go2 setup) vs 500 Hz / 1 kHz (legged_control). Faster gives better contact handling but a noisier $\ddot{\mathbf q}_j^*$ finite difference (smaller $\Delta t$, bigger spikes at policy switches); options: low-pass the difference, difference the policy itself (evaluate $\dot{\mathbf q}_j^*$ at $t$ and $t - \Delta t$ on the **same** policy), or have the MPC publish accelerations. Pure torque output (9.8 A) argues for a faster rate.

### 9.11 Policy transport and evaluation

- Two nodes over `mpc_policy` (current design): needs a WBC-side decode (`ocs2::MRT_ROS_Interface::readPolicyMsg`), interpolation and mode lookup, stale-policy rejection (`reset_epoch`, `policy_sequence`), one clock (`use_sim_time`). **No WBC stub declares these.**
- One process with a shared `MPC_MRT_Interface` (running code): microsecond swap; the MPC stubs keep this option commented out (`updateActivePolicy`, `computePolicySample`).
- Composable container with intra-process communication: keeps the topics without serialization.

### 9.12 Measured state handling

- Odometry topic name (`odom` vs `/state_estimation/odom`: remap or parameter), twist frame (base by default; the WBC must rotate it; `twist_frame: world` exists only for QRC and would rotate twice), Euler-rate conversion (3.1), joint mapping by name, time stamp policy (use the odometry stamp).

### 9.13 Where stubs, equation reference, diagrams and running code disagree

| Topic | Stubs (headers / companion md) | `wbc_pseudo.md` / `.py` | Equation reference `10_wbc` | Diagrams / Diagram Description | Running (legubiao = legged_control) |
|---|---|---|---|---|---|
| Weights | $\sqrt w$; $10^4$, 1, 0.0025 | $\sqrt w$; 100, 1, 0.05 | $\sqrt w$; values from running code | $\sqrt w$ | $w$ rows; 100, 1, 0.05 (lc 0.01) |
| Torque limits | Variable bounds | Bounds (target), rows (baseline) | 24 inequality rows; row count $5N_{\mathrm{st}} + 24$ | "Limit Joint Torques" into the inequality block; QP box has `lb`, `ub` | 24 rows, no bounds |
| Pyramid $\tilde\mu$, frame | $\mu/\sqrt2$, $\mathbf R_{WC,i}$ | same | same | same | $\mu$, world |
| Pyramid row order | faces, then $-f_n \le 0$ | $-f_n \le 0$ first | faces first | — | $-f_n$ first (harmless) |
| Zero rows for swing feet in pyramid | dropped | — | — | — | $3(4-N_{\mathrm{st}})$ zero rows |
| Regularisation | none in pseudocode; `setToMPC` mentioned | `HST_SEMIDEF`, optional $\epsilon\mathbf I$ | "running code adds no regularization" (qpOASES does internally) | $\mathbf H = \mathbf A_w^\top\mathbf A_w + \epsilon\mathbf I$ | qpOASES internal only |
| Notation | $\ddot{\mathbf q}$, $\dot{\mathbf q}$ | $\dot{\mathbf v}$, $\mathbf v$ | $\ddot{\mathbf q}$, $\dot{\mathbf q}$ | $\dot{\mathbf v}$, $\mathbf v$ | $\ddot{\mathbf q}$ (Euler) |
| Contact set | Planned flags only | Planned; measured as check | Planned | Planned + measured ("Determine Active Contact Set") | Planned (`modeNumber2StanceLeg`) |
| Joint-acceleration history | Reset at start-up and new epoch | — | Reset at start-up | — | Starts at zero (first-tick spike) |
| Failed solve | Hold last valid torques | Hold or safe fallback | Report failure to supervisor | "failed solves are rejected" | Return code ignored |
| Desired model grouping | In `WbcCost` | — | In 01 (model evaluation) | In Model Evaluation & Constraints | `WbcBase::updateDesired` |
| Task type | Own `Task`/`InequalityTask` structs | — | — | `ocs2::legged_robot::Task` | `legged::Task {a, b, d, f}` |
| Swing references | FK of MPC $\mathbf q^*$ | same | same | same ("not the nominal spline") | same; but `ros_topics.md` lists WBC as reader of `swing_leg_controller` output |
| Index base | 0-based | 0-based | 0-based ($\mathbf x^*_{6:24}$) | 0-based | — ; `02_robot_model/implementation/02` writes 1-based $\mathbf x_{7:24}$ |
| Output | Torque only on `ctrl_msgs/torque_output` | Torque only | Torque; targets "pass through" to 11 | Feedforward Joint Torques only | Torque + $\mathbf q_j^*$, $\dot{\mathbf q}_j^*$, $k_p$, $k_d$ |
| Header comment claim | "pyramid inside the cone the MPC planned with" | — | — | — | MPC cone is soft (relaxed barrier), so its forces can still exceed the WBC pyramid |

### 9.14 Naming and stub coverage (rename candidates; Aidan decides)

- `controlUpdate()` is a timer callback; the standard's example name is `controlTimerCallback()`.
- `computeDesiredConfiguration` is a pure slice of $\mathbf x^*$; by the prefix table that is `get` (e.g. `getDesiredConfiguration`). `computeDesiredVelocity` does calculate and fits `compute`.
- `buildWeightedTask` scales an existing task; `apply` ("apply a defined operation to supplied data") is an alternative, e.g. `applyTaskWeight`.
- Missing declarations implied by the pseudocode in 8.2: policy decode and evaluation, mode → contact flags, odometry + joint states → $(\mathbf q, \dot{\mathbf q})$, contact frames from normals, publishing the torque, joint-name mapping, and the hold-last-valid logic.
- Callbacks for future inputs would be named after their topics, e.g. `footholdPlanCallback`, `measuredContactsCallback`.

---

## 10. Visualisations to Ask ChatGPT For

1. **Friction cone vs pyramids in 3-D:** the circular cone $\sqrt{f_x^2 + f_y^2} \le \mu f_z$ with $\mu = 0.3$, the inner pyramid ($\mu/\sqrt2$) and the outer pyramid ($\mu$), plus the example force (14, 14, 50) N; and a tilted version with a terrain normal $\mathbf n$ and tangents $\mathbf t_1$, $\mathbf t_2$.
2. **2-D friction wedge** for the sagittal example of 4.4.
3. **Block structure of the QP matrices:** a sparsity plot of the $(30 + 5N_{\mathrm{st}})\times42$ constraint matrix for a trot (4.8) and of $\mathbf H$ (5.7), coloured by block (dynamics, stance, swing, friction; base, swing, force tasks).
4. **Data flow MPC → WBC:** policy message → interpolation at $t$ → $(\mathbf x^*, \mathbf u^*, \text{mode})$ → desired model ($\mathbf q^*$, $\dot{\mathbf q}^*$, $\dot{\mathbf h}_G^*$, $\ddot{\mathbf q}_b^*$, $\mathbf p_i^*$) and measured model ($\mathbf M$, $\mathbf b$, $\mathbf J$, $\dot{\mathbf J}\dot{\mathbf q}$) → constraints and tasks → QP → $\boldsymbol\tau_{\mathrm{ff}}$.
5. **Null-space projection geometry:** the 2-D hierarchical example of 5.8 (the line $z_1 + z_2 = 1$, the level-2 target (2, 0), the hierarchical solution (1.5, −0.5) and the weighted solutions for $w_1 = 1$ and $100$).
6. **Timeline of one control cycle:** 5 ms WBC ticks against 10 ms MPC solves, 1 kHz PD plugin steps and the policy arriving between ticks, highlighting the $\ddot{\mathbf q}_j^*$ finite-difference spike.
7. **The one-leg hopper:** free-body diagram and the QP solution as $\tau_{\max}$ varies (base acceleration saturating at $\tau_{\max}/m_b - g$).
8. **Foot Jacobian columns:** which entries of $\mathbf J_i$ are nonzero (base columns plus leg $i$'s three joints).

---

## 11. Glossary of Symbols

| Symbol | Size | Units | Frame | Meaning |
|---|---|---|---|---|
| $W$, $B$, $C_i$ | — | — | — | World (odom), base, contact frame of foot $i$ ($z$ along the terrain normal) |
| $\mathbf q = (\mathbf p_b, \boldsymbol\theta_b, \mathbf q_j)$ | 18 | m, rad, rad | $W$ | Generalized coordinates (OCS2 Euler form) |
| $\dot{\mathbf q}$, $\ddot{\mathbf q}$ | 18 | m/s, rad/s; m/s², rad/s² | $W$ (linear), Euler rates | Generalized velocity, acceleration (also written $\mathbf v$, $\dot{\mathbf v}$) |
| $\boldsymbol\theta_b = (\psi, \theta, \phi)$ | 3 | rad | — | ZYX yaw, pitch, roll |
| $\mathbf R_{WB}$ | 3×3 | — | — | Base orientation |
| $\mathbf T(\boldsymbol\theta)$ | 3×3 | — | $W$ | Euler rates → world angular velocity |
| $\mathbf x_{\mathrm{rbd}}$ | 36 | — | $W$ | Estimator rigid-body state $(\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, {}^W\boldsymbol\omega_b, {}^W\mathbf v_b, \dot{\mathbf q}_j)$ |
| $\mathbf x^*$, $\mathbf u^*$ | 24, 24 | see 2.2 | $W$ | MPC optimized state, input at the current time |
| $\mathbf h_G = (\mathbf l_G, \mathbf k_G)$ | 6 | kg·m/s, kg·m²/s | $W$ | Centroidal momentum |
| $\mathbf A_G = [\mathbf A_b\ \mathbf A_j]$, $\dot{\mathbf A}_G$ | 6×18 | mixed | $W$ | Centroidal momentum matrix and its rate |
| $m$, $\mathbf g$ | 1, 3 | kg, m/s² | $W$ | Total mass (about 15 kg; 148 N weight), gravity $(0,0,-9.81)$ |
| $\mathbf p_G$ | 3 | m | $W$ | Centre of mass |
| $\mathbf M$ | 18×18 | mixed | — | Mass matrix |
| $\mathbf b$ | 18 | N, N·m | — | Nonlinear effects (Coriolis, centrifugal, gravity) |
| $\mathbf S$ | 12×18 | — | — | Actuation selector $[\mathbf 0\ \mathbf I_{12}]$ |
| $\mathbf J_i$, $\mathbf J$ | 3×18, 12×18 | m per unit $\dot{\mathbf q}$ | $W$ (LWA) | Foot Jacobian, stacked |
| $\dot{\mathbf J}_i\dot{\mathbf q}$ | 3 | m/s² | $W$ | Foot acceleration at zero $\ddot{\mathbf q}$ |
| $\mathbf p_i$, $\dot{\mathbf p}_i$ | 3 | m, m/s | $W$ | Measured foot position, velocity |
| $\mathbf p_i^*$, $\dot{\mathbf p}_i^*$ | 3 | m, m/s | $W$ | Desired foot position, velocity (FK at $\mathbf q^*$) |
| $\mathbf f_i$, $\mathbf f$ | 3, 12 | N | $W$ | Contact force on foot $i$ (the prompt's $\boldsymbol\lambda_i$), stacked |
| $\mathbf f_i^C = (f_{t_1}, f_{t_2}, f_n)$ | 3 | N | $C_i$ | Contact force in the contact frame |
| $\mathbf R_{WC,i} = [\mathbf t_1\ \mathbf t_2\ \mathbf n]$ | 3×3 | — | $W$ | Contact frame of foot $i$ |
| $\mu$, $\tilde\mu$ | 1 | — | — | Friction coefficient (0.3), pyramid coefficient ($\mu/\sqrt2$ target) |
| $\mathbf D$ | 5×3 | — | $C_i$ | Friction pyramid matrix |
| $\mathbf E_i$ | 3×12 | — | — | Selects foot $i$'s force |
| $c_i$, $N_{\mathrm{st}}$ | — | — | — | Planned contact flag (1 stance), number of stance feet |
| $\boldsymbol\tau$, $\boldsymbol\tau_{\max}$, $\boldsymbol\tau_{\mathrm{ff}}$ | 12 | N·m | joint | Torques, limits (23.7, 23.7, 35.5 per leg), feedforward output |
| $\mathbf z = (\ddot{\mathbf q}, \mathbf f, \boldsymbol\tau)$ | 42 | mixed | — | WBC decision vector |
| $\mathbf A_r$, $\mathbf b_r$, $w_r$ | $m_r$×42, $m_r$, 1 | — | — | Task rows, target, weight |
| $\mathbf A_w$, $\mathbf b_w$ | $n_t$×42, $n_t$ | — | — | Stacked weighted tasks |
| $\mathbf H$, $\mathbf g$ | 42×42, 42 | — | — | QP Hessian, gradient |
| $\mathbf A_{\mathrm{eq}}, \mathbf b_{\mathrm{eq}}$; $\mathbf A_{\mathrm{in}}, \mathbf b_{\mathrm{in}}$ (or $\mathbf D$, $\mathbf f$) | — | — | — | Equality, inequality constraint rows |
| $\mathbf l$, $\mathbf u$ | 42 | — | — | Variable bounds |
| $k_p$, $k_d$ (swing) | 1 | s⁻², s⁻¹ | — | Cartesian swing PD gains (350, 37) |
| $k_p$, $k_d$ (joint) | 1 | N·m/rad, N·m·s/rad | — | Joint PD in execution (0, 5.5 running) |
| $\mathbf a_i^{\mathrm{cmd}}$ | 3 | m/s² | $W$ | Commanded swing-foot acceleration |
| $\ddot{\mathbf q}_b^*$, $\ddot{\mathbf q}_j^*$ | 6, 12 | m/s², rad/s² | $W$, Euler | Desired base and joint accelerations |
| $\Delta t$ | 1 | s | — | WBC tick period (0.005) |
| $\mathbf N_k$, $\mathbf Z_k$ | 42×42, 42×$n_k$ | — | — | Null-space projector, basis (hierarchical) |
| $n_{\mathrm{WSR}}$ | 1 | — | — | qpOASES working-set recalculation limit (20) |

---

## 12. METADATA FOR AGENTS

### Repositories and branches

- `NMPC-WBC-legged-controller`, branch `devel`, GitHub `ArcKnight01` (`git@github.com:ArcKnight01/NMPC-WBC-legged-controller.git`); only checkout: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller` (HEAD at writing: `41ad5cb`).
- `EECE555x_Project_Diagrams`, branch `main`, GitLab `eece5554_rsn_project` (`git@gitlab.com:eece5554_rsn_project/EECE555x_Project_Diagrams.git`); `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams` (HEAD `c89d95e`).
- `traversability`, branch `devel`, GitLab `eece5554_rsn_project` (`git@gitlab.com:eece5554_rsn_project/traversability.git`); `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability`.

### WBC package (stubs)

- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/terrain_aware_legged_wbc/README.md`
- `.../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcConstraints.hpp`
- `.../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcCost.hpp`
- `.../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcQpAssembly.hpp`
- `.../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcNode.hpp`
- `.../terrain_aware_legged_wbc/src/WbcNode.cpp`
- `.../terrain_aware_legged_wbc/pseudocode/WbcConstraints.md`, `WbcCost.md`, `WbcQpAssembly.md`, `wbc_pseudo.md`, `wbc_pseudo.py`

(`...` = `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller`)

### Equation reference (EECE555x_Project_Diagrams)

Root: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/equations_reference/`

- `10_wbc/README.md`, `10_wbc/01_model_evaluation_and_constraints.md`, `10_wbc/02_tasks_and_weighted_qp.md`
- `10_wbc/proposed/01_legubiao_weighted_wbc.md`, `10_wbc/proposed/02_legged_control_wbc.md`
- `10_wbc/alternatives/01_hierarchical_qp.md`, `02_wbic.md`, `03_projected_inverse_dynamics.md`, `04_mpc_forces_plus_leg_jacobian.md`
- `00_foundations/01_notation_and_frames.md`, `02_rigid_body_dynamics.md`, `03_contact_and_friction.md`
- `02_robot_model/03_dynamics_algorithms.md`, `02_robot_model/implementation/02_pinocchio_in_the_running_stack.md` (also `01_forward_kinematics.md`, `02_leg_kinematics_and_inverse_kinematics.md`)
- `09_mpc/01_references_and_observation.md`, `09_mpc/04_mpc_mrt_execution.md`
- `11_execution_interface/README.md`, `11_execution_interface/01_joint_level_control.md`

### Diagrams

- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/high level/components/WBC/wbc.drawio` (and `.svg`)
- `.../high level/components/WBC/subcomponents/Model_Evaluation_and_Constraints/wbc_model_evaluation_and_constraints.drawio`
- `.../high level/components/WBC/subcomponents/Tasks_and_Weighted_QP/wbc_tasks_and_weighted_qp.drawio`
- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/Diagram Description.md` (§2, §3.4, §3.6, §3.7, §4, §6)

### Reference implementations

- legged_control (read-only, commit `a7f381c`): `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/reference/legged_control/legged_wbc/` (`src/WbcBase.cpp`, `src/WeightedWbc.cpp`, `src/HierarchicalWbc.cpp`, `src/HoQp.cpp`, `include/legged_wbc/Task.h`, `HoQp.h`, `test/HoQp_test.cpp`)
- legubiao QRC port: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/` (`src/wbc/`, `src/FSM/StateOCS2.cpp`, `include/ocs2_quadruped_controller/FSM/StateOCS2.h`)
- Go2 parameters: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info` (`torqueLimitsTask`, `frictionConeTask`, `swingLegTask`, `weight`, lines ~209-232), `.../go2_description/config/gazebo.yaml` (`update_rate`, `default_kd`)
- OCS2 policy decode: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/ocs2/ocs2_ros_interfaces/include/ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h` (`readPolicyMsg`)
- Notes on legged_control: `.../docs/references/legged_control/` (`design.md`, `legged_wbc/design.md`, `docs/architecture.md`)

### NMPC repository notes and neighbours

- `.../docs/notes/ocs2-options-underactuated.md`, `.../docs/notes/ros_topics.md`, `.../docs/changelog/changelog.md`
- `.../state_estimation/docs/state_output_review.md`
- `.../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcSolver.hpp`, `MessageConversions.hpp`, `.../terrain_aware_legged_mpc/src/MpcNode.cpp`
- `.../locomotion_reference/include/locomotion_reference/swing_leg_controller/` (`design.md`, `SwingTrajectory.hpp`, `SwingLegController.hpp`, `RobotKinematics.hpp`, `LegKinematics.hpp`), `.../locomotion_reference/src/nodes/SwingLegControllerNode.cpp`, `.../locomotion_reference/src/nodes/FootholdPlanner.cpp`, `.../locomotion_reference/README.md` (`foothold_plan` with normals)
- `.../execution_interface/src/` (torque forwarding, zero on timeout)

### Coding standards and workflow

`/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/docs/coding-standards/`: `code_format.md`, `companion-doc-format.md`, `design-doc-format.md`, `readme-format.md`, `engineering-workflow.md`.

### Companion handoffs in this folder

`mpc_handoff.md`, `locomotion_reference_handoff.md`, `README.md` (written by others).
