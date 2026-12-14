# WBC control-tick design

Phase 1 design at controller `82f3d92` and diagram source `9a72510`. The [engineering review (its open items are in the package handoff)](../docs/terrain_aware_legged_wbc.handoff.md) records the audit and approval gates. The custom WBC has numerical helpers and ROS scaffolding. `WbcNode`'s policy, odometry, joint-state and timer callbacks are empty. MPC publishes `mpc_policy` with the existing flattened-controller converter. The execution relay checks torque array length and finiteness, then sends effort. Its one-shot zero-on-silence watchdog is an existing relay behavior. The supervisor response to a failed control tick remains open.

## WBC-I1 Acquire one coherent tick snapshot

The following interfaces are proposed. Value types in signatures describe the intended contract.

- `decodeWbcPolicy(const ocs2_msgs::msg::MpcFlattenedController & message) -> PolicyDecodeResult`. The policy subscriber uses OCS2 `MRT_ROS_Interface::readPolicyMsg` and feedforward or linear-controller unflattening as the wire reference. Preserve knots, post-event indices, schedule, controller type and payload, reset epoch and sequence. Publish a coherent accepted record to the timer's input buffer only after structural checks. OCS2's MPC/MRT buffering is a library reference.
- `sampleWbcPolicy(const DecodedPolicy & policy, double time) -> PolicySampleResult`. Return nominal $x^*,u^*\in\mathbb R^{24}$ and discrete mode at the accepted command time in ROS seconds. Use decoded OCS2 interpolation and event-side semantics with post-event indices. Confirm exact knot-side behavior against `readPolicyMsg` and the evaluator during replay. Validate mode in $[0,15]$ and preserve it as an integer. $x^*=(\bar h_G^*,p_B^*,\theta_B^*,q_j^*)$ contains mass-normalized linear/angular momentum in m/s and m²/s, then the 18-slot configuration. $u^*=(f^*,\dot q_j^*)$ has four world-odom force-on-robot vectors in N and 12 joint rates in rad/s. Feedback evaluation $u_{ff}+K(x_{meas}-x_{nom})$ is a separate, unwired output with $K$ of shape $24\times24$ in input units per state unit.
- `convertMeasuredState(const nav_msgs::msg::Odometry & odometry, const sensor_msgs::msg::JointState & jointStates, const JointNames & jointNames) -> MeasuredStateResult`. Reorder the 12 joint positions and rates by validated names. Apply verified odometry frame/twist transformations, quaternion-to-ZYX conversion and Euler-rate mapping before stacking $q,v\in\mathbb R^{18}$ as in [WbcModelEvaluation](WbcModelEvaluation.md#coordinate-and-workspace-contract). Preserve source stamps. Existing MPC `MessageConversions` and `CentroidalObservation` supply reference conversions. WBC ownership and the source alignment contract belong at the adapter.
- `computeContactFlagsFromMode(std::size_t mode) -> ContactFlags` is implemented in MPC and proposed as the WBC decode contract with the same semantics. For validated planned mode use bits 3, 2, 1, 0 for FL, FR, RL, RR. Reuse after confirming the shared dependency boundary. The same snapshot flags feed constraints and swing task selection.
- `buildFlatGroundContactFrames() -> std::array<Eigen::Matrix3d, 4>` is the proposed flat-ground geometry provider. Return four dimensionless $R_{WC,i}=I_3$. Terrain mode is an unwired provider contract. A future contact owner would validate and snapshot a per-foot normal at actual touchdown with frame, source, timestamp and quality, then apply approved updates and retire it on loss. A fitted MPC plane and future foothold geometry remain separate. The proposed flat frame supplies geometry only. The friction coefficient and torque bounds require verified configuration inputs.

`WbcNode::controlTimerCallback()` is the proposed caller. It selects a single evaluation time, reads coherent policy and state records, checks clock domain, epoch, ordering and age, then freezes policy, measured state, flags and geometry for the tick. Coherence of odometry and joint times and the allowed skew, age and horizon extrapolation require approval. Invalid, stale or missing inputs return explicit status to supervision before a solve.

## WBC-D1 Finish desired motion

Use [WbcModelEvaluation](WbcModelEvaluation.md) to finish measured and desired models first. [WbcCost](WbcCost.md) preserves the declared signatures and equations for the existing helpers.

- Proposed `computeDesiredLinearMomentumRate(const Eigen::VectorXd & plannedInput, double totalMass, const Eigen::Vector3d & gravity) -> Eigen::Vector3d`. Return $m g_W+\sum_i f_i^*$ in odom N, with mass in kg and gravity in m/s². The current combined helper uses world-down $g_W=(0,0,-9.81)$.
- Proposed `computeDesiredAngularMomentumRate(const Eigen::VectorXd & plannedInput, const std::array<Eigen::Vector3d, 4> & desiredFootPositions, const Eigen::Vector3d & desiredComPosition) -> Eigen::Vector3d`. Sum $(p_i^*-p_G^*)\times f_i^*$ in world axes about the CoM, N·m. Positions are odom m and the four force slots are the first 12 entries of `plannedInput`.
- Implemented `computeDesiredCentroidalMomentumRateFromPlannedContactForces` currently computes both terms together. Its proposed body calls the two extracted operations and returns their linear-then-angular 6-vector. Swing forces should be zero under the MPC constraint. Handling an inconsistent sample remains a contact/policy decision.
- Proposed pure overload contract `computeDesiredJointAcceleration(const JointVector & desiredJointVelocity, const JointVector & previousDesiredJointVelocity, double period) -> JointVector` replaces the existing mutable-reference contract in a later implementation. `JointVector` is a 12-vector. Subtract previous from current rad/s and divide by actual accepted sample interval in seconds to obtain rad/s².
- Proposed node-owned `updateDesiredJointVelocityHistory(DesiredJointVelocityHistory & history, const PolicySample & sample) -> DesiredJointAccelerationResult` owns the previous accepted time, epoch and 12 sampled rates. It calls the pure calculation only with a usable same-epoch pair and finite positive interval. Startup and epoch/time discontinuities invalidate the predecessor. First-sample handling, allowed gaps, event/policy revision continuity and the history commit point remain open. A missing valid derivative exits through supervision before the join. Same-policy derivative and explicit acceleration are unwired alternatives.
- Implemented `computeDesiredBaseAcceleration` consumes the completed physical momentum rate, joint acceleration, $A_G$, $\dot A_G$ and $v^*$. Its existing base-block expression returns six desired chart accelerations in m/s² then rad/s². A direct momentum-rate task remains an unwired alternative.

## WBC-Q1 Compose, solve and validate

Proposed `runWbc(const WbcTickInputs & inputs, WbcModelWorkspaces & workspaces, DesiredJointVelocityHistory & history) -> WbcTickResult` is the mathematical tick boundary called by the timer. The node owns the workspaces and history and loans them to the tick. `WbcTickInputs` freezes sample metadata, $q,v,x^*,u^*$, planned mode, contact frames, friction, torque limits and task settings. Missing or rejected prerequisites return a diagnostic, with no torque value.

1. Call `computeMeasuredModelTerms`. Finish desired reconstruction and desired model evaluation, then finish both desired momentum and history branches. Join their outputs to compute desired base acceleration.
2. Proposed `buildWbcConstraints(const MeasuredModelTerms & measured, const ContactFlags & contactFlags, const std::array<Eigen::Matrix3d, 4> & contactFrames, double frictionCoefficient, const JointVector & torqueLimits) -> WbcConstraintsResult`. Call the three equality builders, the inner pyramid builder and the stance friction builder, and the independent torque bound builder. Return 30 equality rows, $5N_{st}$ friction rows and two 42-slot bound vectors in separate fields. See [WbcConstraints](WbcConstraints.md).
3. Proposed `buildWbcCost(const MeasuredModelTerms & measured, const DesiredModelTerms & desired, const BaseAcceleration & desiredBaseAcceleration, const Eigen::VectorXd & plannedInput, const ContactFlags & contactFlags, const WbcTaskSettings & settings) -> std::vector<Task>`. `BaseAcceleration` is a six-vector in chart units. Build the base task, compute Cartesian PD acceleration for each swing foot from measured/desired foot motion, build swing rows with measured Jacobian and drift, and build force rows from the 12 planned force slots. Weight each task once. Return $6+3(4-N_{st})+12$ weighted rows and their targets. See [WbcCost](WbcCost.md).
4. Proposed `buildWeightedQp(const std::vector<Task> & weightedTasks, const WbcConstraintsResult & constraints) -> WeightedQp`. Join the weighted tasks, equality/friction rows and distinct variable bounds. Stack weighted rows, compute Gram Hessian and linear term, and build two-sided row bounds. `WeightedQp` holds $H,g,A,l_A,u_A,l,u$ with 42 decision columns. See [WbcQpAssembly](WbcQpAssembly.md).
5. Invoke `solveWeightedQp` with both bound sets. Validate init and primal retrieval separately, finite decision values, per-block equality residuals and each finite bound side. Recheck sample age, deadline, mode and joint order before extraction. Return a specific outcome for unavailable/invalid estimate, stale policy, derivative unavailable, unexpected contact, solver failure or infeasibility, failed primal retrieval/residual, or deadline. The supervisor owns the resulting response.
6. On acceptance, call `getFeedforwardTorque` and return the 12 joint torques in N·m with the tick metadata. `WbcNode::controlTimerCallback()` is the proposed owner of authorization and dispatch. The execution contract must establish joint order and final effort, including downstream feedback and clamping if a hybrid path is later selected.

## Runtime decisions awaiting approval

| Review | Settled design | Open boundary |
|---|---|---|
| R04 | Planned schedule supplies the proposed flags | Measured contact arbitration, consistency and early/late/lost contact |
| R07 | Inner pyramid helper already exists | Reference parity experiment and selection for runtime |
| R09 | Independent variable bounds | Actuator limits/order/envelope and total effort |
| R10 | MPC producer and OCS2 wire reference | Common clock, accepted ages and skew, horizon/event and epoch/sequence acceptance |
| R12 | Configuration-only map precedes velocity-dependent terms | Actual model/chart and conditioned solution acceptance |
| R14 | Pure difference with separate history owner | Startup/reset continuity, valid interval and commit policy |
| R15 | Feedforward base acceleration | Whether to add feedback, frame-consistent errors and gains |
| R17 | Optimized-state foot motion is the proposed target | Target ownership approval and touchdown validation |
| R19 | Cost weights use one square-root scaling | Runtime weights/gains and any naming change |
| R21 | Gram Hessian | Conditioning diagnostics, solver strategy and numerical regularization |
| R24 | Two solver statuses and full primal checks | Physical tolerances and acceptance/deadline policy |
| R25 | Existing array relay | Torque-only versus hybrid, downstream feedback/clipping |
| R26 | Rejected tick returns to supervision | Response per failure, deadline or contact transition |

Stance stabilization would add a stance anchor and velocity correction to zero-acceleration rows. Swing acceleration feedforward would add desired Cartesian foot acceleration to the PD command. A direct momentum-rate task would use measured $A_G a+\dot A_G v$ against the planned physical rate. A reduced formulation would keep $y=(a,f)\in\mathbb R^{30}$, retain the six base dynamics equations and substitute torque recovered from the 12 joint equations into every torque bound and cost. Hierarchical QP would preserve higher-priority optima within tolerances. These paths and additional posture/limit soft tasks remain unwired. See [10.01](../../../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md) and [10.02](../../../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md).

## Fall-audit selections (2026-12-06)

[`docs/notes/custom_stack_fall_audit_2026-12-06.md`](../../docs/notes/custom_stack_fall_audit_2026-12-06.md) gives the evidence. These are startup selections of `WbcNode`, and the earlier behaviour stays the default until review:
- `contact_switch_handling: strict | continuous` (F3; R14, R26);
- `control_clock: steady | ros` (F4; R10);
- `friction_pyramid: inner | outer` (F6; R07; [WbcConstraints](WbcConstraints.md#8-build-the-outer-friction-pyramid-matrix), block 8).

The `legged_controller_bringup` profile `sim_blind_robust` turns them on. Notation: $k(t) = \#\{\, e \in \mathcal E : e \le t \,\}$ is the phase index of time $t$ in the policy's event times $\mathcal E$.

### F3.1 Decide whether the previous sample gives a usable difference

<a id="isdesiredjointvelocitypairusable-pseudocode"></a>

[contract:wbc-joint-rate-history](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-joint-rate-history) · [`wbc_desired_motion` / `history`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-isdesiredjointvelocitypairusable) · [`terrain_aware_legged_wbc::isDesiredJointVelocityPairUsable()`](../src/WbcTick.cpp#L45) · Exact · live strict and continuous profiles.


$$
u = h_{\mathrm{prev}} \;\wedge\; t - t_{\mathrm{prev}} \le \Delta t_{\max} \;\wedge\; \sigma = \sigma_{\mathrm{prev}} \;\wedge\; k(t) = k(t_{\mathrm{prev}})
$$

- Inputs: $h_{\mathrm{prev}}$, whether a previous sample exists; $t_{\mathrm{prev}}, t$ (s), the previous and current evaluation times; $\sigma_{\mathrm{prev}}, \sigma$, their planned modes; $\mathcal E$ (s), event times; $\Delta t_{\max}$ (s), the largest interval accepted.
- Outputs: $u$, whether the backward difference of the two samples is a valid $\ddot{\mathbf q}_j^*$.

```cpp
bool isDesiredJointVelocityPairUsable( const DesiredJointVelocityHistory & previous,
                                       double                              time,
                                       size_t                              mode,
                                       const std::vector<double> &         eventTimes,
                                       double                              maximumInterval )
{


    // pseudo-code:
    // usable = previous exists and t - t_prev <= dt_max and mode = mode_prev and k( t ) = k( t_prev )
    // k( t ) = number of event times <= t
}
```

This is the condition the strict history already applied inline, extracted so that both selections share it.

### F3.2 Update the joint-rate history and select the desired joint acceleration

<a id="updatedesiredjointvelocityhistory-pseudocode"></a>

[contract:wbc-joint-rate-history](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-joint-rate-history) · [`wbc_desired_motion` / `history`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-updatedesiredjointvelocityhistory) · [`terrain_aware_legged_wbc::updateDesiredJointVelocityHistory()`](../src/WbcTick.cpp#L66) · Exact · live strict and continuous profiles.


$$
\ddot{\mathbf q}_j^* =
\begin{cases}
\text{rejected} & t < t_{\mathrm{prev}}, \text{ or } t = t_{\mathrm{prev}} \text{ under strict} \\[0.5ex]
\ddot{\mathbf q}_j^*(t_{\mathrm{prev}}) & t = t_{\mathrm{prev}} \text{ under continuous (repeated stamp)} \\[0.5ex]
\dfrac{\dot{\mathbf q}_j^*(t) - \dot{\mathbf q}_j^*(t_{\mathrm{prev}})}{t - t_{\mathrm{prev}}} & u \text{ (F3.1)} \\[1.5ex]
\text{rejected (strict)} \;/\; \mathbf 0 \text{ (continuous)} & \text{otherwise}
\end{cases}
$$

- Inputs: the history $( h_{\mathrm{prev}}, t_{\mathrm{prev}}, \sigma_{\mathrm{prev}}, \dot{\mathbf q}_j^*(t_{\mathrm{prev}}), \ddot{\mathbf q}_j^*(t_{\mathrm{prev}}) )$; the sample at $t$, mode $\sigma$ and $\dot{\mathbf q}_j^*(t) \in \mathbb R^{12}$ (rad/s); $\mathcal E$; $\Delta t_{\max}$; the selection.
- Outputs: $\ddot{\mathbf q}_j^* \in \mathbb R^{12}$ (rad/s²), or the reason it is unavailable; the history, advanced to $t$.

```cpp
DesiredJointAccelerationResult updateDesiredJointVelocityHistory( DesiredJointVelocityHistory & history,
                                                                  double                        time,
                                                                  const NominalSample &         sample,
                                                                  const std::vector<double> &   eventTimes,
                                                                  double                        maximumInterval,
                                                                  bool                          isContinuousAcrossSwitches )
{


    // pseudo-code:
    // if t < t_prev, or t = t_prev under strict:  reject "Repeated or regressed derivative time" ( history unchanged )
    // if t = t_prev ( continuous ):               return qddot_j*( t_prev )
    // previous = history ;  history = ( t, mode, qdot_j*( t ), 0 )
    // if isDesiredJointVelocityPairUsable( previous, t, mode, E, dt_max ):
    //     qddot_j* = computeDesiredJointAcceleration( qdot_j*( t ), qdot_j*( t_prev ), t - t_prev ) ;  keep it in the history
    // else strict: reject "Derivative history primed; no usable predecessor" ;  continuous: qddot_j* = 0
}
```

legubiao's `WbcBase` differences the planned joint rates on every update, across contact events too. Here $\mathbf 0$ replaces a difference that would mix two phases.

### F3.3 Admit an accepted solution for dispatch

$$
\mathrm{dispatch} = \mathrm{fresh}(t_{\mathrm{policy}}, t_d) \wedge \mathrm{fresh}(t, t_d) \wedge t_d \le t_{\mathrm{horizon}} \wedge \Delta t_{\mathrm{compute}} \le T_{\mathrm{deadline}} \wedge \big( \text{continuous} \vee k(t) = k(t_d) \big)
$$

- Inputs: $t$ (s), the sample time; $t_d$ (s), the dispatch time; $t_{\mathrm{policy}}$ (s), the policy's origin; $t_{\mathrm{horizon}}$ (s), its last knot; $\Delta t_{\mathrm{compute}}$ (s), the tick's steady-clock duration; $T_{\mathrm{deadline}}$ (s), `control_deadline`.
- Outputs: whether the torque is published.

The condition stays inline in `WbcNode::controlTimerCallback` (the dispatch gate), with the phase term skipped under `continuous`. The existing strict check counts events strictly before each time (`lower_bound`), while F3.1 counts events up to and including it (`upper_bound`); the two differ only for a time exactly on an event; [R4](#r4-one-phase-convention-in-the-dispatch-gate) makes the gate use `upper_bound` too. The measured-state bracket ([WBC-I1](#wbc-i1-acquire-one-coherent-tick-snapshot)) likewise interpolates across a contact switch under `continuous`: `convertMeasuredState` receives an empty schedule, because odometry and joint states are continuous through a touchdown.

### F4 Tick the WBC on the selected clock

$$
t_{n+1} = t_n + \frac{1}{f_{\mathrm{control}}} \quad \text{on the steady clock (steady) or the node clock (ros)}
$$

- Inputs: $f_{\mathrm{control}}$ (Hz), `control_rate`; the selection.
- Outputs: the control timer.

This is a startup selection in the `WbcNode` constructor, not a function: `create_wall_timer` (steady) or `rclcpp::create_timer` with the node clock (ros). With `use_sim_time` the node clock follows `/clock`, so a stalled simulation stalls the timer instead of re-ticking on unchanged stamps. legubiao's controller runs inside ros2_control on simulated time in the same way.

### R1 Respond to a rejected tick

Reference: missing in the index (contract; audit item R26). Source: `WbcNode::controlTimerCallback`, `WbcNode::dispatchControlTick`, `WbcNode::isLastTorqueResendable`.

$$
\text{send } \tau_{\mathrm{last}}, \dot q^*_{j,\mathrm{last}} \text{ again} \iff \text{resend\_last} \wedge h_{\mathrm{last}} \wedge t_{\mathrm{now}} - t_{\mathrm{last}} \le T_{\mathrm{state}}
$$

- Inputs: $t_{\mathrm{now}}$ (s), node clock at the tick; $t_{\mathrm{last}}$ (s), the sample time of the last dispatched torque; $h_{\mathrm{last}}$, whether one exists; $T_{\mathrm{state}}$ (s), `state_max_age` (commissioning).
- Outputs: on a rejected tick, the last torque and joint-rate reference again, or nothing (`hold`).

```cpp
bool isLastTorqueResendable( bool hasLastTorque, double now, double lastTime, double maximumAge )
{


    // pseudo-code:
    // return hasLastTorque and now - lastTime <= maximumAge
}
```

Selection `rejected_tick_response: hold | resend_last` (default `hold`, the earlier behaviour: send nothing and let the effort controller keep the last torque until the execution_interface watchdog). `resend_last` re-publishes the same torque, which also refreshes the watchdog, but only while it is no older than `state_max_age`; after that the tick sends nothing and the watchdog acts as before. The timer callback is split into `dispatchControlTick() -> bool` (the earlier body, `true` when a torque was published) and the response.

### R2 Regularise the qpOASES problem

Reference: missing in the index (solver option; audit item R21). Source: `solveWeightedQp` (WbcQpAssembly).

$$
H_{\mathrm{solved}} = H + \epsilon_{\mathrm{qpOASES}} I \quad \text{only when qpOASES detects a singular reduced Hessian (enableRegularisation)}
$$

- Inputs: the selection `qp_regularisation: none | qpoases` (YAML would read off/on as booleans).
- Outputs: the qpOASES option `enableRegularisation`.

`solveWeightedQp` gains `bool isRegularised`, passed from `WbcTickParameters::isQpRegularised`. qpOASES picks $\epsilon$ itself (its `epsRegularisation`), so no new value is introduced. `none` keeps the earlier behaviour.

### R3 Accept a repeated joint-state stamp as a replacement

Reference: missing in the index (record-buffer contract). Source: `updateRecordBuffer` (WbcSampling.hpp).

$$
\text{buffer} \leftarrow \begin{cases} \text{buffer with its last record replaced by } r & t_r = t_{\mathrm{last}} \text{ and replace} \\ \text{reject} & t_r < t_{\mathrm{last}}, \text{ or } t_r = t_{\mathrm{last}} \text{ and reject} \\ \text{buffer} + r & t_r > t_{\mathrm{last}} \end{cases}
$$

- Inputs: record $r$ with stamp $t_r$; the selection.
- Outputs: the updated buffer, or the rejection "Non-increasing source stamp".

`updateRecordBuffer` gains `bool isEqualStampReplaced`. WbcNode passes `joint_state_duplicate_stamps == replace` for joint states and `false` for every other buffer. About 16 % of the simulated joint states repeat the previous stamp with newer data; `reject` (default) drops them, as before.

### R4 One phase convention in the dispatch gate

Reference: related: F3.1 notation $k(t)$. Source: `WbcNode::dispatchControlTick` (dispatch gate).

$$
k(t) = \#\{\, e \in \mathcal E : e \le t \,\} \quad \text{(upper bound), in both the derivative history and the dispatch gate}
$$

The strict dispatch gate counted events strictly before a time (`lower_bound`); it now uses `upper_bound`, as F3.1 does. The two differ only when the sample or the dispatch time falls exactly on an event, so the check is unchanged everywhere else. Under `continuous` the term is skipped.

## Implementation status (2026-12-06, controller devel `ba027bf` + uncommitted completion)

The tick is now wired in source and builds; it has not been run, replayed or tested. Each proposed operation above has a definition and a caller, under the names below. Where the implemented signature differs from the proposed contract, the proposed name was kept and the difference is recorded here instead of renaming either side.

| Proposed contract | Implemented (file) | Difference to resolve |
|---|---|---|
| `decodeWbcPolicy(message) -> PolicyDecodeResult` | `ocs2::PrimalSolution decodeWbcPolicy(const MpcFlattenedController &)` (WbcSampling) | Throws a reason instead of returning a result type |
| `sampleWbcPolicy(const DecodedPolicy &, double) -> PolicySampleResult` | `NominalSample sampleWbcPolicy(const ocs2::PrimalSolution &, double)` (WbcSampling) | Same; `NominalSample` = $x^*,u^*$, mode |
| `convertMeasuredState(odometry, jointStates, jointNames) -> MeasuredStateResult` | `RigidBodyState convertMeasuredState(base buffer, joint buffer, time, maximumGap, modeSchedule)` (WbcSampling); messages are converted on arrival by `convertMeasuredBase` and `convertJointStateMessageToJointVectors` | Takes stamped buffers so it can interpolate between bounding samples (SLERP for orientation) without crossing a mode event |
| `buildFlatGroundContactFrames()` | `ControlState::contactFrames(time, flags)` (WbcNode) | One provider for both `contact_geometry` selections: `world_up` returns $I_3$; `terrain` freezes the elevation normal at the measured touchdown |
| `updateDesiredJointVelocityHistory(history, sample)` | Inline in `controlTimerCallback` (history advances on every admitted sample) and `runWbc` (pair check) | Not extracted as a function |
| `runWbc(WbcTickInputs, WbcModelWorkspaces &, history &) -> WbcTickResult` | `ControlState::runWbc(time, body, sample, previous) -> JointVector` (WbcNode) | Rejections are thrown with a reason; the timer publishes the reason with tick, writer, epoch and sequence on `~/status` and dispatches nothing |
| WBC `computeCentroidalMomentumMatrix(Model, Data, qStar)` | MPC `computeCentroidalMomentumMatrix(ocs2::PinocchioInterface &, q)` reused | Configuration-only; WBC-local overload not added |
| `computeFootJacobian(const Model &, const Data &, ...)`, `computeFootJacobianRateTimesVelocity(..., const Data &, ...)` | take `pinocchio::Data &` | Pinocchio's getters require mutable data |
| `isQpSolutionValid(result, rows, bounds, QpAcceptanceTolerances)` | `(result, rows, bounds, const Eigen::VectorXd & rowTolerance)` | One tolerance per row, filled per physical block by `runWbc` |

`computeDesiredJointAcceleration` is now the pure contract (`const` previous rate) and rejects a nonpositive interval; [WbcCost](WbcCost.md) still documents the earlier mutating form.

**Startup.** `launch/wbc.launch.py` loads `config/wbc.yaml` (values with a cited source: frames, joint order, 200 Hz rate, contact age 0.05 s, terrain timeout 2.0 s, nWSR 20; friction 0.3 and swing gains 350/37 default from `task.info`) and then `config/wbc_commissioning.yaml`. The commissioning file holds every value with no verified source (ages, skew, deadline, conditioning floor, reconstruction and QP residual tolerances, the three task weights) as `.nan`; the node lists every missing one and refuses to start. Nothing in the existing launch scripts starts the WBC. The only actuator path is `ctrl_msgs/joint_effort_command` to `execution_interface`.

## `terrain_aware_legged_wbc::convertMeasuredBase()`

<a id="convertmeasuredbase-pseudocode"></a>

[contract:wbc-base-measurement](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-base-measurement) · [`wbc_system` / `snapshot`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertmeasuredbase) · [`terrain_aware_legged_wbc::convertMeasuredBase()`](../src/WbcSampling.cpp#L31) · Exact · live custom path.

Validate incoming pose and twist, preserve the stamp, and rotate both body-frame velocities to world coordinates.

## `terrain_aware_legged_wbc::convertMeasuredState()`

<a id="convertmeasuredstate-pseudocode"></a>

[contract:wbc-measured-state-sampling](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-measured-state-sampling) · [`wbc_system` / `snapshot`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertmeasuredstate) · [`terrain_aware_legged_wbc::convertMeasuredState()`](../src/WbcSampling.cpp#L72) · Exact · live custom path.

Bracket base and joint records separately at the evaluation time. Interpolate orientation on the quaternion sphere and other state components linearly, then assemble the rigid-body state in controller order.

## `terrain_aware_legged_wbc::decodeWbcPolicy()`

<a id="decodewbcpolicy-pseudocode"></a>

[contract:wbc-policy-admission](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-policy-admission) · [`wbc_system` / `snapshot`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-decodewbcpolicy) · [`terrain_aware_legged_wbc::decodeWbcPolicy()`](../src/WbcSampling.cpp#L115) · Exact · live custom path.

Decode the OCS2 wire message and validate the Go2 layout, knot times, modes and state/input dimensions. Match duplicate knot markers, post-event indices and in-horizon events.

## `terrain_aware_legged_wbc::sampleWbcPolicy()`

<a id="samplewbcpolicy-pseudocode"></a>

[contract:wbc-policy-sampling](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-policy-sampling) · [`wbc_system` / `snapshot`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-samplewbcpolicy) · [`terrain_aware_legged_wbc::sampleWbcPolicy()`](../src/WbcSampling.cpp#L174) · Exact · live custom path.

Reject a nonfinite or out-of-horizon sample time and an initial knot on an event. Interpolate the nominal state and input and sample the discrete mode using the policy timing convention.

## `terrain_aware_legged_wbc::buildFlatGroundContactFrames()`

<a id="buildflatgroundcontactframes-pseudocode"></a>

[contract:wbc-flat-contact-frames](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-flat-contact-frames) · [`wbc_con` · proposed contact-frame branch before friction assembly](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildflatgroundcontactframes) · [`terrain_aware_legged_wbc::buildFlatGroundContactFrames()`](../src/WbcTick.cpp#L31) · Exact · live custom path.

Return four identity matrices for the flat-ground contact-frame variant.

## `terrain_aware_legged_wbc::WbcNode::buildTerrainContactFrames()`

<a id="buildterraincontactframes-pseudocode"></a>

[contract:wbc-terrain-contact-frames](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-terrain-contact-frames) · [`wbc_con` · proposed terrain contact-frame alternative before friction assembly](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildterraincontactframes) · [`terrain_aware_legged_wbc::WbcNode::buildTerrainContactFrames()`](../src/WbcNode.cpp#L511) · Exact · live selectable terrain-frame path.

Retire frozen frames on lift-off or a changed touchdown. For planned stance, require observed touchdown and select a fresh map at or before touchdown. Query the normal at the foot reconstructed at touchdown and freeze the validated frame. **Fallback (added 2026-12-09, hand-off torque dropout).** With `contact_frame_fallback: world_up` (default), a planned stance leg whose measured contact is missing, stale or in swing, or whose touchdown map or normal is unavailable, gets the flat-ground frame $\mathbf R_{WC,i} = \mathbf I$ ([contract:wbc-flat-contact-frames](#contract:wbc-flat-contact-frames)) for that tick, and the reason is published on the status topic; the tick is solved. `reject` keeps the earlier rule: the whole tick is rejected. A rejected tick dispatches no torque, and rejections lasting the execution interface's `command_timeout` (0.1 s) zero all twelve torques: in run `go2_goal_navigation_custom_planner_20261209_184325` all nine torque gaps (56-122 ms) around the hand-off and the trot onset were such rejections (planned stance against measured swing, and stale measured contact), and the robot fell at the third zero-torque command. The fallback only changes the friction-cone orientation of the affected legs for those ticks; the flat-ground variant already ran with the same disagreements and never rejected.

## `terrain_aware_legged_wbc::computeDesiredBaseVelocity()`

<a id="computedesiredbasevelocity-pseudocode"></a>

[contract:wbc-desired-base-velocity](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-desired-base-velocity) · [`wbc_model` · proposed base-rate substep within `dvel`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredbasevelocity) · [`terrain_aware_legged_wbc::computeDesiredBaseVelocity()`](../src/WbcCost.cpp#L38) · Exact · live custom path.

Evaluate $A_b^{-1}(m\bar h^*-A_j\dot q_j^*)$ for the supplied configuration map.

## `terrain_aware_legged_wbc::computeCentroidalMomentumMatrixRate()`

<a id="computecentroidalmomentummatrixrate-pseudocode"></a>

[contract:wbc-desired-map-rate](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-desired-map-rate) · [`wbc_model` · proposed map-rate substep within `dmt`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computecentroidalmomentummatrixrate) · [`terrain_aware_legged_wbc::computeCentroidalMomentumMatrixRate()`](../src/WbcCost.cpp#L57) · Exact · live custom path.

Use $[A_G(q+hv)-A_G(q-hv)]/(2h)$ in the model chart. Reevaluate $A_G(q)$ to restore the workspace.

## `terrain_aware_legged_wbc::computeCenterOfMass()`

<a id="computecenterofmass-pseudocode"></a>

[contract:wbc-desired-centre-of-mass](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-desired-centre-of-mass) · [`wbc_model` · proposed center-of-mass substep within `dmt`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computecenterofmass) · [`terrain_aware_legged_wbc::computeCenterOfMass()`](../src/WbcCost.cpp#L82) · Exact · live custom path.

Evaluate the model center of mass at the supplied desired configuration.

## `terrain_aware_legged_wbc::computeDesiredLinearMomentumRate()`

<a id="computedesiredlinearmomentumrate-pseudocode"></a>

[contract:wbc-linear-momentum-rate](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-linear-momentum-rate) · [`wbc_desired_motion` / `lin`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredlinearmomentumrate) · [`terrain_aware_legged_wbc::computeDesiredLinearMomentumRate()`](../src/WbcCost.cpp#L164) · Exact · live custom path.

In world coordinates, add $m g_W$ to the sum of the four planned force vectors.

## `terrain_aware_legged_wbc::computeDesiredAngularMomentumRate()`

<a id="computedesiredangularmomentumrate-pseudocode"></a>

[contract:wbc-angular-momentum-rate](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-angular-momentum-rate) · [`wbc_desired_motion` / `ang`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredangularmomentumrate) · [`terrain_aware_legged_wbc::computeDesiredAngularMomentumRate()`](../src/WbcCost.cpp#L187) · Exact · live custom path.

Accumulate $(p_i^*-p_G^*)\times f_i^*$ for each planned force about the desired center of mass.

## `terrain_aware_legged_wbc::packQpRowTolerances()`

<a id="packqprowtolerances-pseudocode"></a>

[contract:wbc-row-tolerances](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-row-tolerances) · [`wbc_qp` · proposed before primal validation `val`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-packqprowtolerances) · [`terrain_aware_legged_wbc::packQpRowTolerances()`](../src/WbcTick.cpp#L125) · Exact · live custom path.

Pack tolerances in dynamics, planned stance, planned swing and stance-friction row order.

## `terrain_aware_legged_wbc::runWbc()`

<a id="runwbc-pseudocode"></a>

[contract:wbc-tick-solve](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-tick-solve) · [`wbc_qp` / `val`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-runwbc) · [`terrain_aware_legged_wbc::runWbc()`](../src/WbcTick.cpp#L152) · Exact · live custom path.

Evaluate measured and desired terms, assemble constraints and tasks, solve with the configured working-set budget, and return feedforward torque only for an accepted primal.

## `terrain_aware_legged_wbc::WbcNode::controlTimerCallback()`

<a id="controltimercallback-wbcnode-pseudocode"></a>

[contract:wbc-tick-dispatch](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-tick-dispatch) · [`wbc_system` / `dispatch`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-controltimercallback-wbcnode) · [`terrain_aware_legged_wbc::WbcNode::controlTimerCallback()`](../src/WbcNode.cpp#L663) · Exact · live custom path.

Reset buffers on clock regression, admit a fresh policy and coherent measured state, select evaluation time and contact frames, and run the tick. Apply the time, phase and deadline dispatch gates before publishing effort. The optional feedback evaluation is diagnostic.


## CuPy contact admission and paired dispatch

For each fresh measured stance record, attempt to freeze terrain geometry even when the plan still marks that foot as swing. Use the newest causal raw map at the observed touchdown. For a foot already in measured stance with no observed touchdown, use causal map and kinematics at the evaluation time while keeping its unknown touchdown identity. Retire the cached frame on measured lift-off or a new touchdown identity. Collect failures across legs and reject the tick if any planned stance leg lacks valid support.

Dispatch effort and the corresponding joint-rate reference in one JointEffortCommand. Retry only within the same policy sequence and contact interval, with fresh policy and a nonnegative, bounded age.
