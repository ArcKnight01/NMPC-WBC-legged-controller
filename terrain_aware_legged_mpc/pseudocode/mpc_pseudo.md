# Go2 MPC pseudocode

**Status:** Proposed, not fully fleshed out. This is a design draft, not executable code. Keep the first pass close to the math; choose the implementation language separately.

## 1. Set up the optimal control problem once

- Load the shared Go2 model and confirm joint order, foot order and frame conventions.
- Load configuration: horizon settings, state weights `Q`, input weights `R`, joint limits and the assumed friction coefficient. A surface normal describes orientation, not grip.
- Define **prediction dynamics**: given a candidate centroidal state and control input, compute the state derivative. Over each horizon interval, the solver integrates this model and enforces consistency between consecutive candidate states. Contact forces change momentum; joint velocities change joint angles. The model uses momentum, posture and joint velocities to recover base motion. It does not generate the tracking reference.
- Define **tracking cost**: compare candidate state and input to the desired state and nominal input at the same horizon time. Square and weight the residuals via `Q` and `R`, then accumulate across the horizon. Start with base-position tracking; add other state residuals when needed. An optional terminal weight is a separate decision.
- Define **constraints**: use the planned mode to select active constraints. Start with zero swing-foot force, stationary stance feet, joint position and joint speed limits, and friction/unilateral force limits on stance feet. Compute the friction cone using the contact normal and configured coefficient; do not clamp the solver output afterward. Start on flat ground; document which constraints are hard versus soft. The running baseline's soft friction penalty is not a hard cone.
- Build the OCS2 problem with those dynamics, costs and constraints. Local C++ examples expose `LeggedRobotInterface::getOptimalControlProblem()` and construct `ocs2::SqpMpc` from a problem, initializer and solver settings. Use the example as a reference, not a requirement to reuse the whole interface. TODO: trace how our reference manager and initializer attach before wiring the solver.

## 2. Update the observation and references for each solve

### Build the observation: what is happening now?

1. Assemble a time-aligned estimated rigid-body snapshot: base pose and twist, joint angles and joint velocities. That is 36 scalars in the baseline's six-coordinate base-pose convention, not a requirement for the estimator's message encoding.
2. Use a continuous, gravity-aligned local frame such as `odom`. Transform map-frame goals upstream. Apply the frame and ordering rules for each quantity, rather than rotating every field indiscriminately.
3. Use the robot model to convert the measured snapshot into the 24-element MPC state: normalized centroidal momentum (6), base pose (6), joint angles (12). Measured velocities help compute momentum; do not copy them into additional state slots.
4. Pack the four measured contact flags into the **current measured mode** in the expected leg order. Keep raw measured loads upstream unless a separate feature needs them.
5. Fill `SystemObservation` with time, state and measured mode. If using its input field, record the last evaluated policy input, with explicit initialization before the first policy. This is not measured force, the nominal input reference, or the new solution.

### Build references: where do we want the robot to go?

1. Generate a time-stamped **base-link** reference from the commanded Twist, measured starting pose and horizon times. For straight constant-speed motion, integrate velocity over time. This is desired motion, not a predicted rollout or a target for every joint.
2. Read the **planned contact schedule** from the gait scheduler. Adapt footholds and swing paths into the OCS2 reference format here, alongside other reference data. The reference adapter is not part of the prediction model. Planned contact normals can accompany footholds if the constraint uses them.
3. Build the **nominal input reference** for the tracking cost. For the flat-ground starting case, use zero nominal joint speeds and share upward support force among the scheduled stance feet, with zero contact force on swing feet. This is a preference, not the force the solver must choose.

## 3. Solve and hand off the policy

1. Supply the observation and references to OCS2 and advance the solve. The solver optimizes candidate inputs across the horizon: 12 contact-force components plus 12 joint velocities per sample. In multiple shooting it also optimizes candidate states at the knots, subject to the prediction constraints.
2. Buffer the resulting policy. On the faster control tick, MRT adopts the latest complete policy and evaluates it at the current time and measured MPC state.
3. Hand WBC the evaluated desired state, desired input and planned contact mode. WBC gets its measured rigid-body state separately; MPC does not output motor torques.

## First checks before implementing

- At 0.2 m/s straight ahead for 1 s, the base reference ends about 0.2 m ahead of the starting pose.
- An early touchdown can change the measured mode without changing the planned schedule. Verify the two do not share one source.
- In a simple standing case with four symmetric stance feet, the nominal upward components sum to the robot's weight. Treat this as a reference check, not a substitute for dynamics or feasibility.
- Confirm exact vector indexing, orientation convention and frames in the selected OCS2 adapter before coding. Keep this draft in Markdown; decide between C++ integration and Python math prototypes later.

## `terrain_aware_legged_mpc::MpcNode::mpcUpdate()`

<a id="mpcupdate-pseudocode"></a>

[contract:mpc-node-tick](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-node-tick) · [`mpc_terr` / `sel`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-mpcupdate) · [`terrain_aware_legged_mpc::MpcNode::mpcUpdate()`](../src/MpcNode.cpp#L853) · Exact · live solver caller.

Check the current input snapshot and assemble the estimated observation and selected references. Submit the observation and reference data to the solver. Publish an optimized policy only when the solve produces a new policy.

A timer calls `mpcUpdate` every $1/f_{\text{MPC}}$ (`update_rate`). Selection `mpc_clock: steady | ros` (default `steady`, the earlier wall timer) sets the clock of that period, as the WBC's `control_clock`. With `ros` and `use_sim_time` the period is in simulated seconds, so the number of solve opportunities per simulated second, $f_{\text{MPC}}$, no longer depends on the real-time factor $\text{RTF}=\Delta t_{\text{sim}}/\Delta t_{\text{wall}}$. With `steady` it is $f_{\text{MPC}}/\text{RTF}$. A solve slower than the period runs back to back in both cases, and the timer only bounds the rate from above.

Receive all six `cmd_vel` components and check finiteness of the three used by the planar reference. The stale-command zero policy clears both three-vectors. Pass the full command to `buildMpcReferences`, where the current trajectory projects it (`eq:mpc-twist-planar-projection`).

Subscribe to the preview map in map-based foothold mode when `terrain_preview.enabled` is true. On arrival, clear the old snapshot, retain only the elevation layer in the odometry frame, and store the source stamp. Pass its snapshot and the nominal stance envelope and map height bias to reference assembly during normal locomotion when the map passes the existing terrain age check. The first reference knot comes from the support plane. Later knots can receive bounded height and attitude corrections (`eq:mpc-terrain-preview-footprint`, `eq:mpc-terrain-preview-correction`). Keep the original plane for swing and contact geometry.

Only the odometry, joint-state, command and schedule checks reject a tick. A foothold plan (`terrain_source: foothold_plan`, T2) degrades the terrain reference instead, because a skipped solve lets the WBC's policy expire and the robot falls:

- Plan rejected (wrong frame, stale plan or map, other gait session or revision, or none received yet): this tick has no footholds and uses the measured-stance-feet plane (T1). The node logs a throttled warning.
- Leg touchdown not matched (no touchdown on a planned swing, planner flat-ground fallback, nonfinite position, phase id not in the schedule, not a swing-to-stance event, event time mismatch, touchdown already passed): only that foothold is marked invalid. Its swing ends at the leg's last support height, its support point stays $\mathbf p_{\mathrm{sup},i}$ and it has no XY touchdown target. One throttled warning lists every unusable leg and its reason.
- A planned-stance leg without a touchdown is marked invalid without a warning, as before.

Where the foothold heights come from is `foothold_height_source`. With `map` (default), the accepted footholds keep the plan's heights and move into the estimator's height reference (`foothold_height_bias_correction`, default true; [ReferenceManager.md block 4g](ReferenceManager.md#footholdheightbias-pseudocode)). The estimator's z drifts against the map, so raw map heights mixed with estimator stance heights flip the plane and the swing heights at every pair swap, which shows up as a base bounce at the step rate. The bias $b$ is the low-passed mean of (estimated stance-foot height minus the recorded map height of the touchdown it stands on). It is added to a copy of every valid foothold, logged at INFO when it moves more than 1 cm (at most every 2 s), and reset with a new gait session.

With `stance_feet`, the plan gives only where to step: acceptance, the per-leg fallback, touchdown times, xy targets and normals stay as above, but the plane is the T1 plane through the measured stance feet and every valid foothold's height is that plane's height at its xy plus $r_{\mathrm{foot}}$ ([ReferenceManager.md block 4h](ReferenceManager.md#footholdheightsource-pseudocode)). No bias is kept. This is for a live map with holes under the robot or heights that disagree with the estimator.

```cpp
// footholds ( T2 only; never skips the solve ):
//     plan rejected:                       footholds = none,  plane = computeTerrainPlaneFromFootPositions( p_sup, r_foot )
//     otherwise, for each leg i:
//         planned stance, no touchdown:    foothold_i invalid
//         touchdown not matched:           foothold_i invalid, warn ( leg, first failed condition )
//         otherwise:                       foothold_i.touchdownTime = touchdown time
//
// foothold_height_source map, height bias ( foothold_height_bias_correction ):
//     record    = updateTouchdownHeightRecord( record, footholds ( raw map z ), flags, t )
//     b         = updateFootholdHeightBias( b, computeFootholdHeightResidual( p_sup, record, flags ), t - t_prev, tau, b_max )
//     footholds = applyFootholdHeightBias( footholds, b )        ( a copy )
//     plane     = computeTerrainPlaneFromFootPositions( buildTerrainSupportPoints( p_sup, footholds, flags ), r_foot )
//
// foothold_height_source stance_feet ( no bias ):
//     plane     = computeTerrainPlaneFromFootPositions( p_sup, r_foot )                       ( T1 )
//     footholds = projectFootholdsOntoTerrainPlane( footholds, plane, r_foot )               ( plan xy, z = h_plane( xy ) + r_foot )
//
// the same footholds go to buildMpcReferences and referenceManager.setTerrainReferences
```

**Source stamp freshness** ([contract:mpc-source-stamp-freshness](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-source-stamp-freshness)), the `isFresh` check of every input:

$$
\mathrm{fresh}(t_s;\ t, a_{\max}, \varepsilon) = \big[\,0 < t_s\,\big] \wedge \big[\,t_s \le t + \varepsilon\,\big] \wedge \big[\,t - t_s \le a_{\max}\,\big]
$$

$t_s$ (s), the source stamp; $t$ (s), the receiving node's clock; $a_{\max}$ (s), the largest admissible age; $\varepsilon \ge 0$ (s), `clock_skew_tolerance`, how far a stamp may lie after the receiver's clock (in Gazebo the bridged `/clock` trails the sensor stamps by about 1-10 ms). $\varepsilon = 0$ is the strict check. The same rule as the WBC's source-stamp check.

```cpp
// pseudo-code:
// isFresh( t_s, a_max ) = 0 < t_s  and  t_s <= t + clockSkewTolerance  and  t - t_s <= a_max        t = the node clock now
```

## `terrain_aware_legged_mpc::selectJointStateAtOrBefore()`

<a id="select-joint-state-at-or-before-pseudocode"></a>

Reference: missing in the index (observation-timing contract; audit flag "time-matched MPC observation"; related: [contract:mpc-node-tick](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-node-tick)) · [`terrain_aware_legged_mpc::selectJointStateAtOrBefore()`](../src/MessageConversions.cpp) · caller `MpcNode::mpcUpdate` under `observation_matching: stamp_matched`.

Pair the odometry with the joint state measured at or just before it, so base and joint coordinates of the observation describe one instant.

$$
j^\star = \arg\max_{j} \{\, t_j : t_j \le t_{\mathrm{odom}} \,\}
$$

- Inputs: the buffered joint states $\{(t_j, \mathbf q_j, \dot{\mathbf q}_j)\}$ ordered by stamp (s; `jointStateHistory`, the last `input_timeout` seconds); $t_{\mathrm{odom}}$ (s), the odometry stamp.
- Outputs: the index of the selected joint state, or none when every buffered joint state is newer than the odometry (the tick is then rejected as before).

```cpp
std::optional<size_t> selectJointStateAtOrBefore( const std::deque<sensor_msgs::msg::JointState::ConstSharedPtr> & history, double time )
{


    // pseudo-code:
    // j* = the last index whose stamp <= time ( the history is ordered by stamp ); none if there is none
}
```

Selection `observation_matching: latest | stamp_matched` (default `latest`, the earlier pairing of the newest odometry with the newest joint state). The legubiao controller builds its observation from one ros2_control update, so its base and joint coordinates share a time.


## `terrain_aware_legged_mpc::MpcNode::mpcUpdate()` contact schedule, option C: OCS2's gait schedule

<a id="ocs2-gait-schedule-pseudocode"></a>

Reference: missing in the index (contact-schedule source selection; related: [contract:mpc-node-tick](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-node-tick)) · OCS2 `ocs2::legged_robot::GaitSchedule::insertModeSequenceTemplate()` and `getModeSchedule()` (ocs2_legged_robot, the path legubiao's `SwitchedModelReferenceManager` uses) · caller `MpcNode::mpcUpdate` under `contact_schedule_source: ocs2_gait_schedule`.

Take the contact schedule from OCS2's own gait schedule instead of locomotion_reference's gait_scheduler, so the planned contacts come from library code only. A sim A/B to rule our scheduler in or out; the foothold planner and swing controller still read gait_scheduler, so `terrain_source: foothold_plan` is refused with this option.

$$
\mathcal M(t) = \mathrm{GaitSchedule.getModeSchedule}(t - T_h,\ t + 2T_h), \qquad \mathcal G = \texttt{gait.info}[\texttt{ocs2\_gait}] \text{ inserted once at } t_0
$$

- Inputs: $\mathcal G$, the named template of `gait.info` (default `trot`: LF_RH, RF_LH, period 0.6 s, the gait_scheduler's period, duty factor and diagonal pairing); $t$, the observation time (s); $T_h$, the MPC horizon (s); $t_0$, the first accepted tick.
- Outputs: $\mathcal M$, `ocs2::ModeSchedule` over $[t - T_h, t + 2T_h]$, the window legubiao's reference manager reads.

```cpp
// constructor
// if contact_schedule_source == ocs2_gait_schedule:
//     refuse terrain_source foothold_plan ( its plan carries gait_scheduler phase ids )
//     template = ocs2::legged_robot::loadModeSequenceTemplate( gait_file, ocs2_gait )
//     no gait_scheduler subscription; the template counts as the received contact schedule
//
// mpcUpdate, after the observation is accepted ( no gait-record age check under option C )
// if template not inserted:  gaitSchedule.insertModeSequenceTemplate( template, t, t + T_h ); inserted = true
// modeSchedule = gaitSchedule.getModeSchedule( t - T_h, t + 2 T_h )                                          (option C)
```

Selection `contact_schedule_source: gait_scheduler | ocs2_gait_schedule` (default `gait_scheduler`, option A). Option B (an OCS2 template received on `mpc_mode_schedule`) stays commented out.
