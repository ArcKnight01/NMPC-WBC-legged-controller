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
