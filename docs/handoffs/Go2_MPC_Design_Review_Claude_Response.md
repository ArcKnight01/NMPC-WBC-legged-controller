# Go2 MPC design review: response

> **Status (2026-12-07):** partly resolved — open: unexplained LQ time regression (8.3 ms to 24 ms), per-foot friction normals, implementation constants not ROS parameters.

Response to [`Go2_MPC_Design_Review_Claude_Handoff.md`](Go2_MPC_Design_Review_Claude_Handoff.md) (December 5, 2026). The three parts are kept separate: renames, requested stubs and documentation, and review items (now integrated). Anything not marked for review in the package was implemented: `terrain_aware_legged_mpc` now builds its OCS2 problem, solves and publishes a policy. In a second round every review item was integrated (section 3). Not committed.

## 1. Renames (applied, no change to math or behavior)

Applied word-bounded to every header, `src/MpcNode.cpp`, every companion in `pseudocode/`, and the docs that cite the names: `state_estimation/docs/{state_output_review,proposed_stubs}.md`, `locomotion_reference/docs/{rough_terrain_proposals,code_vs_design_review}.md`, both copies of `companion-doc-format.md` (here and in traversability), and `EECE555x_Project_Diagrams/docs/DIAGRAM_CODE_ANNOTATIONS.md`. Every old name was checked for collisions before the edit and for leftovers after it.

| File | New names |
|---|---|
| MessageConversions | `convertTimeToSeconds`, `convertQuaternionToZyxEulerAngles` |
| CentroidalObservation | `getGeneralizedConfigurationFromRigidBodyState`, `computeZyxEulerRatesFromWorldAngularVelocity`, `buildGeneralizedVelocityFromRigidBodyState`, `buildCentroidalState`, `buildOcs2SystemObservation` |
| ReferenceManager | `computeContactModeFromFlags`, `computeContactFlagsFromMode`, `buildOcs2ModeSchedule`, `buildModeScheduleFromOcs2GaitTemplate`, `sampleReferenceHorizonTime`, `advancePlanarReferencePosition`, `advanceReferenceYaw`, `computeBaseReferenceHeight` (argument `terrainHeight`), `buildBaseReferenceTrajectory`, `buildOcs2TargetTrajectories` |
| ConstraintsManager | `computeFirstContactFrameTangent`, `computeSecondContactFrameTangent`, `expressContactForceInContactFrame` |
| CostManager | `computeStateTrackingResidual`, `computeInputTrackingResidual`, `computeInputWeightMatrix`, `computeTrackingStageCost` |
| PredictionModel | `computeCentroidalMomentumRateFromContactForces`, `computeBasePoseRateFromCentroidalKinematics` |

Not renamed, on purpose: the changelog and the earlier handoffs (history). `terrainHeight` is the C++ argument only; the math symbol h_support is unchanged.

Terminology: the math, headers and companions write W for the world frame; six headers carry a note that the ROS TF2 frame ID of W is `odom` (REP 105). Literal ROS names, topics and parameters keep `odom`; `g_odom` became `g_W`.

## 2. Requested stubs and documentation

- **Planar pose step.** `advancePlanarReferencePose` (struct `PlanarReferencePose`, x, y, yaw) calls `advancePlanarReferencePosition` then `advanceReferenceYaw`, velocity at the start-of-step yaw. Implemented and tested; both primitives kept. Companion block 8a.
- **Spatial reference generation.** `SpatialVelocityCommand`, `SpatialReferencePose`, `convertTwistMessageToSpatialVelocityCommand` and `getPlanarVelocityCommand` (projection to planar) are implemented; `advanceSpatialReferencePose` is declared only, with the open questions (command frame, SE(3) convention, vertical motion and tilt from terrain against command) in its comment. Planar stays the default; nothing spatial is wired. Blocks 8b, 8c, MessageConversions 7a.
- **Angle helper.** `computeUnwrappedAngle( angle, referenceAngle )` in `CentroidalObservation.hpp`; `computeUnwrappedYaw` kept unchanged (same formula, its own copy). Named with the repo's `compute` prefix instead of `unwrapAngle`; placement across packages not decided. Equal to OCS2's `moduloAngleWithReference` except exactly at ref ± π. Block 7a.
- **Rigid-body to centroidal conversion.** `convertRigidBodyStateToCentroidalState`, a thin wrapper around `CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel`, pure conversion, no yaw continuity. The name was checked (no collision); note it uses `convert` although OCS2 does math inside. Block 9a.
- **OCS2 audit.** [`terrain_aware_legged_mpc/docs/ocs2_equivalence_audit.md`](../../terrain_aware_legged_mpc/docs/ocs2_equivalence_audit.md). The explicit and OCS2 centroidal states agree to 1e-9 on the Go2 model with identical inputs and conventions (`centroidalModelType 0`); `buildStateDerivative` matches `PinocchioCentroidalDynamics` to 1e-8. The comparisons are gtests, never run in the control loop.
- **Swing and terrain adapters.** Traced in the audit. One genuine gap: the planned foothold heights never reach OCS2's swing planner or the normal-velocity constraint. Proposed stub `buildSwingHeightSequences`, companion block 19a (implemented and wired in the second round, section 3). Swing ownership unchanged; no converter duplicated.
- **Foot forward kinematics.** Cross-links added in the headers and companions of the touchdown residual (ConstraintsManager 12), the swing-foot cost (CostManager 5), `computeFootPositions` (PredictionModel 2) and `buildFootKinematics` (OCP 3): the position comes from the candidate base pose and joint angles, at touchdown for the touchdown constraint, and the residual or cost consumes it.

New companion blocks are lettered (7a, 8a–8c, 9a, 19a, 2a, PredictionModel 2a) so the section numbers cited in the handoff stay valid.

## 3. Review items: integrated

Every suggestion is now applied, with the decisions you gave (December 5, 2026). Where the equation reference or a diagram spells out steps that an OCS2 function does in one call, both are implemented and interchangeable, and each companion shows both stubs, **Building blocks** and **OCS2**. Every choice is set in one block of `MpcNode`'s constructor, marked REVIEW. The pairs, tolerances and timings are in the [OCS2 equivalence audit](../../terrain_aware_legged_mpc/docs/ocs2_equivalence_audit.md). Not committed.

### Observation and conventions

- **Rigid-body to centroidal conversion, both paths.** `observationImplementation` selects `buildCentroidalState` (building blocks, the diagram's steps; default) or `convertRigidBodyStateToCentroidalState` followed by `computeUnwrappedYaw` (OCS2). They agree to 1e-9. CentroidalObservation.md is now the walkthrough entry point (blocks 9 and 9a).
- **Rotations.** `computeWorldFrameVector` was renamed `rotateBaseVectorToWorld`, with a matrix overload and the reverse, `rotateWorldVectorToBase`. MessageConversions blocks 4, 4a and 4b.
- **Euler conversions.** Added `convertZyxEulerAnglesToQuaternion`, `computeRotationMatrixFromZyxEulerAngles` and `convertRotationMatrixToZyxEulerAngles`. They round-trip to 1e-12, and the companion names OCS2's equivalents. Blocks 3a to 3c.
- **Joint states.** `getMessageJointIndices` and size checks throw `std::runtime_error`; the node drops a bad message with a throttled warning. Blocks 1a and 2.
- **Diagram labels.** Suggestions are in [`diagram_suggestions.md`](../../terrain_aware_legged_mpc/docs/diagram_suggestions.md), all marked REVIEW. The diagrams repository was not edited.

### References and terrain

- **State reference helpers.** `computeReferenceNormalizedMomentum`, `computeReferenceBaseOrientation` and `getReferenceJointPositions` now compose `buildStateReferenceForSample`. ReferenceManager 11a to 11c.
- **Terrain reference from the stance footholds.** A least-squares plane through four support points, foot radius subtracted, sets the reference base height, pitch, roll and vertical velocity. ReferenceManager 4a to 4f and 10.
- **Two terrain sources, plus flat ground (REVIEW).**
  - T1 `MeasuredStanceFeet` takes the FK of the measured joints at each foot's last planned stance.
  - T2 `FootholdPlan` is T1, with each swing foot replaced by its valid planned foothold. It is the default.
  - Switching between them is one line.
- **FootholdPlan.msg.** New `Foothold.msg` (position, normal, `is_valid`) and `FootholdPlan.msg` (header, four footholds). `locomotion_reference`'s planner already publishes them on `foothold_planner/foothold_plan` and now builds. `MpcNode` subscribes when the source is T2, and checks the plan's frame against the odometry frame.
- **Swing heights.** `buildSwingHeightSequences` is implemented. Each height is the support height or the planned foothold, minus the 0.02 m foot radius. It is wired through `TerrainAwareReferenceManager::modifyReferences`, which is OCS2's `SwitchedModelReferenceManager` with only the height arguments changed. OCS2's flat update stays available as `SwingHeightSource::Ocs2FlatGround`. ReferenceManager 19a to 19e.

### Cost, prediction, OCP and solver

- **Friction cone.** The cost-side sum is `computeCombinedFrictionConeCost`. In the solve, `BuildingBlockFrictionConeConstraint` builds the contact frame from the terrain-plane normal; OCS2's `FrictionConeConstraint` keeps z. They are equal on flat ground.
- **Prediction, cost and contact constraints, both paths.** Each term has a building-block class (`BuildingBlockTerms.hpp`, new companion) next to its OCS2 class, selected per term by `ProblemImplementation`. All four terms default to OCS2. New helpers: `computeFootJacobian`, `buildGeneralizedVelocityFromCentroidalState`, and `integrateStateDerivative` (RK2 with both slopes; the SQP's integrator cannot be swapped).
- **Shooting defect.** Now uses OCS2's sign, F(x_k, u_k) − x_(k+1), which matches the equation reference.
- **Zero velocity.** `A_x(2, 2) = positionErrorGain` is added when nonzero, as OCS2 and legubiao do. It is 0 in the Go2 `task.info`. REVIEW before raising it: the term pulls the foot frame to z = 0 of W, which is 0.02 m below where the Go2 foot frame stands and wrong on terrain.
- **legged_control, legubiao and OCS2, and updateMpc against advanceMpc.** Compared in the audit. Notes:
  - Only legged_control and legubiao have self-collision.
  - legubiao's optional perceptive interface already sets swing heights and base height and pitch from a terrain map. That is prior art for what this package does from the foothold plan.
  - `advanceMpc` is `mpc.run` plus the MRT buffer; this package publishes the policy instead.
- **Prefixes.** `advance`, `express`, `sample`, `rotate`, `pack` and `integrate` were added to the code-format prefix list. Both copies are identical. `update` was already in the list.

## 4. Deviations to review

- `TerrainAwareReferenceManager` replaces `SwitchedModelReferenceManager` everywhere. Its non-const swing planner is why `setContactConstraints`, `setPreComputation` and `buildOptimalControlProblem` take it non-const.
- `observation.mode` is the planned mode (no measured-contact topic), warned once.
- Gait schedule history: `updatePlannedContactSchedule` keeps one horizon of history and `buildOcs2ModeSchedule` puts a stance phase before the window. Without these, the first solve threw.
- The building-block friction cone uses one normal, the plane's, for every foot; per-foot normals from the plan are not used yet.
- A foothold applies to its leg's next touchdown only; later swings of that leg in the horizon hold its height.
- The swing apex is OCS2's min(lift-off, touchdown) + swingHeight, so a step higher than swingHeight still clips the edge.
- The implementation choices are constructor constants, not ROS parameters.

## 5. Verification

- Build clean (`--parallel-workers 1`, `MAKEFLAGS=-j4`). 47 tests pass, 0 failures, in 6 gtest binaries plus lint. New: `test_building_block_terms`, `test_message_conversions`, and five terrain and swing tests in `test_reference_manager`.
- Every companion stub's signature was checked against its header by script, and the pseudocode matches too.
- Node smoke tests with synthetic inputs and a FootholdPlan (separate ROS domain) ran without errors:
  - all OCS2 (default): LQ about 24 ms, about 37 Hz;
  - all building blocks: LQ about 73 ms, about 13 Hz.
- **Unexplained:** the all-OCS2 path measured LQ 8.3 ms (about 79 Hz) earlier on December 5. It now measures 24 ms, even with every terrain feature off, with the original feeder and on an idle machine. No OCS2 library was rebuilt. There is no committed baseline to bisect, and perf is unavailable here. To investigate before relying on the rate.
- Not run in Gazebo or with the real gait scheduler and foothold planner.

The elevation-mapping note at the end of the handoff is outside this work and was not touched.
