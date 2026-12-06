# OCS2 Equivalence Audit

Which building blocks of `terrain_aware_legged_mpc` have an OCS2 counterpart, which pairs can be swapped at run time, and how they compare on identical inputs (December 5, 2026). Where the equation reference or the diagrams spell out steps that OCS2 does in one call, both are implemented: the OCS2 call and the step-by-step building blocks. Each pair is in its companion doc as two stubs, **Building blocks** and **OCS2**.

Conventions shared by both paths: world frame W (ROS frame ID `odom`), ZYX Euler angles ordered (yaw, pitch, roll), rigid-body state ( θ, p, q_j, ω_W, v_W, q̇_j ), centroidal state ( h_G/m, p, θ, q_j ), Pinocchio configuration ( p, θ, q_j ) with Euler-angle rates in the velocity, leg order FL, FR, RL, RR.

## Where the choice is made

Every run-time choice is in one block of `MpcNode`'s constructor, marked REVIEW:

```cpp
observationImplementation = Implementation::BuildingBlocks;         // buildCentroidalState              or convertRigidBodyStateToCentroidalState
terrainSource             = TerrainSource::FootholdPlan;            // FlatGround, MeasuredStanceFeet (T1) or FootholdPlan (T2)
const SwingHeightSource swingHeightSource = SwingHeightSource::TerrainAware;   // TerrainAware or Ocs2FlatGround

ProblemImplementation problemImplementation;
problemImplementation.predictionModel    = Implementation::Ocs2;    // LeggedRobotDynamicsAD               or BuildingBlockCentroidalDynamics
problemImplementation.trackingCost       = Implementation::Ocs2;    // LeggedRobotStateInputQuadraticCost  or BuildingBlockTrackingCost
problemImplementation.frictionCone       = Implementation::Ocs2;    // FrictionConeConstraint (normal z)   or BuildingBlockFrictionConeConstraint (terrain normal)
problemImplementation.contactConstraints = Implementation::Ocs2;    // OCS2 CppAD contact constraints      or the BuildingBlock ones
```

Changing one line and rebuilding switches the path; nothing else changes. These are not ROS parameters yet; making them parameters is a small change if wanted.

## Swappable pairs

| Step | Building blocks | OCS2 | Default | Compared | Companion |
|---|---|---|---|---|---|
| Rigid-body to centroidal state | `buildCentroidalState` (q, v, A_G, h_G, yaw unwrap) | `convertRigidBodyStateToCentroidalState` (`computeCentroidalStateFromRbdModel`) + `computeUnwrappedYaw` | building blocks | 1e-9 (`TestCentroidalObservation`) | CentroidalObservation 9, 9a |
| Prediction model | `BuildingBlockCentroidalDynamics` (`buildStateDerivative`, FD linearization) | `LeggedRobotDynamicsAD` (CppAD) | OCS2 | flow map 1e-8, linearization 1e-5 (`TestPredictionModel`, `TestBuildingBlockTerms`) | BuildingBlockTerms 2, PredictionModel 8 |
| Tracking cost | `BuildingBlockTrackingCost` (residuals, stage cost, `computeFootForceReference`) | `LeggedRobotStateInputQuadraticCost` | OCS2 | value and quadratic approximation 1e-9 | BuildingBlockTerms 3, CostManager 1-4 |
| Friction cone | `BuildingBlockFrictionConeConstraint` (contact frame from the terrain normal, FD) | `FrictionConeConstraint` (normal fixed to z) | OCS2 | equal on flat ground; the building-block cone tilts on a slope | BuildingBlockTerms 4, ConstraintsManager 4-8 |
| Zero force | `BuildingBlockZeroForceConstraint` (analytic) | `ZeroForceConstraint` | OCS2 | equal | BuildingBlockTerms 5 |
| Zero velocity | `BuildingBlockZeroVelocityConstraint` (`computeFootJacobian`, `buildGeneralizedVelocityFromCentroidalState`, FD) | `ZeroVelocityConstraintCppAd` { b = 0, Av = I, Ax( 2, 2 ) = k_p } | OCS2 | equal to OCS2's mapping foot velocity, plus the gain term | BuildingBlockTerms 6 |
| Normal velocity | `BuildingBlockNormalVelocityConstraint` (FD) | `NormalVelocityConstraintCppAd` + `LeggedRobotPreComputation` | OCS2 | same swing planner on both | BuildingBlockTerms 7 |
| Swing heights | `buildSwingHeightSequences` (support heights, footholds, minus r_foot) | `SwingTrajectoryPlanner::update( modeSchedule, 0 )` | terrain aware | `TestReferenceManager` | ReferenceManager 19a, 19e |
| Terrain plane | T2 `FootholdPlan`, T1 `MeasuredStanceFeet`, `FlatGround` | (none in OCS2) | T2 (REVIEW) | `TestReferenceManager` | ReferenceManager 4a-4f |

The contact-constraint switch moves all three contact constraints together; `LeggedRobotPreComputation` is always set (the OCS2 constraints read it, the building blocks ignore it).

## Reference-only pairs (tests, not in the solve)

| Building blocks | OCS2 counterpart | Compared |
|---|---|---|
| `computeZyxEulerRatesFromWorldAngularVelocity` | `getEulerAnglesZyxDerivativesFromGlobalAngularVelocity` | 1e-12 |
| `computeUnwrappedAngle`, `computeUnwrappedYaw` | `moduloAngleWithReference` | 1e-9 over a sweep, except exactly at ref ± π |
| `convertZyxEulerAnglesToQuaternion`, `computeRotationMatrixFromZyxEulerAngles` | `getQuaternionFromEulerAnglesZyx`, `getRotationMatrixFromZyxEulerAngles` | round trips 1e-12 (`TestMessageConversions`) |
| `computeBaseMomentumMatrixInverse` (closed form) | `computeFloatingBaseCentroidalMomentumMatrixInverse` | closed form times A_b = I to 1e-9 |
| `buildGeneralizedVelocityFromCentroidalState` | `CentroidalModelPinocchioMapping::getPinocchioJointVelocity` | round-off (`TestBuildingBlockTerms`) |
| `computeContactModeFromFlags`, `computeContactFlagsFromMode` | `stanceLeg2ModeNumber`, `modeNumber2StanceLeg` | same bit layout; round trip tested |
| `computeRelaxedBarrierPenalty`, `computeCombinedFrictionConeCost` | `RelaxedBarrierPenalty` inside `StateInputSoftConstraint`, one term per foot | same formula; continuity tested |
| `integrateStateDerivative`, `computeRungeKutta2Step` | the SQP's RK2 integrator (`SensitivityIntegratorType::RK2`) | not swappable: the integrator is inside the solver |
| `computeShootingDefect` | `multiple_shooting::Transcription` | same sign now: F( x_k, u_k ) − x_(k+1), as OCS2 |

Rigid-body to centroidal, the starting point of this audit: `computeCentroidalStateFromRbdModel` reorders q and v exactly as the building blocks do, maps ω_W to Euler rates, calls `updateCentroidalDynamics` and returns ( A_G v / m, q ). Equality holds for `centroidalModelType 0` (full centroidal dynamics, the Go2 setting); with type 1 OCS2 uses the nominal-inertia approximation of A_G and the paths differ by design.

## Timing (Go2, synthetic inputs, one SQP iteration per solve)

| Configuration | LQ approximation | QP | Line search | Achieved rate |
|---|---|---|---|---|
| all OCS2, earlier today (20:41, before this round) | 8.3 ms | 1.2 ms | 1.7 ms | about 79 Hz |
| all OCS2, now (default) | 24.0 ms | 1.4 ms | 1.8 ms | about 37 Hz |
| all OCS2, FlatGround + Ocs2FlatGround | 24.2 ms | 1.5 ms | 1.9 ms | about 37 Hz |
| all building blocks | 73.2 ms | 1.5 ms | 1.2 ms | about 13 Hz |

The building blocks cost about 3 times OCS2's CppAD, as expected from finite differences. The tripling of the OCS2 path since the earlier run is **not explained**: it persists with the terrain features off, with the original input feeder, on an idle machine (performance profile, Release build, same CppAD libraries), and no OCS2 library was rebuilt. There is no committed baseline to bisect against, and `perf` cannot run here (kernel tools missing, `perf_event_paranoid` 4). To investigate before relying on the rate.

## Swing and terrain contracts (trace)

- **Contact schedule.** `locomotion_reference` `gait_scheduler` → `GaitSchedule` → `MpcNode` (option A) → `TerrainAwareReferenceManager` (OCS2's `SwitchedModelReferenceManager` with its gait handling unchanged). `updatePlannedContactSchedule` keeps one horizon of history so OCS2's swing planner finds every lift-off time.
- **Terrain plane.** FK of the measured joints gives each foot's support position at its last planned stance (`updateFootSupportPositions`); T2 replaces each swing foot by its valid planned foothold; the plane is fitted through the four points minus r_foot = 0.02 m. It sets the base height, pitch, roll and vertical velocity of the reference, and the normal of the building-block friction cone.
- **Swing references in the MPC.** OCS2's `SwingTrajectoryPlanner`, now updated in `modifyReferences` with `buildSwingHeightSequences`: lift-off at the support height, touchdown at the planned foothold minus r_foot for each leg's next swing, later swings hold the height. Both normal-velocity constraints read it. The apex is OCS2's min( lift-off, touchdown ) + swingHeight, so a step higher than swingHeight still clips (review).
- **Footholds.** `foothold_planner` → `FootholdPlan` (position, normal, `is_valid`) on `foothold_planner/foothold_plan`; `MpcNode` subscribes only for T2 and drops a plan whose frame differs from the odometry frame. The old `Float64MultiArray` converter remains, normal +z, valid.
- **Swing joint positions.** `locomotion_reference` `swing_leg_controller`; consumer none yet (planned: the WBC). Ownership unchanged.
- **Measured contacts.** No topic yet; `observation.mode` is the planned mode, warned once.

## legged_control, legubiao's controller and OCS2

From the legged_control reference docs (`docs/references/legged_control`), legubiao's `ocs2_quadruped_controller` source (`quadruped_ros2_control`) and OCS2 `ocs2_legged_robot`:

| Feature | OCS2 `ocs2_legged_robot` | legged_control | legubiao (QRC) | this package |
|---|---|---|---|---|
| Centroidal dynamics (CppAD) | yes | yes | yes | yes, or building blocks |
| Quadratic tracking cost, weight-compensating u_ref | yes | yes | yes | yes, or building blocks |
| Soft friction cone, relaxed barrier | yes, normal z | yes, normal z | yes, normal z | yes, normal z, or terrain normal |
| Zero force, zero velocity, normal velocity | yes | yes | yes | yes, or building blocks |
| positionErrorGain on zero velocity | yes | yes (0 in configs) | yes | yes (0 in Go2 task.info) |
| Self-collision soft constraint | no | yes | yes | no |
| Perceptive: foot placement, foot collision, sphere SDF | no | no | optional (`PerceptiveLeggedInterface`) | no |
| Terrain-aware swing heights | no (flat) | no | perceptive: lift-off and touch-down heights from convex-region projections | yes (`buildSwingHeightSequences`, from support positions and the foothold plan) |
| Terrain-aligned base reference | no | no | perceptive: height and pitch from the smoothed map (`PerceptiveLeggedReferenceManager`) | yes: height, pitch, roll and vertical velocity from the support-point plane |
| Solver | SQP or DDP | `SqpMpc` | `SqpMpc` | `SqpMpc` |
| MPC loop | MPC-MRT via ROS | MPC thread, `advanceMpc`, MRT in the controller | MPC thread, `advanceMpc`, MRT in the controller | node timer, `updateMpc` (`mpc.run`), policy published |
| State estimation | none | linear KF | linear KF, odom topic, or ground truth | none (consumes `odom`) |
| WBC | none | `WeightedWbc` (QP) | `WeightedWbc` | separate package (stubs) |

`updateMpc` against `advanceMpc`: both end in `mpc.run( t, x )`. `MPC_MRT_Interface::advanceMpc` also takes the observation from a mutex-guarded buffer, copies the solution into the MRT buffer and leaves `updatePolicy` / `evaluatePolicy` to the control thread, so MPC and WBC share one process. This package keeps the MPC side only: `MpcNode` calls `updateMpc` on a wall timer and publishes the whole policy; the WBC package owns the buffer, the swap and the evaluation (see the "MPC is a node" decision). The cost is a serialization and a topic hop per policy; the benefit is separate processes and rates.

## What is not covered

- Self-collision is not in the problem.
- The building-block friction cone uses one normal (the plane's) for all feet; per-foot normals from the foothold plan are not used yet.
- The building-block terms are compared with OCS2 at single points; a whole closed-loop comparison in simulation has not been run.
