# Code review: unwired code, format, naming and traceability

Audit of `NMPC-WBC-legged-controller`, run on Dec 14th, 2026. Third-party trees are out of scope (Legubiao quadruped_ros2_control apart from our
`patches/qrc-*` additions, elevation_mapping_cupy apart from our terrain plugins, ocs2, FAST_LIO, livox, VINS-Fusion,
`src/reference/`). Companion files: `../../CODE_REVIEW.md` (traversability; it holds the workspace traceability tables), `../../../EECE555x_Project_Diagrams/CODE_REVIEW.md`.

Every row with a box is **marked for review**. Tick it after deciding to delete the code, rewire it, or keep it (and then
remove the deprecation marker).

**How "unwired" was decided.** A function or class is unwired when nothing live reaches it: no call chain from a node
`main`, a launched or README-documented script, a pluginlib or component registration, a parameter or YAML string
dispatch, or a virtual override. Code called only from unit tests counts as unwired. Code whose comments call it
*proposed / not yet wired*, a disabled alternative (option B), or a medium-confidence case is **not** marked: it is listed
under "Unwired, not marked" for an owner decision.

**Markers.** C++: `[[deprecated( "..." )]]` on the header declaration. Python in ROS packages:
`@deprecated( "..." )` from `typing_extensions` (Python 3.12 on Jazzy; `warnings.deprecated` arrives in 3.13), with
`python3-typing-extensions` declared in `package.xml`. Python scripts with no functions, and the Diagrams tools (no
package manifest): `warnings.warn( ..., DeprecationWarning, stacklevel = 2 )`. Each message starts "Not wired in (code
audit 2026-12-14)" and points here.

## Deprecated in code (marked for review)

| Review | Location | Symbol | Language | Why it is unwired, and what replaces it |
|---|---|---|---|---|
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcReferenceNode.hpp:39` | `MpcReferenceNode` | C++ | its target needs the package swing_leg_controller, which no longer exists, so it is never built or launched; MpcNode with TerrainAwareReferenceManager replaces it. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceGenerator.hpp:18` | `ReferenceGenerator` | C++ | used only by the unbuilt MpcReferenceNode and its unbuilt test; TerrainAwareReferenceManager replaces it. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:20` | `computeKnotTimes` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:30` | `computeEulerZyxFromQuaternion` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:38` | `computeQuaternionFromEulerZyx` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:47` | `computeUnwrappedYaw` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:58` | `computeExtrapolatedYaw` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:69` | `computeWorldPlanarVelocity` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:82` | `computePlanarDisplacement` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:97` | `computePostureReference` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:110` | `computeGravityCompensatingForces` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:120` | `computeContactMode` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:130` | `solveModeSwitchTime` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:142` | `buildModeSchedule` | C++ | the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp:803` | `advancePlanarReferencePose` | C++ | only unit tests call it; buildBaseReferenceTrajectory writes the same steps inline. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp:840` | `advanceSpatialReferencePose` | C++ | declared only, with no definition and no caller. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp:141` | `convertRigidBodyStateMessageToRigidBodyState` | C++ | nothing publishes or subscribes to RigidBodyState; the node builds the state from odometry and joint states. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp:156` | `convertTwistMessageToVelocityCommand` | C++ | only unit tests call it; the node uses convertTwistMessageToSpatialVelocityCommand. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:108` | `computeSwingFootCost` | C++ | no caller. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:128` | `computeRelaxedBarrierPenalty` | C++ | only unit tests call it; the live problem uses the OCS2 RelaxedBarrierPenalty. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:140` | `computeCombinedFrictionConeCost` | C++ | only unit tests call it. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:156` | `computeHorizonCost` | C++ | only unit tests call it. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp:51` | `computeRotationMatrixFromZyxEulerAngles` | C++ | only unit tests call it; use convertZyxEulerAnglesToQuaternion(...).toRotationMatrix(). |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp:64` | `convertRotationMatrixToZyxEulerAngles` | C++ | only unit tests call it; use convertQuaternionToZyxEulerAngles. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp:102` | `rotateWorldVectorToBase` | C++ | only unit tests call it. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp:257` | `computeRungeKutta2Step` | C++ | called only by the unwired integrateStateDerivative and by unit tests; OCS2 integrates the live problem. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp:282` | `integrateStateDerivative` | C++ | no caller; OCS2 discretisation in buildSqpMpc integrates the live problem. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp:302` | `computeShootingDefect` | C++ | only unit tests call it. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CentroidalObservation.hpp:146` | `computeUnwrappedAngle` | C++ | only unit tests call it; live code calls computeUnwrappedYaw. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp:71` | `getSurfaceNormal` | C++ | no caller; read foothold.normal. |
| [ ] | `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp:249` | `computeTouchdownResidual` | C++ | only unit tests call it; the live problem uses TouchdownPositionCost. |
| [ ] | `locomotion_reference/include/locomotion_reference/GaitScheduleLookup.hpp:52` | `computeStanceDuration` | C++ | only unit tests call it; live code uses computeStanceDurationFromSchedule. |
| [ ] | `locomotion_reference/include/locomotion_reference/foothold_planner/TerrainMap.hpp:183` | `computeMaximumElevationAlongSegment` | C++ | only unit tests call it. |
| [ ] | `locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp:25` | `isTrotGait` | C++ | TrotGait is used only by unit tests; the live scheduler uses buildGaitSchedule. |
| [ ] | `locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp:34` | `computeTrotPhaseIndex` | C++ | TrotGait is used only by unit tests; the live scheduler uses buildGaitSchedule. |
| [ ] | `locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp:46` | `buildTrotSchedule` | C++ | TrotGait is used only by unit tests; the live scheduler uses buildGaitSchedule. |
| [ ] | `locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp:46` | `LegKinematics` | C++ | only unit tests and the unwired SwingLegController use it; the swing node uses RobotKinematics. |
| [ ] | `locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp:109` | `buildJointReference` | C++ | only unit tests call it; the swing node solves inverse kinematics with RobotKinematics. |
| [ ] | `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp:25` | `SwingLegController` | C++ | only unit tests build it through buildSwingLegController. |
| [ ] | `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp:45` | `PdSwingLegController` | C++ | only unit tests build it through buildSwingLegController. |
| [ ] | `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp:74` | `CustomSwingLegController` | C++ | only unit tests build it through buildSwingLegController. |
| [ ] | `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp:106` | `buildSwingLegController` | C++ | only unit tests call it. |

| Review | Location | Symbol | Language | Why it is unwired, and what replaces it |
|---|---|---|---|---|
| [ ] | `state_estimation/state_estimation/contact.py` | `is_foot_force_stale` | Python | only unit tests call it. |
| [ ] | `state_estimation/state_estimation/odometry_fusion.py` | `update_state_with_odometry_sequential` | Python | only unit tests call it; the node uses update_state_with_odometry. |
| [ ] | `state_estimation/state_estimation/evaluation.py` | `compute_normalized_estimation_error_squared` | Python | only unit tests call it. |
| [ ] | `state_estimation/state_estimation/robot_model/inverse_kinematics.py` | `compute_hip_position_body` | Python | only unit tests and the unwired compute_leg_joint_angles call it. |
| [ ] | `state_estimation/state_estimation/robot_model/inverse_kinematics.py` | `compute_leg_joint_angles` | Python | only unit tests and the unwired compute_foot_joint_angles call it. |
| [ ] | `state_estimation/state_estimation/robot_model/inverse_kinematics.py` | `compute_foot_joint_angles` | Python | only unit tests call it. |
| [ ] | `analysis/scripts/plotting.py` | `plot_magnetometer_calibration` | Python | no caller. |
| [ ] | `analysis/scripts/plotting.py` | `plot_xy_comparison` | Python | no caller. |
| [ ] | `analysis/scripts/plotting.py` | `plot_time_intervals` | Python | no caller. |
| [ ] | `locomotion_reference/test.py` | `last_paths` | Python | stray plotting script, not installed and run by nothing. |
| [ ] | `terrain_aware_legged_mpc/launch/mpc_reference.launch.py` | `generate_launch_description` | Python | no launch includes this file, and the MpcReferenceNode plugin it loads is never built; use mpc.launch.py. |

## Unwired, not marked (owner decision)

- [ ] **Proposed, not yet wired** (docstrings say so; exercised by `test/test_proposed_stubs.py`), in `state_estimation/state_estimation/`: `ekf_core.compute_noise_input_matrix`, `compute_continuous_noise_covariance`, `compute_discrete_process_noise`, `apply_flight_hold`; `contact.compute_contact_confidence`, `compute_terrain_adjusted_confidence`, `is_stance_contact_valid`, `compute_contact_mode`; `ros_conversions.convert_contact_flags_to_message`; `odometry_output.build_rigid_body_state`, `compute_base_state_covariance`. These were never wired, so they are not "no longer wired"; decide whether to wire or drop them.
- [ ] **Option B, disabled by a comment**: `MpcNode::modeScheduleCallback` (the subscription is commented out at `MpcNode.cpp:578`), `convertModeScheduleMessageToModeSequenceTemplate`, `buildModeScheduleFromOcs2GaitTemplate` (commented out at `MpcNode.cpp:964`). Your rule is that the B behaviour stays a configurable option: make it a parameter, or deprecate it.
- [ ] `TerrainAwareReferenceManager::setSignedDistanceField` has no caller, so the SDF swing-collision constraint is always inactive (`MpcNode.cpp:292-294` says no node input sets the SDF yet). Not yet wired, rather than no longer wired.
- [ ] `ReferenceTypes.hpp` structs (`ContactScheduleFunction`, `BaseEstimate`, `CommandedTwist`, `TerrainReference`, `ReferenceParameters`, `ModeSchedule`, `ReferenceTrajectory`) serve only the deprecated MotionReference path. `BaseEstimate` and `ReferenceParameters` are also defined in `ReferenceManager.hpp` with different layouts, and `computeUnwrappedYaw( double, double )` is declared in both `MotionReference.hpp` and `CentroidalObservation.hpp` in the same namespace. Both pairs are ODR risks if the two paths are ever linked into one binary.
- [ ] The `mpc_reference` STATIC library is still built only to serve `test_motion_reference`. The `if(swing_leg_controller_FOUND)` block in `terrain_aware_legged_mpc/CMakeLists.txt` can never be true.
- [ ] `interfaces/traversability_aware_legged_interfaces/msg/RigidBodyState.msg` has no publisher or subscriber.
- [ ] `state_estimation/state_estimation/synthetic_data.py` (`SyntheticLog`, `run_synthetic_trot`, `run_imu_dead_reckoning` and helpers) is test support, used by tests and by `tools/plot_synthetic_results.py`. Not marked.
- [ ] `state_estimation/state_estimation/bias_experiments.py` and the tools nothing invokes (`analyze_distance_metric.py`, `analyze_foot_forces.py`, `analyze_foot_slip.py`, `check_integration_options.py`, `investigate_distance_bias.py`, `make_worlds.py`, `plot_synthetic_results.py`, `probe_gt_links.py`, `summarize_results.py`, `tune_noise.py`) may be manual one-offs (medium).
- [ ] Stale docs: `ros_conversions.convert_odometry_message_to_pose` is still marked "PROPOSED ... not wired", but `state_estimation_node.py:696` calls it; `state_estimation/README.md:295` says `odometry_fusion` is "not called", but the node imports it.
- [ ] Out of scope: `docs/references/legged_control/.../diagram_gen/datatypes.py:52` `DataDef.variant` and `inventory.py` look unused, but this is third-party-derived reference code.
- [x] The Diagrams trace records `trace-computestanceduration` and `trace-buildtrotschedule` now identify their deprecated functions as unwired and exercised by unit tests.

## Dead-code audit detail

### MPC, WBC, locomotion_reference, execution_interface, bringup

#### Dead-code audit: `terrain_aware_legged_mpc/`, `terrain_aware_legged_wbc/`, `locomotion_reference/`, `execution_interface/`, `legged_controller_bringup/`, `interfaces/`

I found 34 unwired symbols or files. Most sit in `terrain_aware_legged_mpc` and `locomotion_reference`; `terrain_aware_legged_wbc`, `execution_interface` and the bringup launch code came up clean. Nothing was edited, built or launched.

**Method.** I searched every `.cpp`/`.hpp`/`.py` under `traversability/src` (excluding `build/`, `install/`, `log/`, `docs/` and `pseudocode/`) with `grep -w`, after stripping `//` and `/* * */` comments. Source and test files were counted separately. No package outside this repo includes the in-scope headers (`grep '#include <(terrain_aware_legged_mpc|terrain_aware_legged_wbc|locomotion_reference)/'` found nothing outside the scope).

A few repeated facts back the evidence column:
- There is no `swing_leg_controller` package in `src/`, `install/` or `/opt/ros/jazzy`, so the `if(swing_leg_controller_FOUND)` block in the MPC `CMakeLists.txt` never builds `mpc_reference_node` or `test_reference_generator`. `install/terrain_aware_legged_mpc/lib/terrain_aware_legged_mpc/` contains only `mpc_node`.
- "decl+def only" means the name appears only on its header declaration and its `.cpp` definition in non-test code.

| file:line | symbol | kind | language | evidence | confidence | tests-only | suggested replacement |
|---|---|---|---|---|---|---|---|
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcReferenceNode.hpp:39 ; src/MpcReferenceNode.cpp (whole file) | `terrain_aware_legged_mpc::MpcReferenceNode` (and all its methods, `ContactScheduleSource` enum hpp:25) | class / component node | C++ | Its target is gated on `find_package(swing_leg_controller QUIET)`, which is never found (see above). Nothing installs `mpc_reference_node`. `mpc_reference.launch.py` loads the plugin, but no launch file, bash script or go2_bringup file includes that launch file. | high | no | `MpcNode` + `TerrainAwareReferenceManager` |
| terrain_aware_legged_mpc/launch/mpc_reference.launch.py:15 | `generate_launch_description` (whole file) | launch file | Python | `grep -rn "mpc_reference.launch"` over src and bash-scripts finds no includer. It loads a plugin that is not built. | high | no | `mpc.launch.py` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceGenerator.hpp:18 ; src/ReferenceGenerator.cpp | `ReferenceGenerator` (ctor, `buildReferenceTrajectory`, `buildStateReference`, `buildInputReference`, `getContactFlags`, `getParameters`) | class | C++ | The header is included only by `MpcReferenceNode.hpp` (dead), its own `.cpp`, and `test_reference_generator.cpp`. That test is also gated on `swing_leg_controller_FOUND`, so it never compiles either. | high | no | `TerrainAwareReferenceManager` / `buildMpcReferences` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp:20–142 ; src/MotionReference.cpp | `computeKnotTimes`, `computeEulerZyxFromQuaternion`, `computeQuaternionFromEulerZyx`, `computeUnwrappedYaw`, `computeExtrapolatedYaw`, `computeWorldPlanarVelocity`, `computePlanarDisplacement`, `computePostureReference`, `computeGravityCompensatingForces`, `computeContactMode`, `solveModeSwitchTime`, `buildModeSchedule` | free functions (`mpc_reference` STATIC lib) | C++ | The header is included only by `MpcReferenceNode.cpp`, `ReferenceGenerator.cpp` and the tests. `mpc_reference` is linked only by `test_motion_reference`. | high | yes | `ReferenceManager.cpp` / `FrameRotations.cpp` equivalents |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceTypes.hpp:28–96 | `ContactScheduleFunction`, `BaseEstimate`, `CommandedTwist`, `TerrainReference`, `ReferenceParameters`, `ModeSchedule`, `ReferenceTrajectory` | structs | C++ | Included only by `MotionReference.hpp`, `ReferenceGenerator.hpp` and `MpcReferenceNode.hpp`, all dead. | high | yes (via test_motion_reference) | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp:55 ; src/MpcNode.cpp:748 | `MpcNode::modeScheduleCallback` (plus member `modeScheduleSubscription` hpp:67) | ROS callback | C++ | The only binding is commented out at `MpcNode.cpp:578` (`// modeScheduleSubscription = create_subscription…`). Otherwise decl+def only. | high | no | (option B, disabled) |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp:229 ; src/MessageConversions.cpp:279 | `convertModeScheduleMessageToModeSequenceTemplate` | free function | C++ | Only caller is `MpcNode.cpp:756`, inside the dead `modeScheduleCallback`. | high | no | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp:429 ; src/ReferenceManager.cpp:236 | `buildModeScheduleFromOcs2GaitTemplate` | free function | C++ | Only use in source is commented out at `MpcNode.cpp:964` (option B). Called in tests. | high | yes | `buildOcs2ModeSchedule` / `gaitSchedule->getModeSchedule` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp:803 ; src/ReferenceManager.cpp:774 | `advancePlanarReferencePose` (and struct `PlanarReferencePose` hpp:213) | free function / struct | C++ | decl+def only. `buildBaseReferenceTrajectory` (cpp:868–932) inlines the same steps instead. | high | yes | inline loop in `buildBaseReferenceTrajectory` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp:840 | `advanceSpatialReferencePose` (and struct `SpatialReferencePose` hpp:220) | declaration with no definition / struct | C++ | Declared only. `grep -w` finds no definition and no caller. | high | no | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp:1476 ; src/ReferenceManager.cpp:1817 | `TerrainAwareReferenceManager::setSignedDistanceField` | method | C++ | decl+def only, never called. As a result `signedDistanceField` is always null at runtime. | high | no | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp:141 ; src/MessageConversions.cpp:150 | `convertRigidBodyStateMessageToRigidBodyState` | free function | C++ | decl+def only. | high | no | `buildRigidBodyState` (from odometry and joint states) |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp:156 ; src/MessageConversions.cpp:164 | `convertTwistMessageToVelocityCommand` | free function | C++ | decl+def only. Called in tests. | high | yes | `convertTwistMessageToSpatialVelocityCommand` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:108 ; src/CostManager.cpp:87 | `computeSwingFootCost` | free function | C++ | decl+def only. Mentioned only in a doc comment in `PredictionModel.hpp`. | high | no | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:128 ; src/CostManager.cpp:118 | `computeRelaxedBarrierPenalty` | free function | C++ | decl+def only. | high | yes | OCS2 `RelaxedBarrierPenalty` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:140 ; src/CostManager.cpp:135 | `computeCombinedFrictionConeCost` | free function | C++ | decl+def only. | high | yes | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp:156 ; src/CostManager.cpp:159 | `computeHorizonCost` | free function | C++ | decl+def only. | high | yes | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp:51 ; src/FrameRotations.cpp:58 | `computeRotationMatrixFromZyxEulerAngles` | free function | C++ | decl+def only. | high | yes | `convertZyxEulerAnglesToQuaternion(...).toRotationMatrix()` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp:64 ; src/FrameRotations.cpp:72 | `convertRotationMatrixToZyxEulerAngles` | free function | C++ | decl+def only. | high | yes | `convertQuaternionToZyxEulerAngles` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp:102 ; src/FrameRotations.cpp:123 | `rotateWorldVectorToBase` | free function | C++ | decl+def only. | high | yes | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp:282 ; src/PredictionModel.cpp:351 | `integrateStateDerivative` | free function | C++ | decl+def only. OCS2 SQP does the integration in the live path. | high | no | OCS2 discretisation in `buildSqpMpc` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp:257 ; src/PredictionModel.cpp:333 | `computeRungeKutta2Step` | free function | C++ | Only caller is `PredictionModel.cpp:371`, inside the dead `integrateStateDerivative`. | high | yes | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp:302 ; src/PredictionModel.cpp:375 | `computeShootingDefect` | free function | C++ | decl+def only. | high | yes | |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CentroidalObservation.hpp:146 ; src/CentroidalObservation.cpp:157 | `computeUnwrappedAngle` | free function | C++ | decl+def only. Live code calls `computeUnwrappedYaw` (cpp:223). | high | yes | `computeUnwrappedYaw` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp:71 ; src/ConstraintsManager.cpp:37 | `getSurfaceNormal` | free function | C++ | decl+def only. Its body is just `return foothold.normal`. | high | no | `foothold.normal` |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp:249 ; src/ConstraintsManager.cpp:243 | `computeTouchdownResidual` | free function | C++ | decl+def only. Mentioned only in a doc comment. | high | yes | `TouchdownPositionCost` (OptimalControlProblem.cpp:40) |
| locomotion_reference/include/locomotion_reference/GaitScheduleLookup.hpp:52 ; src/GaitScheduleLookup.cpp:76 | `computeStanceDuration` | free function | C++ | decl+def only. | high | yes | `computeStanceDurationFromSchedule` (cpp:97) |
| locomotion_reference/include/locomotion_reference/foothold_planner/TerrainMap.hpp:183 ; src/foothold_planner/TerrainMap.cpp:435 | `TerrainMap::computeMaximumElevationAlongSegment` | method | C++ | decl+def only. | high | yes | |
| locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp:25,34,46 ; src/gait_scheduler/TrotGait.cpp:18,42,56 | `isTrotGait`, `computeTrotPhaseIndex`, `buildTrotSchedule` (whole module) | free functions | C++ | `TrotGait.hpp` is included only by `TrotGait.cpp` and `TestGaitSchedule.cpp`. `computeTrotPhaseIndex` is called only by `buildTrotSchedule`. | high | yes | `buildGaitSchedule` (GaitSchedule.cpp) |
| locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp:46 ; src/swing_leg_controller/LegKinematics.cpp:20–114 | `LegKinematics` (ctor, `computeFootPosition`, `computeFootJacobian`, `computeFootBiasAcceleration`, `solveInverseKinematics`) + structs `LegGeometry` hpp:13, `JointReference` hpp:25, `JointState` hpp:36 | class / structs | C++ | `LegKinematics.hpp` is included only by `LegKinematics.cpp`, `SwingLegController.hpp` (dead) and the tests. The swing node uses `RobotKinematics` (`SwingLegControllerNode.cpp:206,407`). | high | yes | `RobotKinematics` |
| locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp:109 ; src/swing_leg_controller/LegKinematics.cpp:147 | `buildJointReference` | free function | C++ | decl+def only. | high | yes | `RobotKinematics::solveInverseKinematics` path in `SwingLegControllerNode` |
| locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp:14,25,45,74,106 ; src/swing_leg_controller/SwingLegController.cpp:14,26,43,55,71 | `SwingLegGains`, `SwingLegController`, `PdSwingLegController`, `CustomSwingLegController` (ctors, `computeJointAcceleration`), `buildSwingLegController` (string factory) | classes + factory | C++ | `SwingLegController.hpp` is included only by its own `.cpp` and the tests. The factory itself is called only from tests. Compiled into `swing_leg_controller_core` but never reached. | high | yes | |
| interfaces/traversability_aware_legged_interfaces/msg/RigidBodyState.msg | `traversability_aware_legged_interfaces/msg/RigidBodyState` | ROS message type | msg | No publisher or subscriber in the workspace. Its only C++ use is the dead `convertRigidBodyStateMessageToRigidBodyState`. In Python it is named only in a docstring (`state_estimation/odometry_output.py:204`). | medium | no | `nav_msgs/Odometry` + `sensor_msgs/JointState` |
| locomotion_reference/test.py:16 | `last_paths` (whole file) | stray script | Python | Not installed and not referenced anywhere. Its docstring says `Usage: python3 plot_vs_baseline.py`, so it is a misplaced analysis script. | medium | no | |

**What I chose not to flag, and why:**
- **Unreachable in practice but statically wired.** `computeSignedDistanceGradient` and the gradient branch of `SphereCollisionConstraint` are referenced from live code. They can never run, though, because `setSignedDistanceField` is never called, so the field is always null.
- **Matched by grep but live.** These were all confirmed reached:
  - the OCS2 overrides (`clone`, `getValue`, `linearApproximation`, `modifyReferences`);
  - the local message-codec structs `PolicyMessageBuilder` and `PolicyMessageReader`;
  - `ExecutionInterface::onWBCCommand` and `isCommandTimedOut`, which are bound through lambdas.
- **`connect_controller.sh`.** It is installed and only the README describes it, so I treated it as a user run instruction. Note that the fixed-route driver loads the same `go2.yaml` itself.
- **`pseudocode/` stubs.** `ReferenceEquationStubs.hpp`, `mpc_pseudo.py` and `wbc_pseudo.py` are not compiled, by design (documentation).
- **`swing_leg_controller.launch.py`.** It is live: `go2_bringup/launch/lib/fixed_route_test.py:529` includes it.
- **Live dependency, not dead code.** The `mpc_reference` STATIC lib is still built and installed, even though it only serves `test_motion_reference`.

### state_estimation, analysis, docs code

#### Dead-code audit: `state_estimation/`, `analysis/` and the Python/C++ under `docs/`

I found 33 unwired symbols and 13 unwired files. Nothing was edited, built or launched.

**How I checked.** I ran an AST-based reachability pass over every `def` and `class` in scope (audit scratch, not kept). It scanned all of `traversability/src`, skipping `build/`, `install/`, `log/`, comments and docstrings, and it did not count import lines or `__all__` as uses.

The entry points it starts from are:
- the four `console_scripts`: `state_estimation_node`, `drive_robot`, `ground_truth_node`, `waypoint_follower`. All four are launched by `state_estimation.launch.py` or by `ros2 run` in `scripts/*.sh`.
- `generate_launch_description` in the three launch files.
- tool scripts invoked from a `.sh` file or a README run instruction.

No package outside `state_estimation` imports `state_estimation.*`. A `grep "(from|import) state_estimation"` over the workspace found only in-package hits, so every outside "use" the token scan picked up was a name collision and was discarded.

Every symbol row below was confirmed with `grep -rnw <name>` over the workspace (`.py/.sh/.cpp/.hpp/.yaml/.xml`). The file rows were confirmed by grepping for each file's basename: no hits in any `.sh`, launch file, setup or CMake file, or README run line.

##### Symbols

| file:line | symbol | kind | lang | evidence | conf | tests-only | suggested replacement |
|---|---|---|---|---|---|---|---|
| state_estimation/state_estimation/ekf_core.py:640 | compute_noise_input_matrix | function | Py | only test_proposed_stubs.py:139,187; docstring says "Proposed, not wired" | high | yes | ekf_core.compute_process_noise (:566), the live one |
| state_estimation/state_estimation/ekf_core.py:691 | compute_continuous_noise_covariance | function | Py | only test_proposed_stubs.py:162,188 | high | yes | compute_process_noise |
| state_estimation/state_estimation/ekf_core.py:729 | compute_discrete_process_noise | function | Py | only test_proposed_stubs.py:189 | high | yes | compute_process_noise |
| state_estimation/state_estimation/ekf_core.py:1854 | apply_flight_hold | function | Py | only test_proposed_stubs.py:447 | high | yes | |
| state_estimation/state_estimation/contact.py:73 | is_foot_force_stale | function | Py | only test_contact.py:21,87 | high | yes | |
| state_estimation/state_estimation/contact.py:347 | compute_contact_confidence | function | Py | only test_proposed_stubs.py:556-558; "Proposed, not wired" | high | yes | |
| state_estimation/state_estimation/contact.py:387 | compute_terrain_adjusted_confidence | function | Py | only test_proposed_stubs.py:574 | high | yes | |
| state_estimation/state_estimation/contact.py:424 | is_stance_contact_valid | function | Py | only test_proposed_stubs.py:576 | high | yes | contact.compute_valid_stance_flags (live) |
| state_estimation/state_estimation/contact.py:491 | compute_contact_mode | function | Py | test_proposed_stubs.py:580-582; otherwise named only in the docstring of the dead convert_contact_flags_to_message | high | yes | |
| state_estimation/state_estimation/ros_conversions.py:409 | convert_contact_flags_to_message | function | Py | only test_proposed_stubs.py:894 | high | yes | |
| state_estimation/state_estimation/odometry_output.py:180 | build_rigid_body_state | function | Py | only test_proposed_stubs.py:802 | high | yes | |
| state_estimation/state_estimation/odometry_output.py:226 | compute_base_state_covariance | function | Py | only test_proposed_stubs.py:832,863 | high | yes | compute_pose_covariance / compute_twist_covariance (live) |
| state_estimation/state_estimation/odometry_fusion.py:799 | update_state_with_odometry_sequential | function | Py | only test_external_odometry.py:15,59,67,91; the node imports update_state_with_odometry instead | high | yes | update_state_with_odometry / update_state_with_selected_odometry |
| state_estimation/state_estimation/evaluation.py:281 | compute_normalized_estimation_error_squared | function | Py | only test_stance_and_odometry.py:37,193 | high | yes | |
| state_estimation/state_estimation/robot_model/inverse_kinematics.py:45 | compute_hip_position_body | function | Py | called by :102, which is inside the dead compute_leg_joint_angles; otherwise test_robot_model.py:324,455 | high | yes | |
| state_estimation/state_estimation/robot_model/inverse_kinematics.py:70 | compute_leg_joint_angles | function | Py | called by :152, which is inside the dead compute_foot_joint_angles; otherwise test_robot_model.py:333,362 | high | yes | |
| state_estimation/state_estimation/robot_model/inverse_kinematics.py:128 | compute_foot_joint_angles | function | Py | only test_robot_model.py:42,285 | high | yes | |
| state_estimation/state_estimation/synthetic_data.py:33 | SyntheticLog | class | Py | tests (test_ekf_core, test_replay, test_orientation_source), plus run_synthetic_trot / run_imu_dead_reckoning (both dead) and `__all__` | high | yes | |
| state_estimation/state_estimation/synthetic_data.py:127 | compute_true_base_pose | function | Py | called only by the dead run_synthetic_trot and its helpers | high | yes | |
| state_estimation/state_estimation/synthetic_data.py:159 | compute_true_rotation | function | Py | called only by the dead run_synthetic_trot | high | yes | |
| state_estimation/state_estimation/synthetic_data.py:187 | compute_nominal_foot_position | function | Py | called only by the dead run_synthetic_trot | high | yes | |
| state_estimation/state_estimation/synthetic_data.py:217 | is_synthetic_foot_in_stance | function | Py | called only by the dead run_synthetic_trot | high | yes | |
| state_estimation/state_estimation/synthetic_data.py:247 | run_synthetic_trot | function | Py | tests (9 refs) and tools/plot_synthetic_results.py:51, a tool nothing invokes | high | yes | |
| state_estimation/state_estimation/synthetic_data.py:350 | run_imu_dead_reckoning | function | Py | tests and plot_synthetic_results.py:53, a tool nothing invokes | high | yes | |
| state_estimation/state_estimation/bias_experiments.py:37 | compute_hysteresis_contact_flags | function | Py | only tools/investigate_distance_bias.py:131 and analyze_distance_metric.py, neither invoked | high | no | contact.is_foot_in_stance_with_hysteresis (live per-sample form; contact.py:119 says so) |
| state_estimation/state_estimation/bias_experiments.py:71 | compute_trimmed_contact_flags | function | Py | only investigate_distance_bias.py:134 (not invoked) | high | no | |
| state_estimation/state_estimation/bias_experiments.py:108 | compute_reconstructed_times | function | Py | only investigate_distance_bias.py:139 (not invoked) | high | no | |
| state_estimation/state_estimation/bias_experiments.py:150 | run_replay_variant | function | Py | only investigate_distance_bias.py:149 and analyze_distance_metric.py (not invoked) | high | no | replay.run_replay |
| analysis/scripts/plotting.py:88 | plot_magnetometer_calibration | function | Py | 0 references anywhere; the module is imported by time_series_analysis.py and trajectory_analysis.py | high | no | |
| analysis/scripts/plotting.py:181 | plot_xy_comparison | function | Py | 0 references | high | no | |
| analysis/scripts/plotting.py:210 | plot_time_intervals | function | Py | 0 references | high | no | |
| docs/references/legged_control/docs/diagrams/tools/diagram_gen/datatypes.py:52 | DataDef.variant | method | Py | no `.variant(` call in docs/; the other "variant" hits are an unrelated local in investigate_distance_bias.py | medium | no | |
| state_estimation/pseudocode/reference_candidates/ReferenceEquationStubs.hpp:26,42 | state_estimation::reference_candidates::computeNormalizedInnovationSquared, computeBiasRandomWalkIncrement | function decls | C++ | declared only, no definition or caller; state_estimation is ament_python with no CMakeLists, so the header is never built | high | no | ekf_core.compute_normalized_innovation_squared (:1990) for the first |

##### Files

| file:line | symbol | kind | lang | evidence | conf | tests-only | suggested replacement |
|---|---|---|---|---|---|---|---|
| state_estimation/state_estimation/bias_experiments.py:1 | (module) | file | Py | imported only by the two tools below that nothing invokes | high | no | |
| state_estimation/state_estimation/robot_model/inverse_kinematics.py:1 | (module) | file | Py | imported only by test_robot_model.py; not re-exported in robot_model/`__init__` | high | yes | |
| state_estimation/tools/analyze_distance_metric.py:62 | main | file | Py | basename appears only in REPORT.md, tools/design.md and the changelog; no `.sh`, launch or README run line | medium | no | |
| state_estimation/tools/analyze_foot_forces.py:210 | `__main__` | file | Py | same | medium | no | |
| state_estimation/tools/analyze_foot_slip.py:110 | main | file | Py | same | medium | no | |
| state_estimation/tools/check_integration_options.py:77 | main | file | Py | same; test_integration_options.sh does not call it | medium | no | |
| state_estimation/tools/investigate_distance_bias.py:156 | main | file | Py | same | medium | no | |
| state_estimation/tools/make_worlds.py:150 | `__main__` | file | Py | named only in the "Generated by" header of worlds/*.sdf | medium | no | |
| state_estimation/tools/plot_synthetic_results.py:103 | `__main__` | file | Py | same as analyze_distance_metric | medium | no | |
| state_estimation/tools/probe_gt_links.py:126 | main | file | Py | same | medium | no | |
| state_estimation/tools/summarize_results.py:141 | `__main__` | file | Py | same | medium | no | |
| state_estimation/tools/tune_noise.py:201 | main | file | Py | same | medium | no | |
| docs/references/legged_control/docs/diagrams/tools/diagram_gen/inventory.py:105 | `__main__` | file | Py | not called by update_pngs.sh or build.py; no README run line, only its own usage docstring | medium | no | |

##### What I chose not to flag

- **The 10 unflagged tools in `tools/`.** `evaluate_run.py`, `evaluate_waypoints.py` and `profile_node.py` are run by `scripts/*.sh`. `replay_bag.py` is named by the "evaluate with tools/replay_bag.py" line printed by `run_experiment.sh`. `evaluate_ocs2_waypoints.py`, `evaluate_shadow_run.py` and `summarize_level2.py` are in the run line at state_estimation/README.md:299. The six `analysis/scripts/*.py` have README run instructions.
- **The four "not invoked" tool files above are only medium confidence.** README:299 describes `tools/` in general terms ("Evaluation, replay, tuning"), so they may be meant as manual one-offs.
- **`docs/coding-standards/example_format.py:3` (`compute_body_error_transform`).** It has no callers, but it is a style example and was never meant to run.
- **Name collisions in the diagram generators.** The `docs/references/legged_control/.../diagram_gen` and `docs/diagrams/expanded` code is third-party-derived and reached through `update_pngs.sh`, `build.py` and `build_expanded.py`. Its short method names (`Box.cx`, `Diagram.n`, ...) collide with other code, so dead methods there could still be hidden.
- **`build_expanded.py`** imports `dhelp`, `diagrams` and `build` from the separate EECE555x_Project_Diagrams repo, not from the in-repo copy. I treated it as live through its README.
- **Stale "not wired" comment.** `ros_conversions.convert_odometry_message_to_pose` (:461) is still marked "PROPOSED … not wired", but `state_estimation_node.py:696` now calls it. Most of `odometry_fusion.py` is also live through the node's imports, even though state_estimation/README.md:295 says it is "not called". Both docs are out of date.

## Format, naming and function-type findings

Name suggestions are proposals: existing names are kept until the owner approves a rename.

### MPC, WBC, locomotion_reference, execution_interface, bringup

#### Code-format and naming review: NMPC-WBC-legged-controller (read-only)

Paths are relative to `src/NMPC-WBC-legged-controller/`. Line numbers point to definitions in the `.cpp` files unless a row says otherwise. I skipped the OCS2 and ros2_control overrides (`clone`, `getValue`, `getLinearApproximation`, `getQuadraticApproximation`, `isActive`, `getNumConstraints`, `linearApproximation`, `modifyReferences`). The test gaps come from searching the test sources for each function's name. A block that is only exercised through its caller therefore counts as untested.

| file:line | category | issue | suggested fix | severity |
|---|---|---|---|---|
| terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcSampling.hpp:17,19 (src/WbcSampling.cpp:31,115) | function-type | A core building-block file includes `nav_msgs` and `ocs2_msgs`. `convertMeasuredBase` takes `nav_msgs::msg::Odometry`; `decodeWbcPolicy` takes `MpcFlattenedController`. The building blocks touch ROS. | Move both into the node layer (a WBC `MessageConversions`), so that `WbcSampling` takes core types only | high |
| terrain_aware_legged_wbc/src/WbcSampling.cpp:31 | naming / function-type | `convertMeasuredBase` is not in `convertXToY` form. It also validates the quaternion, rotates velocities into the world frame and throws. That is a conversion mixed with rules and a frame transform. | `convertOdometryMessageToStampedBase` (rearranging only), with the rotation in `rotateBaseVelocityToWorld` and the validation in an `is…` predicate | high |
| terrain_aware_legged_wbc/src/WbcSampling.cpp:115 | naming / function-type | `decodeWbcPolicy`: "decode" is not a standard prefix. The body interprets a message and then runs about 4 contract checks inline. | `parsePolicyMessage` plus an `isPolicyContractValid` predicate | high |
| terrain_aware_legged_mpc/src/MpcNode.cpp:783 | naming | `mpcUpdate` is the timer callback (bound at :594) but has no `Callback` suffix. | `mpcTimerCallback` | high |
| terrain_aware_legged_mpc/src/MpcNode.cpp:783-1180 | function-type | About 400-line higher-level function containing inline math and rules: the `isFresh` lambda (:882), the quaternion-norm check (:892), stand-up timing and the foothold-acceptance logic. The callback does a lot of work itself. | Split into named building blocks and predicates (`isSourceStampFresh` already exists in WbcNode) and compose them | high |
| terrain_aware_legged_mpc/src/MpcNode.cpp:642,689 | function-type | `terrainPreviewCallback` and `gaitScheduleCallback` read message fields and do validation and arithmetic inline (cell counts, layout checks, monotonic event checks). Callbacks should convert, then call. | `isGridMapMessageConsistent` / `isGaitScheduleMessageValid` predicates in MessageConversions; the callbacks then convert and store | high |
| execution_interface/src/execution_interface.cpp:213 | naming | `onWBCCommand` is a callback with an `on` prefix, and `WBC` is all-caps inside a camelCase name. | `wbcCommandCallback` | high |
| execution_interface/src/execution_interface.cpp:259 | naming | `onWatchdog` is a timer callback without the `Callback` suffix. | `watchdogTimerCallback` | high |
| execution_interface/src/execution_interface.cpp:165 | naming | `makeArray`: "make" is not a prefix, and the name says nothing about the message type. | `convertValuesToFloat64MultiArrayMessage` | medium |
| execution_interface/src/execution_interface.cpp:239 | function-type / test | `isCommandTimedOut` is a building block that takes `rclcpp::Time`. It is a private static in a class defined in the `.cpp`, so it cannot be unit-tested, and no test exists. | Take seconds as `double`, move it to a ROS-free header, add a test | high |
| execution_interface/src/execution_interface.cpp:1-301 | format | Snake_case file name; the class is declared and defined in the `.cpp` with no `.hpp`; there is no `test/` at all. | `ExecutionInterface.hpp/.cpp`; add a test for the predicate | medium |
| terrain_aware_legged_wbc/src/WbcNode.cpp:807 | naming | `dispatchControlTick` returns `bool` (whether it dispatched) and runs about 126 lines of pipeline. "dispatch" is not a prefix. | `runControlTick` (or `publishControlTick`), with the Boolean result named explicitly | medium |
| terrain_aware_legged_wbc/src/WbcNode.cpp:764-777 | function-type | `controlTimerCallback` contains an inline resend rule: a 5-term condition plus a `lower_bound` event comparison. | `shouldResendLastTorque( … )` predicate | medium |
| terrain_aware_legged_wbc/src/WbcNode.cpp:81,797 | test / traceability | `isSourceStampFresh` (in an anonymous namespace) and `isLastTorqueResendable` have no tests. `isSourceStampFresh` has no Reference/Companion. The code of `isLastTorqueResendable` adds `now >= lastTime`, which is not in its pseudocode. | Move both to a core header and test them; add the term to the pseudocode | medium |
| terrain_aware_legged_wbc/src/WbcNode.cpp:93,111,737 | naming / format | `describeParameter` ("describe" is not a prefix); `getPublisherIdentity` formats hex inside a loop and has no pseudocode; `resetInputs` ("reset" is not a prefix). The same `describeParameter` is duplicated at terrain_aware_legged_mpc/src/MpcNode.cpp:82. | `buildParameterDescriptor`, `convertPublisherGidToHexString`, `initializeInputs` (or `setInputsEmpty`) | low |
| terrain_aware_legged_wbc/src/WbcTick.cpp:21 | naming | `rejectTick` is not a prefix and does not reject anything: it builds a result. | `buildRejectedTickResult` | low |
| terrain_aware_legged_wbc/src/WbcNode.cpp:756,797; WbcSampling.hpp:75; terrain_aware_legged_mpc/src/MessageConversions.cpp:323 | traceability | Malformed `Reference: missing in the index (… audit R26)` placeholders; no stable ID. | Assign `contract:` IDs in the equation reference | medium |
| locomotion_reference/src/foothold_planner/TerrainMap.cpp:164 | naming / function-type | `queryTerrainEstimate`: "query" is not a prefix. It is also a 112-line function that does inline clamping, block selection, a nearest-valid fallback and provenance. | Name it `computeTerrainEstimate` and compose small blocks (`getSupportBlock`, `getNearestValidCell`, existing `computeBilinearWeights`) | high |
| locomotion_reference/src/foothold_planner/TerrainMap.cpp:280,305,331 | function-type | `getRawElevation`, `getVariance` and `getTraversability` each repeat the inline cell-index math `lround((p-origin)/res)` plus a clamp. | One `getCellFromPosition` block, called by the three getters | medium |
| locomotion_reference/src/foothold_planner/TerrainMap.cpp:357,435 | function-type / traceability | `computeElevationSpread` (74 lines) and `computeMaximumElevationAlongSegment` are multi-step loops with no Reference/Companion. `computeElevationSpread` has no test. | Split them; add IDs and tests | medium |
| locomotion_reference/src/foothold_planner/FootholdSelector.cpp:42 | function-type | `solveFoothold` hides two building blocks as inline lambdas: `getCandidateEstimate` and `computeCandidateCost` (5 weighted cost terms). | Make `computeCandidateCost` a free, tested building block | medium |
| locomotion_reference/src/foothold_planner/FootholdSelector.cpp:213 | function-type | `computeSwingApexHeight` is a sampling loop that re-implements the swing-curve blend and bump formulas inline, duplicating SwingTrajectory. | Call the SwingTrajectory blocks. The loop makes it higher-level, so name it `solveSwingApexHeight` or similar | medium |
| locomotion_reference/src/foothold_planner/FootholdSelector.cpp:301; terrain_aware_legged_mpc/src/ReferenceManager.cpp:686,1475; terrain_aware_legged_mpc/src/MessageConversions.cpp:319 | naming | `select…` is not a prefix: `selectSwingApexHeight`, `selectContactNormal`, `selectSwingSegmentApexHeight`, `selectJointStateAtOrBefore`. | `getSwingApexHeight`, `getContactNormal` (free function), `getSwingSegmentApexHeight`, `getJointStateIndexAtOrBefore` | medium |
| terrain_aware_legged_mpc/src/ReferenceManager.cpp:1028 | naming | `holdStanceModeUntil`: "hold" is not a prefix. | `applyStanceModeUntil` | medium |
| terrain_aware_legged_mpc/src/ReferenceManager.cpp:550 | naming / traceability | `fillUnknownFootholds`: "fill" is not a prefix. It also has no Reference comment. | `applyFallbackToUnknownFootholds` | medium |
| terrain_aware_legged_mpc/src/ReferenceManager.cpp:465 | naming / traceability | `projectFootholdsOntoTerrainPlane`: "project" is not a prefix. It also has no Reference comment. | `computeFootholdsOnTerrainPlane` | medium |
| terrain_aware_legged_mpc/src/ReferenceManager.cpp:118 | naming / function-type | `extendPlannedContactSchedule`: "extend" is not a prefix. It is an 80-line loop with inline period arithmetic. | `buildExtendedPlannedContactSchedule`, composed of blocks | medium |
| locomotion_reference/src/gait_scheduler/GaitSchedule.cpp:84 | naming / function-type / test | `computeLegContact` returns `bool`; the Boolean is its purpose. It also computes two equations (phase, then contact). No direct test. | `isLegInPlannedContact`; split out `computeLegPhase` | medium |
| terrain_aware_legged_mpc/src/MpcSolver.cpp:71 | naming | `updateMpc` returns only a success `bool`, not a new state. | `solveMpc` (returns whether it converged) | low |
| terrain_aware_legged_wbc/src/WbcConstraints.cpp:114; terrain_aware_legged_wbc/src/WbcCost.cpp:123 | naming | `computeMeasuredModelTerms` and `computeDesiredModelTerms` are compositions of many blocks plus Pinocchio calls, which makes them higher-level. | `buildMeasuredModelTerms`, `buildDesiredModelTerms` | medium |
| terrain_aware_legged_mpc/src/CentroidalObservation.cpp:174 | naming | `getCentroidalState` stacks four parts into one vector in a fixed order. | `packCentroidalState` | low |
| terrain_aware_legged_mpc/src/ReferenceManager.cpp:1231 | naming | `getInputReference` assembles values from calls. | `buildInputReference` | low |
| terrain_aware_legged_mpc/src/MotionReference.cpp:35 vs src/FrameRotations.cpp:15 | traceability / naming | The same quaternion-to-ZYX equation is implemented twice under different prefixes: `computeEulerZyxFromQuaternion` and `convertQuaternionToZyxEulerAngles`. | Keep one, with one algorithm ID | medium |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceTypes.hpp:34,68 vs ReferenceManager.hpp:187,272 | naming | `BaseEstimate` and `ReferenceParameters` are each defined twice, with different layouts, in the same namespace (ODR risk under the shared export set). | Rename one set (e.g. `MotionReferenceParameters`) or remove the duplicate path | medium |
| terrain_aware_legged_mpc/src/MotionReference.cpp (all 12), src/ReferenceGenerator.cpp (all 5), src/MpcReferenceNode.cpp (all 11) | traceability | No `Reference:` or `Companion:` on any function. MpcReferenceNode functions also have no pseudocode, and their `.cpp` files have no file header. | Add IDs and anchors, or retire this parallel reference path | medium |
| terrain_aware_legged_mpc/src/ReferenceManager.cpp:21,34,49,236,395,422,443,713-810,1103-1231,1455,1621-1862 | traceability | 33 of 71 functions lack `Reference:`; most of them also lack `Companion:`. | Add `eq:`/`contract:` IDs and anchors | medium |
| terrain_aware_legged_mpc/src/MessageConversions.cpp:34-300 | traceability | 11 of 13 `convert…` blocks lack Reference/Companion; the same applies to locomotion_reference/src/nodes/MessageConversions.cpp:90,181,249. | Add `contract:` IDs and anchors | low |
| terrain_aware_legged_mpc/src/PredictionModel.cpp:333,351,375; src/CentroidalObservation.cpp:157,233; src/ConstraintsManager.cpp:37,49,155,172; src/CostManager.cpp:159; src/MpcSolver.cpp:17,32,57 | traceability | These building blocks are missing `Reference:`/`Companion:`. | Add them | medium |
| terrain_aware_legged_wbc/src/WbcConstraints.cpp:16-89; locomotion_reference/src/FrameTransforms.cpp:13; src/swing_leg_controller/SwingLegController.cpp:26,55; src/swing_leg_controller/LegKinematics.cpp:114 | traceability | These building blocks are missing `Reference:`/`Companion:`. | Add them | medium |
| terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp:68,117,221 | traceability | `computeFlowMap` and `computeDeviations` have no Reference/Companion. `FrictionCone::getValue` has a Reference but no Companion. | Add them | low |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/BuildingBlockTerms.hpp:118 | format | Doxygen is missing on the non-override method `computeDeviations`. | Add Doxygen | low |
| terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp:46-60; terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcNode.hpp:58-66 | format | No Doxygen on any MpcNode declaration (10 of 10), and none on the WbcNode constructor and callbacks. | Add Doxygen blocks | low |
| terrain_aware_legged_mpc/src/OptimalControlProblem.cpp:40,128,255,362 | format | Classes (`TouchdownPositionCost`, `TerrainClearanceConstraint`, `RegionPlacementConstraint`, `SphereCollisionConstraint`) are declared in the `.cpp`, not in a header. | Declare them in `OptimalControlProblem.hpp` (or their own headers) | low |
| terrain_aware_legged_mpc/src/SwingCollisionConstraints.cpp:20,81 | function-type | `computeSignedDistance` and `computeSignedDistanceGradient` combine grid validation, index search and trilinear interpolation (about 56 and 59 lines). | Split into `isSignedDistanceFieldValid`, `getGridCellFromPoint` and the interpolation block | low |
| terrain_aware_legged_mpc/src/MpcNode.cpp:603,608,636,774 | format | No pseudocode or blank-line layout. `jointStatesCallback` stores the raw message and trims the history inline. | Convert, then store via an `update…History` block | low |
| locomotion_reference/src/foothold_planner/RaibertHeuristics.cpp:28 | function-type | `computeNominalFootholds` does three calculations in one body: the pendulum gain, the world-to-body rotation and the per-leg formula. | Pass the gain and the body velocity in, or split `computePendulumGain` and `rotateWorldVectorToBase` | low |
| tests (by name): terrain_aware_legged_mpc CostManager:16,31,87; ConstraintsManager:16-80,196,210; PredictionModel:129,146,212,230,246,351; ReferenceManager:713-1231,1192,1213; MotionReference:91,199; terrain_aware_legged_wbc WbcCost:38,82,164-347; WbcQpAssembly:138,198; WbcSampling:31,72; locomotion_reference MessageConversions (all 10); RobotKinematics:65 | test | About 90 building blocks have no test that names them (full list in the scan). | Add ROS-free unit tests per block | high |
| locomotion_reference/test.py | format / naming | A stray, tracked plotting script: its docstring calls it `plot_vs_baseline.py`; `last_paths` has no prefix, annotations or docstring; code runs at module level with no `main`. | Move it to `scripts/plot_path_versus_baseline.py`; `load_last_paths( bag : str ) -> dict[ str, np.ndarray ]` | low |
| locomotion_reference/launch/foothold_planner.launch.py:46, gait_scheduler.launch.py:57, terrain_aware_legged_mpc/launch/mpc_reference.launch.py:15 | format | `build_container( context )` has no annotations, and in foothold_planner it is nested inside `generate_launch_description`. `generate_launch_description()` in mpc_reference has no return type. None of these have Reference/Companion. | Annotate as in controller_stack.launch.py | low |
| locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp:74 | naming | The class name `CustomSwingLegController` says nothing about the control law. | Name it after its law once defined (e.g. `FeedforwardSwingLegController`) | low |
| terrain_aware_legged_mpc/test/test_motion_reference.cpp, test_reference_generator.cpp | format | Snake_case test file names; the other tests are `TestX.cpp`. | `TestMotionReference.cpp`, `TestReferenceGenerator.cpp` | low |

**Overall observations**
- The core packages (WbcCost, WbcQpAssembly, FrameRotations, SwingTrajectory, GaitSchedule, FootholdRegionConstraints) follow the format and traceability rules closely. Problems cluster in the node layer (MpcNode, WbcNode, execution_interface) and the reference path (ReferenceManager, MotionReference, ReferenceGenerator, MpcReferenceNode).
- The biggest structural gaps are building blocks that take ROS message types (WbcSampling) and long callbacks or ticks full of inline rules (`mpcUpdate`, `gaitScheduleCallback`, `terrainPreviewCallback`, `dispatchControlTick`).
- Non-standard prefixes keep recurring: `select`, `hold`, `fill`, `project`, `extend`, `query`, `decode`, `describe`, `reject`, `make`, `on`.
- No code cites `code_format.md`.
- MotionReference, ReferenceGenerator and MpcReferenceNode duplicate structs and equations from ReferenceManager and FrameRotations. Their CMake target is only built if a package named `swing_leg_controller` is found, and this repo appears to call it `locomotion_reference` now, so that node may be dead code. Worth deciding whether to keep it before investing in its traceability.

### state_estimation, analysis, docs code

Paths are relative to `traversability/src/NMPC-WBC-legged-controller/`. Prefix `SE/` means `state_estimation/state_estimation/`. The review was read-only: I edited, built and committed nothing.

| file:line | category | issue | suggested fix | severity |
|---|---|---|---|---|
| SE/state_estimation_node.py:523 | function-type | `imu_callback` is about 170 lines of inline logic. It does the tick arithmetic, the dt and gap rules, the quaternion-norm tests, the no-contact hold, the `every_sample` NIS calculation and the innovation rate limit. The standard says a callback contains no mathematics. | Move the sequence into a core `update_` function with no ROS, and have the callback only convert, call and publish. | high |
| SE/state_estimation_node.py:699 | naming / function-type | `fuse_external_odometry` uses a prefix that is not in the list and is public. It is about 100 lines of filter logic with no ROS, sitting in the node, so it cannot be tested without ROS. | Rename to `update_state_with_external_odometry` and move it to `odometry_fusion.py`. | high |
| SE/state_estimation_node.py:448 | function-type | `foot_force_callback` does the stamp gating, chooses between hysteresis and threshold, runs the touchdown-time state machine and rate-limits publishing, all inline. | Add a core `update_` block for contact/touchdown state; the callback should convert and call only. | high |
| SE/state_estimation_node.py:414 | function-type | `joint_states_callback` sorts and trims the history buffer inline. | Add a core `update_joint_state_history(...)`. | medium |
| SE/state_estimation_node.py:885 | function-type | `__get_contact_flags`: a `get_` name, but it selects the freshness-gated record, applies the fallback policy and logs a warning. | Split it into a pure `compute_` / `apply_` block plus logging in the node; e.g. `__apply_missing_force_policy`. | medium |
| SE/state_estimation_node.py:394 | naming | `__on_tuning_parameters` is a parameter callback without the `_callback` suffix. It also writes through `setattr` using mangled attribute names. | `tuning_parameters_callback` | medium |
| SE/state_estimation_node.py:932, 963 | function-type / test | `is_imu_sample_due` and `select_joint_state_at_or_before` are pure blocks living in a module that imports rclpy. `select_` is not a listed prefix. | Move both to a core module. Rename `select_joint_state_at_or_before` to `get_joint_state_at_or_before` (a lookup). | medium |
| state_estimation/test/test_ekf_core.py:373 | test / format | The test imports the node module inside a function, which pulls rclpy into a test meant to run with no ROS. Imports inside functions are also not allowed. | Import from the core module (after the move above), at the top of the file. | medium |
| SE/state_estimation_node.py:204-232, 261, 298-317 (about 16 params) | format | `declare_parameter` uses literal defaults (0.0, -1.0, 0.05, 22.46, "sequential", "determinant", "nav_msgs", "position_yaw", 0.2, 1.0, False, "", nan). Lines 298-306 and 232 also have no `ParameterDescriptor`. | Add `DEFAULT_<NAME>` constants with unit and reason, and descriptors. | medium |
| SE/ground_truth_node.py:125, 130; SE/drive_robot_node.py:99-103; SE/waypoint_follower_node.py:115-116 | format | Literal defaults (`""`, an f-string topic), or constants without the `DEFAULT_` prefix (`PUBLISH_PERIOD_S`, `JOINT_MOTION_RAD`, …). | `DEFAULT_` constants. | low |
| SE/robot_model/inverse_kinematics.py:70 | function-type | `compute_leg_joint_angles` is one building block holding about 6 calculations: the hip offset, hip, knee cosine, calf and thigh angles, the 2π wrap, the clip and the exactness flag. | Split into blocks (hip angle, knee angle, thigh angle, joint-limit wrap/clip) composed by a higher-level function. | high |
| SE/evaluation.py:345 | function-type | `compute_metrics` packs about 25 separate calculations (path lengths, speed errors, projected speed, RMS/max/final errors) into one dict literal. | Higher-level `build_metrics` composing one `compute_` block per metric. | high |
| SE/ekf_core.py:408, 460 | naming / function-type | `get_initial_state` computes the height, the foot positions and the covariance, and calls `compute_orthonormalized_rotation`. `get_reinitialized_state` composes calls. Neither is an extraction. | `initialize_state`, `build_reinitialized_state` (or `compute_initial_state`) | medium |
| SE/ekf_core.py:2060 | naming | `get_valid_stance_flags` composes four blocks (slip residual, covariance, statistic, gate). | `apply_slip_gate_to_stance_flags` | medium |
| SE/ekf_core.py:2116 | naming / function-type | `correct_` is not a defined prefix. The body also slices the noise blocks and computes NIS inline. | `update_state_at_tick` | medium |
| SE/ekf_core.py:766 | function-type | `apply_imu_prediction` is higher-level with inline multi-step math (a_world, p', v', R' next to three calls). That is beyond a hybrid. | Add `compute_` blocks for the world acceleration and the mean-state propagation. | medium |
| SE/ekf_core.py:1737 | function-type | `compute_touchdown_covariance` builds the anchor Jacobian, then rebuilds P: two calculations. | Split out `compute_touchdown_anchor_jacobian`. | low |
| SE/ekf_core.py:331 | function-type | `compute_quaternion_from_rotation` runs Shepperd's method, then normalisation, then sign canonicalisation. | Acceptable as one formula family; note it, or split the sign rule out. | low |
| SE/odometry_fusion.py:234 | naming | `select_` is not a prefix. The block also embeds a positive-definite test, which is a predicate written inline. | `compute_external_odometry_covariance` (+ an `is_covariance_positive_definite` predicate, only if approved) | medium |
| SE/odometry_fusion.py:506 | naming / function-type | `compute_covariance_intersection_weight` is a 40-iteration golden-section search with an inline cost. | `solve_covariance_intersection_weight` | medium |
| SE/odometry_fusion.py:1116 | function-type | `update_state_with_selected_odometry` has inline math: the selected residual, H, R and `error = K r`. | Move those into `compute_` blocks. | low |
| SE/odometry_fusion.py:849, 1081 | naming | `compute_odometry_covariance_layout` is a pure permutation, i.e. a rearrangement. `compute_odometry_selection` returns a matrix. | `convert_odometry_covariance_layout`; `compute_odometry_selection_matrix` | low |
| SE/odometry_output.py:226 | function-type | `compute_base_state_covariance` builds the Euler-rate Jacobian and assembles 4 covariance blocks. | Split out `compute_euler_rate_jacobian`. | low |
| SE/ground_truth.py:110 | naming | `get_base_pose_from_entities` calls `compute_rotation_from_quaternion` and `compute_composed_pose`, so it is a calculation. | `compute_base_pose_from_entities` | medium |
| SE/ground_truth.py:152 | function-type | `compute_central_difference_sample` makes three calculations (v_world, ω_body, v_body). | Split into `compute_` blocks. | low |
| SE/evaluation.py:206, 240 | function-type | `compute_aligned_trajectory` and `compute_error_series` are higher-level functions with inline math (yaw offset, window clipping, masking). | `build_error_series`; move the inline steps into blocks. | low |
| SE/waypoint_follower.py:138 | function-type | `compute_body_velocity_command` does the error, distance, tolerance branch, speed clip and rotation. | Split into blocks. | low |
| SE/synthetic_data.py:96 | function-type | `compute_so3_log` duplicates `ekf_core.compute_so3_log`; a second implementation breaks traceability. | Import the `ekf_core` block. | medium |
| SE/bias_experiments.py:37 | function-type | `compute_hysteresis_contact_flags` re-implements `contact.is_foot_in_stance_with_hysteresis` over time and returns Booleans. | Reuse the block, or rename to `is_foot_in_stance_with_hysteresis_series`. | low |
| SE/contact.py:249 | naming | `compute_valid_stance_flags` is a Boolean AND. | `is_stance_valid_without_slip` | low |
| SE/evaluation.py (9 of 10 fns), ground_truth.py (5/5), waypoint_follower.py (8/8), synthetic_data.py (8/8), bias_experiments.py (4/4), replay.py (3/3), bag_reader.py (4/4), gait_commands.py (6/7), ros_conversions.py (10/14), drive_robot_node / ground_truth_node / waypoint_follower_node (all) | traceability | About 70 functions have no `Reference:` / `Companion:` lines, although `pseudocode/<module>.md` companions exist for each module. | Add `Reference: eq:/alg:/contract:` and `Companion: ../pseudocode/<module>.md#<fn>-pseudocode` (check the anchors exist). | high |
| SE/state_estimation_node.py:954, 981 | traceability | `Reference: missing in the index`. The `Companion:` path uses the style `state_estimation/pseudocode/...` instead of `../pseudocode/...` like the rest of the package. | Add an ID to the equation index; normalise the path. | medium |
| SE/ekf_core.py (compute_skew, compute_kalman_gain, compute_joseph_covariance, compute_process_jacobian, compute_process_noise, compute_predicted_covariance, compute_kinematics_residual, compute_orientation_jacobian, compute_orthonormalized_rotation, compute_rolled_foot_positions, update_state_with_error, get_body_*_velocity) | test | 13 core building blocks have no direct unit test. They are at most covered indirectly. | Add hand-checkable pytest cases. | high |
| SE/waypoint_follower.py, gait_commands.py, ground_truth.py:80/152, evaluation.py:123/148/171/206, bias_experiments.py, synthetic_data.py | test | Roughly 25 more blocks have no direct test, e.g. compute_yaw_rotation, compute_sticks_from_body_velocity, compute_composed_pose, compute_wrapped_angle, compute_reconstructed_times. | Add tests. | medium |
| SE/ros_conversions.py (all 14) | test | No conversion has a unit test, although the standard says conversions should be testable without ROS running. | Construct messages in pytest (as `test_proposed_stubs.py:887` already does). | medium |
| analysis/scripts/time_series_analysis.py:39, 47, 56 | naming / function-type | `get_body_velocity`, `get_rolling_shake` and `get_aligned_error` are calculations. `get_aligned_error` is about 12 steps of inline math and duplicates the alignment in `evaluation`. | `compute_body_velocity`, `compute_rolling_shake`, `compute_aligned_error` (split up) | medium |
| analysis/scripts/goal_trajectory_analysis.py:54, 72, 46 | naming | `get_goal_distances` computes. `get_run` loads, prints and raises `SystemExit`. `get_run_description` reads YAML. | `compute_goal_distances`, `load_run`, `load_run_description` | medium |
| analysis/scripts/trajectory_analysis.py:60, 77 | naming | `get_polyline_distance` computes; `get_run` loads a bag. | `compute_polyline_distance`, `load_run` | medium |
| analysis/scripts/read_bags.py:46, 56, 103, 173 | naming / format | `get_euler` computes; `flatten` has no prefix; `read_bag` is file I/O; `import argparse` sits inside a function. | `compute_euler_from_quaternion`, `convert_message_to_row`, `load_bag`; move the import to the top. | medium |
| analysis/scripts/map_analysis.py:40, 67, 78 | naming | `read_last_message` is I/O; `get_grid_map_cell_centres` and `get_ground_truth_heights` compute. | `load_last_message`, `compute_grid_map_cell_centres`, `compute_ground_truth_heights` | low |
| analysis/scripts/check_gyro_chatter.py:149 | naming / function-type | `check_bag` loads, computes inline (dedup, speeds, worst RMS), prints and returns pass/fail. | `run_gyro_chatter_check` (composing `load_` and `compute_`) | medium |
| analysis/scripts/*.py (all 7) | traceability | No `Reference:` / `Companion:` anywhere. `plotting.py` has no module header and uses non-project spacing (copied from LAB4). | Add references and a header. | low |
| state_estimation/tools/*.py (get_tf_samples:35, get_events:48, get_events_from_log:80, get_rows:39, get_node_parameters:47, get_case:99, write_metrics_csv:174) | naming | `get_` / `write_` names on file or bag I/O. | `load_transform_samples`, `load_events`, `parse_events_from_log`, `load_rows`, `load_node_parameters`, `load_case`, `save_metrics_csv` | medium |
| state_estimation/tools/analyze_foot_forces.py:39; evaluate_run.py:114; make_worlds.py:66 | naming | `get_` on calculations or generation. | `compute_force_magnitudes_on_grid`, `compute_fall_truncated_end`, `build_slab_models` | low |
| state_estimation/tools/tune_noise.py:99 | format | `get_case` caches in a module-level mutable `_CASES`, i.e. global mutable state. | Pass the cache explicitly, or use a class. | low |
| state_estimation/test/test_contact_matching.py:1, test_external_odometry.py:1, test_memory_bounds.py:1 | format | Module docstring lacks the `Created on` / `@author` header. | Add the header. | low |
| SE/ekf_core.py:62 | format | `OrientationSource( str, Enum )` with a hand-written `__str__`. | `StrEnum` | low |
| SE/state_estimation_node.py:208, 233 | format | `raise RuntimeError` parameter checks; the standard says no checks unless the owner requested them. | Confirm the owner approved these, or remove. | low |
| docs/references/kinematics_dynamics/fd_reference.py:164 | naming | `update_state_semi_implicit_euler` integrates over one interval with no new information. | `integrate_state_semi_implicit_euler` | low |
| docs/references/kinematics_dynamics/*.py (31 fns) | traceability | Pseudocode is present but there is no `Reference:` / `Companion:` and no unit tests. | Add IDs and tests if these are kept as references. | low |
| docs/diagrams/expanded/d_mpc_expanded.py:6-411, d_wbc_split.py:10-359, build_expanded.py:35 | naming / format | Function names have no verb prefix and are abbreviated (`mpc_obs_cmm`, `wbcs_qpa`, `_mterms`). Parameters are single letters (`D`). There are no headers, docstrings or type annotations. | e.g. `build_centroidal_momentum_diagram`, `build_wbc_qp_assembly_diagram`; add headers and docstrings. | low |
| docs/references/legged_control/.../diagram_gen/*.py (about 125 fns) | format | Vendored generator: no headers or docstrings in the project format, and names do not follow the prefixes. | Leave as-is if it is third-party; if not, the same fixes as the row above. | low |
| state_estimation/pseudocode/reference_candidates/ReferenceEquationStubs.hpp:13-40 | format | The Doxygen block is separated from the signature by the pseudocode, which the standard does not allow. It has no `@param` / `@return`, uses `Equation:` instead of `Equation reference:`, and its pseudocode includes validation checks and `solve` rather than the inverse. | Fix if this file is ever adopted (it sits under `#if 0`). | low |

Overall observations:
- The core estimator (`ekf_core`, `odometry_fusion`, `contact`, `robot_model`, `odometry_output`) is in good shape: correct prefixes, Reference/Companion lines on almost every function, and every Companion anchor I checked resolves.
- The biggest gap is in the node layer. `state_estimation_node.py` callbacks hold a lot of untestable filter logic (`imu_callback`, `fuse_external_odometry`, `foot_force_callback`). Moving that into core `update_` functions would fix the thin-layer rule and the unit-test gap together.
- Traceability falls off sharply outside the EKF modules: evaluation, ground_truth, waypoint_follower, gait_commands, synthetic_data, analysis and tools have pseudocode but no `Reference:` / `Companion:` lines.
- `get_` is widely misused for calculations and file I/O in `analysis/` and `tools/`, where `compute_` or `load_` fits.
- I did not rename or suggest renaming any variables.
