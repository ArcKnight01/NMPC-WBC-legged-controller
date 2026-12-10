# Go2 MPC design review

> **Status (2026-12-07):** resolved — answered item by item in Go2_MPC_Design_Review_Claude_Response.md.

## Claude handoff \| December 5, 2026

# Scope and instructions

* Apply the named decisions below to the custom MPC package on devel. Anything skipped or not explicitly approved stays unchanged. No WBC rename pass was completed, and this document is separate from the ChatGPT teaching prompts.  
* Match declarations, call sites, pseudocode, companions, and diagrams only where they already name a changed symbol. Keep math, units, dimensions, ordering, feasibility rules, and runtime behavior unchanged for renames. Use the repo’s code-format rules; ask before splitting a diagram or moving a package, folder, file, or class.  
* Separate the rename pass, requested stubs, and review-only work. Check the repo for each old/new symbol and collisions before editing, then verify references and run relevant checks. No repository edits were made during the call.  
* [Controller source and handoffs (devel)](https://github.com/ArcKnight01/NMPC-WBC-legged-controller/tree/devel/docs/handoffs)  
* [MPC pseudocode companions (devel)](https://github.com/ArcKnight01/NMPC-WBC-legged-controller/tree/devel/terrain_aware_legged_mpc/pseudocode)  
* [MPC component diagrams](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/tree/main/high%20level/components/MPC)

# Renames to apply

## MessageConversions.hpp and MessageConversions.md

* computeTimeInSeconds → convertTimeToSeconds.  
* computeEulerAnglesFromQuaternion → convertQuaternionToZyxEulerAngles.

## CentroidalObservation.hpp and CentroidalObservation.md

* getGeneralizedConfiguration → getGeneralizedConfigurationFromRigidBodyState.  
* computeEulerAngleRates → computeZyxEulerRatesFromWorldAngularVelocity.  
* buildGeneralizedVelocity → buildGeneralizedVelocityFromRigidBodyState.  
* buildEstimatedCentroidalState → buildCentroidalState. Section 9 wrapper only; leave section 8’s getCentroidalState unchanged.  
* buildSystemObservation → buildOcs2SystemObservation.

## ReferenceManager.hpp and ReferenceManager.md

* §1: computeContactMode → computeContactModeFromFlags.  
* §2: computeContactFlags → computeContactFlagsFromMode.  
* buildModeSchedule → buildOcs2ModeSchedule.  
* buildModeScheduleFromTemplate → buildModeScheduleFromOcs2GaitTemplate.  
* computeSampleTime → sampleReferenceHorizonTime.  
* computeNextPlanarPosition → advancePlanarReferencePosition.  
* computeNextYaw → advanceReferenceYaw.  
* supportHeight → terrainHeight. Parameter only; same terrain-elevation input.  
* computeBaseHeight → computeBaseReferenceHeight.  
* buildBaseTrajectory → buildBaseReferenceTrajectory.  
* buildTargetTrajectories → buildOcs2TargetTrajectories.

## ConstraintsManager.hpp and ConstraintsManager.md

* computeFirstTangent → computeFirstContactFrameTangent.  
* computeSecondTangent → computeSecondContactFrameTangent.  
* §7: computeContactFrameForce → expressContactForceInContactFrame.

## CostManager.hpp and CostManager.md

* computeStateDeviation → computeStateTrackingResidual.  
* computeInputDeviation → computeInputTrackingResidual.  
* computeInputWeight → computeInputWeightMatrix.  
* computeStageCost → computeTrackingStageCost.

## PredictionModel.hpp and PredictionModel.md

* computeMomentumRate → computeCentroidalMomentumRateFromContactForces. Preserve gravity and mass normalization.  
* computeBasePoseRate → computeBasePoseRateFromCentroidalKinematics.

# Requested stubs and documentation

* Planar pose step: add advancePlanarReferencePose as a composition helper that calls advancePlanarReferencePosition and advanceReferenceYaw. Keep both primitives. Preserve the current forward-Euler convention: use velocity evaluated at the start-of-step yaw. The wrapper returns x, y and yaw, not a full trajectory.  
* Spatial reference generation: add proposed stubs alongside the planar helpers for the full six-component Twist. Keep planar as the existing default; retain spatial quantities and project to planar only when needed. Decide the command frame, SE(3) integration convention, and terrain-versus-command treatment of vertical motion and tilt before wiring spatial behavior.  
* Angle helper: add or plan a general unwrapAngle helper; retain computeUnwrappedYaw. It should select the equivalent angle closest to a reference angle. Decide placement before sharing it across packages.  
* Rigid-body-to-centroidal conversion: add a thin OCS2-backed stub beside the explicit math path. Proposed wrapper name: convertRigidBodyStateToCentroidalState; verify before adopting. Keep pure conversion separate from yaw continuity and observation assembly.  
* Audit equivalent OCS2 APIs starting with CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel. Retain an explicit math implementation and an OCS2-backed path where appropriate. Compare equivalent outputs for identical inputs and conventions, including frames, ordering and yaw handling; don’t run both in the control loop.  
* Swing and terrain adapters: trace current producer and consumer contracts. If there is a genuine gap, add a proposed stub with companion pseudocode, not runtime wiring. Don’t silently change swing ownership or duplicate an existing converter.  
* Foot forward kinematics: cross-link touchdown and swing-position helpers to the prediction model and buildFootKinematics. Foot position comes from the candidate base pose and joint angles, evaluated at touchdown for the touchdown constraint. The residual/cost consumes that position rather than doing FK again.  
* Terminology: use world frame W in the math and note that the local ROS TF2 frame ID is odom. Preserve literal ROS names, topics, and configuration. Make source and destination explicit for frame operations. compute…Rotation produces a rotation; compute…Transform produces a rigid transform; rotate… applies a rotation to a vector.  
* [OCS2 reference implementation: rigid-body to centroidal conversion](https://github.com/leggedrobotics/ocs2/blob/ros2/ocs2_pinocchio/ocs2_centroidal_model/src/CentroidalModelRbdConversions.cpp)

# Review only: do not apply without a decision

## Observation and diagram conventions

* computeWorldFrameVector: rename considered, exact spelling open. rotateBaseVectorToWorld is the suggested source-to-destination spelling; Aidan also considered world-from-base wording. Keep the quaternion overload for now. Review a matrix overload and the reverse world-to-base operation; the quaternion specifies the rotation, not the quantity being rotated. Defer naming the full point-transform operation.  
* Low priority: ZYX Euler angles to quaternion, Euler angles to rotation matrix, and rotation matrix to Euler angles. Keep the existing joint-state converter; possible future get or reorder-only helper, and explicit errors for missing joint/velocity data, are review only.  
* Consider making CentroidalObservation.md the walkthrough entry point, linking to ROS conversions in diagram order. Keep ROS decoding and centroidal math separate in source. If Estimated ever returns to the wrapper name, review consistent naming for getCentroidalState; don’t restore the withdrawn rename of section 8\.  
* Check world/odom terminology against REP 105 and the project’s actual message and TF frame IDs. Review fixed-size Eigen inside math helpers versus ocs2::vector\_t at OCS2 interfaces; diagram code type and mathematical dimensions should be separate. ocs2::vector\_t aliases Eigen::VectorXd.  
* Review diagram labels “Compute Nominal Body Motion” versus “Generate Base Reference Trajectory,” and “Body Reference Generation” versus “Base Reference Generation.” Use base only where the floating base is meant. Preserve ‘rigid-body state’ and ‘whole-body control’. No global replacement.

## References and terrain

* Keep computeReferenceVelocity; consider computeReferenceVelocityFromHeading later. Keep nominalBaseHeight; consider nominalBaseClearance later. The approved height-function name is computeBaseReferenceHeight and the approved argument name is terrainHeight.  
* Keep getStateReference and buildStateReference; consider packStateReference and buildStateReferenceForSample later. Review whether buildStateReference should compose small momentum, orientation and posture math helpers instead of doing their work inline.  
* Keep setReferenceManagerReferences; review setOcs2References. It sets target trajectories and planned mode schedule only. Footholds, terrain normals and swing data take separate routes.  
* Review terrain-relative height and attitude: choose terrain sampled beneath the desired base XY versus geometry under planned stance feet. This matters on stairs. The current baseline uses zero terrain height and zero roll/pitch; per-foot friction normals are separate.  
* Keep convertFootholdsMessageToFootholds while reviewing the actual foothold message, timestamps, frames, validity and phase association. The stub has an upward placeholder normal and the custom MPC node doesn’t subscribe to the foothold plan. Reuse existing contact-frame math rather than duplicating it.

## Cost, prediction, OCP and solver

* Keep computeFrictionConeCost; review computeCombinedFrictionConeCost or sumStanceFrictionConePenalties. It adds the stance-foot penalties into one stage scalar.  
* Review section 9 of PredictionModel.md: keep RK2/Heun unchanged now; consider a generic RK2 step and a separate integrateStateDerivative wrapper that evaluates both slopes and returns one predicted endpoint.  
* Review section 10’s shooting defect and sign convention. The companion uses guessed next state minus integrated next state; check the opposite-sign OCS2 convention when comparing linearizations. This is dynamics continuity, not tracking error.  
* Keep MpcSolver names. Review updateMpc versus advanceMpc in the reference implementations; compare observation handling, solve, policy buffering and swap. Also compare which MPC features are implemented and active in legged\_control, Legubiao’s controller, and OCS2 versus optional or documented only.  
* Review OptimalControlProblem.md section 3 (buildFootKinematics) and section 5 (setContactConstraints). No approved change. Contact equalities apply according to planned stance/swing for standing, walking and trotting; keep separate from the friction inequality.

# Explicit keeps and separate project note

* Keep convertJointStateMessageToJointVectors, buildRigidBodyState, computeNormalizedMomentum, computeUnwrappedYaw, getCentroidalState, and getConfigurationFromCentroidalState.  
* Keep getStateReference, buildStateReference, computeStanceFootCount, computeFootForceReference, getInputReference, buildInputReference, buildMpcReferences, and the foothold converter.  
* Keep isFootInStance, getSurfaceNormal, getFrictionCoefficient, buildContactFrame, computeNormalVelocityResidual, computeSwingFootCost, computeRelaxedBarrierPenalty, computeFrictionConeCost, and computeHorizonCost. Leave anything else not called out unchanged.  
* Separate elevation-mapping note, not part of the MPC work: use the same frozen pre-scan prior for CPU and CUDA gating, pending review. Unknown-cell initialization remains open.

