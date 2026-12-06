# Log

Newest first. One entry per commit on `main`; "no commit" marks work outside the repository or not yet committed.

- Dec 6th, 2026 (COMMIT_PENDING, custom MPC + WBC walks in simulation: estimator lag and drift, joint damping, clock skew):
    - state_estimation: `sensor_qos_depth` 1 and `imu_decimation` 2 by default (config, launch and code), cutting the odometry latency from 52 to 2 ms and the measured-contact latency from 49 to 1 ms. New `measured_contact_period` (0.005 s in the config, 0 in code): a foot's contact is published on a change, otherwise at most once per period. The node spins on rclpy's `EventsExecutor`: the default executor kept it CPU-bound (272 Hz output). `noise.accel_noise` 0.00625 → 0.2 and `noise.kinematics_noise` 0.02 → 0.005, re-tuned by offline replay of four custom-stack trot bags: height error 4–10 cm RMS → 0.3–0.8 cm, same XY error. Fixed the pre-existing flake8 D205 in `foot_force_callback`.
    - WBC: new `clock_skew_tolerance` (0 in code, 0.005 s in `wbc.yaml`): input stamps up to that far ahead of the node clock count as fresh (Gazebo stamps arrive a few ms ahead). New publisher `ctrl_msgs/joint_velocity_reference`: the policy's planned joint rates of each torque, published just before it.
    - execution_interface: new `joint_damping` parameter (0 in code, 5.5 in the config: legubiao's `default_kd`). Every torque goes out with velocity (the planned joint rates, or zeros), kp 0 and kd on three new forward command controllers (`velocity_controller`, `kp_controller`, `kd_controller`, in the config); the watchdog zeroes them too. Before, the hardware kept the previous controller's kp/kd. New dependency `forward_command_controller`.
    - MPC test: `ImplementationMixesUnderAPlannedTrot` also times the stand mix (update mean and process CPU per solve).
    - Sim (controller-only harness, kept local under `traversability/log/controller_test`): the hand-off is now one atomic `switch_controllers` call. Results: trot in place 5 of 5 runs without a fall; `test_go2_waypoints.sh`'s 2 m square 4 of 4 waypoints (ground-truth distances 0.21–0.38 m); the open-loop timed square completes, with short, drifting sides. Details, best configuration and open items: `docs/notes/mpc_wbc_gap_map_and_sim_findings_2026-12-06.md` §5.
    - Docs: state_estimation README (new parameters, noise, executor), WBC README (new topic and parameter; the stale "callbacks are empty" sentence replaced), `code_vs_design_review.md`.
    - Tests: `colcon test` on locomotion_reference, state_estimation, MPC, WBC and execution_interface: all pass except execution_interface's uncrustify check, which also fails on the previous commit (code_format spacing).

- Dec 6th, 2026 (9b8b7a2, terrain clearance, implementation-mix timing, MPC solve timing, controller-only sim findings):
    - New (design change): swing-foot terrain clearance, the diagram's "Terrain Clearance" box (previously the helper `computeSwingClearanceValue` only). `TerrainClearanceConstraint` (OptimalControlProblem.cpp) is a relaxed-barrier soft state constraint p_z - h_plane(p_xy) - r_foot >= 0, active in the middle 60 % of each planned swing. New `TerrainAwareReferenceManager::getTerrainPlane()`. MpcNode parameters `terrain_clearance` (default false), `terrain_clearance_barrier_weight` and `terrain_clearance_barrier_relaxation` (no defaults; required when enabled). On flat ground the gradient matches finite differences (7e-8) and the trot policy moves by at most 2.4 N.
    - MpcNode logs the `updateMpc` wall time (mean and max) every 200 solves.
    - Tests: `ImplementationMixesUnderAPlannedTrot` (seven OCS2/building-block mixes: timing, and policy against all-OCS2) and `TerrainClearanceKeepsThePolicyOnFlatGroundAndItsGradientMatches`. MPC 50 and WBC 16 tests pass.
    - Fixed the misplaced gravity / touchdownWeight comments in `OptimalControlProblemParameters`.
    - New `docs/notes/mpc_wbc_gap_map_and_sim_findings_2026-12-06.md`: the diagram/equation gap map, the mix timings (analytic building-block friction cone 7.3 ms against OCS2's 10.1 ms; finite-difference dynamics and contact constraints about 34 ms), and the first controller-only Gazebo runs. The custom stack trots for about 1.5 s, then falls. The note gives the causes found: 50 ms estimator lag, MPC LQ 37 ms in the node (21 ms with nThreads 8), and dispatch-gate rejections.
    - Machine: `ros-jazzy-effort-controllers` installed with rosdep (execution_interface dependency; it was missing).

- Dec 6th, 2026 (ef8ee54, unit tests, three solver/WBC bugs found by them, code_format pass, rosdep/CMake audit):
    - Unit tests (gtest, no ROS running; all pass). WBC: new `TestWbcModel` (mass matrix, gravity, foot Jacobian and drift vs finite differences, A_G vs the MPC's, Adot_G vs finite difference, dynamics rows vs `rnea`) and `TestWbcTick` (standing and trot ticks accepted, friction pyramid, rejections, joint-rate history, row tolerances, record buffers, policy message round trip); `TestWbcMathematics` converted to gtest. MPC: new `TestMpcSolve` (whole MPC assembled as `MpcNode` does: standing solve, planned trot reaches the policy, OCS2 vs building blocks per term, touchdown target, planned-schedule extension).
    - Bug, MPC (design change): `TerrainAwareReferenceManager::modifyReferences` replaced the planned schedule with reference.info's STANCE gait on every solve, so the solver and the WBC never saw the gait scheduler's trot. It now keeps the planned schedule once one is set (`setModeSchedule` overrides set `hasPlannedModeSchedule`).
    - Bug, MPC: the gait scheduler's window (one 0.6 s period) is shorter than the 1 s horizon, so the last planned swing had no touchdown and OCS2's swing planner throws. New `extendPlannedContactSchedule` repeats the planned cycle past the window (called in `MpcNode::mpcUpdate` before `buildOcs2ModeSchedule`). `buildOcs2ModeSchedule`'s doc corrected: OCS2 does not tile its template past the last switch.
    - Bug, MPC: the extended schedule must end in stance, or OCS2's swing planner throws ("touch-down for last swing not defined") when the horizon ends mid-swing. `extendPlannedContactSchedule` appends a closing stance after the last repeated phase, and `modifyReferences` appends one when a planned schedule ends in a swing (tests that hand it such a schedule pass again).
    - Bug, MPC (design change): the building-block friction cone was `ConstraintOrder::Linear`, so OCS2's relaxed-barrier penalty had no curvature and stance forces were squeezed by +/-3.6 N against OCS2. New analytic `computeFrictionConeGradient` / `computeFrictionConeHessian` (ConstraintsManager); the term is now quadratic. OCS2 and building-block policies agree to 2e-8 N for every term.
    - Bug, OCS2 (vendored in traversability, `src/ocs2`): `TrajectorySpreading::set` let its search index pass the last active mode when the new schedule's leading mode is not in the old active window, handing `std::mismatch` a reversed range (segfault in `adjustTrajectory`). Loop bound patched to `oldLastActiveModeIndex`; with no match it now erases the old trajectory, the intended path. A planned window rebuilt without history triggered it; regression test `ScheduleWithoutHistorySurvivesTrajectorySpreading`. The trot test now merges windows with `updatePlannedContactSchedule`, as `MpcNode` does.
    - Tests: MPC 48, WBC 16, locomotion_reference 50, all pass (`colcon test`, memory-capped).
    - Also committed here: the Dec 6th Go2 MPC/WBC wiring entry below (it was not committed before).
    - Bug, WBC (design change): on the OCS2 model's translation + ZYX composite root, Pinocchio's `getFrameJacobianTimeVariation( LOCAL_WORLD_ALIGNED ) * v` and `dccrba`'s `dAg` are wrong (0.24 m/s^2 and 1.2 off the finite differences; correct on a free-flyer). `computeFootJacobianRateTimesVelocity` now returns the classical foot acceleration at a = 0 (bias + omega x pdot); `computeCentroidalMomentumMatrixRate` is a central difference of `computeCentroidalMap` along v. Signatures unchanged.
    - code_format pass on the Codex snippets: MPC foothold acceptance block, parameter block (`declareImplementation`, descriptions on every selector), `TouchdownPositionCost`, `getTouchdownTarget` (Doxygen), `getMessageJointIndices`; locomotion_reference `FootholdPlanner` (gait validity, terrain header, plan provenance) and `GaitScheduler` (session, revision, phase ids); state_estimation `foot_force_callback` (renamed `__contact_publisher` to `__measured_contact_publisher`). Behaviour unchanged except where listed above.
    - rosdep/CMake: every key resolves. Added missing direct dependencies (boost in locomotion_reference; pinocchio and launch tools in the MPC; grid_map_msgs/core, ocs2_core/oc/centroidal_model/pinocchio_interface, boost and launch tools in the WBC; broadcasters and the interfaces package in state_estimation; controller_manager, effort_controllers, ros2controlcli in execution_interface). execution_interface installs `config/` and `connect_controller.sh`, drops a nonexistent include directory, and the script no longer sources a hard-coded `/home/mgeisel/...` workspace.

- Dec 6th, 2026 (no commit, Go2 MPC/WBC wiring completed on top of `ba027bf`; builds, not run):
    - WBC: `WbcSampling.cpp` added to the library (the checkpoint did not compile it). New `config/wbc.yaml` (values with a cited source), `config/wbc_commissioning.yaml` (every unverified age, tolerance, conditioning floor and task weight as `.nan`; the node names all of them and refuses to start) and `launch/wbc.launch.py`, which no existing launch or script starts.
    - WBC: task weights are commissioning parameters instead of squared `task.info` multipliers; odometry and torque topics relative again (`odom`, `ctrl_msgs/torque_output`); `world_up` treats measured contact as a diagnostic only; joint-rate history advances on each admitted sample; pseudocode in every new function.
    - MPC: `touchdown_xy_tracking` defaults off (it was on with a rejected zero weight, so the node could not start); the weight has no default. Overlay `config/mpc_touchdown_xy.yaml` and launch argument `overlay_parameters_file`. Cited defaults for the new acceptance parameters in `mpc.yaml`; null guard on the gait record.
    - Companions: `wbc_pseudo.md` implementation-status table (signature differences kept, not renamed), `WbcCost.md`, `WbcQpAssembly.md`, `OptimalControlProblem.md` section 7a, `ReferenceManager.md` names, handoff completion note.
    - Built with colcon: interfaces, locomotion_reference, state_estimation, terrain_aware_legged_mpc, terrain_aware_legged_wbc, execution_interface.

- Dec 5th, 2026 (no commit, expanded MPC child diagrams and WBC five-part split):
    - New folder `docs/diagrams/expanded/` with 20 diagram views (.drawio and .svg), built with the EECE555x_Project_Diagrams generator, which is imported read-only. Nothing in that repository was edited.
    - MPC: 11 child diagrams, one for each box that hides several steps inside one OCS2 or Pinocchio call:
        - Centroidal Momentum Matrix;
        - Terrain Parameters;
        - Swing Reference Adaptation;
        - Pre-Computation;
        - Foot Kinematics;
        - Derivative Generation (CppAD and finite differences);
        - LQ Approximation;
        - QP Solve (HPIPM);
        - Step-Length Search;
        - Policy Generation;
        - MPC Update.
    - WBC: an alternative five-part split, made of:
        - Model Evaluation, with Desired and Measured children;
        - Constraints (all hard);
        - Tracking Tasks (soft, weighted least squares);
        - QP Assembly;
        - QP Solve & Torque Extraction, with a qpOASES child (REVIEW).
    - `build_expanded.py`, `d_mpc_expanded.py`, `d_wbc_split.py`; `README.md` maps each view to its parent box, code functions and equation sections, and lists the REVIEW flags. All 20 views pass the generator's validation.

- Dec 5th, 2026 (no commit, Go2 MPC review items integrated, OCS2 and building-block paths):
    - Every review suggestion is integrated, with the decisions given: terrain from the stance footholds, `computeCombinedFrictionConeCost`, OCS2's defect sign, the zero-velocity position gain, `rotateBaseVectorToWorld`, swing heights minus the 0.02 m foot radius.
    - Interchangeable implementations: where the diagrams or the equation reference spell out steps that OCS2 does in one call, both run. `enum class Implementation { Ocs2, BuildingBlocks }` and one REVIEW block in the `MpcNode` constructor select:
        - the observation path (default building blocks);
        - the terrain source (default T2);
        - the swing height source (default terrain aware);
        - the prediction model, tracking cost, friction cone and contact constraints (default OCS2).
    - New `BuildingBlockTerms.hpp/.cpp`: OCS2 dynamics, cost and constraint classes built from this package's functions, with central finite-difference derivatives (the tracking cost and zero force are analytic). The friction cone uses the terrain-plane normal. New companion `pseudocode/BuildingBlockTerms.md`.
    - Interfaces: new `Foothold.msg` and `FootholdPlan.msg`, with the `geometry_msgs` dependency. `locomotion_reference` builds again.
    - ReferenceManager:
        - Terrain plane: `updateFootSupportPositions`, `buildTerrainSupportPoints`, `computeTerrainPlaneFromFootPositions`, `computeTerrainHeightAtPosition`, `computeTerrainAlignedPitchRoll`, `computeTerrainNormal`. Sources T1 (measured stance feet) and T2 (foothold plan) are flagged REVIEW.
        - The base reference follows the plane: height, pitch, roll, vertical velocity.
        - New state-reference helpers.
        - `buildSwingHeightSequences` is implemented and wired through the new `TerrainAwareReferenceManager` (a `modifyReferences` override).
    - MessageConversions:
        - Joint-state checks (`getMessageJointIndices`, throws).
        - Euler/quaternion/matrix conversions.
        - Base/world rotations.
        - `convertFootholdPlanMessageToFootholds`.
    - PredictionModel: `computeFootJacobian`, `buildGeneralizedVelocityFromCentroidalState`, `integrateStateDerivative`. The defect is now F − x_next.
    - OCP: every `set*` takes an `Implementation`. `ProblemImplementation` and the gravity parameter are new. The zero-velocity constraint gets A_x(2, 2) = positionErrorGain when nonzero (REVIEW).
    - MpcNode: new `foot_radius` parameter, a `FootholdPlan` subscription (T2, frame checked), FK support positions each tick, terrain references handed to the reference manager, and joint-state messages validated.
    - Docs:
        - Every companion now shows both stubs of each pair, and all stub signatures and pseudocode were checked against the headers. CentroidalObservation.md is the entry point.
        - The audit was rewritten: swappable pairs, timings, and the legged_control / legubiao / OCS2 comparison including updateMpc against advanceMpc.
        - New `docs/diagram_suggestions.md` (REVIEW; diagrams repo not edited).
        - README, `config/mpc.yaml` and the response doc were updated.
        - The code-format prefix list gained advance, express, sample, rotate, pack and integrate (both copies).
    - Tests: 47 pass, 0 failures. New `test_building_block_terms`, `test_message_conversions`, and five terrain and swing tests.
    - Timing (synthetic inputs): all OCS2, LQ 24 ms (about 37 Hz); all building blocks, LQ 73 ms (about 13 Hz). The OCS2 path measured LQ 8.3 ms earlier the same day. The cause of the tripling is not found: it persists with the terrain features off and on an idle machine, and there is no baseline to bisect.

- Dec 5th, 2026 (no commit, Go2 MPC design review applied):
    - Response: `docs/handoffs/Go2_MPC_Design_Review_Claude_Response.md`, for `Go2_MPC_Design_Review_Claude_Handoff.md`. The renames, the requested stubs and the review items are kept separate in it.
    - Renames: the 26 approved names in the `terrain_aware_legged_mpc` headers, companions and `MpcNode`, and in the docs that cite them (`state_estimation/docs`, `locomotion_reference/docs`, both `companion-doc-format.md`, `DIAGRAM_CODE_ANNOTATIONS.md` in EECE555x_Project_Diagrams). The math is unchanged. W replaces the frame `odom` in the math; ROS names keep `odom`.
    - Stubs and helpers:
        - Implemented: `advancePlanarReferencePose`, `SpatialVelocityCommand`/`SpatialReferencePose`, `getPlanarVelocityCommand`, `convertTwistMessageToSpatialVelocityCommand`, `computeUnwrappedAngle`, `convertRigidBodyStateToCentroidalState`.
        - Declared only: `advanceSpatialReferencePose` and `buildSwingHeightSequences` (the foothold-height gap).
        - FK cross-links added in the headers and companions.
    - `terrain_aware_legged_mpc` implemented. New sources (one per header) build the `mpc_core` library. `MpcNode` loads the Go2 task, builds the OCP from OCS2 classes, runs one SQP iteration per tick and publishes `mpc_policy`. It is registered as a component and as the executable `mpc_node`. New `config/mpc.yaml` and `launch/mpc.launch.py`.
    - Changes the pseudocode did not cover:
        - The zero-velocity config is b = 0, A_v = I (OCS2's default is empty).
        - The OCP builders take a non-const reference manager.
        - New `updatePlannedContactSchedule` and a stance prefix in `buildOcs2ModeSchedule`. Without them the first solve threw: no lift-off time for the swing in progress. `PlannedContactSchedule.windowStartTime` is new.
        - New `computeFootJointJacobian`.
        - `observation.mode` is the planned mode.
    - New `docs/ocs2_equivalence_audit.md`: OCS2 counterparts and a contract trace. It records that the OCS2 shooting defect has the opposite sign. README rewritten.
    - Tests: 4 gtests (30 cases), 0 failures. The explicit and OCS2 centroidal states agree to 1e-9; `buildStateDerivative` and `PinocchioCentroidalDynamics` agree to 1e-8.
    - Smoke test with synthetic inputs: policy published at about 79 Hz (SQP takes about 11 ms per iteration). Not run in Gazebo.

- Dec 5th, 2026 (commit: ff2fbb5, "Kinematics/dynamics references and proposed state_estimation stubs"):
    - New `docs/references/kinematics_dynamics/`, linked from the README. It holds Python Pinocchio reference implementations for the Go2, adapted from the Pinocchio path of the G1 IK (sslab_rl_deployment `PythonIK_Code/NumericalIKSolverG1.py`). Each file runs a self-check:
        - `fk_reference.py`: frame poses, foot positions, Jacobians, J v and J̇ v.
        - `ik_reference.py`: damped least squares on a log6 error, LOCAL Jacobian, step-norm cap, nullspace home term; foot positions to joint angles.
        - `id_reference.py`: M, h, g, RNEA, torques given contact forces, static stance forces.
        - `fd_reference.py`: ABA, solve(M, τ − h), KKT contact forward dynamics, semi-implicit Euler.
    - Self-check results: FK J v against finite differences 1e-6; IK reaches its targets in 3 iterations; RNEA matches M a + h; stand Σ f_z = m g = 148.1 N; FD(ID(a)) = a; a held stand stays still for 0.5 s. Nothing in the ROS packages imports these files.
    - `state_estimation`: 38 proposed stubs, plus an `IntersectionCriterion` enum, for the equations not yet in code. Each stub is marked `# PROPOSED STUB (review): <source>`, has a docstring starting "Proposed stub.", and raises `NotImplementedError`. None is wired into the node or the replay.
        - `contact.py` (9): hysteresis, slip test, contact confidence, touchdown, contact mode.
        - `ekf_core.py` (13): process and measurement noise, stance-only update, error reset, touchdown re-anchoring, flight hold.
        - New `odometry_fusion.py` (12): covariance-intersection fusion of an external odometry.
        - `odometry_output.py` (2) and `ros_conversions.py` (2): the rigid-body state and its covariance, a contact-flags message and odometry-to-pose conversion.
        - Index in the new `state_estimation/docs/proposed_stubs.md`, with open review questions: slip gate, γ form, the ω criterion, contact message design, flight-hold velocity, and the leg Jacobian missing from `robot_model`.
        - design.md (insertions only), companions and `test/design.md` updated; new `test/test_proposed_stubs.py`. 78 tests, 0 failures.

- Dec 5th, 2026 (commit: 90404e3, "ChatGPT handoffs, state output review, state_estimation YAML parameters"):
    - New `docs/handoffs/` for working through the controller stack with ChatGPT and the voice agent: `README.md` (how to use them, shared conventions, pipeline with planned links dashed, cross-package gaps, metadata), `locomotion_reference_handoff.md`, `mpc_handoff.md` and `wbc_handoff.md`. Each is self-contained: architecture, function names (existing or proposed stubs) with the equation each implements, the math in pipeline order, process flow, data contracts, decisions to make, visualisations to ask for, a glossary, and source paths for agents at the bottom. The WBC handoff teaches floating-base dynamics and builds each constraint step by step, with worked examples (1-leg hopper, 2-D and 3-D friction pyramids, hierarchical against weighted QP).
    - Found while writing them (not fixed, listed as decisions in the handoffs):
        - `locomotion_reference` at `41ad5cb` uses `FootholdPlan.msg` and `Foothold.msg`, which are not in `interfaces/traversability_aware_legged_interfaces` or in git history, so devel does not build until they are pushed.
        - The gait schedule covers 0.6 s against the MPC's 1 s horizon.
        - OCS2's `SwitchedModelReferenceManager` overwrites the mode schedule before each solve.
        - The terrain-normal friction cone needs a custom OCS2 constraint class.
        - The WBC weights in `wbc_pseudo` disagree with the headers.
        - Torque limits are bounds in the stubs and inequality rows in the reference.
        - No WBC stubs yet for policy decoding, mode to contact flags, measured state conversion, contact frames or torque output.

- Dec 5th, 2026 (commit: 90404e3, "ChatGPT handoffs, state output review, state_estimation YAML parameters"):
    - `state_estimation/docs/state_output_review.md` (new, linked from `docs/README.md`). It compares the output formats of `state_estimation`, legged_control and quadruped_ros2_control with what `terrain_aware_legged_mpc` reads, and the two reference Kalman filters with ours. All three use the same 36-value rigid-body layout. Gaps found: no measured-contact output for the MPC, the MPC subscribes to `odom` and not `state_estimation/odom`, and `twist_frame: world` would be rotated twice by the MPC. Issues found in QRC: foot-force interfaces listed FL, RL, FR, RR against contacts FL, FR, RL, RR (FR/RL probably swapped, hidden by the trot); `FromOdomTopic` never updates contacts, so `observation.mode` stays 0; orientation and angular-velocity covariances are uninitialised. Review only.
    - `state_estimation`: tunable values of the running nodes moved to ROS parameters in YAML, with the values unchanged:
        - `config/state_estimation.yaml`: `max_dt` 0.1 s, `odometry_qos_depth` 10, `gravity` 9.81 m/s². Gazebo's default is 9.8; the accelerometer bias absorbs the difference. `ekf_core.apply_imu_prediction` and `update_state_estimate` take `gravity` (default `GRAVITY`).
        - `foot_force_threshold` (15 N) was already a parameter; its comment now gives the measured range.
        - New `config/drive_robot.yaml` (`publish_period_s`, `discovery_margin_s`, `joint_motion_rad`, `first_command_timeout_s`, `command_hold_s`) and `config/waypoint_follower.yaml` (`publish_period_s`, `event_subscriber_wait_s`). The scripts start these nodes with `ros2 run`, so the README documents `--params-file`.
        - Kept in code: log throttles, the quaternion-norm guard, the filter's state layout, the controller's stick-to-velocity mapping, the Go2 model constants (they must match the URDF), and the offline analysis tools.
        - Code defaults that still differ from the YAML (unchanged; replay and tools rely on them): `rolling_foot_radius` 0.0 against 0.02, and the `EkfNoise` defaults are the old untuned values.
        - design.md, companions, README and docs updated. 41 tests, 0 failures.

- Dec 5th, 2026 (commit: da6c913, "README: related repositories section"):
    - README: new final section, Related Repositories, linking [traversability](https://gitlab.com/eece5554_rsn_project/traversability) and EECE555x Project Diagrams (also in the table of contents), matching the traversability README.

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `locomotion_reference/docs/known_issue_odom_height.md` (new), linked from the README Notes and `docs/README.md`. It covers the open issue for whoever picks it up: OCS2's Kalman filter pins stance feet at z = 0, so odom height, the elevation map and foothold heights are off by the height climbed. It gives the source and parameters, the cause, the effects on each node, the measurements, what was ruled out (loosening `footHeightSensorNoise`, ground truth, a constant offset) and the options. Not being fixed for now.
    - `locomotion_reference` brought in line with the format guides. Behaviour is unchanged: with comments and whitespace stripped, the sources are identical apart from include order, and the parsed YAML is identical.
        - C++ layout (`if (`, Allman braces, aligned columns, logger spacing) and Doxygen blocks on structs and classes.
        - Launch files have module headers; pep257 runs explicitly, ignoring D202/D400/D413/D415, and is excluded from ament_lint_auto (`AMENT_LINT_AUTO_EXCLUDE`); `flake8.ini` ignores the same rules.
        - `design.md`: pseudocode added to 23 references and declarations copied from the headers. All 106 quoted bodies in `pseudocode/` and `docs/` re-synced. README: docs tree, key files, run-time dependencies, reference links.
        - Proposed, not made: `standingPose` → `buildStandingPose` (test helper), and `explicit` on four constructors.
        - Release build: 101 tests, 0 failures, 37 skipped (same as before).
    - `state_estimation`: remaining gaps fixed: blank lines around logger calls and beside comments, the local functions in `tools/profile_node.py` named by kind, tighter container annotations, design.md section labels and declarations, 137 quoted functions in `pseudocode/` re-synced, `ament_flake8` added to the README dependencies, and mentions of the code format removed. Proposed, not made: `write_metrics_csv` → `save_metrics_csv`. 41 tests, 0 failures.

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `locomotion_reference` foothold height:
        - `config/footholds.yaml`: `selector.foot_height_offset` 0.0 → 0.02 m. The Go2 foot frame is the centre of its 0.02 m collision sphere. In headless Gazebo, it measured 0.020 m above the true surface in all six worlds tested (flat, rough tiles, scattered boards, gentle mesh, the multi-terrain rough patch, Baylands); OCS2's `task.info` has `footRadius 0.02`.
        - `FootholdSelector::solveFoothold`: the no-map fallback now returns `fallbackHeight + footHeightOffset` (it returned `fallbackHeight`), so the fallback is also a foot-frame height. Header, `design.md`, `pseudocode/FootholdSelector.md` and `docs/foothold_planner.md` updated. The code default stays 0.0, and its comment now points to the YAML instead of claiming that the foot frame is the contact point.
        - New `docs/foothold_height_test.md`: method and results. The elevation map reads 2–4 cm below the true surface. The raw D435 cloud is already low with the true base pose, so the bias is in the simulated camera or extrinsic chain, not in the estimator or the mapper. The blind OCS2 controller fell walking onto the scattered boards at 0.18 m/s.
        - New `docs/rough_terrain_proposals.md`: additions from the equation reference (08.01–08.03, 06.01, 08.A4) for the companion documents, with priorities, and the hardcoded values that should move to YAML. Not implemented.
        - `docs/README.md` links the review, the test and the proposals.
        - Confirmed in Gazebo after the change: footholds are 0.020 m above the map. Drift compensation (elevation_mapping_cupy): A/B over 4 runs plus 7 earlier ones shows no consistent difference. Once it slid to −0.12 m; otherwise the map was within the 2–4 cm camera bias. It was briefly turned off in the traversability config, then restored (no net change).
        - Release build passes; `colcon test`: 101 tests, 0 failures (37 skipped).
        - `docs/foothold_height_test.md`: new section on the stairs and ramp. OCS2's odom height does not rise while climbing: the error equals the height climbed (−0.13 m and −0.26 m on the 12° ramp), because its Kalman filter pins stance feet at z = 0. The section lists the options: keep drift compensation on, give the filter the map height under the feet or use `state_estimation`, and the P1 stance-foot anchor. The blind controller fell on the stairs and off the ramp. Raising `footHeightSensorNoise` to 1000 was tested and reverted: odom z wandered +0.13 m in 30 s on flat ground, and the robot sank with it.

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_mpc` now has two contact schedule sources. To switch, comment one out in the `MpcNode` constructor and in the matching `mpcUpdate` pseudo-code line:
        - Option A (active) subscribes to `gait_scheduler/gait_schedule` (`traversability_aware_legged_interfaces/GaitSchedule`), the schedule that `locomotion_reference`'s foothold planner and swing controller also use. It adds `gaitScheduleCallback` and `gaitScheduleSubscription`. The `buildModeSchedule` pseudo-code now says to repeat the last gait period until $t_f$, because the gait scheduler's window (0.6 s) is shorter than the 1 s horizon.
        - Option B (commented out) subscribes to `mpc_mode_schedule` (`ocs2_msgs/ModeSchedule`), an OCS2 gait template like the one OCS2's gait keyboard publisher sends. `convertModeScheduleMessageToModeSchedule` is replaced by `convertModeScheduleMessageToModeSequenceTemplate`. The new `ReferenceManager::buildModeScheduleFromTemplate` tiles the template from t = 0, so its phase matches the gait scheduler's.
        - `buildMpcReferences` takes an `ocs2::ModeSchedule` instead of the planned contact schedule, so either option feeds it.
    - Docs: `pseudocode/MessageConversions.md` block 10 and the new `pseudocode/ReferenceManager.md` block 4 (later blocks renumbered 5–19; signature of block 18 updated); the README node section.
    - Release build of `terrain_aware_legged_mpc` succeeds (`--parallel-workers 1`, `MAKEFLAGS=-j4`). The callbacks are still empty, so nothing was run.
    - Foothold height check: the first attempt (Gazebo GUI, RViz, elevation_mapping_cupy) ran into memory pressure, and systemd-oomd ended the desktop session. It was redone headless (see the entry above).

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `locomotion_reference/docs/code_vs_design_review.md` (new) compares the code with the diagrams (EECE555x_Project_Diagrams `16afc5a`), the 08 equation reference, the package docs, the AI-agent notes and the MPC/WBC consumers. It also answers whether the package should be three nodes: keep the three cores, load them into one multithreaded container now, and move swing into the MPC once it has a reference manager. It is a review only; none of the changes are applied, and nothing else was edited.
    - Checked by hand:
        - The foothold height offset of 0 assumes that the foot frame is the contact point. In the Go2 URDF the foot frame is the centre of a 0.02 m collision sphere.
        - `terrain_aware_legged_mpc` subscribes only to `mpc_mode_schedule`, not to the package's outputs.
        - Nothing subscribes to `swing_leg_controller/joint_positions`.
    - The reviewer's build and test: Release build succeeds; `colcon test` gives 101 tests, 0 failures.

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `state_estimation` brought to the code format, design-document, README and companion-document standards. Topic, node, parameter and executable names are unchanged.
        - Renamed private methods: `DriveRobotNode.__start_schedule_when_ready` → `__initialize_schedule_when_ready`, `WaypointFollowerNode.__fix_origin_when_recorded` → `__set_origin_when_recorded`, `__advance_waypoint` → `__update_waypoint`.
        - Thin ROS layer: messages are built by new `ros_conversions` functions:
            - `convert_state_to_odometry_message`, `convert_odometry_message_to_transform`, `convert_ground_truth_sample_to_odometry_message`;
            - `convert_sticks_to_inputs_message`, `convert_joint_state_message_to_position_array`;
            - `convert_stamp_to_seconds`.

          `ground_truth_node` gains `convert_pose_v_message_to_seconds`, and `odometry_output` gains `compute_pose_covariance` and `compute_twist_covariance`, taken out of the node without changing what is published. The nodes' publish code and callbacks call them.
        - Docstrings, annotations and `# pseudo-code:` blocks on every function in `state_estimation/`, `robot_model/`, `test/`, `launch/` and `tools/` (17 scripts). Docstrings added to the enums `ControllerCommand`, `Scenario`, `TurnMode`, `TwistFrame`, `FollowerPhase` and `FollowerEvent`. Reasons added on the `DEFAULT_*` constants that lacked one; `main( args : list[ str ] | None = None )`. The `build_turn_segments` pseudo-code now says the ramps add 2/3 rx·ramp_time, which is what the code does. `replay.build_replay_inputs` annotates `run` and `kinematics` as `Any`, because the core does not import the ROS bag reader. The unused `numpy` import was removed from `drive_robot_node`.
        - Launch arguments without a description now have one (`urdf_path`, `output_topic`, `use_sim_time`, `world_name`; `sim_headless`: `pkg_description`, `world`, `gz_verbosity`).
        - Lint: new `test/test_flake8.py` and a `[flake8]` section in `setup.cfg`. It keeps ament_flake8's defaults and ignores only the rules the code format breaks on purpose. `package.xml` test_depends on `ament_flake8`. It also fixed `tools/analyze_distance_metric.py` (E305) and `tools/evaluate_run.py` (D401).
        - Tests: `test_pose_and_twist_covariance_blocks` in `test/test_odometry_output.py`.
    - Documentation:
        - `docs/README.md`, `docs/inertial_prediction.md`, `docs/contact_and_kinematic_correction.md`, `docs/odometry_fusion_and_output.md` (new): component documents, one per diagram subcomponent.
        - `pseudocode/<module>.md` (new): companions for the 20 package modules with functions, 137 blocks, each with the full definition under its pseudocode.
        - `state_estimation/design.md` and `robot_model/design.md` regenerated from the source:
            - every function and method is in its inventory;
            - each non-trivial function is expanded with Files, Declaration, Parameters, Returns, Exceptions and the source pseudocode;
            - the hand-written formulations, assumptions and attribute descriptions are kept;
            - expanded sections misplaced under Topics and the duplicated `imu_callback` are gone.
        - New `design.md` in `tools/`, `test/` and `launch/`.
        - `docs/code_vs_design_review.md` (new): the code compared with the diagrams and the equation reference. It is a review only; none of the changes are applied.
        - `README.md`: the OCS2 scripted-run and shadow-mode commands moved to `docs/team_integration.md` (new section "Scripted runs and shadow mode"); Dependencies, File Structure and Key Files updated.
    - Checked:
        - `python3 -m pytest -q test` gives 41 passed, flake8 included.
        - `colcon build --packages-select state_estimation` succeeds.
        - `ros2 launch state_estimation state_estimation.launch.py --show-args` lists every argument with a description.
        - The four executables start (no simulation was running).
        - Every relative link and anchor in the new and changed documents resolves.
    - Open:
        - `tools/profile_node.py` and `tools/analyze_foot_slip.py` already failed to import before this change. The first imports the package before its `sys.path.insert`; the second uses the removed `get_trajectory_at`.
        - `StateEstimationNode.imu_callback` still runs the filter inside the subscription callback, unlike a timer-driven thin layer.

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `locomotion_reference` brought to the code format, design-document, README and companion-document standards. Topic, node and parameter names are unchanged (`/gait_scheduler/gait_schedule`, `/foothold_planner/footholds`, `/swing_leg_controller/joint_positions`).
        - Headers renamed `.h` → `.hpp` with `git mv` (`Constants`, `Types`, `FootholdSelector`, `RaibertHeuristics`, `TerrainMap`, `LegKinematics`, `RobotKinematics`, `SwingTrajectory`); every function declared in a header with Doxygen and defined in a `.cpp`. `GaitScheduleLookup` moved from inline into `src/GaitScheduleLookup.cpp`, with `computeStanceDuration` moved there from the node.
        - Renamed to the prefixes: `getOptimalFootPlacement` → `computeNominalFootholds`, `selectFoothold` → `solveFoothold`, `getCols` → `getColumns`, `toPinocchioConfiguration` → `convertJointVectorToPinocchioConfiguration`; tests renamed to `Test<Name>.cpp`.
        - New building blocks: `FrameTransforms` (`computeHeadingOrientation`, `computeWorldPosition`, `computeFramePosition`), `gait_scheduler/TrotGait` (`isTrotGait`, `computeTrotPhaseIndex`, `buildTrotSchedule`), `computeFilteredBaseVelocity`, `computeSwingDuration`, `computeSwingTime`; `ContactSchedule` (ROS-free `GaitSchedule`) and the `TROT_FL_RR_CONTACTS` / `TROT_FR_RL_CONTACTS` masks.
        - Nodes moved to `src/nodes/` as composable components (`locomotion_reference::GaitScheduler`, `FootholdPlanner`, `SwingLegControllerNode`) with standalone executables of the old names; message conversions in `nodes/MessageConversions`. Callbacks only convert and store; one timer per node does the work (`gait_scheduler` gains `publish_period`, default 0.01 s, the period its timer had hard-coded). `DEFAULT_<PARAMETER>` constants with units and reasons, descriptors on every parameter, relative topics (outputs `~/<topic>`), QoS stated with its reason.
        - Every function body, constructors and callbacks included, has the `// pseudo-code:` block. `RobotKinematics::solveInverseKinematics` now uses the explicit `( J J^T + lambda^2 I ).inverse()` instead of `ldlt().solve`, with the robust form in the pseudocode.
        - Removed: `src/gait_scheduler.cpp`, `src/foothold_planner.cpp`, `src/swing_leg_controller.cpp` (ported into `src/nodes/`); the unused `control_input_msgs` dependency. Added `builtin_interfaces`.
        - `CMakeLists.txt`: static cores (`locomotion_reference_core`, `gait_scheduler_core`, `foothold_planner_core`, `swing_leg_controller_core`, `message_conversions`) and three shared component libraries; uncrustify, cpplint and copyright skipped with the reason (they reject the format's layout); flake8 reads `flake8.ini`, which ignores only style rules.
        - Launch files load each node into its own `component_container`, with `use_sim_time`, `namespace`, `parameters_file` and (foothold, swing) `geometry_file` arguments.
        - Tests: new `TestGaitSchedule`, `TestRaibertHeuristics`, `TestLegKinematics`; swing timing added to `TestSwingTrajectory`. Seven suites, hand-worked expected values.
    - Documentation (all new): `locomotion_reference/README.md` (readme format); `docs/README.md`, `docs/gait_scheduler.md`, `docs/foothold_planner.md`, `docs/swing_leg_controller.md` (component documents: purpose, diagram and contracts, equations, mathematical and algorithmic pseudocode with the implementation under it, verification, rationale); `pseudocode/<File>.md` for the 14 source files with functions (per-source-file companions: one numbered block per function with equation, inputs and outputs, the full definition under its pseudocode, one line of detail); `design.md` in `include/locomotion_reference/` and its four subdirectories, and in `src/`.
    - `README.md`: the `locomotion_reference` lines describe the components in `src/nodes/`; `terrain_aware_legged_mpc/pseudocode/MessageConversions.md` points at `src/nodes/MessageConversions.cpp`.
    - Checked: `colcon build --packages-select locomotion_reference` (Release) succeeds; `colcon test` gives 101 tests, 0 failures (37 skipped: cppcheck and the disabled linters). Earlier in the session the three launch files loaded their components on a private domain and the topic names were confirmed unchanged. Every relative link and anchor in the new documents resolves.
    - Open: `terrain_aware_legged_mpc/pseudocode/` and `terrain_aware_legged_wbc/pseudocode/` predate the restored format (their equations join displays with `\qquad`).

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `locomotion_reference`: `footholds_planner` renamed `foothold_planner` (a noun used as a modifier stays singular, as in `gait_scheduler` and `FootholdSelector`). Moved with `git mv`: `src/foothold_planner.cpp`, `src/foothold_planner/`, `include/locomotion_reference/foothold_planner/`, `test/foothold_planner/`, `launch/foothold_planner.launch.py`. Renamed in the code: the executable, `foothold_planner_core`, the node name and its parameter namespace in `config/footholds.yaml`, the class `FootholdPlanner`, and the topic `/foothold_planner/footholds` (also the default footholds topic of `swing_leg_controller` and the references in `geometry.yaml` and `swing.yaml`). `footholds.yaml` keeps its name, like `gait.yaml` and `swing.yaml`.
    - `README.md`, `docs/notes/ros_topics.md` and `terrain_aware_legged_mpc/pseudocode/MessageConversions.md` use the new names; past changelog entries are unchanged.
    - EECE555x_Project_Diagrams (separate repository): `/foothold_planner/footholds` in `config/diagram_annotations.json` (the generator input) and in the 12 Locomotion Reference and Terrain Processing `.drawio` and `.svg` files; their six PDFs regenerated with `tools/diagram_gen/export_pdf.py <stem ...>` and their six PNGs at 2x with headless Chrome (the `update_pngs.sh` fallback; `rsvg-convert` and Inkscape are not installed), only those six so no other diagram was touched. `pdftotext` finds the new topic and not the old one in each PDF. `tex/main.pdf` is not recompiled.
    - Checked: `colcon build --packages-select locomotion_reference` succeeds; its 4 gtests pass (`test_terrain_map`, `test_foothold_selector`, `test_swing_trajectory`, `test_robot_kinematics`). `flake8` and `uncrustify` fail on every file of the package, renamed or not (the repository's format differs from ament's default style), so not from this rename. The stale `footholds_planner` executable, launch file and build objects were removed from `install/` and `build/`.
    - `docs/coding-standards/companion-doc-format.md`, `docs/coding-standards/README.md`: copied from traversability (byte-identical). The format is the companion-documentation workflow rewrite (traversability 4abb495) plus a restored `## Per-Source-File Companion` section: the one-block-per-function layout (objective, equation with analytical-before-discrete, variables, pseudocode stub, detail), the third-party-wrapper rule, the `computeBaseHeight` example and its conventions. That section has no rule for referring to blocks by number. The equation-layout pointer now links to `design-doc-format.md#equation-layout`. The copy it replaces held no content beyond the rewrite.
    - Checked: every relative link in the format resolves in this repository.

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `README.md`: the `swing_leg_controller` package it described (one composable `SwingLegNode`, `swing_leg_controller_interfaces`) no longer exists; replaced by `locomotion_reference` and its three executables (`gait_scheduler`, `footholds_planner`, `swing_leg_controller`) with their topics as documented in each node's source, in Nodes, the Locomotion Reference status line, File Structure and Key Files. The remaining `swing_leg_controller` mentions name the executable.
    - Same pass: the MPC and WBC packages are described as stubs with composable nodes (`MpcNode`: `odom`, `joint_states`, `cmd_vel`, `mpc_mode_schedule` in, `mpc_policy` out; `WbcNode`: `mpc_policy`, `odom`, `joint_states` in, `ctrl_msgs/torque_output` out) rather than skeletons with no nodes; the interfaces package lists `GaitSchedule` as well as `RigidBodyState`; the MPC README pointer no longer mentions the MPC-MRT interface.
    - Checked: every relative link in the README resolves.

- Dec 5th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - Manifests declare what the code includes, so `rosdep install --from-paths src --ignore-src` installs every system dependency; each `CMakeLists.txt` finds the same packages.
        - `terrain_aware_legged_mpc`: adds `std_msgs`, `builtin_interfaces`, `traversability_aware_legged_interfaces`, `eigen`, `boost` and the eight OCS2 packages its headers include (`ocs2_core`, `ocs2_oc`, `ocs2_mpc`, `ocs2_sqp`, `ocs2_robotic_tools`, `ocs2_pinocchio_interface`, `ocs2_centroidal_model`, `ocs2_legged_robot`). CMake finds Boost explicitly (system, filesystem, log_setup, log) because `ocs2_core` links those targets without exporting them, the same workaround as the QRC controller.
        - `terrain_aware_legged_wbc`: adds `eigen`, `pinocchio` and `qpoases_colcon` (the last two for `WbcConstraints.hpp`, `WbcCost.hpp`, `WbcQpAssembly.hpp`); links `Eigen3::Eigen` and `pinocchio::pinocchio`.
        - `locomotion_reference`: adds `exec_depend` `ament_index_python`, used by its launch file.
        - `execution_interface`, `traversability_aware_legged_interfaces` and `state_estimation` were already complete.
    - `README.md`: Install Dependencies says which dependencies are apt (via rosdep) and which must already be in `src/` (OCS2, `qpoases_colcon`, `control_input_msgs`, `go2_description`, `gz_quadruped_playground`), and adds `rosdep install --simulate`; the Build command names `locomotion_reference` instead of the old `swing_leg_controller` package; Dependencies lists OCS2, qpOASES, Eigen and Boost per package. Other `swing_leg_controller` mentions in the README are still stale.
    - Checked: with nothing sourced, every rosdep key of the repository resolves (`rosdep resolve`) to an apt package except the source packages above; with the workspace sourced, `rosdep check` reports all system dependencies satisfied. `colcon build --packages-select traversability_aware_legged_interfaces terrain_aware_legged_mpc terrain_aware_legged_wbc locomotion_reference` succeeds (the interfaces package is now built in this workspace).

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcConstraints.hpp` (new): the shared types `ContactFlags`, `Task`, `InequalityTask`, `VariableBounds`, `MeasuredModelTerms` (now also the measured foot positions and velocities) and the 7 constraint declarations, pseudocode in the Doxygen blocks, no `.cpp`.
    - `WbcCost.hpp` (new): a `DesiredModelTerms` struct and 11 declarations; adds `computeDesiredModelTerms` (second Pinocchio data; `dccrba`, `centerOfMass`, desired foot positions and velocities), which the markdown lacked.
    - `WbcQpAssembly.hpp` (new): `ConstraintRows`, `QpSolution` and the 8 qpOASES assembly declarations, with the qpOASES calls as pseudocode.
    - `WbcConstraints.md`, `WbcCost.md`, `WbcQpAssembly.md`: linked to the headers; `WbcCost.md` gains block 3 (`computeDesiredModelTerms`), later blocks renumbered and cross-references fixed. A script check confirms every markdown stub has the same signature and pseudocode as its header declaration.
    - Checked: the three headers pass `g++ -std=c++17 -Wall -Wextra -fsyntax-only` against `/opt/openrobots` Pinocchio (`pinocchio/multibody/fwd.hpp`; the old `multibody/model.hpp` path is only under `deprecated/` there) and qpOASES; the only warnings are inside qpOASES. `package.xml` and `CMakeLists.txt` do not yet list Pinocchio or qpOASES.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_wbc/pseudocode/WbcConstraints.md`, `WbcCost.md` and `WbcQpAssembly.md` (new): WBC stubs as companion markdowns only, in the block layout; no headers or `.cpp` yet. The WBC runs as its own node, evaluating the `mpc_policy` message from the MPC node at its tick.
        - `WbcConstraints.md`, 7 blocks: `computeMeasuredModelTerms` (Pinocchio $\mathbf M$, $\mathbf b$, $\mathbf J$, $\dot{\mathbf J}\dot{\mathbf q}$), `buildFloatingBaseDynamicsConstraint`, `buildStanceNoAccelerationConstraint`, `buildSwingZeroForceConstraint`, `buildFrictionPyramidMatrix` ($\mu/\sqrt2$), `buildFrictionPyramidConstraint` (terrain contact frame) and `buildTorqueLimitBounds` (qpOASES variable bounds instead of the running code's 24 rows).
        - `WbcCost.md`, 10 blocks: desired model (`computeDesiredConfiguration`, `computeDesiredVelocity`, `computeDesiredMomentumRate`, `computeDesiredJointAcceleration` with the derivative above the backward difference, `computeDesiredBaseAcceleration`), tasks (`buildBaseAccelerationTask`, `computeSwingFootAccelerationCommand`, `buildSwingFootTask`, `buildContactForceTask`) and `buildWeightedTask` (rows scaled by $\sqrt{w}$; Go2 cost weights $10^4$, 1, 0.0025 to match the running code).
        - `WbcQpAssembly.md`, 8 blocks, with the qpOASES calls as pseudocode: `buildStackedTask`, `computeQpHessian`, `computeQpGradient`, `buildConstraintRows` (equalities as equal bounds), `convertMatrixToRowMajor`, `solveWeightedQp` (`QProblem`, `setToMPC`, `enableEqualities`, `init`, `getPrimalSolution`), `isQpSolutionValid` (status, finiteness, residuals) and `getFeedforwardTorque` ($\mathbf z^*_{30:42}$).
    - Equations from EECE555x_Project_Diagrams `equations_reference/10_wbc/01`, `02`, `proposed/01` and `proposed/02`. The existing `wbc_pseudo.md` and `wbc_pseudo.py` are unchanged.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcSolver.hpp` (new): an `MpcPolicy` struct (primal solution, command data, performance indices) and 5 declarations, no `.cpp`, with the OCS2 calls as pseudocode, for the MPC as its own node: `buildInitializer` (`LeggedRobotInitializer`), `buildSqpMpc` (`SqpMpc` plus the reference manager), `initializeMpc`, `updateMpc` (`mpc.run` on the node timer) and `getMpcPolicy`. A comment block weighs node against thread; the MPC-MRT thread option (`PolicySample`, `buildMpcMrtInterface`, `initializeThreadedMpc`, `updateThreadedMpc`, `updateActivePolicy`, `computePolicySample`) is kept commented out, with a note that its controller half belongs on the WBC tick and the WBC is in `terrain_aware_legged_wbc`.
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp` (new): a `JointVectors` struct and 11 declarations, no `.cpp`: `computeTimeInSeconds`, `convertJointStateMessageToJointVectors` (matched by name), `computeEulerAnglesFromQuaternion`, `computeWorldFrameVector` (odometry twist is in the base frame), `buildRigidBodyState`, `convertRigidBodyStateMessageToRigidBodyState`, `convertTwistMessageToVelocityCommand`, `convertGaitScheduleMessageToPlannedContactSchedule`, `convertFootholdsMessageToFootholds` (normal a flat placeholder), `convertModeScheduleMessageToModeSchedule` (`readModeScheduleMsg`) and `convertMpcPolicyToFlattenedControllerMessage` (`MPC_ROS_Interface::createMpcPolicyMsg`).
    - `terrain_aware_legged_mpc/pseudocode/MpcSolver.md` and `MessageConversions.md`: companions in the block layout, with the node-versus-thread note in the solver's Notes. Equations from EECE555x_Project_Diagrams `equations_reference/09_mpc/01`, `03`, `04`, `proposed/01`, `proposed/04` and `proposed/05`.
    - `MpcSolver.md`: no build note for HPIPM and BLASFEO; `ocs2_sqp` exports `hpipm_catkin` and `blasfeo_catkin` (`ament_export_dependencies`), so `find_package( ocs2_sqp )` brings their headers. Only a manual `g++` check needs them passed by hand.
    - `MpcNode.cpp`: the `mpcUpdate()` pseudocode now names the conversions, `updateMpc`, `getMpcPolicy` and the policy publication.
    - Checked: `MpcSolver.hpp` passes `g++ -std=c++17 -fsyntax-only` against the workspace's OCS2, Pinocchio, `hpipm_catkin` and `blasfeo_catkin` headers; `MessageConversions.hpp` passes with the generated `ocs2_msgs` headers and stand-in headers for `traversability_aware_legged_interfaces` (not built in this workspace); `colcon build --packages-select terrain_aware_legged_mpc` succeeds. `package.xml` and `CMakeLists.txt` still lack the OCS2, Pinocchio and interface dependencies.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp` (was empty): an `OptimalControlProblemParameters` struct ($\mathbf Q$, $\mathbf R$, `ConstraintParameters`, `PenaltyParameters`) and 7 declarations, no `.cpp`, assembling the `ocs2::OptimalControlProblem` as upstream `LeggedRobotInterface::setupOptimalConrolProblem` does: `setPredictionModel` (`LeggedRobotDynamicsAD`), `setTrackingCost` (`LeggedRobotStateInputQuadraticCost`), `buildFootKinematics` (`PinocchioEndEffectorKinematicsCppAd`), `setFrictionConeConstraint` (`FrictionConeConstraint` + `RelaxedBarrierPenalty` as a soft constraint), `setContactConstraints` (zero force, zero velocity, normal velocity), `setPreComputation` and `buildOptimalControlProblem`. At the owner's request their pseudocode is the OCS2 calls themselves.
    - `terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md`: companion in the block layout; the last block shows the continuous problem above the multiple-shooting problem SQP solves. Equations from EECE555x_Project_Diagrams `equations_reference/09_mpc/02`, `03` and `05`.
    - `docs/coding-standards/companion-doc-format.md`: a file that only assembles a third-party library may give the library calls as its pseudocode. Same change in the traversability copy.
    - Checked: the header passes `g++ -std=c++17 -fsyntax-only` against the workspace's OCS2 and Pinocchio headers.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp` (new): a `PenaltyParameters` struct (barrier 0.1 and 5.0) and 8 declarations with their pseudocode in the Doxygen blocks, no `.cpp`: tracking cost (`computeStateDeviation`, `computeInputDeviation`, `computeInputWeight` with $\mathbf J^\top\mathbf R_v\mathbf J$, `computeStageCost`, tentative `computeSwingFootCost`), soft constraints as cost (`computeRelaxedBarrierPenalty`, `computeFrictionConeCost`, moved here from `ConstraintsManager.hpp`) and `computeHorizonCost`.
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp` (new): 10 declarations, no `.cpp`: model quantities (`getConfigurationFromCentroidalState`, `computeFootPositions`, `computeCenterOfMassPosition`), centroidal dynamics for the momentum (`computeMomentumRate`), kinematics for the base and joints (`computeBaseMomentumMatrixInverse`, `computeBasePoseRate`, `getJointRate`), the flow map (`buildStateDerivative`) and its discretization (`computeRungeKutta2Step`, `computeShootingDefect`). Named a prediction model rather than dynamics: only the momentum follows dynamics; joint-level dynamics belongs to the WBC.
    - `ConstraintsManager.hpp`: `computeRelaxedBarrierPenalty` and `computeFrictionConeCost` and the barrier fields of `ConstraintParameters` moved to `CostManager.hpp`; it keeps the friction cone value. `ConstraintsManager.md` regenerated with 13 blocks.
    - `terrain_aware_legged_mpc/pseudocode/CostManager.md` and `PredictionModel.md`: companions in the block layout; the horizon cost (integral vs. node sum) and the interval integration (integral vs. RK2) show the analytical equation above the computed one. Equations from EECE555x_Project_Diagrams `equations_reference/09_mpc/02`, `03`, `proposed/02`, `03`, `04` and `06`.
    - Checked: `CostManager.hpp`, `PredictionModel.hpp` and `ConstraintsManager.hpp` pass `g++ -std=c++17 -fsyntax-only` against the workspace's OCS2 and Pinocchio headers.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CentroidalObservation.hpp` (was empty): a `RigidBodyState` alias (36 values, OCS2 order) and 10 declarations with their pseudocode in the Doxygen blocks, no `.cpp`, following the Observation chain of the References & Observation diagram: convert coordinates (`getGeneralizedConfiguration`, `computeEulerAngleRates`, `buildGeneralizedVelocity`), centroidal momentum (`computeCentroidalMomentumMatrix`, `computeCentroidalMomentum`), normalize the state (`computeNormalizedMomentum`, `computeUnwrappedYaw`, `getCentroidalState`, `buildEstimatedCentroidalState`) and assemble the observation (`buildSystemObservation`, measured mode kept separate from the planned schedule).
    - `terrain_aware_legged_mpc/pseudocode/CentroidalObservation.md`: companion in the block layout; equations from EECE555x_Project_Diagrams `equations_reference/09_mpc/01` and `09_mpc/proposed/02`.
    - Checked: the header passes `g++ -std=c++17 -fsyntax-only` against the workspace's OCS2 (`ocs2_mpc`, `ocs2_pinocchio_interface`) and Pinocchio headers.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp`: the owner's comments kept verbatim; added `#pragma once`, includes (it reuses `ContactFlags` and `Foothold` from `ReferenceManager.hpp`), a `ConstraintParameters` struct ($\mu$ 0.3, $\epsilon^2$ 25 N², barrier 0.1 and 5.0), and 15 declarations with their pseudocode in the Doxygen blocks, no `.cpp`: contact selection (`isFootInStance`), terrain contact frame (`getSurfaceNormal`, `getFrictionCoefficient`, `computeFirstTangent`, `computeSecondTangent`, `buildContactFrame`), friction cone (`computeContactFrameForce`, `computeFrictionConeValue`, `computeRelaxedBarrierPenalty`, `computeFrictionConeCost`), contact equalities (`computeZeroForceResidual`, `computeZeroVelocityResidual`, `computeNormalVelocityResidual`) and tentative terrain terms (`computeTouchdownResidual`, `computeSwingClearanceValue`).
    - `terrain_aware_legged_mpc/pseudocode/ConstraintsManager.md`: companion in the `companion-doc-format.md` block layout, equations from EECE555x_Project_Diagrams `equations_reference/00_foundations/03`, `06_terrain_processing/01`, `09_mpc/02`, `09_mpc/06`, `09_mpc/proposed/03` and `proposed/06`; the friction cone cost shows the continuous integral above the per-node sum.
    - Checked: the header passes `g++ -std=c++17 -fsyntax-only` against the workspace's OCS2 headers.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`: the owner's pseudocode comments kept verbatim; added `#pragma once`, the OCS2 reference includes, the structs `PlannedContactSchedule`, `Foothold`, `BaseEstimate`, `VelocityCommand`, `BaseReferenceSample`, `ReferenceParameters`, `MpcReferences`, and declarations of 18 functions in the owner's five steps (planned contacts, base trajectory, state reference, input reference, OCS2 handoff). Each Doxygen block holds the function's pseudocode; there is no `ReferenceManager.cpp` yet (pseudocode stays in the header until the bodies are written).
    - `terrain_aware_legged_mpc/pseudocode/ReferenceManager.md`: companion in 18 blocks, one per function, each with the objective, the equation (from EECE555x_Project_Diagrams `equations_reference/09_mpc/01` and `proposed/01`), the inputs and outputs, the stub with its pseudocode, and one line of detail; then sources and notes. Stubs are generated from the header so they match it.
    - `docs/coding-standards/companion-doc-format.md`: documents that block layout (no tables, no metadata); listed in `docs/coding-standards/README.md`. Copied to the traversability repository; not yet in github.com/ArcKnight01/coding-standards. The format now asks for the analytical (continuous) equation before any discrete one that the code computes.
    - `ReferenceManager.md` blocks 6 (planar position) and 7 (yaw): the analytical equation and its closed form (the sinc chord of the arc; $\psi_0 + \omega s$) shown above the forward Euler step that is computed.
    - `MpcNode`: an `mpc_rate` parameter (100 Hz) drives a wall timer calling an empty `mpcUpdate()`, whose body holds the pseudocode of one MPC step (check inputs, observation, references, solve, publish the policy). Named like `WbcNode::controlUpdate()`.
    - Checked: `ReferenceManager.hpp` passes `g++ -std=c++17 -fsyntax-only` against the workspace's `ocs2_core`/`ocs2_oc` headers; `colcon build --packages-select terrain_aware_legged_mpc` succeeds. `package.xml` does not yet depend on `ocs2_core`/`ocs2_oc`.

- Dec 4th, 2026 (commit: 9b35784, merge of origin/devel ebe4be0 into local devel 0b317a8):
    - Merged without conflicts; the two sides touch different files.
    - ebe4be0 (geisel-m), "Add locomotion_reference: gait scheduler, footholds planner, swing leg controller": `swing_leg_controller/` replaced by `locomotion_reference/` with three nodes (`gait_scheduler`, `footholds_planner`, `swing_leg_controller`); new `traversability_aware_legged_interfaces/msg/GaitSchedule.msg`; `execution_interface` forwards only 12 finite torques and sends zero torques once if the WBC goes silent; `docs/notes/ros_topics.md` added.
    - 0b317a8, "mpc": `docs/references/pdfs/qpOASES_user_manual.pdf`; empty MPC headers (`CentroidalObservation`, `OptimalControlProblem`, `ReferenceManager`, `TrajectoryReferenceGeneration`) and a commented `ConstraintsManager.hpp` (friction-cone outline); `terrain_aware_legged_mpc/pseudocode/old_traj_ref`; `terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md` and `wbc_pseudo.py`; comment-only TODOs in `MpcNode.cpp` and `WbcNode.cpp`.
    - Not built or tested after the merge.

- Dec 4th, 2026 (commit: b4f6e4b, "Add the WbcNode component scaffold to terrain_aware_legged_wbc"):
    - `terrain_aware_legged_wbc/`: `include/terrain_aware_legged_wbc/WbcNode.hpp` and `src/WbcNode.cpp`, a composable node `wbc_node` scaffolded like `MpcNode`. Subscribes to `mpc_policy` (`ocs2_msgs/msg/MpcFlattenedController`, the MRT input: optimized state, optimized input and mode schedule; reliable, transient local, depth 1), `odom` and `joint_states`; advertises `ctrl_msgs/torque_output` (`std_msgs/msg/Float64MultiArray`, the 12 feedforward torques; best effort, depth 1, as `execution_interface` subscribes). A `control_rate` parameter (200 Hz) drives an empty `controlUpdate()`; all callbacks are empty. Inputs and outputs follow the WBC component diagram and its data dictionary; the terrain contact geometry and measured-contact inputs are TODOs.
    - `CMakeLists.txt` builds and registers `wbc_node_component`; `package.xml` adds `rclcpp_components`, `nav_msgs`, `sensor_msgs`, `std_msgs` and `ocs2_msgs`; `README.md` documents the node.
    - Checked: builds with colcon on Jazzy (no warnings) against the traversability workspace's `ocs2_msgs`; `ros2 component standalone` loads it, and `ros2 node info` lists the three subscriptions and the torque publisher; `control_rate` reads 200.0.

- Dec 4th, 2026 (commit: 349a412, "Foothold offset, MPC/WBC stubs, format conformance and known odom issue"):
    - Added `interfaces/traversability_aware_legged_interfaces/`: an interface-only `ament_cmake` package created with `ros2 pkg create` and set up as in the Jazzy "Creating custom msg and srv files" tutorial. `package.xml` has `rosidl_default_generators` (buildtool), `rosidl_default_runtime` (exec) and `member_of_group rosidl_interface_packages`, MIT. `CMakeLists.txt` lists the interface files explicitly for `rosidl_generate_interfaces` and exports `rosidl_default_runtime`. The package has a `README.md`.
    - Added `msg/RigidBodyState.msg`: a placeholder `float64[36] state` vector. Its comments give the layout of legged_control's `rbdState` (`legged_estimation/StateEstimateBase`) for 12 joints: base ZYX orientation, base position, joint positions, then base angular velocity, base linear velocity and joint velocities.
    - `README.md`: the package added to Nodes, Build, Dependencies, File Structure and Key Files.
    - Before adding it, checked for existing interface packages for legged robots. None is in this repository or in `docs/references/legged_control`; the legged_control reference uses `ocs2_msgs`, and its `legged_interface` is OCS2 C++ code, not messages. The traversability workspace has `control_input_msgs` (quadruped_ros2_control, a keyboard/joystick `Inputs`), `ocs2_msgs` (`MpcObservation`, `MpcState` as `float32[]`) and `ocs2_switched_model_msgs` (gaits). None of these defines a fixed-size rigid-body state.
    - Checked: builds with colcon on Jazzy in a separate workspace; `ros2 interface show` prints the message; the Python class imports with a 36-element float64 array; the C++ header `msg/rigid_body_state.hpp` is generated; `colcon test` gives 4 tests, 0 failures; `rosdep check` reports all dependencies satisfied.

- Dec 3rd, 2026 (commit: eef3954, "Sync the denser Go2 diagrams from EECE555x_Project_Diagrams (9c4ee51)"):
    - `docs/diagrams/`: synced from EECE555x_Project_Diagrams (9c4ee51). Every diagram is regenerated denser: 16 px text, output data outside each dashed group, gaps compacted, and long chains wrapped into bands. MPC and WBC are the new names of the controller groups: `components/Terrain_Aware_Legged_MPC/` and `…_WBC/` are now `components/MPC/` and `components/WBC/`, and the `terrain_aware_legged_*` exports are now `mpc*` and `wbc*`. Also new: `system_level/go2_system_level.*`, the system-level diagram, with one box per component. `exports/` and `all_diagrams.pdf` are regenerated, with one landscape letter page per diagram.
    - `README.md`: MPC (`terrain_aware_legged_mpc`) and WBC (`terrain_aware_legged_wbc`) in the Locomotion note; `system_level/` in File Structure and a Key Files entry for the system-level diagram. The high-level image's alt text names MPC and WBC.
    - `docs/claude-prompts.md`: the onboarding prompt lists the system-level diagrams (`docs/diagrams/system_level/`).
    - `terrain_aware_legged_mpc/README.md`, `terrain_aware_legged_wbc/README.md`: the component diagram is now `docs/diagrams/components/MPC/mpc.svg` / `WBC/wbc.svg`.
    - Checked: every relative diagram link and image in the Markdown files resolves (outside `archive/`); no reference to the old MPC/WBC folders is left outside `archive/` and the changelog.

- Dec 3rd, 2026 (commit: 22a8929, "Sync the corrected diagram description from EECE555x_Project_Diagrams (8f543c9)"):
    - `docs/diagrams/diagram_description.md`, `docs/diagrams/components/DATA_DICTIONARY.md`: synced from EECE555x_Project_Diagrams (8f543c9). The odom → base TF is now credited to the OCS2 controller's `QuadrupedVisualizer` (`odom_to_tf_ros2` runs only with `use_odom_to_tf:=true`); the follower is described at 20 Hz, `pd` by default, rate limits in every mode, minimum forward speed off.

- Dec 3rd, 2026 (commit: 988ef63, "Update the Go2 diagrams to the component hierarchy"):
    - `docs/diagrams/`: the revised Go2 diagrams from EECE555x_Project_Diagrams (7896023): `high_level/`, `low_level/` (combined sheet), `components/` (one diagram per high-level group, sub-components under `subcomponents/`, alternatives under `alternatives/`, `README.md`, `DATA_DICTIONARY.md`), `diagram_description.md`, and `exports/` (PDF and PNG of every diagram; `all_diagrams.pdf` with one landscape letter page each). The previous flat set moved to `docs/diagrams/archive/pre_hierarchy_revision_2026-12-02/`.
    - `README.md`: the high-level diagram with an "Implementation differences" note; `swing_leg_controller` (renamed from `swing-leg-controller`, now with code) in Nodes, Build, Dependencies, File Structure and Key Files; the obsolete package-name note replaced.
    - `terrain_aware_legged_mpc/README.md`, `terrain_aware_legged_wbc/README.md`: the component diagram and a note on what runs instead (legubiao's `ocs2_quadruped_controller`) and where it differs.
    - Checked: every relative link and image in the three READMEs resolves; each note was verified against the source.

- Dec 2nd, 2026 (commit: 63da076, "state_estimation: default output_topic /state_estimation/odom; skip FK tests without Pinocchio"):
    - `state_estimation/`: the estimate now defaults to `/state_estimation/odom` (`config/state_estimation.yaml`, the `output_topic` argument of `launch/state_estimation.launch.py`, and the node's `DEFAULT_OUTPUT_TOPIC`), so the node no longer adds a second publisher to the controller's `/odom` by default. Feeding the OCS2 controller through `FromOdomTopic` needs `output_topic:=/odom` explicitly, as `scripts/run_ocs2_experiment.sh` (`ESTIMATOR=mine`) and the README already pass; shadow mode and the other scripts and tools already use `/state_estimation/odom`. README, `design.md` and `docs/team_integration.md` updated. Same change in the package's own repository.
    - `state_estimation/test/test_robot_model.py`: the tests that use `load_leg_kinematics_model` or the forward kinematics call `get_urdf_path()` first, so they skip instead of raising `NameError` when Pinocchio is missing.
    - Checked: `pytest` passes (39 tests); with Pinocchio's import blocked, `test/test_robot_model.py` gives 5 passed and 7 skipped (5 `NameError` failures before this change); `ros2 launch --show-args` shows the new default.

- Dec 2nd, 2026 (commit: 9534d14, "state_estimation: drop the ament_python buildtool_depend"):
    - `state_estimation/package.xml`: removed `<buildtool_depend>ament_python</buildtool_depend>`. `ament_python` is a build type, not a rosdep key, so `rosdep install` without `-r` (the README's command) failed on it; `<build_type>ament_python</build_type>` stays in `<export>`. Same change in the package's own repository.
    - Checked: in a fresh clone of this branch, the README's `rosdep install --from-paths src --ignore-src --rosdistro jazzy -y` reports no unresolvable keys with the quadruped_ros2_control packages the README requires already built and sourced (it failed on `ament_python` before this change); `state_estimation` builds with colcon and its 39 tests pass.

- Dec 2nd, 2026 (commit: ce4426b, "state_estimation REPORT: Level 2 Phase 3 and Phase 4 sections"):
    - `state_estimation/REPORT.md`: Level 2 Phase 3 (this branch: the merge of `main` at 1556ae6, checks, push) and Phase 4 (the team summary) sections, and a Level 2 summary.
    - Checked: the copy matches the package's own repository; no code changed.

- Dec 2nd, 2026 (commit: 32b7e97, "state_estimation: Level 2 shadow mode, orientation_source and sensor_qos_depth, results"):
    - `state_estimation/`: Level 2 shadow mode and the closed-loop falls. `scripts/run_ocs2_experiment.sh` gains `ESTIMATOR=shadow` (the controller keeps `linear_kalman`; this EKF publishes only `/state_estimation/odom`, no TF), optional CPU pinning (`SIM_CPUS`, `AUX_CPUS`) and `ORIENTATION_SOURCE` / `QOS_DEPTH`; new tools `tools/evaluate_shadow_run.py` (both estimators and an optional offline replay against ground truth, corner distances, distance error over time) and `tools/summarize_level2.py`; `bag_reader.load_odometry_log`. New node parameters, defaults unchanged: `orientation_source` (`filter`; `imu_tilt` and `imu_full` add the IMU's orientation output as an EKF measurement update with `noise.orientation_noise`) and `sensor_qos_depth` (50). Results in `state_estimation/results/level2/`; `REPORT.md` Level 2 sections; README, `design.md` and `docs/team_integration.md` updated.
    - `README.md`: the Usage line for `state_estimation` mentions the shadow-mode comparison.
    - Checked: `pytest` passes (39 tests, 6 new); the three launch files load; replay with the default `orientation_source: filter` is bit-identical to the previous version on 11 recorded bags. In headless Gazebo with OCS2 on this aarch64 VM: in shadow mode the built-in estimator under-reads distance by 12–20 % on the same runs where this EKF reads within 1 % (straight walks live, the square by offline replay); with this EKF in the loop, `orientation_source:=imu_full imu_decimation:=2 sensor_qos_depth:=2` completed 2 of 6 waypoint squares (every other setting 0 of 3). In Gazebo the IMU orientation is the true orientation, so the `imu_*` results are optimistic. Details in `state_estimation/REPORT.md` (Level 2).

- Dec 2nd, 2026 (commit: 4731d66, "Rename RohitThesis.pdf to its bib key, rajput2023m4.pdf"):
    - `docs/references/pdfs/RohitThesis.pdf` renamed `rajput2023m4.pdf`, after its key in `docs/references/tex/master/references_master.bib` and `eece5550/references_eece5550.bib` (Rajput, M.S. thesis, Northeastern 2023). Nothing linked the old name except the Dec 1st entry below, left as written.

- Dec 1st, 2026 (commit: 9283973, "state_estimation REPORT: wording of the Phase 5 review note"):
    - `state_estimation/REPORT.md`: wording of the Phase 5 review note.

- Dec 1st, 2026 (commit: 2b3b5f1, "state_estimation: correct the CppAD compile time in two comments"):
    - `state_estimation/launch/go2_ocs2_headless.launch.py`, `state_estimation/scripts/run_ocs2_experiment.sh`: comments corrected; the first-start CppAD compile takes about 3.5 min on the 4-core aarch64 VM, not 20.
    - Checked: the launch file loads and the script parses (`bash -n`); comments only.

- Dec 1st, 2026 (commit: 1c5d8fa, "state_estimation REPORT: Phase 5 and Phase 6 sections"):
    - `state_estimation/REPORT.md`: Phase 5 (the package in this repository: standards pass, checks, commits, open questions) and Phase 6 (leg inverse kinematics) sections, and a summary table.
    - Checked: the copy matches the package's own repository file for file; no code changed.

- Dec 1st, 2026 (commit: 66ac30e, "Add state_estimation: contact-aided EKF for the Go2 base, OCS2 FromOdomTopic integration"):
    - Added `state_estimation/` (`ament_python`, MIT): a contact-aided error-state EKF for the Go2 floating base (IMU prediction, leg-kinematics correction with foot-force contact at 15 N, optional rolling-foot term, no-contact hold while the robot lies down), its nodes (`state_estimation`, `ground_truth`, and the test drivers `drive_robot` and `waypoint_follower`), the robot model as a ROS-independent subpackage (`state_estimation/robot_model/`: URDF loading through Pinocchio, forward kinematics, analytic leg inverse kinematics with the URDF joint limits, rolling-contact geometry), launch files (estimator, headless unitree_guide simulation, headless OCS2 simulation with a controller parameter override), `config/ocs2_from_odom.yaml` (`estimator_type: "odom"`, so `ocs2_quadruped_controller` reads this package's `/odom` through `FromOdomTopic` without editing go2_description's `gazebo.yaml`), offline replay, evaluation and tuning tools, the scripted run harness `scripts/run_ocs2_experiment.sh`, 33 tests, `design.md` files, `docs/` and `REPORT.md`, and `results/` (metrics, plots and summaries of the recorded runs; the rosbags themselves are not included).
    - `README.md`: the package added to Nodes, Build, Usage, Dependencies, File Structure and Key Files; the planned-dependencies sentence now notes that Pinocchio is declared (`state_estimation/package.xml`).
    - Checked: builds with colcon on Jazzy in the traversability workspace and in a separate workspace; `rosdep check` reports all dependencies satisfied; `pytest` passes (33 tests); all three launch files load (`ros2 launch --show-args`); replay of 40 recorded bags is bit-identical before and after moving the robot model into its subpackage. With the OCS2 controller in headless Gazebo, on this aarch64 VM: with its own `linear_kalman` estimator the robot stands, walks straight and completes a 2 m square of waypoints; with this estimator through `FromOdomTopic` (`twist_frame:=world`, `imu_decimation:=2`) it stands (roll/pitch error 0.35°/0.22°) and walks straight (distance error −0.4 % against −12.7 % for `linear_kalman`), but fell in all three waypoint runs (two at `imu_decimation:=2`, one at 1). Details in `state_estimation/REPORT.md` (Phase 4).

- Dec 1st, 2026 (commit: ad2fcdf, "Add terrain_aware_legged_mpc mixed C++/Python package skeleton"):
    - Added `terrain_aware_legged_mpc/`: an empty mixed C++ and Python package for the terrain-aware NMPC (OCP formulation, OCS2 integration with SQP / HPIPM and the MPC-MRT interface, optimized policy generation), with the same layout as `terrain_aware_legged_wbc/`: `package.xml` (`ament_cmake`, `ament_cmake_python`, `rclcpp`, `rclpy`, MIT; OCS2 and Pinocchio not declared yet), `CMakeLists.txt`, the Python module `terrain_aware_legged_mpc/__init__.py` with the file header, `include/terrain_aware_legged_mpc/`, `src/`, `scripts/`, `launch/`, `config/` and `test/` (each with a `.gitkeep`), and a package `README.md` linking `docs/notes/ocs2-options-underactuated.md`.
    - `README.md`: the package added to Nodes, Build, Dependencies, File Structure and Key Files.
    - Checked: builds with colcon on Jazzy in a separate workspace; `ros2 pkg list` shows it, the Python module imports, `launch/` and `config/` install to `share/`, and `rosdep check` reports all dependencies satisfied. No nodes or tests to run yet.

- Dec 1st, 2026 (commit: 0775bdd, "Add terrain_aware_legged_wbc mixed C++/Python package skeleton"):
    - Added `terrain_aware_legged_wbc/`: an empty mixed C++ and Python package (`ament_cmake` with `ament_cmake_python`, `rclcpp`, `rclpy`, MIT), laid out as `code_format.md` section 6.2.3 describes: `package.xml`, `CMakeLists.txt` (C++17, compile commands exported, Python module installed, commented lines for C++ and Python nodes and tests), the Python module `terrain_aware_legged_wbc/__init__.py` with the file header, `include/terrain_aware_legged_wbc/`, `src/`, `scripts/`, `launch/`, `config/` and `test/` (each with a `.gitkeep`), and a package `README.md`.
    - `README.md`: the package added to Nodes, Build, Dependencies, File Structure and Key Files.
    - Checked: builds with colcon on Jazzy in a separate workspace; `ros2 pkg list` shows it, the Python module imports, `launch/` and `config/` install to `share/`, and `rosdep check` reports all dependencies satisfied. No nodes or tests to run yet.

- Dec 1st, 2026 (commit: 6dfade6, "commit"):
    - Added `docs/notes/ocs2-options-underactuated.md`: the options OCS2 (`ros2` at 88ce706) offers for the MPC (multiple shooting vs DDP rollouts; SQP + HPIPM, IPM, SLP + PIPG, SLQ / iLQR; integrators; hard, soft and augmented-Lagrangian constraints; `FullCentroidalDynamics` vs `SingleRigidBodyDynamics` vs user-defined models; fixed mode sequence; MRT, feedback policy, real-time iteration, terminal cost), each mapped to the corresponding section of Tedrake's Underactuated Robotics notes, and the three MPC decisions left open.
    - `README.md`: the note added to the file tree and Key Files.
    - `.vscode/settings.json` added in the same commit.
    - Checked: every OCS2 source link resolves at 88ce706 and the option names match the workspace copy in traversability `src/ocs2`. The Underactuated contact chapter was cited from its table of contents only.

- Dec 1st, 2026 (commit: ed9ad08, "Add legged_control study: design.md per package, architecture, diagrams"):
    - Added `docs/references/legged_control/`: documentation of [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control) at a7f381c, moved here from traversability `src/reference/legged_control/` (gitignored there). The folder mirrors the upstream package layout: a `design.md` at the root and per package (in the `design-doc-format.md` layout, KaTeX equations and pseudocode checked against the source; 213 source links rewritten to the pinned GitHub commit), `docs/architecture.md` (package roles, threads and topics, OCP / WBC / Kalman filter mathematics, comparison with our Go2 diagrams, `quadruped_ros2_control` reuse list), and `docs/diagrams/` (a copy of the EECE555x_Project_Diagrams generator with `diagrams.py` / `datatypes.py` rewritten and colours reassigned; one high-level and seven component diagrams as `.drawio` + `.svg`, PDF/PNG exports, `DATA_DICTIONARY.md`).
    - `README.md`: the folder added to the file tree and Key Files.
    - Checked: every local link resolves, a sample GitHub link returns 200, and the generator rebuilds from its new location (`build.py cmd`: ALL OK).
 "Synchronize Useful Information with shared project resources"):
    - `docs/Useful Information.md` replaced by the canonical copy from traversability `devel` (925794b, `docs/Useful Information.md`): 134 unique resource URLs (was 113), adding educational resources on underactuated robotics, MPC, path planning, whole-body control, the Raibert heuristic and gait planning, optimal control and OCS2, ETH Zürich Robot Learning, and TF2. No resource was unique to the old copy. SHA-256 of both: e49e2c2854a55526d0e5f5820ab736507d70b46cda37d97b83627c32bfadbf4a.

- Dec 1st, 2026 (commit: 9b73223, "README: cloning, installation and build instructions; full readme-format sections"):
    - `README.md` filled in per `docs/coding-standards/readme-format.md`: badges (ROS 2 Jazzy, Ubuntu 24.04, docs, MIT), Nodes (none yet), Installation with clone instructions (HTTPS, SSH, or `vcs import` from the traversability workspace), rosdep, Build, Usage, Dependencies (from `swing-leg-controller/package.xml`; OCS2, Pinocchio, qpOASES and ROS 2 Control noted as planned, not yet declared), File Structure, Key Files, References, Authors and Contributors, License, and a note on the hyphen in `swing-leg-controller` (REP 144).
    - Checked: the README's clone, rosdep and build commands run in a fresh workspace (rosdep reports nothing missing; `swing-leg-controller` builds); all local links resolve.

- Dec 1st, 2026 (commit: 9b187d4, "Add Claude Code prompts for this repository"):
    - Added `docs/claude-prompts.md`, adapted from the traversability repository's copy for this repository: EECE5550 Mobile Robotics, the GitHub repository and `main` branch (pull requests instead of merge requests), `swing-leg-controller/` and the root package directories as first-party code, legged_control, quadruped_ros2_control, OCS2, Pinocchio and qpOASES as external references, no GPU requirement, and the companion traversability repository for waypoints and example READMEs and design.md files.
    - `README.md`: `docs/claude-prompts.md` added to the file tree and Key Files.

- Dec 1st, 2026 (commit: 1823564, "Archive superseded diagrams; match traversability docs"):
    - Diagrams: only the high-level, low-level and component diagrams from EECE555x_Project_Diagrams (and their `exports/`) are in use. Superseded diagrams moved to `docs/diagrams/archive/`: the former `old/` and the EECE5550 and EECE5554 proposal dataflow diagrams (`archive/eece5550/`, `archive/eece5554/`). `README.md` updated.
    - `docs/coding-standards/example_format.py`: CRLF line endings converted to LF.
    - Checked: every shared file under `docs/` is byte-identical to the traversability repository's copy; the differences are per stack (`diagrams/rosgraph/` and the `eece5554`/`combined` bibliographies only there).

- Dec 1st, 2026 (commit: 6e869ed, "Populate docs: diagrams, format guides, bibliographies and shared documents"):
    - `docs/` populated to match the traversability repository's `docs/`, for the EECE5550 side:
        - `docs/diagrams/`: the Go2 diagrams (high level, low level, one per component, `diagram_description.md`, PNG/PDF `exports/` with `all_diagrams.pdf`, `old/`), copied from traversability `docs/diagrams/` (the same as the EECE555x_Project_Diagrams repository); `eece5550/` adds the EECE5550 proposal dataflow diagrams.
        - `docs/references/tex/eece5550/` and `master/`: bibliographies with a `.tex` each, copied from traversability `references/tex/`; `docs/references/pdfs/RohitThesis.pdf` from traversability `references/pdf/`.
        - `docs/researchpapers.md` and `docs/Useful Information.md`, copied from traversability `docs/`.
        - `docs/coding-standards/`: the format guides, plain copies of github.com/ArcKnight01/coding-standards at 1a64a60 (the maintained version); refresh by copying the files over.
        - `docs/notes/`: empty for now.
    - `README.md`: centered header, packages, file structure, key files, references and licence, following `docs/coding-standards/readme-format.md`.

- Dec 1st, 2026 (commit: 39d9b09, "Added a swing leg controller package", Matt Geisel):
    - `swing-leg-controller/`: `ament_cmake` package skeleton.

- Nov 10th, 2026 (commits: 9dfc359, 411b1e4, 0219a6a, Aidan Carrier):
    - Initial commit: `README.md`, `LICENSE` (MIT), `.gitignore`; project description and contributors.
