# Documentation audit findings, 2026-12-15

Issue: [CTL-CR-ROOT-0005](../../ISSUES.md#ctl-cr-root-0005)

This file collects the candidate findings and unverified descriptions from the two-pass documentation audit on branch `docs/console-help-standards`. That audit changed comments, docstrings, YAML comments and launch-argument descriptions only. Every changed file was checked as follows: typed YAML values, Python syntax trees ignoring docstrings and `description=` strings, and C, C++, CUDA and JavaScript token streams ignoring comments.

The findings below were **not** fixed. Each one is a candidate: recheck it against the implementation and the existing trackers before acting on it. A fix that changes behaviour, an equation, pseudocode or a parameter value needs owner approval.

Severity tags:
- **bug:** the code does the wrong thing.
- **risk:** a likely failure or silent misconfiguration.
- **doc:** the text disagrees with the code.
- **style:** a coding-standard gap.
- **Unverified:** a symbol whose meaning the code, references and companion documents do not establish. Its comment was left unchanged or limited to what is confirmed.

Headings marked "pass 2" come from the second, symbol-by-symbol pass. Unmarked headings come from the first pass.

### terrain_aware_legged_wbc
- WbcNode.hpp isLastTorqueResendable @return omits `now >= lastTime` (WbcNode.cpp ~838); same in pseudocode. doc
- "inner friction pyramid" wording (WbcQpAssembly.hpp:60, WbcNode.cpp ~228 descriptor, tuning_config.yaml) vs selectable outer (design_config friction_pyramid: outer). doc
- wbc.launch.py Returns/pseudocode omit setup_file, extra_overlay_parameters_file, odom_frame, tuning_file; load order omits setup and tuning. doc
- Unverified unit: tuning_config base_acceleration_weight, swing_weight, contact_force_weight (mixed / not stated).

### terrain_aware_legged_mpc
- core_param.yaml subscribers.gait_schedule says "gait_source gait_schedule only"; code subscribes when contact_schedule_source != ocs2_gait_schedule (MpcNode.cpp ~575). doc
- MpcNode.hpp gaitScheduleCallback comment "option A or B"; only A subscribed, B commented out (~578), C none. doc
- presets/touchdown_xy/design_config.yaml:2-3 says core_param.yaml holds the weight; it is tuning_config.yaml. doc
- mpc.launch.py docstring omits setup_file, tuning_file, gait_file, extra_overlay_parameters_file, odom_frame, stand_up. doc
- CostManager.hpp "(0.1 / 5.0 friction cone)" and core_param sqp_threads "(3)" rest on task.info, unopened.

### locomotion_reference
- FootholdPlanner.hpp "arrival (node clock)" vs callbacks storing header stamps (FootholdPlanner.cpp); odometryCallback pseudocode "arrival = now". doc/risk
- FootholdPlanner.cpp:153 traversability_layer declared with terrain-topic descriptor text. doc
- core_param.yaml gait.phi "offset angles" vs fractions of period [0,1) (GaitScheduler.cpp:59). doc
- foothold_planner.launch.py Returns lists 4 of 9 args; gait_scheduler.launch.py:4 "trot" vs any preset; launch docstrings omit setup_file. doc
- go2_foothold_planner_gt_odom.yaml:3-4 banned wording "custom stack", "boardF1". doc
- Unverified: go2.yaml:15-19 leg_offset_x, leg_offset_y, thigh_offset, thigh_length, calf_length: not read by any code. risk (dead config)

### execution_interface / legged_controller_bringup / analysis
- execution_interface.cpp comments on wrong lines (~52, ~58 vs command_timeout / default_kd). doc
- time_series_analysis.py get_aligned_error docstring "heading" vs `heading_deg`; get_rolling_shake "1 s" vs window_s. doc
- controller_stack.launch.py @return lists 4 of 14 args; build_controller_stack lists 5 read values but reads more. doc
- execution_interface core_param.yaml:3-6 describes default_kd which lives in tuning_config.yaml. doc
- analysis/scripts/plotting.py copied from LAB4: no docstrings; owner decision whether first-party.

### state_estimation
- state_estimation_node.py:130 WARN_THROTTLE_S defined never read. style
- waypoint_follower_node.py ~98 FEEDBACK_QOS old comment "only latest pose matters" but RELIABLE depth 10. risk
- tune_noise.py ~57 _CASES comment 3-tuple vs 4-tuple (get_case ~131). doc
- bag_reader.py RunLog.imu_accel/imu_gyro units not set in code.
- launch DeclareLaunchArgument descriptions not yet §11 (pass 2).

### terrain_aware_legged_mpc
- launch/mpc.launch.py:44-47, 110-113 pseudocode stale (omits gait_file; setup_file, tuning_file, overlays, odom_frame, stand_up). doc (pseudocode: owner approval)
- MpcNode.cpp:895-917 clock-jump reset does not clear footholdBias, footholdBiasTime, touchdownHeights (gait-session reset 771-783 does). risk (suspected stale bias after sim restart)
- MpcNode.cpp:627 / MpcNode.hpp modeScheduleCallback + subscription dead (option B commented out); hasReceivedInputs still reads latestModeSequenceTemplate. style
- ReferenceGenerator.hpp:18 deprecated message says unbuilt; CMakeLists.txt:82-84 builds it into mpc_reference. doc
- src/design.md covers only deprecated ReferenceGenerator path; says publish_rate (code update_rate, MpcReferenceNode.cpp:73); no design doc for MpcNode/MPC core. doc
- MpcNode.cpp:200-218 friction_cone code default ocs2 vs shipped building_blocks. style
- design_config.yaml:57 ocs2_gait "same 0.5 s period as gait.yaml" unverified against gait.info (mpc_reference gait period 1.2).

### execution_interface / bringup / analysis pass 2
- connect_controller.sh:35 spawns only effort_controller; node also publishes velocity/kp/kd controllers; hardware keeps stand gains. risk (suspected bug)
- execution_interface.cpp ~83 deprecated joint_damping overrides jointDamping but default_kd still reports its own value. risk
- execution_interface.cpp ~104 commented-out joint-state subscriber. style
- execution_interface.cpp command_timeout, joint_damping, watchdog_clock declared without descriptor description. doc
- execution_interface.md and controller_stack.md pseudocode #L anchors stale. doc
- time_series_analysis.py ~170 footholds time origin differs from other series. risk; :93 max() on empty footholds raises. risk
- trajectory_analysis.py:84, goal_trajectory_analysis.py:79 read only /odom and /state_estimation/odom; other estimate topics exit. risk
- map_analysis.py ~110 searchsorted is next-not-nearest (doc corrected); ~200 legend ">= 20" vs set_over > 20. doc/risk
- check_gyro_chatter.py:196 last sample outside windows on exact multiple; KeyError without IMU topic. risk
- controller_stack.launch.py:85 open() not closed. style
- bringup go2.yaml wbc_node joints "node rejects any other order" unverified.
- Decision: profile overlay keys (mpc.yaml, wbc.yaml, footholds.yaml) not commented, per config-format §11 write-once rule.

### locomotion_reference pass 2
- FootholdPlanner.cpp:200 traversability_layer reuses "Deprecated name of subscribers.terrain.topic_name." descriptor. doc
- FootholdPlanner.cpp:285 descriptor.description assigned then overwritten. style
- FootholdPlanner.cpp:411,425 ages by header stamp vs SwingLegControllerNode.cpp:272,306 by now(); pseudocode FootholdPlanner.cpp:420 says arrival. doc/risk (pseudocode: owner)
- FootholdPlanner.cpp:540 isTerrainFresh terrainAge >= 0 without clockSkewTolerance. risk
- FootholdPlanner.cpp:244,249 + pseudocode 116-117, SwingLegControllerNode.cpp:87-88, GaitScheduler.cpp:50 name removed footholds.yaml/geometry.yaml. doc
- update_rate not validated > 0 (FootholdPlanner.cpp:133, GaitScheduler.cpp:79, SwingLegControllerNode.cpp:101). risk
- GaitScheduler.cpp:135 live gait.preset "" uses unvalidated dutyFactor/phi; computeContactMask may index past phaseOffsets. bug (suspected)
- SwingLegControllerNode.cpp:111 swing_time_fraction not validated (0,1]. risk
- SwingLegControllerNode.cpp:185 robot_pkg no descriptor, conditional declaration. style
- MessageConversions.cpp:241 FootholdResult::isProvisional never published. risk
- FootholdSelector.hpp:80-86 isUnknown, isFromMap, cost uninitialised. style
- FootholdSelector.cpp:326 selectSwingApexHeight returns h_min unclamped to h_max. risk
- Missing Reference:/Companion: lines: FrameTransforms.cpp:13 computeHeadingOrientation; TerrainMap.cpp isInside, getRawElevation, computeElevationSpread, computeMaximumElevationAlongSegment; MessageConversions.cpp conversions (3); LegKinematics.cpp solveInverseKinematics; SwingLegController.cpp computeJointAcceleration (PD, Custom). doc
- Types.hpp:59 enum class Leg unused. style
- GaitScheduler.hpp std::string without <string>. style
- go2.yaml:17-21 leg offset keys never read. style
- Launch pseudocode blocks omit setup_file/tuning_file. doc
- FootholdPlanner.cpp:518 "Waiting for %s%s" no separator. style

### terrain_aware_legged_wbc pass 2
- WbcNode.cpp:839 pseudocode omits now >= lastTime (code :842). doc (pseudocode: owner)
- WbcNode.cpp:263, :387 descriptor strings "inner pyramid", "legubiao's" vs selectable. doc (string change)
- wbc.launch.py:116,118 design_file/overlay_parameters_file descriptions give wrong load position; pseudocode 103-104 omits setup_file, extra overlay, odom_frame. doc
- WbcQpAssembly.hpp:269 pseudocode PL_LOW vs code PL_NONE; WbcQpAssembly.cpp:225 "no regularisation" vs isRegularised. doc (pseudocode: owner)
- WbcCost.hpp:229 pseudocode qdot_j_star_prev update not done by pure function. doc
- WbcCost.hpp:143-145, WbcConstraints.hpp:179-186 pseudocode dccrba/dAg and Pinocchio order vs implementation notes. doc (pseudocode: owner)
- WbcNode.cpp:868/489-491 resetInputs keeps policyOrigin; after backward clock jump same-epoch policy fails isNewer, stuck "Waiting for policy". risk (suspected)
- WbcNode.cpp:823 lower_bound vs upper_bound elsewhere for events at tick time. risk
- WbcNode.hpp:65,68 FrozenContact::mapStamp, position written never read. style
- WbcTick.cpp:182 minimumReciprocalCondition reused as |cos pitch| floor. risk
- WbcCost.cpp:228 gravity hard-coded -9.81 vs model.gravity. risk
- WbcNode.cpp:923 sample.state[9] magic index. style
- WbcConstraints.cpp:149, WbcCost.cpp:156 getFrameId string lookup each tick, unchecked in blocks. style
- WbcConstraints.cpp measured-model blocks lack Reference:/Companion:. doc
- 17 building blocks without direct unit tests (e.g. computeSwingFootAccelerationCommand, computeDesiredBaseAcceleration, computeFootJacobianRateTimesVelocity, convertMeasuredBase, isDesiredJointVelocityPairUsable, computeQpHessian). standards
- WbcQpAssembly.cpp:125-134, WbcConstraints.cpp:202-215 body layout not two-blank-line, compressed for style. style

### terrain_aware_legged_mpc pass 2b
- ReferenceManager.cpp:857-922 buildBaseReferenceTrajectory preview correction inline with hard-coded clamps (0.08 m, 0.20 rad) and rate limits (0.15, 0.50 /s). style/risk
- ReferenceManager.cpp:1659/1681 swingTrajectorySource read without lock. risk (suspected)
- ReferenceManager.cpp:1725-1734 getContactNormal reads plane and footholds under two locks. risk (minor)
- MotionReference.cpp:252-260 buildModeSchedule empty std::function, front() on empty, lengths unchecked. risk (deprecated path)
- MessageConversions.hpp:203 convertFootholdsMessageToFootholds no caller, no size check. risk
- MessageConversions.cpp:102 joints list > 12 overflows fixed 12-vector. risk
- ConstraintsManager.hpp:100 computeFirstContactFrameTangent NaN when n parallel to x_W. risk (low)
- OptimalControlProblem.cpp:1002 kneeFrameNames.at(i) assumes 4 entries. risk
- MpcReferenceNode.cpp:171 publishRate unvalidated; :116 unknown contact_schedule_source falls back silently. risk (deprecated node)
- Header pseudocode out of sync (owner): ReferenceManager.hpp:1014 buildBaseReferenceTrajectory; buildSwingHeightSequences/buildSwingSegments; updateFootholdHeightBias; SwingCollisionConstraints computeSignedDistance(+gradient); MessageConversions.hpp:77 getMessageJointIndices, :209 convertFootholdPlanMessageToFootholds; PredictionModel.hpp:42 computeFootPositions; MpcSolver.hpp:67 buildSqpMpc; MotionReference.cpp:84 [-pi,pi) vs [-pi,pi]. doc
- ReferenceManager.hpp:33-94 stale TODO block; :959/997 dead advancePlanarReferencePose / advanceSpatialReferencePose (latter undefined). style
- ReferenceManager.cpp:1405/1553 local isFootholdApplied inverted name. style
- OptimalControlProblem.cpp:215-253 TerrainClearanceConstraint::isActive reimplements computeSwingPhase. style
- MotionReference module: no traceability, duplicates FrameRotations; FrameRotations.hpp:91 overload not deprecated. style
- CostManager.hpp:153 computeHorizonCost sizes not compared. style
- MpcNode.cpp:520 frictionConeSoftConstraint.mu loaded into barrierWeight (OCS2 naming) needs comment. style
- MpcReferenceNode.hpp:177 terrainReference never written. style
- Unverified: ReferenceManager.hpp:111 derivative-method claims; :148 OCS2 apex formula; robotMass 15.098 kg URDF sum.

### state_estimation (3363899, 9e53b8d)
- state_estimation.launch.py:126-141 launch-arg dict last in `parameters` overrides design/overlay for imu_decimation, orientation_source, twist_frame... risk
- state_estimation_node.py:959-974 covariance_intersection branch ignores covariance layout/scale/dof/min_interval/max_delay; uses current state not pose at t_o. risk
- odometry_fusion.py:39,:86 "PROPOSED not wired" but used (node:445,960). doc
- synthetic_data.py:124 compute_so3_log duplicates ekf_core.py:278; production imports test-data blocks. style
- node docstring "predict then correct per IMU msg" vs every_sample + decimated correction; "filter (the default)" vs YAML imu_tilt. doc
- bag_reader.py:227-230 KeyError if JointState lacks a name; velocity presence from first msg only. risk (suspected)
- test_stance_and_odometry.py:107 never asserts velocity error drops. style
- drive_robot_node.py:93 SENSOR_QOS / odometry_qos "latest only" vs depth 10. style
- probe_gt_links.py:44 world "empty" hard-coded. style
- Unverified: gz_verbosity level meanings; sim_headless `world` resource-path claim.
