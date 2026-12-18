# NMPC-WBC controller issues

### [Open] CTL-BUG-LR-0015 · Planner ground prior admits negative terrain variance
<a id="ctl-bug-lr-0015"></a>

- Type: BUG
- Package: `locomotion_reference`
- Path: `locomotion_reference/src/foothold_planner/GroundPrior.cpp`
- Priority: P2

**Evidence:** Since `a72b9d9`, `applyGroundPrior()` accepts any finite map variance for a finite height. Its fusion divides by the sum of map and prior variance. Negative values can generate negative fused variance and the exact negative of the prior variance yields a zero denominator. The mapper variant rejects negative variance.

**Close when:** Decide and document invalid-variance admission, then cover negative, non-finite, zero and valid variance with focused tests. Runtime behavior was not changed in the Console/traceability pass.

## Active

### [Open] CTL-BUG-LRG-0016 · Planner ground prior refreshes cached joint observations without a freshness check
<a id="ctl-bug-lrg-0016"></a>

- Type: BUG
- Package: `locomotion_reference`
- Path: `locomotion_reference/src/nodes/FootholdPlanner.cpp`
- Priority: P2

**Question or problem:** Planner ground prior refreshes cached joint observations without a freshness check.

**Evidence:** At `382d25c`, `jointStatesCallback()` (594–606) saves only angles, with no stamp. The timer checks schedule and odometry freshness (650–660), but when the optional ground prior is enabled it combines any cached joint vector with the latest base pose and assigns the result the current planning time (708–722). When the joint stream freezes, old kinematics can be fused as fresh support on every scheduled stance tick. The parameter defaults off; this is not evidence of the cause of a historical fall. This differs from invalid map variance in [CTL-BUG-LR-0015](#ctl-bug-lr-0015).

**Required outcome:** Apply the appropriate freshness and alignment checks before fusing support.

**Close when:** Freeze the joint stream with fresh odometry and gait; establish a documented freshness and skew limit for the samples used in forward kinematics, and confirm a stale sample does not refresh support or inject a local prior. Verify nominal stamped observations retain the prior.

### Static review checkout (2026-12-16)

Nested controller `devel` at `0727b7a73ef9affbdfb87ec715d8cce99285d318`, traversability `devel` at `a81126b28e469ed33fe5aa502b58d27865d8b384`. Traversability advanced concurrently to `5dd8c023` in the issue register, test notes and changelog. Both registers had uncommitted entries. Controller working edits affected `default/wbc_commissioning.yaml` and `robust/{footholds,mpc}.yaml`. The robust foothold overlay moved from terrain/filled through filtered/despiked to filtered/plane while the review was in progress. The initial WBC commissioning budget was 1.0 s in the working tree and 0.004 s at HEAD. Traversability also had working edits to mapper and fixed-route settings plus generated run outputs. These observations do not identify settings loaded by a historical binary.

The Go2 launcher passes selected odometry, frames, profile and run overrides. `controller_stack.launch.py:185–238` selects the first file in the profile chain and passes it after package config. The extra foothold overlay comes later. WBC commissioning replaces the package file and is applied last among YAML files. Default and robust both take the paired execution relay, but select different friction/contact geometry, swing implementations and estimator propagation. Compared against Diagrams `5ba1e23`, package pseudocode and applicable local OCS2/Legubiao code. No runtime verification was performed in this review.

### [Open] CTL-BUG-MPC-0107 · Timestamp-matched MPC checks the age of a joint sample it may not use
<a id="ctl-bug-mpc-0107"></a>

- Type: BUG
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcNode.cpp`
- Priority: P1

**Evidence:** At controller `0727b7a`, the freshness check uses `latestJointStates` (947–951), then `observation_matching: stamp_matched` can select an older joint sample and build the observed state without checking that sample (974–987). This defeats the actual-input freshness contract in Diagrams §09.04 (`contract:mpc-source-stamp-freshness`). It does not apply to the default `latest` branch. Do not confuse this with the estimator's independent cached-joint-stamp defect.

**Static follow-up (2026-12-16):** Confirmed by static review. In the custom stack the Go2 profile proceeds through `controller_stack.launch.py:208–213`; `design_config.yaml:67` defaults to `latest`. The opt-in cache keeps one boundary sample (`MpcNode.cpp:671–682`). The latest-stamp check then precedes the at-or-before selection without an age recheck (941–951,974–987). The observation may mix fresh odometry and expired joints before issuing a policy. Compare the actual selected sample against §09.04.

**Close when:** With a fresh odometry sample and a fresh joint sample newer than it, leave only an expired joint sample at or before the odometry stamp. Assert the observation is rejected; separately assert that an in-age matched sample is accepted.

### [Open] CTL-BUG-WBC-0006 · WBC current-tick sampling requires newer measurements than it usually has
<a id="ctl-bug-wbc-0006"></a>

- Type: BUG
- Package: `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_wbc/src/WbcNode.cpp`
- Priority: P2

**Evidence:** At `0727b7a`, opt-in `sample_time: current_tick` chooses the node clock at callback entry (865–885), then tries to interpolate measured base and joint state at that time (906–907). `WbcSampling.hpp:173–177` rejects a time after the newest measurement. An otherwise fresh pair ending before the tick cannot bracket it, even if both satisfy the age and skew thresholds. The default `aligned_state` chooses a common measurement time instead. No assertion this occurred in the reported runs.

**Static follow-up (2026-12-16):** Confirmed by static review, limited to `current_tick`. Go2 default and robust use ROS control timers but retain `aligned_state` (`WbcNode.cpp:469–470,865–907`; design config line 58). Usable measurements ending before the tick fail to bracket it. Compare status and whether a fresh command is dispatched across staggered measurement arrivals.

**Close when:** Exercise both modes using two fresh streams with slightly staggered timestamps, both lagging the tick. Specify the intended causal contract for `current_tick`, and verify it without silently introducing state extrapolation.

### [Open] CTL-BUG-SE-0009 · The default estimator re-stamps cached joint states with IMU time
<a id="ctl-bug-se-0009"></a>

- Type: BUG
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/state_estimation_node.py`
- Priority: P1

**Evidence:** At controller `0727b7a`, the default latest-joint mode builds `(stamp, cached_positions, cached_velocities)` from the current IMU stamp (854–859). The joint-age check therefore reads zero even if the actual joint publisher froze. Timestamp-matched mode instead carries the joint sample stamp. In every-sample mode, IMU-only propagation already occurs before the joint check (841–849); that is separate from using stale kinematics in correction. This is not the joint-history memory issue and has not been tied to the drift runs.

**Static follow-up (2026-12-16):** Confirmed by static review. `0edeeb4` added every-sample propagation and retained the cached-latest correction path. `state_estimation_node.py:841–859` synthesizes the joint stamp from IMU time before FK. The default estimator selects `latest` and `every_sample`; robust changes propagation to `at_tick` and still inherits `latest` (estimator design lines 20,33; robust overlay line 8). Both can admit frozen joints for correction, while direct MPC/WBC joint inputs have their own age gates.

**Close when:** Freeze joint messages while IMU and contacts continue. Assert that expired joint samples do not enter kinematic corrections in either mode and document the intended prediction/output behaviour during and after the gap.

### [Open] CTL-BUG-SE-0010 · Standalone estimator launch requires bringup even with an explicit setup file
<a id="ctl-bug-se-0010"></a>

- Type: BUG
- Package: `state_estimation`, `legged_controller_bringup`
- Path: `state_estimation/launch/state_estimation.launch.py`
- Priority: P2

**Evidence:** At `0727b7a`, lines 92–94 resolve the bringup share directory while constructing the launch description, before an explicit `setup_file` override can be used. The standalone estimator manifest does not depend on bringup, and adding that dependency would run opposite to the existing bringup-to-estimator dependency.

**Static follow-up (2026-12-16):** Confirmed by static review for the standalone launch description (`state_estimation.launch.py:92–94`). The custom Go2 stack already depends on controller bringup, so this boundary cannot explain drift in that launch.

**Close when:** An estimator-only install can inspect and evaluate launch with an explicit setup file, and the existing full Go2 launch still resolves the same default.

### [Review] CTL-DR-EX-0001 · The effort relay cannot tell command age from recent delivery
<a id="ctl-dr-ex-0001"></a>

- Type: DR
- Package: `execution_interface`, `traversability_aware_legged_interfaces`
- Path: `execution_interface/src/execution_interface.cpp`; `interfaces/traversability_aware_legged_interfaces/msg/JointEffortCommand.msg`
- Priority: P1

**Evidence:** At `0727b7a`, `onWBCCommand()` (257–271) accepts finite commands and refreshes the watchdog on callback arrival. The paired message carries no source time, producer session or sequence, so the watchdog detects silence but cannot identify an old command delivered recently. This is an interface limitation, not evidence that stale efforts were sent in a particular run.

**Static follow-up (2026-12-16):** Confirmed by static review. Custom Go2 selects the paired relay (`controller_stack.launch.py:223–226`); the message carries torque and joint-rate reference without source identity/time. `execution_interface.cpp:257–271,283–326` measures callback silence and zeroes once on timeout or rewind, then accepts later valid delivery. The ROS-time profile watchdog can also stop ageing during a sim pause. Compare delay, pause and rewind as separate fixtures against §11.01.

**Close when:** Decide where to enforce source freshness and how to handle restart or clock reset. Test delayed command delivery across watchdog expiry and confirm obsolete commands cannot re-enable effort under the chosen contract.

### [Open] CTL-ISS-MPC-0101 · Build type Release compatibility of the MPC and WBC
<a id="ctl-iss-mpc-0101"></a>

- Type: ISSUE
- Package: `terrain_aware_legged_mpc`, `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_mpc/src/MpcNode.cpp` (wall timer, line 650; solve, line 1246)
- Priority: P2
- Related issues: [CTL-BUG-MPC-0099](#ctl-bug-mpc-0099)

**Question or problem:** The controller was developed and tuned on the README build (no build type). Build type Release
(`-O3 -DNDEBUG`) was first used by an agent session on 2026-12-05 without an owner request. On it, estimated-odometry
runs fell in the settle (4 of 4, 2026-12-15) while ground-truth odometry walked 16/16 in 63-69 s.

**Evidence:** Review of 2026-12-15: no `assert` or `NDEBUG` in our code, no uninitialized members found, no
`-ffast-math` or `-march`. Build type Release cuts the solve from about 120 ms to about 14 ms, so the effective replan
rate rises from about 8 Hz to about 70 Hz; the gains and weights were tuned at about 8 Hz. Hypothesis: the slow solve
low-pass filters the EKF estimate, and the faster replanning passes estimator noise to the feet.

**Static follow-up (2026-12-16):** Unverified. The source tree cannot identify the flags of the installed MPC, WBC, vendored OCS2 or generated derivative libraries used in the cited run. Match build IDs and compile flags before comparing solve latency, command admission, or movement under the Release and README build variants.

**Required outcome:** After every non-Release test: (1) an AddressSanitizer run of the README build shows no memory
error (Eigen and OCS2 bounds checks are off under `NDEBUG`); (2) build type Release runs with estimated odometry, and
with `update_rate` capped near 8 Hz, separate timing from code; (3) a code review lists which parts are build type
Release compatible.

### [Open] CTL-BUG-MPC-0099 · MPC solve never returns with ground-truth odometry and accepted foothold plans
<a id="ctl-bug-mpc-0099"></a>

- Type: BUG
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcNode.cpp`
- Priority: P1
- Related issues: [CTL-BUG-SE-0008](#ctl-bug-se-0008), traversability TRV-BUG-GB-0007

**Question or problem:** With `odometry_source:=gt` and the foothold plan accepted (`terrain_source: foothold_plan`), one
`updateMpc` call stopped returning about 9 s into the Legubiao stand-up. No policy was published afterwards, the node
logged nothing more (single-threaded executor) and the robot held its pose for the rest of the run.

**Evidence:** Runs of 2026-12-15 on `forward_stair`, profile `robust`, `foothold_height_source:=gt`: S1b (bag
`~/bags/tmp/go2_terrain_course_custom_20261215_172607`: 111 policies, the last at 9.4 s sim time), S1c (`sqp_threads: 1`:
the same freeze, so not the OCS2 thread pool), S1d and S1e (freeze; S1e fell in the settle). gdb (S1d, two dumps 5 s
apart): main thread in `MpcNode::mpcUpdate` → `MPC_BASE::run` → `SqpSolver::runImpl` → `setupQuadraticSubproblem`, the
workers at different nodes (`luConstraintProjection`, `rk2SensitivityDiscretization`). The Go2 `task.info` has
`sqpIteration 1`, so one QP setup ran for more than 200 s against about 110 ms normally: a hypothesis is a very large
time grid; the OCS2 libraries have no local symbols, so the grid size was not read. After a rebuild of
`terrain_aware_legged_mpc` (17:45, same source plus a temporary schedule log) the freeze did not recur in three runs
(S1f, S1g, the ground-truth loop), and the logged mode schedule was normal (3-4 events in the horizon, smallest gap
1 ms). The installed library before the rebuild dated from 16:14. Not yet explained.

**Static follow-up (2026-12-16):** Unverified as a current hang. `MpcNode.cpp:1058–1117,1213–1248` shows admission changes the terrain references reaching the common solver, while timing is emitted after a return. The two historical conditions (GT pose and admitted plan) must be reproduced independently and verified from inputs. The current traversability GT-height overlay can itself change whether a plan is usable (traversability LEG-LR-005). Capture one observation, schedule and accepted plan plus phase entry/exit and process build identity.

**Required outcome:** Find the input or build state that makes the QP setup run without end, or show that the 16:14
build was at fault.

**Close when:** The cause is identified and either fixed or shown to be the stale build, and five ground-truth-odometry
runs with accepted foothold plans complete without a freeze. The temporary `DEBUG schedule` log in `MpcNode.cpp`
(marked REVIEW) is removed.

### [Open] CTL-BUG-SE-0008 · Ground-truth odometry is stamped up to 0.47 s ahead of the ROS clock
<a id="ctl-bug-se-0008"></a>

- Type: BUG
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/ground_truth_node.py`
- Priority: P2
- Related issues: [CTL-BUG-MPC-0099](#ctl-bug-mpc-0099)

**Question or problem:** `ground_truth_node` stamps `/ground_truth/odom` with the Gazebo pose message's sim time. That
time leads the `/clock` the ROS nodes run on, so the MPC (`clock_skew_tolerance` 0.02 s) and the foothold planner (0.02
s) reject some samples as future-stamped when they run on ground-truth odometry.

**Evidence:** Stamp minus bag receive time: median -0.004 s, bursts up to +0.288 s (bag
`go2_terrain_course_custom_20261215_173940`) and +0.466 s (`..._172132`); our estimator's `/state_estimation/odom`
never leads by more than 0.002 s. The foothold planner logged "odometry -0.024 s old" (S1b log).

**Static follow-up (2026-12-16):** Narrower than reported. `ground_truth_node.py:113,217–239` uses the Gazebo pose source time, while `MpcNode.cpp:941–951` checks freshness against the node clock. A bag receipt-time difference alone cannot establish the node-clock offset or ordering under increased RTF. Compare Gazebo header, latest received `/clock`, callback ROS time and steady arrival at the consumer. GT scoring-only odometry is outside this admission path.

**Required outcome:** Ground-truth odometry stamped consistently with the ROS clock, or consumers that tolerate the
lead, decided by the owner (ground truth is for evaluation and reference runs).

**Close when:** In a ground-truth-odometry run no `/ground_truth/odom` sample leads the receive time by more than the
consumers' `clock_skew_tolerance`.

### [Review] CTL-DR-MPC-0100 · Terrain pitch alignment halves the speed on rough ground
<a id="ctl-dr-mpc-0100"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `legged_controller_bringup/config/presets/robust/mpc.yaml` (`terrain_attitude.pitch_weight`)
- Priority: P1
- Related issues: traversability TRV-BUG-SE-0003 (drift accumulates while the robot is slow)

**Question or problem:** Should the reference pitch follow the foothold terrain plane ($\alpha_\theta$ =
`terrain_attitude.pitch_weight`)? With it on, the robot slows and stumbles on the rough patch of the terrain course,
and with estimated odometry that is where the drift builds up and the runs fall (owner observation: worse on rough
terrain after the pitch change).

**Evidence:** Two ground-truth-odometry runs of `terrain_course_loop` (2026-12-15, cupy map, exact ground truth
foothold height, profile `robust`, Legubiao stand-up, 0.6 s gait), one change between them:

| `pitch_weight` | Waypoints 7 → 10 | Whole loop | Result |
|---|---|---|---|
| 1.0 (robust) | 38.1 s (12.2, 12.4, 13.5 s per waypoint) | 110.0 s | 16/16 |
| 0.0 | 15.3 s (about 5 s per waypoint, as everywhere else) | 87.0 s | 16/16 |

Logs `~/sim_logs/loop_gtodom_robust_20261215_175412.log` and `loop_gtodom_robust_pitch0_*.log`. On the stairs,
neither weight was tested; the stair stall is LEG-LR-002 (traversability planned improvements).

**Static follow-up (2026-12-16):** Unverified as a speed effect. The working robust profile selects pitch 1, roll 0, preview disabled; `ReferenceManager.cpp:613–625,926` multiplies terrain attitude components and does not directly halve command velocity. Check effective pitch at the first rough patch with identical accepted heights, preview, odometry and gait before comparing traversal speed.

**Required outcome:** Owner decision on `pitch_weight` for `robust` (and `default`), keeping the option configurable.

**Close when:** The decision and its rationale are recorded and the profile matches it.

### [Open] CTL-REF-MPC-0098 · Extract MPC parameter declarations without changing startup behaviour
<a id="ctl-ref-mpc-0098"></a>

- Type: REF
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcNode.cpp`
- Priority: P2

**Question or problem:** Parameter declaration and validation share a large constructor with runtime assembly. Existing symbol reviews do not cover this extraction.

**Evidence:** [MPC node](terrain_aware_legged_mpc/src/MpcNode.cpp).

**Required outcome:** Pilot a package-local parameter declaration/validation file; leave solver lifecycle, reference-manager locks and OCS2 overrides in place.

**Close when:** Parameter names, defaults, declared types, validation order and selectors match before/after; MPC build and package tests pass; trace and CR IDs are preserved.

### [Review] CTL-DR-WBC-0002 · Choose one WBC contact-event boundary across dispatch and retry
<a id="ctl-dr-wbc-0002"></a>

- Type: DR
- Package: `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_wbc/src/WbcNode.cpp`
- Priority: P1

**Question or problem:** The dispatch predicate and retry path use different boundary searches, which can classify equality differently. Whether this caused a failed run is unverified.

**Evidence:** [WBC node](terrain_aware_legged_wbc/src/WbcNode.cpp). Related documentation work: [CTL-TRC-WBC-0001](#ctl-trc-wbc-0001).

**Static follow-up (2026-12-16):** Confirmed by static review. `WbcNode.cpp:823–826` compares lower-bound indices on retry; dispatch at 951 uses upper-bound indices. The vendored OCS2 `ModeSchedule.cpp:50–52` delegates to `Lookup.h:89–91` (lower bound), assigning equality to the earlier interval. Dispatch and retry can disagree exactly at an event; retry effect requires the resend policy and a retained dispatch. Test on adjacent representable times and equality with fresh policy and states.

**Required outcome:** Select the exact OCS2 event convention for sampling, dispatch and retry; keep suppression, resend and watchdog responsibilities distinct.

**Close when:** Record the owner decision and verify before/equal/after event under both relevant selectors, including absent bracketing measurements; record a separate implementation issue if needed.

### [Review] CTL-DR-LRG-0013 · Separate foothold terrain provenance from scheduled touchdown
<a id="ctl-dr-lrg-0013"></a>

- Type: DR
- Package: `locomotion_reference`
- Path: `locomotion_reference/`
- Priority: P2

**Question or problem:** A recent terrain header and a scheduled touchdown do not by themselves prove that a map supplied the chosen foothold or contact normal.

**Evidence:** Locomotion reference planner and published foothold metadata.

**Static follow-up (2026-12-16):** Confirmed by static review. `FootholdPlanner.cpp:463–490,549–551,630–642` retains the grid header separately from selected terrain and publishes touchdown scheduling; `MpcNode.cpp:1065–1117` validates both headers and gait identifiers, then handles each leg independently. Unknown may be filled from stance feet even after header admission. Log per-leg provenance at the MPC consumer, including bias correction and invalid-leg swing fallback.

**Required outcome:** Decide how to mark actual terrain contribution and fallbacks, and keep the proposed body-at-touchdown prediction separate from the current measured-state path.

**Close when:** Compare same-frame fresh, stale and wrong-frame snapshots, verify selected fallback and phase association, and retain distinct exact swing overloads.

### [Review] CTL-CR-SE-0007 · Validate EKF correction, covariance reset and replay boundaries
<a id="ctl-cr-se-0007"></a>

- Type: CR
- Package: `state_estimation`
- Path: `state_estimation/`
- Priority: P1

**Question or problem:** The filter audit calls for checking the reset, measurement timing and drift sensitivity independently of the executor/memory work.

**Evidence:** [Estimator implementation](state_estimation/). Related: [CTL-CR-ROOT-0005](#ctl-cr-root-0005), the documentation audit.

**Static follow-up (2026-12-16):** Narrower than reported. The active correction path calls `apply_error_reset` after injection (`ekf_core.py:1309–1330,1400–1434`). Default sequential odometry computes a residual from historical pose then updates current state (`state_estimation_node.py:1006–1048`), distinct from replaying intervening IMU/contacts. Static review confirms this boundary. Numerical equivalence, conditioning and drift sensitivity remain unverified; test one delayed correction against nominal replay.

**Required outcome:** Check the active nominal-state and error-state paths against the approved equations. Inspect one reset per injection, joint timing, stance selection and bias/drift cases; separate structural refactoring from filter changes.

**Close when:** Document results for both normal and deliberately delayed/drifting inputs, with innovations, covariance and timestamps. Keep unresolved design choices explicit.

### [Open] CTL-BUG-CB-0001 · Flat-ground run overlay left touchdown tracking on, so default would not start without a map
<a id="ctl-bug-cb-0001"></a>

- Type: BUG
- Package: `legged_controller_bringup`
- Path: `legged_controller_bringup/config/run_overlays/flat_ground_mpc.yaml`
- Priority: P1

**Question or problem:** Profile default turns on `touchdown_xy_tracking` (weight 30, 2026-12-17 tuning). With no height map (`mapping_source:=none`, controller_stack `terrain:=flat_ground`) the run overlay sets `terrain_source: flat_ground` but kept tracking on, and `MpcNode.cpp` throws "touchdown_xy_tracking requires terrain_source foothold_plan and a positive finite touchdown_xy_weight".

**Evidence:** [MpcNode.cpp](terrain_aware_legged_mpc/src/MpcNode.cpp#L305); [flat_ground_mpc.yaml](legged_controller_bringup/config/run_overlays/flat_ground_mpc.yaml). Found while writing profile blind (2026-12-17). Fixed the same day: the overlay sets `touchdown_xy_tracking: false`, and profile blind sets it off.

**Required outcome:** Our MPC-WBC controller starts and walks with profile default and mapping_source none, and with profile blind.

**Close when:** A headless go2_flat run with mapping_source none and one with profile blind stand up and walk, with no mpc_node parameter error.

### [Open] CTL-TRC-CB-0002 · Reconcile which execution relay owns each launch profile
<a id="ctl-trc-cb-0002"></a>

- Type: TRC
- Package: `legged_controller_bringup`
- Path: `legged_controller_bringup/`
- Priority: P2

**Question or problem:** The paired effort command and an independently received velocity/effort relay are different contracts. Source links for the watchdog were corrected, but that does not identify the relay for every launch.

**Evidence:** [Execution interface](execution_interface/src/execution_interface.cpp) and controller profile assembly. At controller `977b4e2`, [controller_stack.launch.py](legged_controller_bringup/launch/controller_stack.launch.py#L171) selects the paired relay. [WbcNode.cpp](terrain_aware_legged_wbc/src/WbcNode.cpp#L947) publishes torque and joint-rate reference together; the relay applies damping to the same joint-rate reference and the default and robust YAML select ROS time. Diagrams §11.01 still describes a torque-only or split-arrival path. The paired stack finding does not settle every other launch.

**Static follow-up (2026-12-16):** Confirmed by static review for Go2. The custom stack instantiates the paired effort relay (`controller_stack.launch.py:223–226`), activated at the driver's effort-group hand-off. Legubiao and hybrid keep `ocs2_quadruped_controller` as effort owner (`traversability/src/go2_bringup/launch/lib/fixed_route_test.py:441–453`; route driver lines 394–401). Standalone and hardware relay variants remain unverified.

**Required outcome:** Map each launch profile to the actual relay, its inputs and clock. Correct source and companion references without changing command or watchdog policies.

**Close when:** Each supported profile has one traced command owner; timeout, rewind and no-publish behaviour are attributed to the correct route.

### [Review] CTL-TRC-WBC-0001 · Timer callback companion contract
<a id="ctl-trc-wbc-0001"></a>
<a id="wbc-01"></a>

- Type: TRC
- Package: `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_wbc/`
- Priority: P2
- Legacy ID: `WBC-01` in the NMPC-WBC-legged-controller register

**Question or problem:** Timer callback companion contract

**Evidence:** Original report and references.

The WBC timer callback companion link in source differs from the canonical
lookup. Resolve the intended dispatch or rejected-tick contract and update both
directions of the trace.

[WBC companion](terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md)
· [WBC node](terrain_aware_legged_wbc/src/WbcNode.cpp)

<!-- go2-decision: wbc-control-timer-companion -->

**Static follow-up (2026-12-16):** Confirmed by static review as a contract gap. `WbcNode.cpp:865–907,947–966` separates chosen sample time, dispatch-time age and event checks and a steady-clock budget. The launch places commissioning last (`wbc.launch.py:56–73`). The reviewed working `control_deadline` is 1.0 s versus 0.004 s at HEAD, inherited by `robust` from `default`. Compare the setting against the bag's actual parameters, then log separate rejection reasons. A permissive budget leaves source-age and contact-phase gates active.

**Required outcome:** Verify that the timer callback and companion point to the same approved contract in both directions.

**Close when:** Verify that the timer callback and companion point to the same approved contract in both directions.

### [Review] CTL-DR-MPC-0002 · Friction derivative and terrain normal diagram
<a id="ctl-dr-mpc-0002"></a>
<a id="mpc-02"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2
- Legacy ID: `MPC-02` in the NMPC-WBC-legged-controller register

**Question or problem:** Friction derivative and terrain normal diagram

**Evidence:** Original report and references.

The building-block comparison view describes finite differences and a plane
normal. Current code uses an analytic derivative and a per-foot contact normal.
Confirm which behavior the Design view should specify.

[Building-block MPC terms](terrain_aware_legged_mpc/src/MpcProblemTerms.cpp)

<!-- go2-decision: diagram-labels-vs-code -->

**Static follow-up (2026-12-16):** Confirmed by static review as a configuration-dependent contract. Default takes building-block friction and the robust overlay selects OCS2 friction (`robust/mpc.yaml:8–9`). Diagrams §09.02 documents per-foot contact frames for the project cone. Verify derivatives on a tilted normal, before/at/after a touchdown and near zero tangential force under each available cone selector.

**Required outcome:** Record the selected design and rationale.

**Close when:** Record the selected derivative and normal convention and align the diagram and links.

### [Open] CTL-FEAT-MPC-0003 · Swing collision needs an SDF input
<a id="ctl-feat-mpc-0003"></a>
<a id="mpc-03"></a>

- Type: FEAT
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2
- Legacy ID: `MPC-03` in the NMPC-WBC-legged-controller register

**Question or problem:** Swing collision needs an SDF input

**Evidence:** Original report and references.

The formulation and implementation are indexed, but the MPC node has no wired
signed-distance-field input for the optional path. Close when the upstream data
is wired and a scoped activation check passes.

[MPC node](terrain_aware_legged_mpc/src/MpcNode.cpp)

**Static follow-up (2026-12-16):** Confirmed by static review for opt-in collision checking. `MpcNode.cpp:348–349` and `ReferenceManager.cpp:1818–1840` expose storage with no runtime producer in the node. Grandia §IV-D uses a populated SDF for swing clearance. Grid height and swing apex are distinct paths. Exercise missing, stale, wrong-frame and valid synthetic SDFs before interpreting an enabled-flag sweep.

**Required outcome:** Wire the stamped signed-distance field and verify that the optional collision path activates.

**Close when:** Wire the stamped signed-distance field and verify that the optional collision path activates.

### [Review] CTL-DR-MPC-0004 · Spatial base-reference convention
<a id="ctl-dr-mpc-0004"></a>
<a id="mpc-04"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2
- Legacy ID: `MPC-04` in the NMPC-WBC-legged-controller register

**Question or problem:** Spatial base-reference convention

**Evidence:** Original report and references.

The live MPC carries all six `cmd_vel` components to reference assembly and
projects the command for the active base trajectory. The map-based mode now
applies bounded height and attitude preview around a nominal stance footprint.
Choose the full twist frame, pose integration convention, and timed pose
reference contract before activating spatial command fields. Verify the chosen behavior
with frame and trajectory tests, then compare estimated and commanded attitude
in simulation.

[Reference manager](terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#buildmpcreferences-pseudocode)

**Static follow-up (2026-12-16):** Confirmed by static review as an open design boundary. `ReferenceManager.cpp:796–807,1340–1349` projects a spatial command to body XY and yaw rate before the Go2 reference builder, which rotates planar velocity by heading (726–742). §09.01 covers the active planar projection. Full spatial integration remains a design choice. Compare on a sloped body pose with nonzero vertical/roll/pitch commands.

**Required outcome:** Record the selected design and rationale.

**Close when:** Record the selected twist frame and trajectory convention with frame and trajectory evidence.

### [Review] CTL-CR-ROOT-0001 · Disposition of controller code review findings
<a id="ctl-cr-root-0001"></a>

- Type: CR
- Package: `Repository-wide`
- Path: `.`
- Priority: P2

**Question or problem:** The audit identified deprecated controller paths, proposed blocks without a runtime caller, and coding-standard gaps.

**Evidence:** [Controller code review](CODE_REVIEW.md) records the symbols and caller evidence.

**Required outcome:** Decide the disposition of the findings and link independently scoped changes.

**Close when:** Each review item has a verified correction, a linked follow-up issue, or an accepted rationale.


### [Review] CTL-CR-ROOT-0005 · Findings and unverified descriptions from the documentation audit
<a id="ctl-cr-root-0005"></a>

- Type: CR
- Package: `Repository-wide`
- Path: `docs/reviews/documentation_audit_2026-12-15.md`
- Priority: P2

**Question or problem:** The documentation audit found places where code and documented intent disagree. It also found suspected defects: launch-argument defaults in the state-estimation launch file that always override design and overlay files, a covariance-intersection fusion branch that skips the shared preprocessing, and foothold timing that mixes header stamps with node-clock arrival. Some symbols have meanings the sources do not establish.

**Evidence:** [Documentation audit findings](docs/reviews/documentation_audit_2026-12-15.md) lists each candidate, with path, line, severity and proposed fix, plus the unverified symbols.

**Required outcome:** Confirm or reject each candidate against the implementation. Route confirmed defects to their owning package. Supply or approve meanings for the unverified symbols. Behaviour, equation and pseudocode changes need owner approval.

**Close when:** Each listed item has a verified correction, a linked follow-up issue, or an accepted rationale.
### [Review] CTL-DR-MPC-0001 · Decide how to expose the alternative mode schedule
<a id="ctl-dr-mpc-0001"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2

**Question or problem:** The alternative subscription and schedule construction are disabled in source comments.

**Evidence:** [MPC node implementation](terrain_aware_legged_mpc/src/MpcNode.cpp) and [controller review](CODE_REVIEW.md).

**Static follow-up (2026-12-16):** Confirmed by static review as an opt-in and constrained path. Both inspected profiles select `gait_scheduler`, while `MpcNode.cpp:268–280` admits `ocs2_gait_schedule` only outside the foothold-plan terrain mode because its event IDs do not match that producer. Test each allowed schedule/terrain pair and compare event equality against §08.01 and vendored OCS2.

**Required outcome:** Record the intended dispatch contract and decide whether to retain the alternative as a supported option.

**Close when:** The selected alternative and rationale are recorded and any implementation work has a linked issue.

### [Open] CTL-CR-ROOT-0002 · Review deprecated function: plot_magnetometer_calibration()
<a id="ctl-cr-root-0002"></a>

- Type: CR
- Package: `Repository-wide`
- Path: `analysis/scripts/plotting.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<analysis/scripts/plotting.py#L90>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22analysis%2Fscripts%2Fplotting.py%22%2C%22plot_magnetometer_calibration%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Danalysis%252Fscripts%252Fplotting.py%26line%3D90%26anchor%3DL90.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-ROOT-0003 · Review deprecated function: plot_xy_comparison()
<a id="ctl-cr-root-0003"></a>

- Type: CR
- Package: `Repository-wide`
- Path: `analysis/scripts/plotting.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<analysis/scripts/plotting.py#L184>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22analysis%2Fscripts%2Fplotting.py%22%2C%22plot_xy_comparison%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Danalysis%252Fscripts%252Fplotting.py%26line%3D184%26anchor%3DL184.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-ROOT-0004 · Review deprecated function: plot_time_intervals()
<a id="ctl-cr-root-0004"></a>

- Type: CR
- Package: `Repository-wide`
- Path: `analysis/scripts/plotting.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<analysis/scripts/plotting.py#L214>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22analysis%2Fscripts%2Fplotting.py%22%2C%22plot_time_intervals%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Danalysis%252Fscripts%252Fplotting.py%26line%3D214%26anchor%3DL214.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0001 · Review deprecated function: computeStanceDuration()
<a id="ctl-cr-lrg-0001"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/GaitScheduleLookup.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/GaitScheduleLookup.hpp#L52>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2FGaitScheduleLookup.hpp%22%2C%22computeStanceDuration%22%2C%22double%20computeStanceDuration%28%20const%20ContactSchedule%20%26%20schedule%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252FGaitScheduleLookup.hpp%26line%3D52%26anchor%3DL52.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0002 · Review deprecated method declaration: locomotion_reference::TerrainMap::computeMaximumElevationAlongSegment()
<a id="ctl-cr-lrg-0002"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/foothold_planner/TerrainMap.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/foothold_planner/TerrainMap.hpp#L183>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Ffoothold_planner%2FTerrainMap.hpp%22%2C%22locomotion_reference%3A%3ATerrainMap%3A%3AcomputeMaximumElevationAlongSegment%22%2C%22std%3A%3Aoptional%3Cdouble%3E%20computeMaximumElevationAlongSegment%28%20const%20Eigen%3A%3AVector2d%20%26%20start%2C%20const%20Eigen%3A%3AVector2d%20%26%20end%20%29%20const%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Ffoothold_planner%252FTerrainMap.hpp%26line%3D183%26anchor%3DL183.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0003 · Review deprecated function: isTrotGait()
<a id="ctl-cr-lrg-0003"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp#L25>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fgait_scheduler%2FTrotGait.hpp%22%2C%22isTrotGait%22%2C%22bool%20isTrotGait%28%20double%20dutyFactor%2C%20const%20std%3A%3Avector%3Cdouble%3E%20%26%20phaseOffsets%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fgait_scheduler%252FTrotGait.hpp%26line%3D25%26anchor%3DL25.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0004 · Review deprecated function: computeTrotPhaseIndex()
<a id="ctl-cr-lrg-0004"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp#L35>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fgait_scheduler%2FTrotGait.hpp%22%2C%22computeTrotPhaseIndex%22%2C%22long%20long%20computeTrotPhaseIndex%28%20double%20t%2C%20double%20halfPeriod%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fgait_scheduler%252FTrotGait.hpp%26line%3D35%26anchor%3DL35.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0005 · Review deprecated function: buildTrotSchedule()
<a id="ctl-cr-lrg-0005"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/gait_scheduler/TrotGait.hpp#L48>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fgait_scheduler%2FTrotGait.hpp%22%2C%22buildTrotSchedule%22%2C%22ContactSchedule%20buildTrotSchedule%28%20double%20t%2C%20double%20period%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fgait_scheduler%252FTrotGait.hpp%26line%3D48%26anchor%3DL48.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0006 · Review deprecated class: locomotion_reference::LegKinematics
<a id="ctl-cr-lrg-0006"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp#L46>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fswing_leg_controller%2FLegKinematics.hpp%22%2C%22locomotion_reference%3A%3ALegKinematics%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fswing_leg_controller%252FLegKinematics.hpp%26line%3D46%26anchor%3DL46.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0007 · Review deprecated function: buildJointReference()
<a id="ctl-cr-lrg-0007"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/swing_leg_controller/LegKinematics.hpp#L109>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fswing_leg_controller%2FLegKinematics.hpp%22%2C%22buildJointReference%22%2C%22JointReference%20buildJointReference%28%20const%20LegKinematics%20%26%20legKinematics%2C%20const%20FootReference%20%26%20footReference%2C%20const%20BaseState%20%26%20baseState%2C%20const%20Eigen%3A%3AVector3d%20%26%20jointSeed%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fswing_leg_controller%252FLegKinematics.hpp%26line%3D109%26anchor%3DL109.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0008 · Review deprecated class: locomotion_reference::SwingLegController
<a id="ctl-cr-lrg-0008"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp#L25>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fswing_leg_controller%2FSwingLegController.hpp%22%2C%22locomotion_reference%3A%3ASwingLegController%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fswing_leg_controller%252FSwingLegController.hpp%26line%3D25%26anchor%3DL25.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0009 · Review deprecated class: locomotion_reference::PdSwingLegController
<a id="ctl-cr-lrg-0009"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp#L45>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fswing_leg_controller%2FSwingLegController.hpp%22%2C%22locomotion_reference%3A%3APdSwingLegController%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fswing_leg_controller%252FSwingLegController.hpp%26line%3D45%26anchor%3DL45.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0010 · Review deprecated class: locomotion_reference::CustomSwingLegController
<a id="ctl-cr-lrg-0010"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp#L74>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fswing_leg_controller%2FSwingLegController.hpp%22%2C%22locomotion_reference%3A%3ACustomSwingLegController%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fswing_leg_controller%252FSwingLegController.hpp%26line%3D74%26anchor%3DL74.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0011 · Review deprecated function: buildSwingLegController()
<a id="ctl-cr-lrg-0011"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/include/locomotion_reference/swing_leg_controller/SwingLegController.hpp#L106>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Finclude%2Flocomotion_reference%2Fswing_leg_controller%2FSwingLegController.hpp%22%2C%22buildSwingLegController%22%2C%22std%3A%3Aunique_ptr%3CSwingLegController%3E%20buildSwingLegController%28%20const%20std%3A%3Astring%20%26%20name%2C%20const%20SwingLegGains%20%26%20gains%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Finclude%252Flocomotion_reference%252Fswing_leg_controller%252FSwingLegController.hpp%26line%3D106%26anchor%3DL106.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-LRG-0012 · Review deprecated function: last_paths()
<a id="ctl-cr-lrg-0012"></a>

- Type: CR
- Package: `locomotion_reference`
- Path: `locomotion_reference/test.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<locomotion_reference/test.py#L20>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22locomotion_reference%2Ftest.py%22%2C%22last_paths%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dlocomotion_reference%252Ftest.py%26line%3D20%26anchor%3DL20.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-SE-0001 · Review deprecated function: is_foot_force_stale()
<a id="ctl-cr-se-0001"></a>

- Type: CR
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/contact.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<state_estimation/state_estimation/contact.py#L75>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22state_estimation%2Fstate_estimation%2Fcontact.py%22%2C%22is_foot_force_stale%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dstate_estimation%252Fstate_estimation%252Fcontact.py%26line%3D75%26anchor%3DL75.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-SE-0002 · Review deprecated function: compute_normalized_estimation_error_squared()
<a id="ctl-cr-se-0002"></a>

- Type: CR
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/evaluation.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<state_estimation/state_estimation/evaluation.py#L283>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22state_estimation%2Fstate_estimation%2Fevaluation.py%22%2C%22compute_normalized_estimation_error_squared%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dstate_estimation%252Fstate_estimation%252Fevaluation.py%26line%3D283%26anchor%3DL283.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-SE-0003 · Review deprecated function: update_state_with_odometry_sequential()
<a id="ctl-cr-se-0003"></a>

- Type: CR
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/odometry_fusion.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<state_estimation/state_estimation/odometry_fusion.py#L801>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22state_estimation%2Fstate_estimation%2Fodometry_fusion.py%22%2C%22update_state_with_odometry_sequential%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dstate_estimation%252Fstate_estimation%252Fodometry_fusion.py%26line%3D801%26anchor%3DL801.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-SE-0004 · Review deprecated function: compute_hip_position_body()
<a id="ctl-cr-se-0004"></a>

- Type: CR
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/robot_model/inverse_kinematics.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<state_estimation/state_estimation/robot_model/inverse_kinematics.py#L47>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22state_estimation%2Fstate_estimation%2Frobot_model%2Finverse_kinematics.py%22%2C%22compute_hip_position_body%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dstate_estimation%252Fstate_estimation%252Frobot_model%252Finverse_kinematics.py%26line%3D47%26anchor%3DL47.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-SE-0005 · Review deprecated function: compute_leg_joint_angles()
<a id="ctl-cr-se-0005"></a>

- Type: CR
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/robot_model/inverse_kinematics.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<state_estimation/state_estimation/robot_model/inverse_kinematics.py#L73>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22state_estimation%2Fstate_estimation%2Frobot_model%2Finverse_kinematics.py%22%2C%22compute_leg_joint_angles%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dstate_estimation%252Fstate_estimation%252Frobot_model%252Finverse_kinematics.py%26line%3D73%26anchor%3DL73.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-SE-0006 · Review deprecated function: compute_foot_joint_angles()
<a id="ctl-cr-se-0006"></a>

- Type: CR
- Package: `state_estimation`
- Path: `state_estimation/state_estimation/robot_model/inverse_kinematics.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<state_estimation/state_estimation/robot_model/inverse_kinematics.py#L132>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22state_estimation%2Fstate_estimation%2Frobot_model%2Finverse_kinematics.py%22%2C%22compute_foot_joint_angles%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dstate_estimation%252Fstate_estimation%252Frobot_model%252Finverse_kinematics.py%26line%3D132%26anchor%3DL132.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0005 · Review deprecated function: computeUnwrappedAngle()
<a id="ctl-cr-mpc-0005"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CentroidalObservation.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CentroidalObservation.hpp#L146>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FCentroidalObservation.hpp%22%2C%22computeUnwrappedAngle%22%2C%22double%20computeUnwrappedAngle%28%20double%20angle%2C%20double%20referenceAngle%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FCentroidalObservation.hpp%26line%3D146%26anchor%3DL146.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0006 · Review deprecated function: getSurfaceNormal()
<a id="ctl-cr-mpc-0006"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp#L71>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FConstraintsManager.hpp%22%2C%22getSurfaceNormal%22%2C%22Eigen%3A%3AVector3d%20getSurfaceNormal%28%20const%20Foothold%20%26%20foothold%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FConstraintsManager.hpp%26line%3D71%26anchor%3DL71.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0007 · Review deprecated function: computeTouchdownResidual()
<a id="ctl-cr-mpc-0007"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp#L250>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FConstraintsManager.hpp%22%2C%22computeTouchdownResidual%22%2C%22Eigen%3A%3AVector3d%20computeTouchdownResidual%28%20const%20Eigen%3A%3AVector3d%20%26%20footPosition%2C%20const%20Eigen%3A%3AVector3d%20%26%20footholdPosition%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FConstraintsManager.hpp%26line%3D250%26anchor%3DL250.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0008 · Review deprecated function: computeSwingFootCost()
<a id="ctl-cr-mpc-0008"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp#L108>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FCostManager.hpp%22%2C%22computeSwingFootCost%22%2C%22double%20computeSwingFootCost%28%20const%20std%3A%3Aarray%3CEigen%3A%3AVector3d%2C%204%3E%20%26%20footPositions%2C%20const%20std%3A%3Aarray%3CEigen%3A%3AVector3d%2C%204%3E%20%26%20referenceFootPositions%2C%20const%20ContactFlags%20%26%20contactFlags%2C%20const%20Eigen%3A%3AMatrix3d%20%26%20footPositionWeight%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FCostManager.hpp%26line%3D108%26anchor%3DL108.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0009 · Review deprecated function: computeRelaxedBarrierPenalty()
<a id="ctl-cr-mpc-0009"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp#L129>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FCostManager.hpp%22%2C%22computeRelaxedBarrierPenalty%22%2C%22double%20computeRelaxedBarrierPenalty%28%20double%20value%2C%20double%20barrierWeight%2C%20double%20barrierRelaxation%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FCostManager.hpp%26line%3D129%26anchor%3DL129.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0010 · Review deprecated function: computeCombinedFrictionConeCost()
<a id="ctl-cr-mpc-0010"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp#L142>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FCostManager.hpp%22%2C%22computeCombinedFrictionConeCost%22%2C%22double%20computeCombinedFrictionConeCost%28%20const%20std%3A%3Aarray%3Cdouble%2C%204%3E%20%26%20penalties%2C%20const%20ContactFlags%20%26%20contactFlags%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FCostManager.hpp%26line%3D142%26anchor%3DL142.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0011 · Review deprecated function: computeHorizonCost()
<a id="ctl-cr-mpc-0011"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CostManager.hpp#L159>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FCostManager.hpp%22%2C%22computeHorizonCost%22%2C%22double%20computeHorizonCost%28%20const%20std%3A%3Avector%3Cdouble%3E%20%26%20stageCosts%2C%20const%20std%3A%3Avector%3Cdouble%3E%20%26%20timeSteps%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FCostManager.hpp%26line%3D159%26anchor%3DL159.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0012 · Review deprecated function: computeRotationMatrixFromZyxEulerAngles()
<a id="ctl-cr-mpc-0012"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp#L51>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FFrameRotations.hpp%22%2C%22computeRotationMatrixFromZyxEulerAngles%22%2C%22Eigen%3A%3AMatrix3d%20computeRotationMatrixFromZyxEulerAngles%28%20const%20Eigen%3A%3AVector3d%20%26%20zyxEulerAngles%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FFrameRotations.hpp%26line%3D51%26anchor%3DL51.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0013 · Review deprecated function: convertRotationMatrixToZyxEulerAngles()
<a id="ctl-cr-mpc-0013"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp#L65>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FFrameRotations.hpp%22%2C%22convertRotationMatrixToZyxEulerAngles%22%2C%22Eigen%3A%3AVector3d%20convertRotationMatrixToZyxEulerAngles%28%20const%20Eigen%3A%3AMatrix3d%20%26%20rotation%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FFrameRotations.hpp%26line%3D65%26anchor%3DL65.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0014 · Review deprecated function: rotateWorldVectorToBase()
<a id="ctl-cr-mpc-0014"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/FrameRotations.hpp#L104>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FFrameRotations.hpp%22%2C%22rotateWorldVectorToBase%22%2C%22Eigen%3A%3AVector3d%20rotateWorldVectorToBase%28%20const%20Eigen%3A%3AQuaterniond%20%26%20orientation%2C%20const%20Eigen%3A%3AVector3d%20%26%20vector%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FFrameRotations.hpp%26line%3D104%26anchor%3DL104.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0015 · Review deprecated function: convertRigidBodyStateMessageToRigidBodyState()
<a id="ctl-cr-mpc-0015"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp#L141>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMessageConversions.hpp%22%2C%22convertRigidBodyStateMessageToRigidBodyState%22%2C%22RigidBodyState%20convertRigidBodyStateMessageToRigidBodyState%28%20const%20traversability_aware_legged_interfaces%3A%3Amsg%3A%3ARigidBodyState%20%26%20message%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMessageConversions.hpp%26line%3D141%26anchor%3DL141.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0016 · Review deprecated function: convertTwistMessageToVelocityCommand()
<a id="ctl-cr-mpc-0016"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp#L157>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMessageConversions.hpp%22%2C%22convertTwistMessageToVelocityCommand%22%2C%22VelocityCommand%20convertTwistMessageToVelocityCommand%28%20const%20geometry_msgs%3A%3Amsg%3A%3ATwist%20%26%20message%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMessageConversions.hpp%26line%3D157%26anchor%3DL157.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0017 · Review deprecated function: computeKnotTimes()
<a id="ctl-cr-mpc-0017"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L20>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeKnotTimes%22%2C%22std%3A%3Avector%3Cdouble%3E%20computeKnotTimes%28%20double%20startTime%2C%20double%20horizon%2C%20double%20timeStep%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D20%26anchor%3DL20.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0018 · Review deprecated function: computeEulerZyxFromQuaternion()
<a id="ctl-cr-mpc-0018"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L31>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeEulerZyxFromQuaternion%22%2C%22Eigen%3A%3AVector3d%20computeEulerZyxFromQuaternion%28%20const%20Eigen%3A%3AQuaterniond%20%26%20orientation%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D31%26anchor%3DL31.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0019 · Review deprecated function: computeQuaternionFromEulerZyx()
<a id="ctl-cr-mpc-0019"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L40>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeQuaternionFromEulerZyx%22%2C%22Eigen%3A%3AQuaterniond%20computeQuaternionFromEulerZyx%28%20const%20Eigen%3A%3AVector3d%20%26%20eulerZyx%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D40%26anchor%3DL40.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0020 · Review deprecated function: computeUnwrappedYaw()
<a id="ctl-cr-mpc-0020"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L50>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeUnwrappedYaw%22%2C%22double%20computeUnwrappedYaw%28%20double%20previousYaw%2C%20double%20yaw%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D50%26anchor%3DL50.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0021 · Review deprecated function: computeExtrapolatedYaw()
<a id="ctl-cr-mpc-0021"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L62>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeExtrapolatedYaw%22%2C%22double%20computeExtrapolatedYaw%28%20double%20initialYaw%2C%20double%20yawRate%2C%20double%20elapsedTime%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D62%26anchor%3DL62.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0022 · Review deprecated function: computeWorldPlanarVelocity()
<a id="ctl-cr-mpc-0022"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L74>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeWorldPlanarVelocity%22%2C%22Eigen%3A%3AVector2d%20computeWorldPlanarVelocity%28%20double%20yaw%2C%20const%20Eigen%3A%3AVector2d%20%26%20planarVelocity%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D74%26anchor%3DL74.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0023 · Review deprecated function: computePlanarDisplacement()
<a id="ctl-cr-mpc-0023"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L88>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computePlanarDisplacement%22%2C%22Eigen%3A%3AVector2d%20computePlanarDisplacement%28%20double%20initialYaw%2C%20const%20Eigen%3A%3AVector2d%20%26%20planarVelocity%2C%20double%20yawRate%2C%20double%20elapsedTime%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D88%26anchor%3DL88.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0024 · Review deprecated function: computePostureReference()
<a id="ctl-cr-mpc-0024"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L104>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computePostureReference%22%2C%22Eigen%3A%3AVector3d%20computePostureReference%28%20const%20Eigen%3A%3AVector3d%20%26%20estimatedPosture%2C%20const%20Eigen%3A%3AVector3d%20%26%20nominalPosture%2C%20double%20elapsedTime%2C%20double%20convergenceTime%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D104%26anchor%3DL104.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0025 · Review deprecated function: computeGravityCompensatingForces()
<a id="ctl-cr-mpc-0025"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L118>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeGravityCompensatingForces%22%2C%22Eigen%3A%3AMatrix%3Cdouble%2C%203%20%2A%20NUM_LEGS%2C%201%3E%20computeGravityCompensatingForces%28%20const%20ContactFlags%20%26%20contactFlags%2C%20double%20robotMass%2C%20double%20gravity%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D118%26anchor%3DL118.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0026 · Review deprecated function: computeContactMode()
<a id="ctl-cr-mpc-0026"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L129>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22computeContactMode%22%2C%22int%20computeContactMode%28%20const%20ContactFlags%20%26%20contactFlags%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D129%26anchor%3DL129.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0027 · Review deprecated function: solveModeSwitchTime()
<a id="ctl-cr-mpc-0027"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L140>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22solveModeSwitchTime%22%2C%22double%20solveModeSwitchTime%28%20const%20ContactScheduleFunction%20%26%20contactSchedule%2C%20double%20timeBefore%2C%20double%20timeAfter%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D140%26anchor%3DL140.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0028 · Review deprecated function: buildModeSchedule()
<a id="ctl-cr-mpc-0028"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MotionReference.hpp#L153>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMotionReference.hpp%22%2C%22buildModeSchedule%22%2C%22ModeSchedule%20buildModeSchedule%28%20const%20std%3A%3Avector%3Cdouble%3E%20%26%20knotTimes%2C%20const%20std%3A%3Avector%3Cint%3E%20%26%20knotModes%2C%20const%20ContactScheduleFunction%20%26%20contactSchedule%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMotionReference.hpp%26line%3D153%26anchor%3DL153.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0029 · Review deprecated class: terrain_aware_legged_mpc::MpcReferenceNode
<a id="ctl-cr-mpc-0029"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcReferenceNode.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcReferenceNode.hpp#L39>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcReferenceNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcReferenceNode%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcReferenceNode.hpp%26line%3D39%26anchor%3DL39.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0030 · Review deprecated function: computeRungeKutta2Step()
<a id="ctl-cr-mpc-0030"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp#L257>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FPredictionModel.hpp%22%2C%22computeRungeKutta2Step%22%2C%22Eigen%3A%3AVectorXd%20computeRungeKutta2Step%28%20const%20Eigen%3A%3AVectorXd%20%26%20state%2C%20const%20Eigen%3A%3AVectorXd%20%26%20firstStageDerivative%2C%20const%20Eigen%3A%3AVectorXd%20%26%20secondStageDerivative%2C%20double%20timeStep%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FPredictionModel.hpp%26line%3D257%26anchor%3DL257.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0031 · Review deprecated function: integrateStateDerivative()
<a id="ctl-cr-mpc-0031"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp#L283>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FPredictionModel.hpp%22%2C%22integrateStateDerivative%22%2C%22Eigen%3A%3AVectorXd%20integrateStateDerivative%28%20const%20Eigen%3A%3AVectorXd%20%26%20state%2C%20const%20Eigen%3A%3AVectorXd%20%26%20input%2C%20ocs2%3A%3APinocchioInterface%20%26%20pinocchioInterface%2C%20double%20robotMass%2C%20const%20Eigen%3A%3AVector3d%20%26%20gravity%2C%20double%20timeStep%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FPredictionModel.hpp%26line%3D283%26anchor%3DL283.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0032 · Review deprecated function: computeShootingDefect()
<a id="ctl-cr-mpc-0032"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp#L304>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FPredictionModel.hpp%22%2C%22computeShootingDefect%22%2C%22Eigen%3A%3AVectorXd%20computeShootingDefect%28%20const%20Eigen%3A%3AVectorXd%20%26%20nextState%2C%20const%20Eigen%3A%3AVectorXd%20%26%20simulatedState%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FPredictionModel.hpp%26line%3D304%26anchor%3DL304.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0033 · Review deprecated class: terrain_aware_legged_mpc::ReferenceGenerator
<a id="ctl-cr-mpc-0033"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceGenerator.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceGenerator.hpp#L18>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceGenerator.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AReferenceGenerator%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceGenerator.hpp%26line%3D18%26anchor%3DL18.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0034 · Review deprecated function: advancePlanarReferencePose()
<a id="ctl-cr-mpc-0034"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L803>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22advancePlanarReferencePose%22%2C%22PlanarReferencePose%20advancePlanarReferencePose%28%20const%20PlanarReferencePose%20%26%20pose%2C%20const%20VelocityCommand%20%26%20velocityCommand%2C%20double%20timeStep%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D803%26anchor%3DL803.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0035 · Review deprecated function: advanceSpatialReferencePose()
<a id="ctl-cr-mpc-0035"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L841>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22advanceSpatialReferencePose%22%2C%22SpatialReferencePose%20advanceSpatialReferencePose%28%20const%20SpatialReferencePose%20%26%20pose%2C%20const%20SpatialVelocityCommand%20%26%20spatialVelocityCommand%2C%20double%20timeStep%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D841%26anchor%3DL841.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0036 · Review deprecated function: generate_launch_description()
<a id="ctl-cr-mpc-0036"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/launch/mpc_reference.launch.py`
- Priority: P3

**Question or problem:** Source explicitly marks this symbol deprecated. Verify its callers and replacement before deciding whether to retain, migrate, or remove it.

**Evidence:** [Deprecated source](<terrain_aware_legged_mpc/launch/mpc_reference.launch.py#L17>). Console review key: %5B%22Deprecation%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Flaunch%2Fmpc_reference.launch.py%22%2C%22generate_launch_description%22%2C%22%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Flaunch%252Fmpc_reference.launch.py%26line%3D17%26anchor%3DL17.

**Required outcome:** Record affected callers, the supported replacement (if any), and the proposed disposition. This issue does not authorize changes to the symbol.

**Close when:** Document the evidence and review decision, or link the completed migration.

### [Open] CTL-CR-MPC-0037 · Review the fixed 12-joint boundary in MPC state conversion
<a id="ctl-cr-mpc-0037"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MessageConversions.cpp`
- Priority: P2

**Question or problem:** The converter writes into fixed 12-element position and velocity vectors but loops over the supplied model joint names. The Go2 model uses 12; whether other accepted callers can violate that contract remains to be checked.

**Evidence:** [Reviewed source](<terrain_aware_legged_mpc/src/MessageConversions.cpp#L102>). Console review key: %5B%22Documentation%20audit%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FMessageConversions.cpp%22%2C%22for%20%28%20std%3A%3Asize_t%20j%20%3D%200%3B%20j%20%3C%20jointNames.size%28%29%3B%20j%2B%2B%20%29%22%5D%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FMessageConversions.cpp%26line%3D102%26anchor%3DL102.

**Required outcome:** Verify caller invariants and document or enforce the fixed-size contract before filling the output. Preserve existing Go2 behavior.

**Close when:** Record the verified boundary or a tested and approved resolution.

### [Open] CTL-CR-MPC-0038 · Review class: terrain_aware_legged_mpc::CentroidalDynamics
<a id="ctl-cr-mpc-0038"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this class against the approved design and its linked representations. Part: Symbol naming

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L67>). Console review key: %5B%22Class%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ACentroidalDynamics%22%2C67%5D%2C%22Symbol%20naming%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D67%26anchor%3DL67.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0039 · Review class: terrain_aware_legged_mpc::CentroidalDynamics
<a id="ctl-cr-mpc-0039"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this class against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L67>). Console review key: %5B%22Class%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ACentroidalDynamics%22%2C67%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D67%26anchor%3DL67.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0040 · Review method declaration: CentroidalDynamics * clone() const override
<a id="ctl-cr-mpc-0040"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this method declaration against the approved design and its linked representations. Part: Other. Additional information: Ne

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L84>). Console review key: %5B%22Method%20declaration%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ACentroidalDynamics%3A%3Aclone%22%2C84%5D%2C%22Other%22%2C%22Ne%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D84%26anchor%3DL84.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0041 · Review class: terrain_aware_legged_mpc::QuadraticStateInputTrackingCost
<a id="ctl-cr-mpc-0041"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this class against the approved design and its linked representations. Part: Symbol naming

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L147>). Console review key: %5B%22Class%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AQuadraticStateInputTrackingCost%22%2C147%5D%2C%22Symbol%20naming%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D147%26anchor%3DL147.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0042 · Review field: terrain_aware_legged_mpc::QuadraticStateInputTrackingCost::referenceManager
<a id="ctl-cr-mpc-0042"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Traceability and documentation

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L230>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AQuadraticStateInputTrackingCost%3A%3AreferenceManager%22%2C230%5D%2C%22Traceability%20and%20documentation%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D230%26anchor%3DL230.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0043 · Review class: terrain_aware_legged_mpc::TerrainAlignedFrictionConeConstraint
<a id="ctl-cr-mpc-0043"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this class against the approved design and its linked representations. Part: Symbol naming

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L261>). Console review key: %5B%22Class%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ATerrainAlignedFrictionConeConstraint%22%2C261%5D%2C%22Symbol%20naming%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D261%26anchor%3DL261.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0044 · Review field: terrain_aware_legged_mpc::TerrainAlignedFrictionConeConstraint::referenceManager
<a id="ctl-cr-mpc-0044"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Traceability and documentation

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L343>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ATerrainAlignedFrictionConeConstraint%3A%3AreferenceManager%22%2C343%5D%2C%22Traceability%20and%20documentation%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D343%26anchor%3DL343.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0045 · Review method declaration: TerrainAlignedFrictionConeConstraint( const TerrainAwareReferenceManager & referenceManager, const ConstraintParameters & parameters,
<a id="ctl-cr-mpc-0045"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this method declaration against the approved design and its linked representations. Part: Symbol naming

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L271>). Console review key: %5B%22Method%20declaration%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ATerrainAlignedFrictionConeConstraint%3A%3ATerrainAlignedFrictionConeConstraint%22%2C271%5D%2C%22Symbol%20naming%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D271%26anchor%3DL271.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0046 · Review method declaration: ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector
<a id="ctl-cr-mpc-0046"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this method declaration against the approved design and its linked representations. Part: Mathematics and assumptions

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L318>). Console review key: %5B%22Method%20declaration%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ATerrainAlignedFrictionConeConstraint%3A%3AgetLinearApproximation%22%2C318%5D%2C%22Mathematics%20and%20assumptions%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D318%26anchor%3DL318.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0047 · Review method declaration: ocs2::VectorFunctionQuadraticApproximation getQuadraticApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::
<a id="ctl-cr-mpc-0047"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this method declaration against the approved design and its linked representations. Part: Mathematics and assumptions

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L330>). Console review key: %5B%22Method%20declaration%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ATerrainAlignedFrictionConeConstraint%3A%3AgetQuadraticApproximation%22%2C330%5D%2C%22Mathematics%20and%20assumptions%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D330%26anchor%3DL330.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0048 · Review method declaration: TerrainAlignedFrictionConeConstraint( const TerrainAlignedFrictionConeConstraint & other ) = default
<a id="ctl-cr-mpc-0048"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this method declaration against the approved design and its linked representations. Part: Symbol naming

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L340>). Console review key: %5B%22Method%20declaration%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ATerrainAlignedFrictionConeConstraint%3A%3ATerrainAlignedFrictionConeConstraint%22%2C340%5D%2C%22Symbol%20naming%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D340%26anchor%3DL340.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0049 · Review function: terrain_aware_legged_mpc::TerrainAlignedFrictionConeConstraint::clone
<a id="ctl-cr-mpc-0049"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcProblemTerms.cpp`
- Priority: P2

**Question or problem:** Review this function against the approved design and its linked representations. Part: Other. Additional information: Unsure why cloning is needed.

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/src/MpcProblemTerms.cpp#L203>). Console review key: %5B%22Function%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FMpcProblemTerms.cpp%22%2C203%5D%2C%22Other%22%2C%22Unsure%20why%20cloning%20is%20needed.%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FMpcProblemTerms.cpp%26line%3D203%26anchor%3DL203.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0050 · Review function: terrain_aware_legged_mpc::TerrainAlignedFrictionConeConstraint::getNumConstraints
<a id="ctl-cr-mpc-0050"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcProblemTerms.cpp`
- Priority: P2

**Question or problem:** Review this function against the approved design and its linked representations. Part: Mathematics and assumptions. Additional information: This function just returns 1.

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/src/MpcProblemTerms.cpp#L215>). Console review key: %5B%22Function%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FMpcProblemTerms.cpp%22%2C215%5D%2C%22Mathematics%20and%20assumptions%22%2C%22This%20function%20just%20returns%201.%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FMpcProblemTerms.cpp%26line%3D215%26anchor%3DL215.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0051 · Review function: terrain_aware_legged_mpc::TerrainAlignedFrictionConeConstraint::getValue
<a id="ctl-cr-mpc-0051"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcProblemTerms.cpp`
- Priority: P2

**Question or problem:** Review this function against the approved design and its linked representations. Part: Traceability and documentation. Additional information: pseudo code and equation reference aren't tracing correctly.

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/src/MpcProblemTerms.cpp#L221>). Console review key: %5B%22Function%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FMpcProblemTerms.cpp%22%2C221%5D%2C%22Traceability%20and%20documentation%22%2C%22pseudo%20code%20and%20equation%20reference%20aren't%20tracing%20correctly.%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FMpcProblemTerms.cpp%26line%3D221%26anchor%3DL221.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0052 · Review function: terrain_aware_legged_mpc::TerrainAlignedFrictionConeConstraint::getLinearApproximation
<a id="ctl-cr-mpc-0052"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcProblemTerms.cpp`
- Priority: P2

**Question or problem:** Review this function against the approved design and its linked representations. Part: Traceability and documentation. Additional information: No associated equation/formula

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/src/MpcProblemTerms.cpp#L242>). Console review key: %5B%22Function%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FMpcProblemTerms.cpp%22%2C242%5D%2C%22Traceability%20and%20documentation%22%2C%22No%20associated%20equation%2Fformula%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FMpcProblemTerms.cpp%26line%3D242%26anchor%3DL242.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0053 · Review function: terrain_aware_legged_mpc::TerrainAlignedFrictionConeConstraint::getQuadraticApproximation
<a id="ctl-cr-mpc-0053"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcProblemTerms.cpp`
- Priority: P2

**Question or problem:** Review this function against the approved design and its linked representations. Part: Traceability and documentation

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/src/MpcProblemTerms.cpp#L263>). Console review key: %5B%22Function%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FMpcProblemTerms.cpp%22%2C263%5D%2C%22Traceability%20and%20documentation%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FMpcProblemTerms.cpp%26line%3D263%26anchor%3DL263.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0054 · Review class: terrain_aware_legged_mpc::SwingFootZeroForceConstraint
<a id="ctl-cr-mpc-0054"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this class against the approved design and its linked representations. Part: Symbol naming

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L363>). Console review key: %5B%22Class%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ASwingFootZeroForceConstraint%22%2C363%5D%2C%22Symbol%20naming%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D363%26anchor%3DL363.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0055 · Review field: terrain_aware_legged_mpc::StanceFootZeroVelocityConstraint::positionErrorGain
<a id="ctl-cr-mpc-0055"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Mathematics and assumptions

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L534>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AStanceFootZeroVelocityConstraint%3A%3ApositionErrorGain%22%2C534%5D%2C%22Mathematics%20and%20assumptions%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D534%26anchor%3DL534.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0056 · Review class: terrain_aware_legged_mpc::StanceFootZeroVelocityConstraint
<a id="ctl-cr-mpc-0056"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this class against the approved design and its linked representations. Part: Other. Additional information: CTL-CR-MPC-0055

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L453>). Console review key: %5B%22Class%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AStanceFootZeroVelocityConstraint%22%2C453%5D%2C%22Other%22%2C%22CTL-CR-MPC-0055%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D453%26anchor%3DL453.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0057 · Review field: terrain_aware_legged_mpc::ConstraintParameters::coneRegularization
<a id="ctl-cr-mpc-0057"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ConstraintsManager.hpp#L35>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FConstraintsManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AConstraintParameters%3A%3AconeRegularization%22%2C35%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FConstraintsManager.hpp%26line%3D35%26anchor%3DL35.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0058 · Review field: terrain_aware_legged_mpc::SwingFootVerticalVelocityConstraint::positionErrorGain
<a id="ctl-cr-mpc-0058"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcProblemTerms.hpp#L639>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcProblemTerms.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ASwingFootVerticalVelocityConstraint%3A%3ApositionErrorGain%22%2C639%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcProblemTerms.hpp%26line%3D639%26anchor%3DL639.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0059 · Review field: terrain_aware_legged_mpc::MpcNode::terrainPreviewSubscription
<a id="ctl-cr-mpc-0059"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L149>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AterrainPreviewSubscription%22%2C149%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D149%26anchor%3DL149.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0060 · Review field: terrain_aware_legged_mpc::MpcNode::modeScheduleSubscription
<a id="ctl-cr-mpc-0060"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Algorithm or implementation

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L155>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AmodeScheduleSubscription%22%2C155%5D%2C%22Algorithm%20or%20implementation%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D155%26anchor%3DL155.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0061 · Review field: terrain_aware_legged_mpc::MpcNode::footholdPlanSubscription
<a id="ctl-cr-mpc-0061"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Traceability and documentation. Additional information: What is terrain source T2?

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L158>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AfootholdPlanSubscription%22%2C158%5D%2C%22Traceability%20and%20documentation%22%2C%22What%20is%20terrain%20source%20T2%3F%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D158%26anchor%3DL158.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0062 · Review field: terrain_aware_legged_mpc::MpcNode::mpc
<a id="ctl-cr-mpc-0062"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Symbol naming. Additional information: Maybe rename to sqpMpcSolver?

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L195>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3Ampc%22%2C195%5D%2C%22Symbol%20naming%22%2C%22Maybe%20rename%20to%20sqpMpcSolver%3F%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D195%26anchor%3DL195.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0063 · Review field: terrain_aware_legged_mpc::MpcNode::terrainSource
<a id="ctl-cr-mpc-0063"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L211>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AterrainSource%22%2C211%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D211%26anchor%3DL211.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0064 · Review field: terrain_aware_legged_mpc::MpcNode::gaitSchedule
<a id="ctl-cr-mpc-0064"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L239>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AgaitSchedule%22%2C239%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D239%26anchor%3DL239.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0065 · Review field: terrain_aware_legged_mpc::MpcNode::isOcs2GaitScheduleUsed
<a id="ctl-cr-mpc-0065"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L242>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AisOcs2GaitScheduleUsed%22%2C242%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D242%26anchor%3DL242.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0066 · Review field: terrain_aware_legged_mpc::MpcNode::isOcs2GaitInserted
<a id="ctl-cr-mpc-0066"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L245>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AisOcs2GaitInserted%22%2C245%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D245%26anchor%3DL245.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0067 · Review field: terrain_aware_legged_mpc::MpcNode::clockSkewTolerance
<a id="ctl-cr-mpc-0067"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Symbol naming

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L263>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AclockSkewTolerance%22%2C263%5D%2C%22Symbol%20naming%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D263%26anchor%3DL263.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0068 · Review field: terrain_aware_legged_mpc::MpcNode::touchdownTracking
<a id="ctl-cr-mpc-0068"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L284>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AtouchdownTracking%22%2C284%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D284%26anchor%3DL284.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0069 · Review field: terrain_aware_legged_mpc::MpcNode::isStaleCommandZeroed
<a id="ctl-cr-mpc-0069"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L287>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AisStaleCommandZeroed%22%2C287%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D287%26anchor%3DL287.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0070 · Review field: terrain_aware_legged_mpc::MpcNode::isObservationStampMatched
<a id="ctl-cr-mpc-0070"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L290>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AisObservationStampMatched%22%2C290%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D290%26anchor%3DL290.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0071 · Review field: terrain_aware_legged_mpc::MpcNode::isFootholdHeightFromStanceFeet
<a id="ctl-cr-mpc-0071"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Mathematics and assumptions. Additional information: Dont we want to fuse both information?

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L299>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AisFootholdHeightFromStanceFeet%22%2C299%5D%2C%22Mathematics%20and%20assumptions%22%2C%22Dont%20we%20want%20to%20fuse%20both%20information%3F%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D299%26anchor%3DL299.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0072 · Review field: terrain_aware_legged_mpc::MpcNode::isFootholdBiasCorrected
<a id="ctl-cr-mpc-0072"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item. Additional information: Possible source of error

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L302>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AisFootholdBiasCorrected%22%2C302%5D%2C%22Entire%20item%22%2C%22Possible%20source%20of%20error%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D302%26anchor%3DL302.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0073 · Review field: terrain_aware_legged_mpc::MpcNode::footholdBiasTimeConstant
<a id="ctl-cr-mpc-0073"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item. Additional information: see CTL-CR-MPC-0072

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L305>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AfootholdBiasTimeConstant%22%2C305%5D%2C%22Entire%20item%22%2C%22see%20CTL-CR-MPC-0072%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D305%26anchor%3DL305.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0074 · Review field: terrain_aware_legged_mpc::MpcNode::footholdBiasLimit
<a id="ctl-cr-mpc-0074"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item. Additional information: see CTL-CR-MPC-0072

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp#L308>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FMpcNode.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AMpcNode%3A%3AfootholdBiasLimit%22%2C308%5D%2C%22Entire%20item%22%2C%22see%20CTL-CR-MPC-0072%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FMpcNode.hpp%26line%3D308%26anchor%3DL308.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0075 · Review struct: terrain_aware_legged_mpc::ProblemImplementation
<a id="ctl-cr-mpc-0075"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this struct against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L97>). Console review key: %5B%22Struct%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AProblemImplementation%22%2C97%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D97%26anchor%3DL97.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0076 · Review enum: terrain_aware_legged_mpc::TerrainSource
<a id="ctl-cr-mpc-0076"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this enum against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L120>). Console review key: %5B%22Enum%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ATerrainSource%22%2C120%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D120%26anchor%3DL120.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0077 · Review enum: terrain_aware_legged_mpc::SwingHeightSource
<a id="ctl-cr-mpc-0077"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this enum against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L134>). Console review key: %5B%22Enum%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ASwingHeightSource%22%2C134%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D134%26anchor%3DL134.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0078 · Review enum value: terrain_aware_legged_mpc::SwingTrajectorySource::Ocs2
<a id="ctl-cr-mpc-0078"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this enum value against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L148>). Console review key: %5B%22Enum%20value%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ASwingTrajectorySource%3A%3AOcs2%22%2C148%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D148%26anchor%3DL148.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0079 · Review enum: terrain_aware_legged_mpc::SwingTrajectorySource
<a id="ctl-cr-mpc-0079"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this enum against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L145>). Console review key: %5B%22Enum%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3ASwingTrajectorySource%22%2C145%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D145%26anchor%3DL145.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0080 · Review struct: terrain_aware_legged_mpc::VelocityCommand
<a id="ctl-cr-mpc-0080"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this struct against the approved design and its linked representations. Part: Mathematics and assumptions. Additional information: Do we want to switch this to Spatial, or deprecate this if we now are using spatial?

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L257>). Console review key: %5B%22Struct%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AVelocityCommand%22%2C257%5D%2C%22Mathematics%20and%20assumptions%22%2C%22Do%20we%20want%20to%20switch%20this%20to%20Spatial%2C%20or%20deprecate%20this%20if%20we%20now%20are%20using%20spatial%3F%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D257%26anchor%3DL257.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0081 · Review field: terrain_aware_legged_mpc::VelocityCommand::planarVelocity
<a id="ctl-cr-mpc-0081"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item. Additional information: see CTL-CR-MPC-0080

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L260>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AVelocityCommand%3A%3AplanarVelocity%22%2C260%5D%2C%22Entire%20item%22%2C%22see%20CTL-CR-MPC-0080%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D260%26anchor%3DL260.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0082 · Review field: terrain_aware_legged_mpc::VelocityCommand::yawRate
<a id="ctl-cr-mpc-0082"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item. Additional information: see CTL-CR-MPC-0080

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L263>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AVelocityCommand%3A%3AyawRate%22%2C263%5D%2C%22Entire%20item%22%2C%22see%20CTL-CR-MPC-0080%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D263%26anchor%3DL263.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0083 · Review field: terrain_aware_legged_mpc::OptimalControlProblemParameters::isTerrainClearanceUsed
<a id="ctl-cr-mpc-0083"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L56>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AOptimalControlProblemParameters%3A%3AisTerrainClearanceUsed%22%2C56%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D56%26anchor%3DL56.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0084 · Review field: terrain_aware_legged_mpc::OptimalControlProblemParameters::terrainClearance
<a id="ctl-cr-mpc-0084"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L59>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AOptimalControlProblemParameters%3A%3AterrainClearance%22%2C59%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D59%26anchor%3DL59.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0085 · Review field: terrain_aware_legged_mpc::OptimalControlProblemParameters::terrainClearancePenalty
<a id="ctl-cr-mpc-0085"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L62>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AOptimalControlProblemParameters%3A%3AterrainClearancePenalty%22%2C62%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D62%26anchor%3DL62.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0086 · Review field: terrain_aware_legged_mpc::OptimalControlProblemParameters::isRegionConstraintUsed
<a id="ctl-cr-mpc-0086"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L65>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AOptimalControlProblemParameters%3A%3AisRegionConstraintUsed%22%2C65%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D65%26anchor%3DL65.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0087 · Review field: terrain_aware_legged_mpc::OptimalControlProblemParameters::regionFootprintRadius
<a id="ctl-cr-mpc-0087"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L68>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AOptimalControlProblemParameters%3A%3AregionFootprintRadius%22%2C68%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D68%26anchor%3DL68.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0088 · Review field: terrain_aware_legged_mpc::OptimalControlProblemParameters::isSwingCollisionUsed
<a id="ctl-cr-mpc-0088"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L77>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AOptimalControlProblemParameters%3A%3AisSwingCollisionUsed%22%2C77%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D77%26anchor%3DL77.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0089 · Review field: terrain_aware_legged_mpc::ProblemImplementation::predictionModel
<a id="ctl-cr-mpc-0089"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L100>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AProblemImplementation%3A%3ApredictionModel%22%2C100%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D100%26anchor%3DL100.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0090 · Review field: terrain_aware_legged_mpc::ProblemImplementation::trackingCost
<a id="ctl-cr-mpc-0090"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L103>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AProblemImplementation%3A%3AtrackingCost%22%2C103%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D103%26anchor%3DL103.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0091 · Review field: terrain_aware_legged_mpc::ProblemImplementation::frictionCone
<a id="ctl-cr-mpc-0091"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L106>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AProblemImplementation%3A%3AfrictionCone%22%2C106%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D106%26anchor%3DL106.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0092 · Review field: terrain_aware_legged_mpc::ProblemImplementation::contactConstraints
<a id="ctl-cr-mpc-0092"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp`
- Priority: P2

**Question or problem:** Review this field against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/OptimalControlProblem.hpp#L109>). Console review key: %5B%22Field%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FOptimalControlProblem.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AProblemImplementation%3A%3AcontactConstraints%22%2C109%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FOptimalControlProblem.hpp%26line%3D109%26anchor%3DL109.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0093 · Review enum: terrain_aware_legged_mpc::Implementation
<a id="ctl-cr-mpc-0093"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this enum against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L109>). Console review key: %5B%22Enum%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AImplementation%22%2C109%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D109%26anchor%3DL109.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0094 · Review enum value: terrain_aware_legged_mpc::Implementation::Project
<a id="ctl-cr-mpc-0094"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this enum value against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L115>). Console review key: %5B%22Enum%20value%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AImplementation%3A%3AProject%22%2C115%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D115%26anchor%3DL115.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0095 · Review enum value: terrain_aware_legged_mpc::Implementation::Ocs2
<a id="ctl-cr-mpc-0095"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp`
- Priority: P2

**Question or problem:** Review this enum value against the approved design and its linked representations. Part: Entire item

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/ReferenceManager.hpp#L112>). Console review key: %5B%22Enum%20value%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Finclude%2Fterrain_aware_legged_mpc%2FReferenceManager.hpp%22%2C%22terrain_aware_legged_mpc%3A%3AImplementation%3A%3AOcs2%22%2C112%5D%2C%22Entire%20item%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Finclude%252Fterrain_aware_legged_mpc%252FReferenceManager.hpp%26line%3D112%26anchor%3DL112.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0096 · Review function: terrain_aware_legged_mpc::ReferenceGenerator::buildReferenceTrajectory
<a id="ctl-cr-mpc-0096"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/ReferenceGenerator.cpp`
- Priority: P2

**Question or problem:** Review this function against the approved design and its linked representations. Part: Traceability and documentation

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/src/ReferenceGenerator.cpp#L15>). Console review key: %5B%22Function%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FReferenceGenerator.cpp%22%2C15%5D%2C%22Traceability%20and%20documentation%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FReferenceGenerator.cpp%26line%3D15%26anchor%3DL15.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-CR-MPC-0097 · Review function: terrain_aware_legged_mpc::ReferenceGenerator::buildStateReference
<a id="ctl-cr-mpc-0097"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/ReferenceGenerator.cpp`
- Priority: P2

**Question or problem:** Review this function against the approved design and its linked representations. Part: Traceability and documentation

**Evidence:** [Indexed source](<terrain_aware_legged_mpc/src/ReferenceGenerator.cpp#L53>). Console review key: %5B%22Function%22%2C%5B%22NMPC-WBC-legged-controller%22%2C%22terrain_aware_legged_mpc%2Fsrc%2FReferenceGenerator.cpp%22%2C53%5D%2C%22Traceability%20and%20documentation%22%2C%22%22%5D. Console review target: %23file%3Frepo%3DNMPC-WBC-legged-controller%26path%3Dterrain_aware_legged_mpc%252Fsrc%252FReferenceGenerator.cpp%26line%3D53%26anchor%3DL53.

**Required outcome:** Record any discrepancy or confirm that the linked representations agree.

**Close when:** Record the reviewed evidence and disposition in the issue.

### [Open] CTL-BUG-LRG-0014 · Missing optional score layer invalidates valid foothold heights
<a id="ctl-bug-lrg-0014"></a>

- Type: BUG
- Package: `locomotion_reference`
- Path: `locomotion_reference/src/nodes/FootholdPlanner.cpp`
- Priority: P2

**Question or problem:** Missing optional score layer invalidates valid foothold heights.

**Evidence:** [FootholdPlanner.cpp:479–483](locomotion_reference/src/nodes/FootholdPlanner.cpp#L479) discards the map when a configured noncanonical score layer is missing. The [default preset](legged_controller_bringup/config/presets/default/footholds.yaml#L8), the selector, and equations §08.02 permit missing scores with a penalty when `require_traversability=false`. Robust uses the canonical name and bypasses that check.

**Static follow-up (2026-12-16):** Confirmed by static review. Default requests `geometric_traversability`, and `FootholdPlanner.cpp:463–483` clears terrain before rejecting a missing configured noncanonical layer, regardless of selector strictness. Robust's `traversability` skips this check. This is distinct from a missing required elevation layer (TRV-BUG-GB-0011). Test four combinations of canonical/alternate name and soft/strict policy on the same finite height grid.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** Missing-score tests cover valid elevation with both canonical and configured layer names; soft and strict policies behave as documented.

### [Open] CTL-VAL-LRG-0015 · Foothold-layer sweep also changes traversability input
<a id="ctl-val-lrg-0015"></a>

- Type: VAL
- Package: `locomotion_reference` (with `elevation_mapping_custom`)
- Path: `locomotion_reference/`
- Priority: P2

**Question or problem:** Foothold-layer sweep also changes traversability input.

**Evidence:** Dec 16 `one_test.py` F0/F1 use `elevation_map_terrain`; F2/F3 use `elevation_map_filtered`, whose configured layers omit traversability. Candidate penalties or map admission may therefore change independently of height. Related: CTL-BUG-LRG-0014.

**Static follow-up (2026-12-16):** Confirmed by static review as a topic-and-layer confound, with actual score differences unverified. The inspected default custom GPU terrain and filtered lists differ (`traversability/src/elevation_mapping_custom/config/presets/default_gpu_configuration/go2_default_gpu_configuration.yaml:16–22`), but neither lists the canonical `traversability` requested by robust. Both can therefore incur the same missing-score penalty in this configuration. The working profile changed from terrain/filled through filtered/despiked to filtered/plane during review. Record received layer names, same-cell coverage and candidate scores per run before attributing a difference to the selected heights.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** Keep score source, coverage and selected XY controlled, or label the comparison as bundled and log score availability, chosen XY and height actually consumed by MPC.

### [Open] CTL-VAL-LRG-0017 · Planned foothold height leaves the mapped height just before falls on level ground
<a id="ctl-val-lrg-0017"></a>

- Type: VAL
- Package: `locomotion_reference`
- Path: `locomotion_reference/src/nodes/FootholdPlanner.cpp`
- Priority: P1

**Question or problem:** Planned touchdown heights depart from the mapped height at the foot on level ground, just before a stumble.

**Evidence (2026-12-17):** On `go2_study_weight_choices_contrast` (robust profile, custom elevation mapping, foothold heights from the elevation map, no ground truth input), two rounded map-survey loops fell on level ground just past the ripple band, entering the north-east corner (tuning runs CHC_survey5 at 102.3 s and CHC_survey6 at 82.7 s, traversability `plan/TEST-RESULTS.md` section 21). In CHC_survey6 the planned touchdown height was 9 to 13 cm above the mapped height at 80.0 to 80.3 s (legs 1 and 0), then 50 cm below it at 82.4 s, while the map and the terrain both read about -5 cm. The yaw estimate matched the simulator until the stumble, and odometry drift grew only after the fall. Over the whole run, plan minus map had a median of 2 cm and a |p95| of 4.8 cm, and 160 of 494 touchdowns used a map older than 0.5 s. PRB_kp025 shows a similar +11 cm plan at 59.2 s. The figures come from each run's `touchdown.txt`.

**Further evidence (2026-12-17, RT_middleb):** the middle predicted route on the same world, as fixed waypoints, fell after 5/18 waypoints; at 37.2 s legs 1 and 2 planned -19.4 and +18.6 cm against a mapped -1 cm, with odometry error 0.05 m. The first pass of the same route (RT_middle) completed. Odometry drift is ruled out as the cause in this fall.

**Required outcome:** Find where the planned touchdown height comes from when it departs from the map at the foot (search window, edge or stale-map fallback, or base-height reference), and bound it.

**Close when:** The survey loop and the three predicted-route waypoint runs (`study_weight_choices_route_direct`, `_middle`, `_south`) finish without a fall, and no touchdown on level ground plans more than 5 cm from the mapped height.

**Register note:** `CTL-BUG-LR-0015` uses the unregistered package code `LR`, so the console's issue tracker refuses to read this register; rename it to the next `LRG` index in a separate pass.

### [Open] CTL-BUG-MPC-0102 · Project observation uses full centroidal momentum with a selectable reduced model
<a id="ctl-bug-mpc-0102"></a>

- Type: BUG
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcNode.cpp`
- Priority: P2

**Question or problem:** Project observation uses full centroidal momentum with a selectable reduced model.

**Evidence:** [MpcNode.cpp:996–1006](terrain_aware_legged_mpc/src/MpcNode.cpp#L996) and [CentroidalObservation.cpp:218–229](terrain_aware_legged_mpc/src/CentroidalObservation.cpp#L218) build the observation with the full Pinocchio centroidal map, independent of the selected task model. OCS2's SingleRigidBodyDynamics path omits the joint columns. The shipped Go2 task uses the full model, so this is not evidence of the present drift.

**Static follow-up (2026-12-16):** Confirmed by static review for the project observation paired with the reduced task model. Project full-map momentum (`CentroidalObservation.cpp:218–229`) includes actuated velocity contributions; vendored OCS2 `ModelHelperFunctions.cpp:61–74` populates only the base columns in the reduced branch. Compare normalized momentum at nonzero joint rates under both selectors before enabling this pairing on Go2.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** Both observation selectors honour the same model, or unsupported pairings are rejected; compare momentum with nonzero joint velocities for each model.

### [Open] CTL-BUG-MPC-0103 · Clock rewind leaves touchdown and foothold-bias state behind
<a id="ctl-bug-mpc-0103"></a>

- Type: BUG
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcNode.cpp`
- Priority: P2

**Question or problem:** Clock rewind leaves touchdown and foothold-bias state behind.

**Evidence:** [MpcNode.cpp:901–923](terrain_aware_legged_mpc/src/MpcNode.cpp#L901) clears gait and policy state on a clock rewind but not pending touchdown heights, foothold bias or its timestamp. The producer-session branch at lines 776–785 resets these only when comparing against an existing gait record. This is a same-process reset risk, not a fresh-launch explanation.

**Static follow-up (2026-12-16):** Confirmed by static review. `MpcNode.cpp:901–923` resets policy/schedule but omits the bias and pending touchdown state; the reset at 776–785 is conditional on a prior gait record. Consequence is specific to a live rewind with retained map-mode bias state. Test rewind during an armed touchdown with bias enabled and compare to a fresh epoch at the same input.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** A clock-rewind test with pending or learned foothold data yields the same first new-epoch reference as a fresh start.

### [Open] CTL-DR-WBC-0003 · Specify the contact-normal source independently of foothold height
<a id="ctl-dr-wbc-0003"></a>

- Type: DR
- Package: `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_wbc/src/WbcNode.cpp`
- Priority: P2

**Question or problem:** Specify the contact-normal source independently of foothold height.

**Evidence:** [WbcNode.cpp:627–631](terrain_aware_legged_wbc/src/WbcNode.cpp#L627) reads the elevation layer; [lines 696–717](terrain_aware_legged_wbc/src/WbcNode.cpp#L696) estimate a normal at touchdown, independently of the foothold planner's chosen height and variance layers. This affects `terrain` geometry, not robust's `world_up`.

**Static follow-up (2026-12-16):** Confirmed by static review. Default terrain/inner WBC estimates normals from its own raw `elevation` at a time-indexed touchdown and has a configurable fallback (`WbcNode.cpp:622–631,696–738`); robust world-up/outer bypasses this. Changing only the planner's height selector cannot change WBC's layer. Compare the estimated normal and friction basis at the same point using a sloped grid with an isolated spike.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** Record the approved layer, confidence and fallback policy, and verify it on a synthetic sloped patch with an outlier or missing cell.

### [Open] CTL-TRC-WBC-0004 · Align WBC equation-reference status with live terrain and frame drift
<a id="ctl-trc-wbc-0004"></a>

- Type: TRC
- Package: `terrain_aware_legged_wbc`
- Path: `legged_controller_bringup/config/presets/default/wbc.yaml`
- Priority: P3

**Question or problem:** Align WBC equation-reference status with live terrain and frame drift.

**Evidence:** Diagrams §10.01 calls per-foot terrain unwired in one passage, but [default/wbc.yaml](legged_controller_bringup/config/presets/default/wbc.yaml#L4) enables it. The same reference lists Jacobian time variation where [WbcConstraints.cpp:95–115](terrain_aware_legged_wbc/src/WbcConstraints.cpp#L95) uses classical frame acceleration at zero generalised acceleration. Finite-difference regression is already in `TestWbcModel.cpp`.

**Static follow-up (2026-12-16):** Confirmed by static review. `WbcConstraints.cpp:95–115` implements the drift term via classical acceleration at zero generalized acceleration, and `WbcNode.cpp:696–717` gives the current default a per-contact terrain path. §10.01 needs both cases and the configured world-up fallback documented.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** Distinguish default terrain/inner and robust world-up/outer, and distinguish the mathematical drift term from the Pinocchio API used to compute it.

### [Open] CTL-VAL-WBC-0005 · Verify applied effort after downstream velocity damping
<a id="ctl-val-wbc-0005"></a>

- Type: VAL
- Package: `terrain_aware_legged_wbc` (with `execution_interface`)
- Path: `terrain_aware_legged_wbc/src/WbcQpAssembly.cpp`
- Priority: P2

**Question or problem:** Verify applied effort after downstream velocity damping.

**Evidence:** [WbcQpAssembly.cpp:35–41](terrain_aware_legged_wbc/src/WbcQpAssembly.cpp#L35) bounds feedforward effort. The relay sends a velocity target and nonzero damping; the Gazebo hardware plugin adds the damping torque before sending JointForceCmd. Simulator enforcement of any downstream limit was not established (Diagrams §§10.02, 11.01).

**Static follow-up (2026-12-16):** Confirmed for the checked Gazebo command path, with applied effort still unverified. Vendored `gz_quadruped_hardware/src/gz_system.cpp:733–745` forms JointForceCmd from the incoming effort, position and velocity terms; the paired relay publishes zero stiffness and nonzero damping (`execution_interface.cpp:225–243`). Feedforward feasibility alone cannot certify the sum. Measure all three terms with the velocity error sign reversed near a torque bound.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** Compare feedforward, damping and actual effort with the joint limits during stance, swing and handoff; document the layer that applies any final limit. No gain or limit change is implied.

### [Open] CTL-VAL-MPC-0104 · Cover ZYX pitch singularity at the rigid-body admission boundary
<a id="ctl-val-mpc-0104"></a>

- Type: VAL
- Package: `terrain_aware_legged_mpc` and `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_mpc/src/CentroidalObservation.cpp`
- Priority: P3

**Question or problem:** Cover ZYX pitch singularity at the rigid-body admission boundary.

**Evidence:** [CentroidalObservation.cpp:52–63](terrain_aware_legged_mpc/src/CentroidalObservation.cpp#L52) divides by cos(pitch); MPC admits a finite rigid-body state before conversion but does not guard the chart on the project path. [WbcTick.cpp:179–186](terrain_aware_legged_wbc/src/WbcTick.cpp#L179) guards before Pinocchio but after computing the inverse. This is a near-vertical/fall-boundary check, not a slight-mound explanation.

**Static follow-up (2026-12-16):** Confirmed by static review on the project observation chart. `CentroidalObservation.cpp:52–63` can amplify finite angular velocity near singular pitch. The WBC's post-computation check (`WbcTick.cpp:179–186`) does not prevent the MPC conversion. Verify just below, at and above the chart boundary and an ordinary slope control.

**Required outcome:** Address the discrepancy without changing unrelated runtime defaults.

**Close when:** Exact and near-singular attitudes are rejected or handled before inversion, and ordinary pitch retains the same first-principles result.

### [Open] CTL-VAL-MPC-0105 · Validate effective MPC task-weight matrices
<a id="ctl-val-mpc-0105"></a>

- Type: VAL
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P3

**Question or problem:** The task loader accepts off-diagonal weights but validates only the diagonals.

**Evidence:** [MpcNode.cpp:493–521](terrain_aware_legged_mpc/src/MpcNode.cpp#L493) preserves off-diagonal entries through diagonal overrides; [CostManager.cpp:46–56](terrain_aware_legged_mpc/src/CostManager.cpp#L46) implements a block-diagonal input transform as documented in §09.02, dropping force/foot-velocity coupling. The local Legubiao reference preserves that coupling in its matrix conversion. The shipped diagonal configuration does not exercise either discrepancy.

**Static follow-up (2026-12-16):** Narrower than reported. The effective configured diagonal task does not exercise discarded couplings. A task-file override can introduce cross-block or non-positive structure, while the project's conversion follows the §09.02 block form (`MpcNode.cpp:493–521`, `CostManager.cpp:46–56`). Test validation and transformed cost separately against the local Legubiao matrix conversion.

**Required outcome:** Document and enforce the supported matrix structure.

**Close when:** Cover asymmetric, indefinite and unsupported cross-block matrices and confirm the shipped diagonal task is unchanged.

### [Open] CTL-DR-MPC-0106 · Decide which joint and self-collision constraints belong in the MPC
<a id="ctl-dr-mpc-0106"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2

**Question or problem:** The first-party MPC does not carry the Legubiao self-collision task or explicit joint position/velocity limits.

**Evidence:** [OptimalControlProblem.cpp](terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L969) adds optional terrain tasks; [package handoff D8](terrain_aware_legged_mpc/docs/terrain_aware_legged_mpc.handoff.md) already notes the missing joint and self-collision terms. This is distinct from CTL-FEAT-MPC-0003 and is not evidence of mound drift.

**Static follow-up (2026-12-16):** Confirmed by static review as a design omission. The custom problem's assembly around `OptimalControlProblem.cpp:969` registers terrain costs, with no equivalent of the vendored Legubiao self-collision task in that path. WBC feedforward torque bounds (`WbcQpAssembly.cpp:35–41`) cover a different quantity. The limit ownership decision remains open.

**Required outcome:** Identify which layer owns each limit and whether the MPC should mirror the reference before hardware use.

**Close when:** Record the design decision, safety assumptions and any separate implementation or validation work.

### [Open] CTL-DR-MPC-0108 · Switching terrain source changes both the body plane and touchdown inputs
<a id="ctl-dr-mpc-0108"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/src/MpcNode.cpp`
- Priority: P1
- Related issues: [terrain pitch comparison](#ctl-dr-mpc-0100), [foothold provenance](#ctl-dr-lrg-0013)

**Question or problem:** The planned body-reference comparison needs a stance-foot body plane while retaining the same accepted touchdowns and swing constraints.

**Evidence:** Confirmed by static review at `0727b7a`. [MpcNode.cpp:636–639](terrain_aware_legged_mpc/src/MpcNode.cpp#L636) creates the plan subscription only for `terrain_source: foothold_plan`. [Lines 1058–1117](terrain_aware_legged_mpc/src/MpcNode.cpp#L1058) require the plan, terrain provenance and gait event to pass admission under the same selector. [Lines 1151–1176,1193–1210](terrain_aware_legged_mpc/src/MpcNode.cpp#L1151) pass the accepted footholds and plane together to the reference path. Selecting `measured_stance_feet` removes plan-fed touchdowns. Keeping `foothold_plan` and selecting the MPC's `foothold_height_source: stance_feet` keeps eligible event/XY data and projects touchdown heights onto the plane. This MPC parameter is independent of the identically named traversability launch argument that chooses the planner's grid. Explicit touchdown tracking and region modes also require the plan selector at startup (lines 293–341). Neither existing switch establishes the body-only arm required by §8.2 P-B of the traversability test plan. Compare the separate base and swing reference contracts in Diagrams §09.01. The committed history includes the terrain-preview/reference work at `65567de` and the later acceptance revisions. Actual touchdown use in historical M1–M4 runs remains unverified.

**Required outcome:** Treat comparisons using these selectors as bundled unless accepted touchdown positions, normals, timing and swing references are held constant at the consumer.

**Close when:** For one fixed odometry/schedule/plan fixture, show identical admitted touchdown coordinates, event IDs and swing endpoints across two body-plane choices, and show that the intended body height or attitude changes. Run the short-mound matrix only after the height-only and body-only premises can be distinguished.

### [Open] CTL-VAL-MPC-0109 · Test the MPC design options the owner marked "test this" (tuning, 2026-12-17)
<a id="ctl-val-mpc-0109"></a>

- Type: VAL
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/config/design_config.yaml`
- Priority: P1

**Question or problem:** Options marked for testing: `core_param.yaml:62` horizon 1.0 s (tunable, most important), `core_param.yaml:63` time_step 0.015 s (possibly tunable); `design_config.yaml:10` observation_implementation (building_blocks | ocs2), `:15` mpc_clock (steady | ros), `:30` friction_cone (building_blocks | ocs2), `:41` terrain_source (foothold_plan | measured_stance_feet | flat_ground), `:47` swing_trajectory_source (ocs2 | locomotion_reference), `:52` foothold_height_source (map | stance_feet), `:56` foothold_height_bias_correction, `:61` contact_schedule_source (gait_scheduler | ocs2_gait_schedule), `:62` ocs2_gait (owner note: changed to a 0.6 s period by default; the comment still says 0.5 s), `:66` touchdown_xy_tracking (needs a weight), `:67` terrain_clearance, `:72` observation_matching (latest | stamp_matched), `:78` contact_schedule_source stance | gait_scheduler. Added by the owner after the baseline (commit after 98e222f): `terrain_aware_legged_mpc/config/tuning_config.yaml:23-24` terrain_attitude pitch/roll weights (test), `:8`, `:11` Q/R diagonals (tune; deferred by the owner 2026-12-17, current values work); `terrain_aware_legged_wbc/config/design_config.yaml:11` contact_switch_handling (owner: strict may break things), `:17` control_clock (test ros); `terrain_aware_legged_wbc/config/tuning_config.yaml` base_acceleration, swing and contact_force weights (tune; deferred with the MPC matrices). Finding 2026-12-17: the run's MPC horizon and time step come from go2_description `config/ocs2/task.info` (timeHorizon 1.0, sqp dt 0.015) through `task_file`; `core_param.yaml:62-63` belong to the mpc_reference node, which controller_stack.launch.py does not start, so editing them changes nothing. Profile files override several of these; check the robust chain before reading a result.

**Evidence:** Owner TODO/MARK notes committed in d4c666e (tag `tuning-default-2026-12-17`), 2026-12-17.

**Required outcome:** Each option tried on a tuning map with short runs (two runs for a switch, two to three values for a number), the trend recorded in traversability plan/TEST-RESULTS.md and the chosen value in the robust profile.

**Close when:** Every listed option has a recorded result and a decision (kept, changed in robust, or deferred by the owner); the ocs2_gait comment matches gait.info.

### [Open] CTL-CR-MPC-0110 · Review MPC behaviour questions the owner marked (2026-12-17)
<a id="ctl-cr-mpc-0110"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcNode.hpp`
- Priority: P2

**Question or problem:** `MessageConversions.hpp:116` selectJointStateAtOrBefore may drop newer joint states (test the effect on performance); `MessageConversions.hpp:146` convertRigidBodyStateMessageToRigidBodyState is not wired in (why?); `ConstraintsManager.hpp:70` getSurfaceNormal; `CostManager.hpp:169` time steps argument; `FootholdRegionConstraints.hpp:21`; `MotionReference.hpp:33` why knot times; `MpcNode.hpp:227` terrainPreviewTime; `MpcNode.hpp:334` latestPolicy empty by design?; `MpcNode.hpp:352` reset counter (new gait session or clock jump back) may cause problems; `MpcNode.hpp:361,364` solve timing in wall time: should it be simulated time?; `PredictionModel.hpp:23` FOOT_FRAME_NAMES hard-coded (URDF-dependent? enum?).

**Evidence:** Owner TODO/MARK notes committed in d4c666e (tag `tuning-default-2026-12-17`), 2026-12-17.

**Required outcome:** Each question answered from the code, with a fix proposed where the behaviour is wrong, and the answer recorded here.

**Close when:** Every listed item has an answer or a linked follow-up issue.

### [Open] CTL-CR-MPC-0111 · MPC code organisation moves the owner marked (2026-12-17)
<a id="ctl-cr-mpc-0111"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/`
- Priority: P3

**Question or problem:** `CentroidalObservation.hpp:148` and `src/CentroidalObservation.cpp:157` computeUnwrappedAngle to a utilities file; `ConstraintsManager.hpp:27` friction cone functions to FrictionConeConstraints.{hpp,cpp}; `CostManager.hpp:21` swing-foot cost functions to their own files; `MessageConversions.hpp:43` to JointVectors.hpp; `:104` name should say it converts a ROS message; `MotionReference.hpp:17` whole file deprecated and unused, `:42`, `:51` Euler/quaternion conversions to FrameRotations.hpp; `MpcDesign.hpp:1,13` stub to implement (design options); `MpcNode.hpp:211` list the TerrainSource options in the comment, `:242`, `:245`, `:341` design flags to MpcDesign.hpp, `:327`, `:330` debug-only bias log members; `OptimalControlProblem.hpp:35` parameters struct to its own header, `:97` ProblemImplementation to MpcDesign.hpp; `ReferenceManager.hpp:109`, `:120` enums to MpcDesign.hpp, `:114` rename building_blocks implementation to Custom; `ReferenceTypes.hpp:8` split file, `:65` CommandedTwist spatial.

**Evidence:** Owner TODO/MARK notes committed in d4c666e (tag `tuning-default-2026-12-17`), 2026-12-17.

**Required outcome:** Owner-approved moves done without behaviour change (build plus existing unit tests pass), traceability comments and lookup TSVs kept in step.

**Close when:** Each move is done or declined by the owner.

### [Open] CTL-CR-MPC-0112 · Generated OCS2 CppAD model folder lives under $HOME
<a id="ctl-cr-mpc-0112"></a>

- Type: CR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/config/core/core_param.yaml`
- Priority: P3

**Question or problem:** `core_param.yaml:11` model_folder_cpp_ad is relative to $HOME; owner note: better in the repository root, gitignored.

**Evidence:** Owner TODO/MARK notes committed in d4c666e (tag `tuning-default-2026-12-17`), 2026-12-17.

**Required outcome:** Folder location decided by the owner; path resolved relative to the workspace and gitignored if moved.

**Close when:** The node generates and loads the libraries from the agreed location on a clean start.

### [Open] CTL-VAL-WBC-0007 · Test a less strict, simulation-oriented WBC (owner MARK notes, 2026-12-17)
<a id="ctl-val-wbc-0007"></a>

- Type: VAL
- Package: `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_wbc/src/WbcNode.cpp`
- Priority: P1

**Question or problem:** The owner marked the WBC's acceptance checks for loosening in simulation (hardware is out of scope): `config/core/core_param.yaml:25` terrain_timeout 2.0 s (test), `:29` clock_skew_tolerance 0.005 s (test less strict), `:39` max_working_set_recalculations 20 (qpOASES default?); `config/design_config.yaml:11` contact_switch_handling (owner: strict may break things), `:17` control_clock steady vs ros; `src/WbcNode.cpp:274` ages and timing and `:284` acceptance tolerances (loosen, several at once allowed), `:418-419` policy and torque QoS, `:495` policy rejection (unknown or retired writer, stale origin, out of order); `config/core/wbc_commissioning.yaml` and `config/tuning_config.yaml` task weights and gains (may need tuning; deferred with the MPC matrices). `src/WbcDefaultConstants.cpp` is an empty placeholder not in CMake (284e73d).

**Evidence:** Owner MARK notes in 6766125 and 284e73d (tag `tuning-default-2026-12-17`). Related: the 0.004 s control_deadline stopped every tick in simulation (now 1.0 s in all simulation profiles).

**Required outcome:** A loosened setting (one group at a time, or several together as the owner allows) compared with the current one on a short tuning run: rejected-policy and rejected-tick counts from `/wbc_node/status`, falls and progress; the better value set in the robust profile.

**Close when:** Each marked group has a recorded result in traversability plan/TEST-RESULTS.md and a decision; the placeholder file is implemented or removed.

### [Resolved] CTL-VAL-SE-0011 · Robust profile's orientation filter underestimated roll by 1-1.5 deg on the rough course
<a id="ctl-val-se-0011"></a>

- Type: VAL
- Package: `state_estimation`
- Path: `legged_controller_bringup/config/presets/robust/state_estimation.yaml`
- Priority: P1

**Evidence (2026-12-17 tuning queue, five-waypoint rough course, no GT input; GT for scoring only):** with `orientation_source: filter` (robust, as Dec 6) the estimated roll stayed near 0 deg while the simulator roll reached -1.0 to -1.8 deg after the mound (lr_tilt.py, 10 s windows: S2, H075; the visual runs V1/V2 showed the same 1.5 deg offset and the owner saw the robot tilt left or right after the mound). Planned touchdowns drifted below the terrain (|err| p95 7.3-9.6 cm). Robust completed the route in 3 of 8 runs tonight, the last four failing (S2 and H075 walk limit, C0 and C0_robust fell). With `orientation_source: imu_tilt` (the package default since 2026-12-09): ORI_imu 5/5 in 33.2 s and ORI_imu2 5/5 in 39.1 s, roll within 0.1 deg of the simulator, touchdown |err| p95 5.5 and 3.1 cm.

**Resolution (2026-12-17, owner rule: clear winners go into robust):** robust sets `orientation_source: imu_tilt` (b1c82c1). Follow-up: why the filter path holds roll near zero (gain, bias state, or the decimated update) is not diagnosed; reopen if the filter is needed again.

### [Open] CTL-VAL-MPC-0113 · Robust profile does not stand with our swing curve and building-block contact constraints
<a id="ctl-val-mpc-0113"></a>

- Type: VAL
- Package: `terrain_aware_legged_mpc`
- Path: `legged_controller_bringup/config/presets/robust/mpc.yaml`
- Priority: P3

**Evidence (2026-12-17 tuning, traversability `analysis/data/tmp/dec17tuning/`):** SW_locoref (robust with `swing_trajectory_source: locomotion_reference` only) did not start: the MPC constructor refuses it without `contact_constraints: building_blocks`. SW_locoref2 (both set) started (MPC stand-up from 0.068 m to 0.350 m logged) but the base stayed at 0.17 m for 60 s (monitor NO_STAND); the log shows 45 "Rejected MPC state, command or schedule time/frame" warnings against 5 in the robust control C2. The default profile uses the same pair and stands, so the failure comes from combining it with the rest of robust (friction_cone ocs2, WBC world_up contact geometry and outer pyramid, terrain_preview off).

**Next action:** find which robust setting blocks the stand-up with the pair (one robust difference at a time on the flat lane).

### [Open] CTL-VAL-SE-0012 · Odometry diverges by metres at forward speed 0.65 m/s
<a id="ctl-val-se-0012"></a>

- Type: VAL
- Package: `state_estimation`
- Path: `legged_controller_bringup/config/presets/robust/state_estimation.yaml`
- Priority: P0

**Evidence (2026-12-17 tuning run SPD_065, robust with imu_tilt, FAST-LIO external odometry, no GT input; traversability `analysis/data/tmp/dec17tuning/SPD_065/`):** the odometry position error against the simulator stayed at 0.02-0.11 m for 29 s, then grew to 0.26 m (33 s), 1.03 m (41 s), 1.5 m (46-58 s), 2.5 m (66 s) and 4.4 m (74 s). The route counter advanced on the estimate (4/5 waypoints), while the robot walked off the route onto the 0.6 m mound at (0, 3) and fell (roll 63 deg). At 0.5 m/s (every other run tonight) the error stayed within about 0.3-0.6 m. Related: traversability LEG-SE-008 (yaw error builds through accepted fusion).

**Second case (G_choice_w01, 0.5 m/s, choices course, goal pose):** the error was 0.3 m from the start, rose from 24 s (0.43 m) to 1.8 m at 73 s; the estimate wandered left and back while the robot walked right onto the ridge and fell (87.8 s). So the divergence is not only a speed effect.

**Third case (G_choice_w20, choices course):** scored COMPLETED on the estimate, but the robot ended 3.9 m from the goal; the simulator path is rotated about 40 deg from the estimate (heading error), error 0.3 m until 42 s, then 0.9 m (50 s), 2.4 m (70 s), 3.9 m (86 s). Both choices-course runs diverged; the choices world is open, flat ground around a low ridge, which may give FAST-LIO few geometric features (degenerate scan matching) - to check.

**Corrected numbers and fourth case (scoring script now subtracts the spawn offset; the earlier choices numbers included the constant 0.3 m spawn offset):** G_choice_w01 0.0 m until 20 s, 0.4 m (28 s), 0.9 m (45 s), 1.6 m (77 s); G_choice_w20 0.0 m until 30 s, 1.1 m (50 s), 2.6 m (70 s), 4.0 m (86 s); G_report_c10 (go2_study_weight_choices, the report choice course, goal poses) 0.0 m until 18 s, 1.0 m (30 s), 4.1 m (42 s), 7.2 m (63 s), fell. Rough course C4 in the same hour: at most 0.17 m. The divergence is specific to the two weight-choices worlds (both open flat ground with one low ridge) and starts as soon as the robot walks; it affects the report runs on study_weight_choices.

**Cause (G_report_c10 bag, each stream relative to its first sample against /ground_truth/odom):** FAST-LIO's `/Odometry` position runs away while its yaw holds: position error 0.76 m at 20 s (robot moved 0.02 m), 2.8 m (25 s), 5.8 m (30 s), 11.5 m (40-55 s), yaw error within 5 deg until 60 s. The EKF follows partly (yaw error 4-11 deg, position 6.4 m at 60 s). FAST-LIO publishes about 8 Hz, so the runaway is about 2 cm per sample, below `external_odometry_increment_position_max` 0.10 m, and `external_odometry_position_std` 0.2 m still pulls the filter. Likely scan-matching degeneracy on open flat ground (translation unconstrained).

**Position std 2.0 m results:** SE_pstd2_report odometry within 0.30 m, goal 1 at 0.11 m; SE_pstd2_five (rough course) within 0.06 m, 5/5 32.2 s. Repeat SE_pstd2_report2 failed to hold: FAST-LIO diverged 46 m in position and 87 deg in yaw, and the filter, which trusts FAST-LIO's yaw (rotation std 0.01 rad), followed to 76 deg (1.1 m by 94 s). Not applied. SE_nolio_report (external odometry none) held within 0.10 m. FAST-LIO's yaw drift (about 0.2 deg per sample) is also below the 0.15 rad rotation gate.

**Degeneracy confirmed (pillar world, unchanged robust FAST-LIO):** FEAT_lio_report COMPLETED 2/2 goals in 73.7 s (0.17 and 0.18 m from the true goals), odometry error at most 0.05 m; FEAT_lio_report2 odometry at most 0.14 m, goal 1 at 0.27 m, walk limit on the way to goal 2. Without the pillars the same terrain drifted 1.1-7.2 m in every run. Cause: FAST-LIO scan matching is degenerate on open flat ground with one low ridge.

**Owner decision needed:** for the report runs on study_weight_choices: (a) external_odometry none there, (b) add LiDAR features to the world (diagnostic copy go2_study_weight_choices_features, runs FEAT_lio_report queued), or (c) a code change: a windowed divergence gate between FAST-LIO and the leg odometry increments (five-pass work).

**go2_flat, the plain launch's world (2026-12-17 rename checks, headless, square_2m, no GT input):** blind with FAST-LIO (RC2) scored 4/4 on the estimate while the simulator path ended 15-20 m away; default with FAST-LIO and the custom mapper (RC6) fell at 3/4, its estimate wandering 0.5-1 m from the simulator path; blind without FAST-LIO (RC5) fell 3.9 s into the route, because flat_ground's absolute height needs FAST-LIO's height. The terrain course held in the same session (RC1 default 5/5, RC7 baseline_legubiao 5/5). So `ros2 launch go2_bringup go2.launch.py` (default on go2_flat) inherits this issue. Option (b) for go2_flat means LiDAR features (pillars off the routes) in a go2_flat world of our own; the world is now the empty playground default.sdf.

**Next action (queued 2026-12-17 07:00):** `external_odometry_position_std` 2.0 m (FAST-LIO yaw kept, position nearly ignored) on the report choice course and the rough course, twice each, against `external_odometry:=none` on the report course. Keep 0.5 m/s meanwhile.

## Closed

### [Closed] CTL-DR-CB-0001 · Swing and contact settings in derived presets
<a id="ctl-dr-cb-0001"></a>
<a id="mpc-01"></a>

- Type: DR
- Package: `legged_controller_bringup`
- Path: `legged_controller_bringup/config/presets/`
- Priority: P3
- Legacy ID: `MPC-01` in the NMPC-WBC-legged-controller register

**Question or problem:** Swing and contact settings in derived presets

**Evidence:** Original report and references.

Verify the intended settings for diag_cupy_rough_gt_odom and
sim_cupy_rough_touchdown_xy. The audit found that the derived MPC files replaced
the inherited files and retained OCS2 selections. Confirm intent before changing
the values.

[Controller preset loader](legged_controller_bringup/launch/controller_stack.launch.py)

<!-- go2-decision: derived-profile-mpc-inheritance -->

**Required outcome:** Record the selected design and rationale.

**Close when:** The retired profiles are absent from the active preset index and the default profile loads.

**Resolution (2026-12-14):** The two named profiles were retired with the other derived profiles. The controller continues with the default profile.

**Verification:** [Default profile](legged_controller_bringup/config/presets/default/profile.yaml).

### [Open] CTL-VAL-SE-0010 · Exercise the keep-anchor rejection transition

**Evidence (2026-12-16):** `fuse_external_odometry()` advances the gate reference but leaves the anchor untouched on a rejected sample when `keep` is selected. No dedicated node-transition test found.

**Close when:** A deterministic test demonstrates both rejection policies and the next-sample behavior after a persistent jump.
