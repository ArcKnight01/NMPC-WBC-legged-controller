# Legged-control review and Claude handoff — 2026-12-06

> **Status (2026-12-07):** partly resolved — open: LC5 QRC gait alignment (GaitManager.cpp:27-49 still passes timeHorizon as the end time and aligns the insertion boundary only); LC1-LC4, LC6-LC8 implemented.

Reviewed the high-risk runtime changes in `03aa1c0` and the estimator changes in `0553df4` on the legged-controller `devel` branch, plus `0a6699d` in traversability for the vendored `ocs2_quadruped_controller`. The review focused on time and command admission, dispatch and profile wiring. The traversability merge `7911a96` has no first-parent tree diff. Simulation worlds, unrelated working-tree edits, and a full mathematical audit of the inactive estimator experiments were outside this pass.

## High severity

### LC1. A torque and its damping reference can come from different ticks

- **Location** — `terrain_aware_legged_wbc/src/WbcNode.cpp:787–797` and `execution_interface/src/execution_interface.cpp:81–87,158–179,214–221,260–270`.
- **Defect and scenario** — The WBC publishes torque and joint-rate targets on independent best-effort topics without a matching identity. If torque arrives first, it uses zeros or a previous rate. A late rate can attach to the next torque. An orphaned rate also survives the watchdog timeout. With nonzero damping, the resulting effort includes a term based on a different control sample even when all numeric fields are finite.
- **Origin and fix** — New in `03aa1c0`. Dispatch one stamped sample containing both quantities, or match them by a bounded sample identity and refuse unmatched pairs. Clear pending commands on timeout and reset. Exercise reorder, loss, timeout, and restart with synthetic messages. Static finding.

### LC2. The WBC retry can bypass the checks that just rejected a torque

- **Location** — `terrain_aware_legged_wbc/src/WbcNode.cpp:632–675,778–797`.
- **Defect and scenario** — With `rejected_tick_response=resend_last`, the fallback checks only the stored state's age. A command generated just before a contact switch can be resent after the next tick rejects for phase change, provided the old state still meets `state_max_age`. A short state age does not show that its policy is still current or that the same legs are in contact. The age helper also accepts negative age after a clock rewind. The retry is opt-in.
- **Origin and fix** — New in `03aa1c0). Record the dispatch's policy generation, validity interval, and contact phase and recheck them before retrying. Require a nonnegative age in the same clock epoch. Clear the stored dispatch on generation or phase change and exercise the boundary on both sides of a policy event. Static finding.

## Medium severity

### LC3. Estimator joint-state selection assumes timestamp order that the subscriber does not enforce

- **Location** — `state_estimation/state_estimation/state_estimation_node.py:247–253,367–371,561–588`.
- **Defect and scenario** — The callback appends in arrival order, but the selector scans in reverse and interprets the first eligible entry as newest by timestamp. For joint stamps 10.02 followed by 10.01 and an IMU stamp of 10.03, it selects 10.01. An IMU sample can therefore use older kinematics than the buffer already contains. There is also no age limit on a selected predecessor following loss of joint updates.
- **Origin and fix** — New in `0553df4`. Keep the buffer sorted or select the maximum admissible stamp explicitly. Bound age and storage, and test reordered, duplicate, and stale inputs. The actual selector returned the older entry in an isolated helper probe.

### LC4. Stamp decimation can suppress the estimator after a clock rewind

- **Location** — `state_estimation/state_estimation/state_estimation_node.py:358–388,530–558`.
- **Defect and scenario** — The stamp-based decimation gate returns before timestamp recovery. After the last update at 100 s, a replay rewind to 1.02 s leaves each new stamp ineligible until it surpasses the old timestamp and decimation interval. The older timer reference remains in place throughout the stall.
- **Origin and fix** — New for stamp decimation in `0553df4`. Handle verified clock discontinuity before decimation, reset time-indexed histories and filter state as appropriate, and distinguish clock resets from individual out-of-order samples. The isolated gate rejected the post-rewind stamp. A full replay was not run.

### LC5. QRC gait alignment can miss the requested starting phase

- **Location** — Traversability `src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/control/GaitManager.cpp:27–49` and `src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/gait/GaitSchedule.cpp:60–72,123–136`.
- **Defect and scenario** — The new code aligns the insertion boundary, but OCS2 may add an intermediate stance interval before it starts tiling the requested gait. Switching from a non-stance final mode with a positive transition stance duration shifts the actual first gait event past the aligned time. The call also passes a duration as the third argument, where OCS2 expects an absolute final time. Once the start time exceeds the duration, the insertion loop has no interval to tile on that call.
- **Origin and fix** — The duration/absolute-time mismatch predates `0a6699d`. Phase alignment's dependence on the insertion boundary is new. Align the first actual template event after accounting for transition stance and pass an absolute end time greater than the actual start. Test at nonzero MPC time and when switching from a non-stance mode. Static finding. The simulation-only comparison was not exercised.

### LC6. The execution watchdog accepts configurations that disable its timeout

- **Location** — `execution_interface/src/execution_interface.cpp:50–65,233–243,249–269`.
- **Defect and scenario** — A NaN or positive-infinite `command_timeout` leaves the elapsed-time comparison false even after an admitted torque stream permanently stops. This affects both the steady and newly selectable ROS clock.
- **Origin and fix** — Missing validation predates `03aa1c0`. The changed watchdog retains it. Require a finite positive timeout at startup and test invalid configuration plus a silent stream on the steady clock. Static finding.

### LC7. The new MPC gait source lacks schedule-driven recovery after a rewind

- **Location** — `terrain_aware_legged_mpc/src/MpcNode.cpp:334–340,428–438,534–546,609–615,726–732`.
- **Defect and scenario** — Option C disables the external gait subscription. The gait-session callback is the existing path that clears `lastSolveTime`, the old policy, and solver initialization. After a solve at 100 s followed by a rewind to 1 s, fresh inputs in the new timeline fail `time > lastSolveTime`, and option C receives no gait-session callback to reset the guard.
- **Origin and fix** — New exposure from option C in `03aa1c0`. Handle verified clock epoch changes independently of the gait source. Reset solver and policy state and recreate the mutable gait schedule on the new timeline. Test rewind separately from an isolated late odometry sample. Static finding.

## Low severity

### LC8. Cyclic bringup profile inheritance never resolves

- **Location** — `legged_controller_bringup/launch/controller_stack.launch.py:64–73`.
- **Defect and scenario** — A profile with `base` set to itself, or a pair referencing each other, repeatedly appends folders without reaching the end. The launch stalls and the list continues growing.
- **Origin and fix** — New in `03aa1c0`. Track visited canonical profile directories and reject a repeated directory with the inheritance chain in the error. Test missing, cyclic, and valid multilevel profiles without starting any nodes. Static finding.

## Build and test results

- Built all seven selected packages using ROS Jazzy in the 5 GB systemd scope, with `MAKEFLAGS=-j2` and one colcon worker.
- Under the 6 GB test scope, `locomotion_reference` passed 50 functional GoogleTests, `terrain_aware_legged_wbc` passed 19, and `state_estimation` passed all 74 pytest cases. The MPC passed all 43 GoogleTests outside its solver executable. All eight solver cases passed across the original run and isolated reruns.
- The full test invocation was killed during `MpcSolve.ImplementationMixesUnderAPlannedTrot`. Retried the remaining package tests without that solver executable, then ran its four remaining cases separately. The interrupted implementation-mix case also passed when run by itself under the same limit. The complete suite in a single invocation remains unverified.
- `execution_interface` failed `uncrustify`. The previous changelog documents that failure. `ocs2_quadruped_controller` failed `flake8`, `lint_cmake`, and `uncrustify`. Their parent-commit baselines were not rerun. The relay, bringup, and QRC checks did not exercise end-to-end command or profile behavior.
- Future verification should use synthetic command transport and clock-reset tests without connecting to a simulated or physical controller. Keep build and test scopes memory-limited.

## Suggested order and boundaries

Start with command pairing and WBC retry admission, then address timestamp matching and clock discontinuity. Keep QRC phase work in its separate simulation-only change. Test the configured profiles offline and retain existing default command paths. The estimator's inactive candidate math stays unwired unless separately reviewed. The review changed only this handoff. No simulation, hardware, commit or push was performed.
