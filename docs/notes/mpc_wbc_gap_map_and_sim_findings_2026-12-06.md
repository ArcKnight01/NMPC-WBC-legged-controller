# MPC/WBC diagram gap map, implementation mixes and first controller-only sim runs (2026-12-06)

Sources: `docs/diagrams/components/MPC/**`, `components/WBC/**`, the equation reference (`EECE555x_Project_Diagrams/equations_reference/09_mpc`, `10_wbc`), and the code at this commit. Equation labels, not numbers, are cited.

## 1. Diagram boxes that are not, or only partly, implemented

### MPC

- **Observation Assembly | measured mode.** It uses the planned mode. ER 09.01 marks measured contacts as future work.
- **Swing Reference Adapter.** The "Swing References" input from locomotion_reference is never consumed. OCS2's `SwingTrajectoryPlanner` builds the curves from our swing heights.
- **Terrain Parameter Preparation → Future Contact Geometry (position, normal, frame, μ) ×4.**
    - There is one fitted-plane normal, with no per-foot frame and a constant μ.
    - `getSurfaceNormal` (ConstraintsManager) has no callers.
    - The default `friction_cone: ocs2` uses normal z. Only the building-block cone uses the plane normal.
- **Cartesian Swing Tracking / Running Cost Assembly (ℓ_swing).** The helper `computeSwingFootCost` exists but is not wired.
- **Selected Touchdown.** Only a soft XY pre-jump cost exists, off by default, with no commissioned weight.
- **Swing vertical-velocity equality.** It uses world e_z, not the terrain normal (ER 02).
- **Terrain Clearance.** Implemented in this commit, optional and off by default; see §2.
- **Robot Limits | joint, input, self-collision.** Missing (ER 02).
- **Terrain Contact Capability input.** Not consumed by the MPC or the WBC.
- **`advanceSpatialReferencePose`.** Declared only.
- **`TrajectoryReferenceGeneration.hpp/.cpp`.** Empty files.
- **SQP boxes** (time discretization, multiple shooting, CppAD, LQ, HPIPM, line search, policy). These are OCS2 calls. The equivalent functions in PredictionModel/CostManager are unused by the solver.

### WBC

- **Active Contact Set.** A planned/measured disagreement is only reported, never acted on.
- **QP Cost Assembly H = AᵀA + εI** (`eq:wbc-gram-hessian`). The code computes plain AᵀA, and qpOASES regularisation is off. ER 10.02 still calls `computeQpHessian` declaration-only, which is stale.
- **Terrain-Oriented Friction Pyramid.** μ is a constant from task.info. The Terrain Contact Capability input is unused.

All other MPC and WBC boxes are implemented: observation, references, contact schedule, prediction model (both paths), tracking cost, stance/zero-force constraints, WBC model, constraints, tasks, QP and torque extraction.

## 2. Implemented here: swing-foot terrain clearance (box "Terrain Clearance")

`TerrainClearanceConstraint` (OptimalControlProblem.cpp) is a soft state constraint:
- **Feasibility:** p_i,z − h_plane(p_i,xy) − r_foot ≥ 0, with h_plane the reference manager's terrain plane (new `getTerrainPlane()`).
- **Penalty:** relaxed barrier.
- **Activity:** active in the middle 60 % of each planned swing. d_i(t) is zero near lift-off and touchdown, where the foot is on the ground.

MpcNode parameters:
- `terrain_clearance` (default false);
- `terrain_clearance_barrier_weight` and `terrain_clearance_barrier_relaxation`, with no defaults; both are required when enabled.

Flat-ground test:
- the analytic gradient matches a central difference to 7e-8;
- the term is zero in stance;
- the trot policy changes by at most 2.4 N.

A first version active over the whole swing changed it by 8.6 N.

Limit: the term sees the fitted plane, not the map, so it helps on slopes but not over individual obstacles. A map-height version needs a terrain source in the MPC: either a terrain processing node, or the elevation map through the foothold planner's TerrainMap.

## 3. OCS2 versus building-block mixes (planned trot, `TestMpcSolve.ImplementationMixesUnderAPlannedTrot`)

| Mix (ProblemImplementation) | update mean (idle machine) | max \|Δf0\| vs all-OCS2 |
|---|---|---|
| all ocs2 | 10.1 ms | 0 |
| prediction_model = building_blocks | 33.6 ms | 2e-8 N |
| tracking_cost = building_blocks | 9.9 ms | 0 |
| friction_cone = building_blocks (analytic Hessian) | 7.3 ms | 4e-5 N |
| contact_constraints = building_blocks | 34.3 ms | 7e-9 N |
| tracking cost + friction cone building blocks | 7.2 ms | 4e-5 N |
| all building blocks | 54.4 ms | 4e-5 N |

Recommended mix:
- `friction_cone: building_blocks`: faster than OCS2's cone, and it uses the terrain normal;
- `tracking_cost`: either implementation (identical);
- `prediction_model: ocs2` and `contact_constraints: ocs2`: their building-block versions use central finite differences, about 3× slower. An analytic Jacobian would close the gap (suggestion).

The earlier "OCS2 LQ 8 → 24 ms" question does not reproduce in the unit test (10 ms per update).

## 4. Controller-only Gazebo runs (custom MPC + WBC, flat ground, headless)

Harness, kept local: `traversability/log/controller_test/`, made of `run_one.sh`, `controller_test.launch.py`, `drive.py` and the trial YAMLs. It works as follows:
- legubiao's `ocs2_quadruped_controller` stands the robot;
- `effort_controller` then takes over, with `execution_interface` relaying the WBC torques;
- there is no elevation mapping and no path planner;
- a watchdog stops the run on low memory or a CPU above 90 °C.

Findings:
1. **`ros-jazzy-effort-controllers` was not installed** (loader not found). It was installed with rosdep from `execution_interface`'s package.xml.
2. **Latency.** Estimator odometry and measured contacts arrive 50 ms after their stamps, because the force samples are 50 ms late. The trial WBC ages were therefore raised: `state_max_age` 0.15, `state_max_skew` 0.1, `policy_max_age` 0.25 and `contact_max_age` 0.15. These are trial values, not commissioning results.
3. **MPC rate.** `updateMpc` takes 42 ms in the node (OCS2 benchmark: LQ approximation 37 ms, 90 %), against 10 ms in the idle unit test and 19 ms in the unit test under the same sim load. With `sqp.nThreads 8` (a task.info copy passed as `task_file`) it drops to 21 ms, about 48 Hz.
4. **Outcome.** The custom stack trots in place on its own torques for about 1.5 s at z ≈ 0.34 m, then drifts backward with yaw and falls after about 4 s, in all of c3–c5. During the run the WBC reports:
    - planned/measured contact disagreements on most ticks;
    - about 20 % of ticks rejected at the dispatch gate (expired policy or state, contact phase change, or the 4 ms deadline);
    - joint-state stamps that do not increase (duplicate broadcaster stamps).

    The square and boards tests were not run, on either stack: the custom stack cannot hold a trot yet, so there was nothing to compare. The legubiao baseline (`stack:=baseline` in the harness) was not re-run.

## 5. Fixes and second round of runs (later on 2026-12-06)

Findings 2–4 above describe the first runs. These changes made the custom stack walk:

| Problem | Cause found | Change |
|---|---|---|
| Odometry and measured contacts 50 ms late | Saturated Python estimator: depth-50 sensor queues backed up | `sensor_qos_depth` 1 and `imu_decimation` 2. Latency 52 → 2 ms (odometry), 49 → 1 ms (contacts) |
| Estimator still CPU-bound (272 Hz output, height error up to 9 cm against an offline replay of the same bag) | rclpy default-executor overhead at ~6 kHz of messages; a contact message per 1 kHz force sample | `EventsExecutor`; contacts published on a change or every `measured_contact_period` (5 ms). Estimator about 70 % of one core |
| Height drifted 4–10 cm while trotting; a run fell after the estimate dropped 80 cm | Noise tuned on smooth OCS2-controller runs trusted the accelerometer through foot impacts | `noise.accel_noise` 0.00625 → 0.2, `noise.kinematics_noise` 0.02 → 0.005 (offline replay of four trot bags: 0.3–0.8 cm RMS, same XY error) |
| WBC rejected samples as future stamps | Gazebo-clock stamps a few ms ahead of the node clock | WBC `clock_skew_tolerance` (0.005 s in `wbc.yaml`) |
| No joint damping (legubiao sends kd 5.5 with the planned joint rates) | `execution_interface` sent effort only, and the hardware kept the old controller's kp/kd | WBC publishes `ctrl_msgs/joint_velocity_reference`; `execution_interface` sends velocity, kp 0 and kd `joint_damping` (5.5) with each torque on three forward command controllers |
| Falls within 1 s of the hand-off (about half the runs) | The harness deactivated legubiao, then spawned the effort group 1.5–3.5 s later; in that gap the robot sometimes sagged on legubiao's leftover hold | Harness: the effort group is loaded inactive during the stand, then one atomic `switch_controllers` call deactivates legubiao and activates it |
| MPC solves 42 ms | (node-versus-test gap still unexplained) | Sim overlay `task_file` with `sqp.nThreads` 8 (21 ms) or 4 (36.5 ms, cooler) |

Results on flat ground, headless, custom MPC + WBC, `mpc_sim.yaml` overlay (flat_ground terrain, zero cmd_vel when stale), WBC trial ages from §4:
- **Trot in place**, after the atomic hand-off: 5 of 5 runs without a fall, 25 s each (e11–e15). Base drift 0.4–0.8 m over 25 s; estimated height within 2 cm of ground truth.
- **Waypoint square** (`test_go2_waypoints.sh`'s 2 m square [2,0] [2,2] [0,2] [0,0], `trajectory_follower` `pd` with `go2.yaml`, steering on `/state_estimation/odom`, cmd_vel straight to the MPC): **4 of 4 waypoints**, no fall, about 51 s from the first waypoint to the last. Ground-truth distances at the waypoints: 0.21, 0.27, 0.38 and 0.23 m. The README's run on the OCS2 controller: 0.06, 0.64, 0.62 and 0.21 m. One run, with `sqp.nThreads` 4; with 8 the CPU reached 91 °C and the harness watchdog stopped the run after waypoint 0.
- **Timed square** (open-loop cmd_vel 0.2 m/s, 6 s sides, 0.5 rad/s corners): no fall. The sides were about 0.9 m instead of 1.2 m, with sideways drift, and the robot ended 1.5 m from the start. The OCS2 controller in the same test: 1.2 m straight sides, ending 0.35 m from the start. Before the atomic hand-off, so one run only.

Best configuration so far (simulation): the repository estimator config; `wbc.yaml` + trial `wbc_commissioning_sim.yaml` (ages 0.15/0.1/0.25 s, swing 10000, base 1, contact 0.0025 = legubiao's task.info weights squared, as `computeWeightedTask` takes the square root); `execution_interface` `joint_damping` 5.5; MPC `mpc_sim.yaml` with `sqp.nThreads` 4–8.

This configuration is committed as the `legged_controller_bringup` profile `sim_blind` (4 SQP threads; `sim_blind_threads8` for 8): `ros2 launch legged_controller_bringup controller_stack.launch.py profile:=sim_blind`. The MPC's new `sqp_threads` parameter replaces the task.info copies.

Still open:
- The node-versus-test MPC CPU gap: the node does about 2.6× the work per solve under the same load.
- Velocity tracking: short, drifting sides in the open-loop square. The base reference restarts at the measured pose every solve (velocity tracking only, as in legubiao's TargetManager), so the cause is elsewhere.
- About 4k "Non-increasing source stamp" joint-state rejections per run (duplicate broadcaster stamps).
- Steady planned/measured contact disagreements.
- Boards, multi-terrain and Baylands are not run yet.

## 6. Suggested next steps (not implemented)

- (Done, §5: the 50 ms estimator lag.)
- Find the node-versus-test LQ gap. The node is about 2× slower than the unit test under the same load; check thread affinity and priority.
- Log the dispatch-gate reason per condition (deadline, expiry or phase) to see which one fires.
- Let the WBC accept repeated joint-state stamps as duplicates, without a rejection status.
- Wire `computeSwingFootCost` (ℓ_swing) and the terrain-normal swing velocity equality.
- Per-foot normals from the foothold plan in the MPC friction cone.
- Add εI to the WBC Hessian, as `eq:wbc-gram-hessian`.
- legubiao's WbcBase uses the same LWA `dJ·v` as the drift bug fixed here (composite-root time variation). Reported only, not modified.

## Moved from package READMEs (2026-12-11)

- locomotion_reference: one visual walk run (2026-12-09) ended in a Gazebo hang a few seconds after the switch to the walk gait; not yet reproduced.
- state_estimation: `orientation_source` defaulted to `filter` before 2026-12-09; it is now `imu_tilt`.
