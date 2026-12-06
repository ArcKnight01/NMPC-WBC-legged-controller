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

## 5. Suggested next steps (not implemented)

- Remove the 50 ms estimator lag:
    - publish the IMU-propagated state without waiting for force samples;
    - or find why the gz force-torque samples arrive late.
- Find the node-versus-test LQ gap. The node is about 2× slower than the unit test under the same load; check thread affinity and priority.
- Log the dispatch-gate reason per condition (deadline, expiry or phase) to see which one fires.
- Let the WBC accept repeated joint-state stamps as duplicates, without a rejection status.
- Wire `computeSwingFootCost` (ℓ_swing) and the terrain-normal swing velocity equality.
- Per-foot normals from the foothold plan in the MPC friction cone.
- Add εI to the WBC Hessian, as `eq:wbc-gram-hessian`.
- legubiao's WbcBase uses the same LWA `dJ·v` as the drift bug fixed here (composite-root time variation). Reported only, not modified.
