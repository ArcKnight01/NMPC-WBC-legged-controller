# Expanded MPC and split WBC diagrams (REVIEW)

Created December 5, 2026. Not yet in `EECE555x_Project_Diagrams`.

This folder holds two kinds of diagram:

- **Expanded MPC children:** one per box in the MPC diagrams that hides several processes inside one OCS2 or Pinocchio call (or, for Terrain Parameters, inside several functions of our own).
- **An alternative WBC split:** model evaluation (desired and measured), constraints, tracking tasks, QP assembly, and QP solve with torque extraction.

**How they are built.** They come from the diagrams repository's own generator, which is imported read-only. That repository holds other people's uncommitted work, so nothing there was edited. The new views are appended to its tree at run time and built with `--check` into this folder, using the same folder layout the repository uses. All 20 pass the generator's validation. That covers structure only: layout, containment and labels. The content, listed below with its sources, is for review.

```bash
python3 build_expanded.py              # all 20 views (about 1 min)
python3 build_expanded.py mpc_sqp_lq   # one view
python3 build_expanded.py --list
```

**Adopting a view in the repository:**
1. Copy its function into `tools/diagram_gen/d_mpc.py` or `d_wbc.py`.
2. Copy its `TREE` line into `diagrams.py`.
3. Run `run.py <key>`.

The diagram functions use only `dhelp` and `datatypes`, like the existing modules. `FOLDER` and the returned stem are ignored, because the tree sets them.

## MPC: expanded children

Each row expands one box of an existing MPC diagram. Sources: `09_mpc/proposed/02`–`05` and `08_locomotion_reference/implementation/02` in the equation reference, our companions (`pseudocode/*.md`), and the library sources named below.

| View (parent) | Box it expands | What it shows | Our functions / library calls |
|---|---|---|---|
| Centroidal Momentum Matrix (Observation) | Compute Centroidal Momentum Matrix (also in Prediction Model) | Forward pass, then the backward composite-inertia pass, then the shift to the CoM. Pinocchio stores linear rows first. | `pinocchio::computeCentroidalMap` (`centroidal.hxx`: forwardKinematics, oYcrb, CcrbaBackwardStep, `Ag_ang += Ag_lin × com`) |
| Terrain Parameters (References) | Prepare Terrain Parameters (and the terrain part of Compute Terrain-Relative Height) | FK support positions, then support points (T1/T2), then the least-squares plane, then height, pitch/roll and normal. | `updateFootSupportPositions`, `buildTerrainSupportPoints`, `computeTerrainPlaneFromFootPositions`, `computeTerrainHeightAtPosition`, `computeTerrainAlignedPitchRoll`, `computeTerrainNormal` (ReferenceManager 4a–4f) |
| Swing Reference Adaptation (References) | Adapt Swing References | Mode schedule for the solve. Both swing height sources, as alternatives. Then OCS2's planner: lift-off and touch-down times, κ, nodes, cubic Hermite segments. | `TerrainAwareReferenceManager::modifyReferences`, `buildSwingHeightSequences` (19a, 19e); `ocs2::legged_robot::SwingTrajectoryPlanner::update` (apex uses min, upstream `SwingTrajectoryPlanner.cpp:107`) |
| Pre-Computation (Optimal Control Problem) | Prepare Pre-Computation | Request check, then sampled swing references, then the four normal-velocity configs. | `ocs2::legged_robot::LeggedRobotPreComputation::request`. Upstream does only this; legubiao's extra kinematics caches are not on our path. |
| Foot Kinematics (Optimal Control Problem) | Build Foot Kinematics | Centroidal → Pinocchio mapping (q, v), FK, frame Jacobian, foot velocity, then packaging as differentiable functions. | `buildFootKinematics` → `ocs2::PinocchioEndEffectorKinematicsCppAd`; `CentroidalModelPinocchioMapping` |
| Derivative Generation (SQP & HPIPM) | Generate CppAD Derivatives | **Both interchangeable paths.** The CppAD path (tape, code generation, compile/load, evaluate) is the OCS2 default. The central finite-difference path is the building-block alternative. | `ocs2::CppAdInterface`, `getLinearApproximation`; `computeFiniteDifferenceJacobian` (BuildingBlockTerms 1) |
| LQ Approximation (SQP & HPIPM) | Integrate Dynamics, Transcribe by Multiple Shooting, Approximate LQ Subproblem | Per node: RK2 step and sensitivities, defect, quadratized cost, linearized equalities, LU projection, change of input variables, initial-state elimination. This is the 24 ms step. | `ocs2::multiple_shooting::setupIntermediateNode`, `projectTranscription`; `SensitivityIntegratorImpl`; ours: `computeRungeKutta2Step`, `computeShootingDefect` (PredictionModel 9a, 10) |
| QP Solve (HPIPM) (SQP & HPIPM) | Solve QP (HPIPM) | Pack the OCP-QP, Riccati factorization, rollout, status check, then the full input step and the descent metric. | `ocs2::HpipmInterface`, `multiple_shooting::Helpers` |
| Step-Length Search (SQP & HPIPM) | Search Step Length | Candidate, performance index, merit and violation, filter acceptance, backtracking loop, convergence. | `SqpSolver::computePerformance`, `FilterLinesearch` |
| Policy Generation (SQP & HPIPM) | Generate Policy | Primal solution. The controller has two alternatives: feedforward (Go2) and Riccati feedback (`useFeedbackPolicy`). | `multiple_shooting::toPrimalSolution`, `FeedforwardController` / `LinearController` |
| MPC Update (MPC–MRT Execution) | advanceMpc() | Reset rule and horizon, reference pre-solve, trajectory spreading, warm start, solve, `getMpcPolicy`, publish. | `updateMpc` → `ocs2::SqpMpc::run` (`MPC_BASE::run`, `SolverBase::run`); `getMpcPolicy`; MpcNode `mpc_policy` |

**Not expanded:**
- The Observation diagram's Centroidal State Conversion group is already the step-by-step expansion of `computeCentroidalStateFromRbdModel`.
- The Prediction Model diagram is already the expansion of `LeggedRobotDynamicsAD`.
- `evaluatePolicy` already shows its interpolation in the parent box.
- `setCurrentObservation` and `updatePolicy` are single steps.

## WBC: five-part split (alternative of WBC)

The repository's split groups the measured model with the constraints, and the desired model with the cost. This split separates the models from what uses them:

- **Model Evaluation**
  - Desired Model: WbcCost blocks 1–5, plus the planned forces.
  - Measured Model: WbcConstraints block 1, `computeMeasuredModelTerms`.
- **Constraints:** WbcConstraints blocks 2–7.
- **Tracking Tasks:** WbcCost blocks 6–11.
- **QP Assembly:** WbcQpAssembly blocks 1–5.
- **QP Solve & Torque Extraction:** WbcQpAssembly blocks 6–8.
  - qpOASES: REVIEW, a flagged sub-diagram.

The views are registered as `alt` under `wbc`, so the existing Constraints / Cost / Weighted QP diagrams are unchanged.

**Soft constraints.** The WBC has none. Every constraint is hard:
- floating-base dynamics;
- stance no-acceleration;
- swing zero force;
- friction pyramid;
- torque bounds.

The tracking tasks are the soft side: the QP minimizes their weighted squared error. The Constraints view is titled "all hard" and the Tracking Tasks view "soft: weighted least squares". The MPC is different: its friction cone is a soft (relaxed-barrier) constraint.

**Grouping suggestions (REVIEW):**
- **QP Solve & Torque Extraction** is one view, not two. Torque extraction is a single slice of z*, and it depends on the validity check, so it is drawn with the solve. A separate Torque Extraction diagram would hold one box.
- **QP Assembly could also merge** into that view, to give "Weighted QP" as in the repository. It is kept separate here as you asked: it is all our code (five functions), while the solve is a library call.
- **Task weighting stays inside Tracking Tasks.** `computeWeightedTask` belongs to WbcCost, and `buildStackedTask` only concatenates.
- **The contact set and friction pyramid matrix stay in Constraints.** Only the constraints and the swing task use them.

## REVIEW flags

- **qpOASES sub-diagram:** drawn from the method (Ferreau et al. 2014: homotopy, KKT step, ratio test, working-set update), not traced through the library source. Whether to keep a library-internal diagram is your call: it explains `nWSR` and the cold start, but no code of ours sits inside it.
- **HPIPM Riccati box:** with the equalities projected and no inequalities, the QP has only the dynamics. The Riccati recursion shown is the textbook one for that case, and `ric_alg 0` selects classical Riccati. HPIPM's interior-point internals are not traced line by line.
- **MPC Update** follows our node design (`updateMpc`, `getMpcPolicy`, topic), not `MPC_MRT_Interface::copyToBuffer`. The parent MPC–MRT Execution diagram still shows the buffer-based design.
- **Status colours** follow the code of December 5. Our MPC functions are implemented (orange). In the WBC, `computeQpHessian`, `solveWeightedQp`, `isQpSolutionValid`, the contact-set logic and the measured-state conversion are not implemented yet (yellow). The friction pyramid stays yellow while the terrain contact frame is open.
- **Box subtitles:** the generator keeps only entry points and equations in process boxes (Formatting Requirements §3). Qualifiers such as "(default)" and "(alternative)" are in the box names. The prose details are in the table above.
