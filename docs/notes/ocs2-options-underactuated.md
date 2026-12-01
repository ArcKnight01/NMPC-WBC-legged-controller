# OCS2 Options Explained with Underactuated Robotics

The choices OCS2 offers for formulating and solving the Go2 MPC, each mapped to the corresponding material in Russ Tedrake's [Underactuated Robotics](https://underactuated.mit.edu/) notes.

OCS2 is the [leggedrobotics/ocs2](https://github.com/leggedrobotics/ocs2) `ros2` branch at `88ce706`, the version in the traversability workspace (`src/ocs2`); source links go to that commit. Course references are to [Ch. 10 Trajectory Optimization](https://underactuated.mit.edu/trajopt.html) ("trajopt"), [Ch. 5 Humanoids](https://underactuated.mit.edu/humanoids.html), [LQR](https://underactuated.mit.edu/lqr.html) and [Appendix B Multibody / Contact](https://underactuated.mit.edu/multibody.html). Section numbers are the page anchors (`#sectionN`).

OCS2 does not prescribe one MPC. The formulation (state, input, dynamics, costs, constraints, reference) is written by the user; OCS2 supplies the transcription, derivatives, solver and real-time loop. The choices below are independent.

## 1. Transcription

How the continuous-time problem becomes a finite-dimensional one.

| OCS2 | Description | Underactuated |
|---|---|---|
| Multiple shooting (`ocs2_sqp`, `ocs2_ipm`, `ocs2_slp`; setting `dt`) | Decision variables are $\mathbf{x}$ and $\mathbf{u}$ at every node; the dynamics between nodes are equality constraints, one integration step per interval. | **Direct transcription** (trajopt §2–3), described as the limit of multiple shooting in which every time step is its own shot (§8). Preferred there for conditioning, easy state constraints and sparsity. With `dt` = 0.015 s and one RK2 step per interval, OCS2's multiple shooting is direct transcription. |
| DDP family (`ocs2_ddp`) | Only $\mathbf{u}$ is optimized; $\mathbf{x}$ follows from forward rollouts of the dynamics. | **Direct shooting** (§2–3): fewer variables, worse conditioning (states depend on products of many $\mathbf{A}$ matrices), state constraints awkward. |
| Not available | — | **Direct collocation** (cubic $\mathbf{x}$, linear $\mathbf{u}$, constraints at interval midpoints) and **pseudo-spectral** methods (§3). |

## 2. Solver

How each iterate of the nonlinear program is solved.

| OCS2 | Method | Underactuated |
|---|---|---|
| [`SqpMpc`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_sqp/ocs2_sqp/include/ocs2_sqp/SqpMpc.h) + HPIPM ([settings](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_sqp/ocs2_sqp/include/ocs2_sqp/SqpSettings.h)); used by `ocs2_quadruped_controller` | Sequential quadratic programming: linearize dynamics and constraints, quadratic cost model, solve the QP with HPIPM, filter line search, repeat. | SQP, as in SNOPT, the solver used by the course examples (§4). The transcription QP has the banded structure of the Riccati recursion (§2); HPIPM is a Riccati-structured QP solver. |
| [`IpmMpc`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_ipm/include/ocs2_ipm/IpmSettings.h) | Interior-point method on the same multiple-shooting problem; inequality constraints handled as hard constraints with slacks and barriers. | Interior point, as in IPOPT (§4). |
| [`SlpMpc`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_slp/include/ocs2_slp/SlpSettings.h) + PIPG | Sequential linear programming with a first-order QP solver (PIPG); cheaper iterations, more of them. | Not covered. |
| [DDP](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_ddp/include/ocs2_ddp/DDP_Settings.h): `SLQ` (continuous-time Riccati) or `ILQR` (discrete-time Riccati), setting `algorithm` | Backward Riccati pass, forward rollout, repeat. | **iLQR / DDP** (trajopt §8): linearize, quadraticize, Riccati backward, simulate forward. Finite-horizon LQR and the Riccati difference equation in [LQR](https://underactuated.mit.edu/lqr.html). Plain iLQR is unconstrained; constraints enter through augmented Lagrangian penalties, which is how OCS2's DDP handles inequalities. |
| `ocs2_frank_wolfe` | General NLP utilities | Not an MPC solver. |

## 3. Integrator

How the dynamics are stepped between nodes.

- Multiple shooting: [`SensitivityIntegratorType`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_core/include/ocs2_core/integration/SensitivityIntegrator.h) `EULER`, `RK2`, `RK4`; these also propagate the derivatives.
- DDP rollouts: [`IntegratorType`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_core/include/ocs2_core/integration/Integrator.h) `EULER`, `ODE45`, `ODE45_OCS2`, `ADAMS_BASHFORTH`, `BULIRSCH_STOER`, `MODIFIED_MIDPOINT`, `RK4`, `RK5_VARIABLE`, `ADAMS_BASHFORTH_MOULTON`.
- Underactuated: the transcription constraint $\mathbf{x}[k+1] = f_d(\mathbf{x}[k], \mathbf{u}[k])$ is a choice of integrator; implicit integrators are possible in the course formulation (trajopt §3, implicit form). OCS2 offers explicit integrators only.

## 4. Constraint Handling

| OCS2 | Underactuated |
|---|---|
| State-input equality constraints (zero swing force, zero stance-foot velocity) are hard; SQP can eliminate them by projection (`projectStateInputEqualityConstraints`). | Equality constraints in the transcription (trajopt §3). |
| Soft constraints ([`soft_constraint/`](https://github.com/leggedrobotics/ocs2/tree/88ce706/ocs2_core/include/ocs2_core/soft_constraint)) turn an inequality into a cost term with a penalty from [`penalties/penalties/`](https://github.com/leggedrobotics/ocs2/tree/88ce706/ocs2_core/include/ocs2_core/penalties/penalties): `RelaxedBarrierPenalty` (the friction cone in `ocs2_quadruped_controller`), `QuadraticPenalty`, `SquaredHingePenalty`, `SmoothAbsolutePenalty`, `DoubleSidedPenalty`. | Penalty methods (trajopt §4), with the caveat that weight tuning is hard. |
| Augmented Lagrangian ([`augmented_lagrangian/`](https://github.com/leggedrobotics/ocs2/tree/88ce706/ocs2_core/include/ocs2_core/augmented_lagrangian), [`penalties/augmented/`](https://github.com/leggedrobotics/ocs2/tree/88ce706/ocs2_core/include/ocs2_core/penalties/augmented)), used with DDP. | Augmented Lagrangian, which schedules the penalty weights (trajopt §4, §8). |
| Hard inequality constraints: IPM. Under SQP, inequalities are penalties. | Inequalities as true constraints in SNOPT or IPOPT. |

## 5. Model

OCS2 is model-agnostic: the dynamics are a subclass of `SystemDynamicsBase`, or of `SystemDynamicsBaseAD` for CppAD-generated derivatives. `ocs2_centroidal_model` provides two legged models, selected by [`CentroidalModelType`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_pinocchio/ocs2_centroidal_model/include/ocs2_centroidal_model/CentroidalModelInfo.h#L47).

| Option | Description | Underactuated |
|---|---|---|
| `FullCentroidalDynamics` | State $\in \mathbb{R}^{24}$ (normalized centroidal momentum, base pose, joint angles), input $\in \mathbb{R}^{24}$ (foot forces, joint velocities). The centroidal momentum matrix $\mathbf{A}(\mathbf{q})$ comes from `pinocchio::computeCentroidalMap`, so joint motion changes the momentum. | Centroidal dynamics, $\mathbf{L} = \mathbf{A}(\mathbf{q})\dot{\mathbf{q}}$ with $\mathbf{A}$ the centroidal momentum matrix (Humanoids §4); the centroidal equations are exact, and approximation enters only when the joints are neglected. |
| `SingleRigidBodyDynamics` | Same state and input. $\mathbf{A}$ is built from the nominal centroidal inertia and CoM offset ([`ModelHelperFunctions.cpp`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L61)), so joint motion does not affect momentum. Still nonlinear; not the linearized convex MPC of MIT Cheetah 3. | The single body driven by contact forces in the spacecraft / massless-legs thought experiment (Humanoids §1). |
| User-defined | Any $f(\mathbf{x}, \mathbf{u}, t)$: e.g. a linear inverted pendulum, or full rigid-body dynamics through `pinocchio::aba`. | ZMP and CoM planning (Humanoids §2–3). |

## 6. Contact

OCS2 solves switched systems with a fixed mode sequence: the gait schedule fixes which feet are in contact and when, and each mode activates its own constraints. Underactuated distinguishes this ("given a fixed mode sequence") from contact-implicit trajectory optimization, in which complementarity constraints let the solver choose contacts ([Ch. 17 Contact](https://underactuated.mit.edu/contact.html), from its table of contents; the chapter text was not reviewed). OCS2 has no contact-implicit option. The friction cone $f_z \ge 0$, $|f_x| \le \mu f_z$ (Humanoids §2; polyhedral approximation in Multibody) is the same constraint `ocs2_quadruped_controller` imposes.

## 7. MPC Execution

| OCS2 | Underactuated |
|---|---|
| [`MPC_MRT_Interface`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_mpc/include/ocs2_mpc/MPC_MRT_Interface.h): receding horizon, re-solved from each new state estimate in its own thread; the control loop evaluates the newest policy at the current time. | MPC and receding-horizon control (trajopt §5). |
| `useFeedbackPolicy`: output the time-varying feedback gains $\mathbf{K}(t)$ along with $\mathbf{u}^*(t)$. | Finite-horizon LQR for local trajectory stabilization (trajopt §5; LQR, finite horizon). |
| `sqpIteration` = 1: one warm-started SQP iteration per solve (real-time iteration), as in `ocs2_quadruped_controller`. | Not covered. |
| No terminal cost or constraint by default; `ocs2_quadruped_controller` adds neither. | Recursive feasibility requires a terminal constraint $\mathbf{x}[N] = \mathbf{x}^*$, and the optimal cost then serves as a Lyapunov function (trajopt §5). Without one, that guarantee does not apply. |
| Derivatives from CppAD, or by finite differences with [`SystemDynamicsLinearizer`](https://github.com/leggedrobotics/ocs2/blob/88ce706/ocs2_core/include/ocs2_core/dynamics/SystemDynamicsLinearizer.h). | Exact gradients make solvers faster and more robust; adjoint method for shooting (trajopt §4). |

## Consequences for This Project

A formulation following the course maps onto OCS2's main path: direct transcription (multiple shooting), SQP with HPIPM for the subproblems, centroidal dynamics, a fixed contact-mode sequence from the gait scheduler, and friction-cone constraints. The open decisions are:

1. Model: `FullCentroidalDynamics`, `SingleRigidBodyDynamics`, or a user-defined model.
2. Solver: SQP (soft inequality constraints) or IPM (hard inequality constraints, slower, less used on legged robots).
3. Terminal cost or constraint, to recover the recursive-feasibility and stability argument.

DDP (SLQ / iLQR) is the shooting-method alternative and is documented here for comparison only.
