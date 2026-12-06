# WbcQpAssembly

Implementation: [`WbcQpAssembly.cpp`](../src/WbcQpAssembly.cpp). See [implementation review](ImplementationReview.md) for unresolved decisions and caller preconditions.

[`WbcQpAssembly.hpp`](../include/terrain_aware_legged_wbc/WbcQpAssembly.hpp)

Diagram key `wbc_qp` under `wbc` (Weighted QP). The updated export is pending.

The stack, linear term, row assembly, storage conversion and torque slice are implemented. The Hessian, solver and validity functions are implemented (2026-12-06): `solveWeightedQp` returns the init and primal statuses separately, and `isQpSolutionValid(result, rows, bounds, rowTolerance)` checks both statuses, finite primal, both variable-bound sides exactly and both row sides against one tolerance per physical row. Proposed [`buildWeightedQp`](wbc_pseudo.md#wbc-q1-compose-solve-and-validate) joins the independently produced rows and bounds.

## 1. Stack the weighted tasks

<a id="buildstackedtask-pseudocode"></a>

[contract:wbc-qp-stack](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-qp-stack) · [`wbc_qp` / `stk`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildstackedtask) · [`terrain_aware_legged_wbc::buildStackedTask()`](../src/WbcQpAssembly.cpp#L113) · Exact · live custom path.


$$
\mathbf A_w = \operatorname{col}_r\big(\sqrt{w_r}\,\mathbf A_r\big), \qquad \mathbf b_w = \operatorname{col}_r\big(\sqrt{w_r}\,\mathbf b_r\big), \qquad r \in \{\text{base acceleration, swing foot, contact force}\}
$$

- Inputs: the weighted tasks from `computeWeightedTask` in `WbcCost.md`.
- Outputs: $\mathbf A_w \in \mathbb R^{n_t\times42}$, $\mathbf b_w \in \mathbb R^{n_t}$, with $n_t = 6 + 3(4 - N_{\mathrm{st}}) + 12$.

```cpp
Task buildStackedTask( const std::vector<Task> & weightedTasks )
{


    // pseudo-code:
    // A_w = vertical concatenation of every A_r
    // b_w = vertical concatenation of every b_r
    //
    // return Task{ A_w, b_w }
}
```

The same stacking, with no weights, joins the hard constraint blocks in block 4.

## 2. Compute the QP Hessian

<a id="computeqphessian-pseudocode"></a>

[eq:wbc-gram-hessian](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-gram-hessian) · [`wbc_qp` / `hg`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeqphessian) · [`terrain_aware_legged_wbc::computeQpHessian()`](../src/WbcQpAssembly.cpp#L138) · Exact · live custom path.


$$
\big\|\mathbf A_w\mathbf z - \mathbf b_w\big\|^2 = 2\big(\tfrac12\mathbf z^\top\mathbf H\mathbf z + \mathbf g^\top\mathbf z\big) + \mathbf b_w^\top\mathbf b_w, \qquad \mathbf H = \mathbf A_w^\top\mathbf A_w
$$

- Inputs: $\mathbf A_w$ from block 1.
- Outputs: $\mathbf H \in \mathbb R^{42\times42}$, symmetric positive semidefinite.

```cpp
Eigen::MatrixXd computeQpHessian( const Task & stackedTask )
{


    // pseudo-code:
    // H = A_w^T * A_w
}
```

The Gram Hessian is positive semidefinite and the torque columns are zero for this task set. Solver numerical regularization and an explicit objective penalty are separate, unselected choices.

## 3. Compute the QP gradient

<a id="computeqpgradient-pseudocode"></a>

[eq:wbc-qp-gradient](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-qp-gradient) · [`wbc_qp` / `grd`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeqpgradient) · [`terrain_aware_legged_wbc::computeQpGradient()`](../src/WbcQpAssembly.cpp#L151) · Exact · live custom path.


$$
\mathbf g = -\mathbf A_w^\top\mathbf b_w
$$

- Inputs: $\mathbf A_w$, $\mathbf b_w$ from block 1.
- Outputs: $\mathbf g \in \mathbb R^{42}$.

```cpp
Eigen::VectorXd computeQpGradient( const Task & stackedTask )
{


    // pseudo-code:
    // g = -A_w^T * b_w
}
```

The constant $\mathbf b_w^\top\mathbf b_w$ and the factor 2 do not move the minimizer, so they are dropped.

## 4. Build the constraint matrix and its bounds

<a id="buildqpconstraintrows-pseudocode"></a>

[contract:wbc-qp-rows](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-qp-rows) · [`wbc_qp` / `bnd`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildqpconstraintrows) · [`terrain_aware_legged_wbc::buildQpConstraintRows()`](../src/WbcQpAssembly.cpp#L165) · Exact · live custom path.


$$
\begin{bmatrix}\mathbf b_{\mathrm{eq}}\\ -\boldsymbol\infty\end{bmatrix} \le \begin{bmatrix}\mathbf A_{\mathrm{eq}}\\ \mathbf A_{\mathrm{ineq}}\end{bmatrix}\mathbf z \le \begin{bmatrix}\mathbf b_{\mathrm{eq}}\\ \mathbf b_{\mathrm{ineq}}\end{bmatrix}
$$

- Inputs: the equality rows (floating-base dynamics, stance no-acceleration, swing zero force) and the inequality rows (friction pyramid) from `WbcConstraints.md`.
- Outputs: $\mathbf A \in \mathbb R^{n_c\times42}$, $\mathbf l_A$, $\mathbf u_A \in \mathbb R^{n_c}$, with $n_c = 30 + 5N_{\mathrm{st}}$.

```cpp
ConstraintRows buildQpConstraintRows( const std::vector<Task> &           equalityConstraints,
                                    const std::vector<InequalityTask> & inequalityConstraints )
{


    // pseudo-code:
    // [ A_eq, b_eq ]     = buildStackedTask( equalityConstraints )
    // [ A_ineq, b_ineq ] = vertical concatenation of inequalityConstraints
    //
    // A   = [ A_eq ; A_ineq ]
    // lbA = [ b_eq ; -qpOASES::INFTY * ones( rows of A_ineq ) ]
    // ubA = [ b_eq ; b_ineq ]
    //
    // return ConstraintRows{ A, lbA, ubA }
}
```

qpOASES has no separate equality block: an equality is a row with equal lower and upper bounds, which `enableEqualities` keeps active from the start.

## 5. Convert a matrix to a row-major array

<a id="convertmatrixtorowmajor-pseudocode"></a>

[contract:wbc-qp-memory](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-qp-memory) · [`wbc_qp` / `qpo`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertmatrixtorowmajor) · [`terrain_aware_legged_wbc::convertMatrixToRowMajor()`](../src/WbcQpAssembly.cpp#L198) · Exact · live custom path.


$$
\mathtt{array}[r\,n_{\mathrm{cols}} + c] = A_{rc}
$$

- Inputs: an Eigen matrix (column-major by default).
- Outputs: a dense row-major `qpOASES::real_t` array.

```cpp
Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> convertMatrixToRowMajor( const Eigen::MatrixXd & matrix )
{


    // pseudo-code:
    // return Eigen::Matrix<double, Dynamic, Dynamic, RowMajor>( matrix )        (pass .data() to qpOASES)
}
```

qpOASES reads $\mathbf H$ and $\mathbf A$ as dense row-major arrays; $\mathbf H$ is symmetric so either order works, but passing a column-major $\mathbf A$ silently transposes the constraints.

## 6. Solve the weighted QP

<a id="solveweightedqp-pseudocode"></a>

[contract:wbc-qp-solve](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-qp-solve) · [`wbc_qp` / `qpo`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-solveweightedqp) · [`terrain_aware_legged_wbc::solveWeightedQp()`](../src/WbcQpAssembly.cpp#L212) · Exact · live custom path.


Declaration-only existing signature:

```cpp
QpSolution solveWeightedQp( const Eigen::MatrixXd & H,
                            const Eigen::VectorXd & g,
                            const VariableBounds &  bounds,
                            const ConstraintRows &  constraints,
                            int                     maxWorkingSetRecalculations );
```

Consume the Gram Hessian (42 × 42), linear term (42), row matrix ($n_c$ × 42), its two $n_c$-vectors and two independent 42-slot variable bounds. Units follow each coefficient's physical residual and decision units. The working-set budget is a count awaiting selection. Use `convertMatrixToRowMajor` for $H,A$, verify contiguous storage and the qpOASES scalar type and keep buffers alive through the adapter call. Existing `QpSolution` declares a single `int status` and a 42-vector. Proposed output carries separate qpOASES init and retrieval statuses and a primal vector only when available, in chart acceleration, world N and joint N·m.

```text
initStatus = qp.init(H, g, A, lower, upper, lowerA, upperA, workingSetBudget)
if initialization fails: return initStatus and retrieval-not-attempted
retrievalStatus = qp.getPrimalSolution(primalStorage)
return both statuses and the primal value when retrieval succeeds
```

Solver instance lifecycle, options, numeric regularization, budget and deadline remain open.

## 7. Check the QP solution

<a id="isqpsolutionvalid-pseudocode"></a>

[contract:wbc-qp-admission](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-qp-admission) · [`wbc_qp` / `val`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-isqpsolutionvalid) · [`terrain_aware_legged_wbc::isQpSolutionValid()`](../src/WbcQpAssembly.cpp#L269) · Exact · live custom path.


Declaration-only existing signature:

```cpp
bool isQpSolutionValid( const QpSolution &     solution,
                        const ConstraintRows & constraints,
                        double                 equalityTolerance,
                        double                 inequalityTolerance );
```

Proposed signature `isQpSolutionValid(const QpSolution & solution, const ConstraintRows & constraints, const VariableBounds & bounds, const QpAcceptanceTolerances & tolerances) -> bool`. Tolerances apply in physical units: dynamics in generalized N or N·m, stance in world m/s², swing force/friction in world or contact-frame N, and joint torque bounds in N·m. Future finite acceleration/force bounds use the corresponding decision units. Preserve equality-block identity for tolerance selection.

```text
require successful init and retrieval and finite primal z of size 42
r = A * z
for each equality row: require finite r and abs(r - target) <= block tolerance
for each inequality row: check finite r and each applicable bound side
for each variable: check each applicable lower and upper bound side
return acceptance of the primal checks
```

Apply the qpOASES infinity convention when identifying inactive sides. Empty inequality blocks require no reduction. `runWbc` checks age, mode, joint order and deadline before calling the torque slice. Rejection returns a diagnostic to supervision.

## 8. Get the feedforward torques

<a id="getfeedforwardtorque-pseudocode"></a>

[eq:wbc-torque-slice](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-torque-slice) · [`wbc_qp` / `tx`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-getfeedforwardtorque) · [`terrain_aware_legged_wbc::getFeedforwardTorque()`](../src/WbcQpAssembly.cpp#L300) · Exact · live custom path.


$$
\boldsymbol\tau_{\mathrm{ff}} = \mathbf z^*_{30:42}
$$

- Inputs: $\mathbf z^*$, a valid QP solution.
- Outputs: $\boldsymbol\tau_{\mathrm{ff}} \in \mathbb R^{12}$ (N·m), order FL, FR, RL, RR (hip, thigh, calf).

```cpp
Eigen::Matrix<double, 12, 1> getFeedforwardTorque( const Eigen::VectorXd & solution )
{


    // pseudo-code:
    // tau_ff = z_star.segment( 30, 12 )
}
```

The WBC node publishes $\boldsymbol\tau_{\mathrm{ff}}$; joint-level PD and clipping happen downstream.

## Sources

- H. J. Ferreau, C. Kirches, A. Potschka, H. G. Bock, M. Diehl, "qpOASES: A Parametric Active-Set Algorithm for Quadratic Programming," Math. Program. Comput., 6(4), 327-363, 2014.
- qpOASES User's Manual (`QProblem::init`, `Options::setToMPC`, `getSimpleStatus`), https://github.com/coin-or/qpOASES
- S. Kuindersma, F. Permenter, R. Tedrake, "An efficiently solvable quadratic program for stabilizing dynamic locomotion," IEEE ICRA, 2014. doi:10.1109/ICRA.2014.6907230
- Q. Liao et al., legged_control, https://github.com/qiayuanl/legged_control (`legged_wbc/src/WeightedWbc.cpp`)
- EECE555x_Project_Diagrams, `equations_reference/10_wbc/02_tasks_and_weighted_qp.md` and `10_wbc/proposed/01_legubiao_weighted_wbc.md`.

## Notes

- `ConstraintRows` holds $(\mathbf A, \mathbf l_A, \mathbf u_A)$; `QpSolution` holds the simple status and $\mathbf z^*$.
- The legubiao reference uses torque rows and ignores solver status. The custom helpers provide independent variable bounds. The two-status acceptance contract awaits implementation.

## `terrain_aware_legged_wbc::buildWbcConstraints()`

<a id="buildwbcconstraints-pseudocode"></a>

[contract:wbc-constraint-assembly](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-constraint-assembly) · [`wbc_system` / `constraints`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildwbcconstraints) · [`terrain_aware_legged_wbc::buildWbcConstraints()`](../src/WbcQpAssembly.cpp#L18) · Exact · live custom path.

Compose the three equality blocks, stance friction with the selected pyramid, and torque bounds.

## `terrain_aware_legged_wbc::buildWbcCost()`

<a id="buildwbccost-pseudocode"></a>

[contract:wbc-cost-assembly](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-cost-assembly) · [`wbc_system` / `cost`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildwbccost) · [`terrain_aware_legged_wbc::buildWbcCost()`](../src/WbcQpAssembly.cpp#L48) · Exact · live custom path.

Compute swing commands, assemble the three tracking tasks, and apply their individual cost weights.

## `terrain_aware_legged_wbc::buildWeightedQp()`

<a id="buildweightedqp-pseudocode"></a>

[contract:wbc-qp-assembly](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#contract:wbc-qp-assembly) · [`wbc_qp` / `qpa`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildweightedqp) · [`terrain_aware_legged_wbc::buildWeightedQp()`](../src/WbcQpAssembly.cpp#L86) · Exact · live custom path.

Stack weighted tasks, calculate the Hessian and gradient, and attach row and variable bounds.
