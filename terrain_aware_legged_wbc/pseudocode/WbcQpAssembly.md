# WbcQpAssembly

Implementation: [`WbcQpAssembly.cpp`](../src/WbcQpAssembly.cpp). See [implementation review](ImplementationReview.md) for unresolved decisions and caller preconditions.

[`WbcQpAssembly.hpp`](../include/terrain_aware_legged_wbc/WbcQpAssembly.hpp)

![WBC: Tasks & Weighted QP](../../docs/diagrams/components/WBC/subcomponents/Tasks_and_Weighted_QP/wbc_tasks_and_weighted_qp.svg)

## 1. Stack the weighted tasks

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

$\mathbf H$ is only semidefinite (the torques appear in no task), so the equality rows must pin down the null space; qpOASES `setToMPC` adds a small regularization when it detects this.

## 3. Compute the QP gradient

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

$$
\mathbf z^* = \operatorname*{arg\,min}_{\mathbf z}\ \tfrac12\mathbf z^\top\mathbf H\mathbf z + \mathbf g^\top\mathbf z \quad\text{s.t.}\quad \mathbf l \le \mathbf z \le \mathbf u,\quad \mathbf l_A \le \mathbf A\mathbf z \le \mathbf u_A
$$

- Inputs: $\mathbf H$, $\mathbf g$ from blocks 2 and 3; $\mathbf l$, $\mathbf u$ from `buildTorqueLimitBounds`; $\mathbf A$, $\mathbf l_A$, $\mathbf u_A$ from block 4; $n_{\mathrm{WSR}}$, the working-set recalculation limit (20).
- Outputs: the qpOASES status and $\mathbf z^* \in \mathbb R^{42}$.

```cpp
QpSolution solveWeightedQp( const Eigen::MatrixXd & H,
                            const Eigen::VectorXd & g,
                            const VariableBounds &  bounds,
                            const ConstraintRows &  constraints,
                            int                     maxWorkingSetRecalculations )
{


    // pseudo-code:
    // qpOASES::QProblem qp( 42, A.rows() )
    //
    // qpOASES::Options options
    // options.setToMPC()
    // options.enableEqualities = qpOASES::BT_TRUE
    // options.printLevel       = qpOASES::PL_LOW
    // qp.setOptions( options )
    //
    // H_rm = convertMatrixToRowMajor( H ), A_rm = convertMatrixToRowMajor( A )
    // qpOASES::int_t nWSR = maxWorkingSetRecalculations
    //
    // status = qp.init( H_rm.data(), g.data(), A_rm.data(),
    //                   bounds.lower.data(), bounds.upper.data(),
    //                   lbA.data(), ubA.data(), nWSR )
    //
    // z_star = zeros( 42 )
    // qp.getPrimalSolution( z_star.data() )
    //
    // return QpSolution{ qpOASES::getSimpleStatus( status ), z_star }        (0 = solved)
}
```

The problem is rebuilt and cold-started every tick, because the number of rows changes with the contact mode.

## 7. Check the QP solution

$$
\mathrm{status} = 0, \qquad \mathbf z^* \in \mathbb R^{42}\ \text{finite}, \qquad \big\|\mathbf A_{\mathrm{eq}}\mathbf z^* - \mathbf b_{\mathrm{eq}}\big\|_\infty \le \epsilon_{\mathrm{eq}}, \qquad \max\big(\mathbf A_{\mathrm{ineq}}\mathbf z^* - \mathbf b_{\mathrm{ineq}}\big) \le \epsilon_{\mathrm{ineq}}
$$

- Inputs: the QP solution from block 6; the constraint rows from block 4; the tolerances $\epsilon_{\mathrm{eq}}$, $\epsilon_{\mathrm{ineq}}$.
- Outputs: whether $\mathbf z^*$ may be sent to the joints.

```cpp
bool isQpSolutionValid( const QpSolution &     solution,
                        const ConstraintRows & constraints,
                        double                 equalityTolerance,
                        double                 inequalityTolerance )
{


    // pseudo-code:
    // if solution.status != 0:            return false        (infeasible, or nWSR reached)
    // if not z_star.allFinite():          return false
    //
    // r   = A * z_star
    // eq  = rows with lbA == ubA
    // if max |r[ eq ] - ubA[ eq ]| > eps_eq:                        return false
    // if max( r[ not eq ] - ubA[ not eq ] ) > eps_ineq:             return false
    //
    // return true
}
```

The running code ignores the qpOASES status; a failed check here lets the WBC node hold the last valid torques and report the failure.

## 8. Get the feedforward torques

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
- The running code passes no variable bounds (torque limits are rows) and ignores the status; here torque limits are bounds and the status and residuals are checked.
