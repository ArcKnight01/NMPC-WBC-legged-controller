# WbcConstraints

Implementation: [`WbcConstraints.cpp`](../src/WbcConstraints.cpp). See [implementation review](ImplementationReview.md) for unresolved decisions and caller preconditions.

[`WbcConstraints.hpp`](../include/terrain_aware_legged_wbc/WbcConstraints.hpp)

Diagram key `wbc_con` under `wbc` (Constraints). The updated export is pending.

The implemented row and bound helpers are called by proposed [`buildWbcConstraints`](wbc_pseudo.md#wbc-q1-compose-solve-and-validate). The implemented measured-model aggregator and proposed primitive split are in [WbcModelEvaluation](WbcModelEvaluation.md).

## 1. Compute the measured model terms

<a id="computemeasuredmodelterms-pseudocode"></a>

[contract:wbc-measured-model](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-measured-model) · [`wbc_model` / `pin`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computemeasuredmodelterms) · [`terrain_aware_legged_wbc::computeMeasuredModelTerms()`](../src/WbcConstraints.cpp#L114) · Exact · live custom path.


$$
\mathbf M(\mathbf q) \in \mathbb R^{18\times18}, \qquad \mathbf b(\mathbf q, \dot{\mathbf q}) \in \mathbb R^{18}, \qquad \mathbf J = \begin{bmatrix}\mathbf J_1^\top & \cdots & \mathbf J_4^\top\end{bmatrix}^\top \in \mathbb R^{12\times18}, \qquad \dot{\mathbf J}\dot{\mathbf q} \in \mathbb R^{12}
$$

- Inputs: the Pinocchio model and data; $\mathbf q$, $\dot{\mathbf q}$, the measured generalized position and velocity, from the WBC node's odometry and joint states.
- Outputs: $\mathbf M$, the mass matrix; $\mathbf b$, Coriolis, centrifugal and gravity terms; $\mathbf J$, the stacked foot Jacobians (world-aligned); $\dot{\mathbf J}\dot{\mathbf q}$, the stacked velocity-product terms; $\mathbf p_i$, $\dot{\mathbf p}_i$, the measured foot positions and velocities.

```cpp
MeasuredModelTerms computeMeasuredModelTerms( const pinocchio::Model & model,
                                              pinocchio::Data &        data,
                                              const Eigen::VectorXd &  q,
                                              const Eigen::VectorXd &  qdot )
{


    // pseudo-code:
    // pinocchio::forwardKinematics( model, data, q, qdot )
    // pinocchio::computeJointJacobians( model, data, q )
    // pinocchio::updateFramePlacements( model, data )
    //
    // M = pinocchio::crba( model, data, q )        (upper triangle only: copy it to the lower triangle)
    // b = pinocchio::nonLinearEffects( model, data, q, qdot )
    //
    // pinocchio::computeJointJacobiansTimeVariation( model, data, q, qdot )
    // for each foot i ( FL, FR, RL, RR ):
    //     J_i    = rows 0:3 of pinocchio::getFrameJacobian( model, data, footFrame_i, LOCAL_WORLD_ALIGNED )
    //     Jdot_i = rows 0:3 of pinocchio::getFrameJacobianTimeVariation( model, data, footFrame_i, LOCAL_WORLD_ALIGNED )
    //     J.rows( 3*i, 3 )           = J_i
    //     JdotQdot.segment( 3*i, 3 ) = Jdot_i * qdot
    //     p_i    = data.oMf[ footFrame_i ].translation()
    //     pdot_i = J_i * qdot
}
```

The constraints use the measured state, while the tasks use the desired state from the MPC policy (see `WbcCost.md`).

## 2. Build the floating-base dynamics constraint

<a id="buildrigidbodydynamicsconstraint-pseudocode"></a>

[eq:wbc-floating-base-eom-constraint](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#eq:wbc-floating-base-eom-constraint) · [`wbc_con` / `k_eom`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildrigidbodydynamicsconstraint) · [`terrain_aware_legged_wbc::buildRigidBodyDynamicsConstraint()`](../src/WbcConstraints.cpp#L162) · Exact · live custom path.


$$
\mathbf M\ddot{\mathbf q} + \mathbf b = \mathbf S^\top\boldsymbol\tau + \mathbf J^\top\mathbf f \;\Longleftrightarrow\; \begin{bmatrix}\mathbf M & -\mathbf J^\top & -\mathbf S^\top\end{bmatrix}\mathbf z = -\mathbf b, \qquad \mathbf S = \begin{bmatrix}\mathbf 0_{12\times6} & \mathbf I_{12}\end{bmatrix}
$$

- Inputs: $\mathbf M$, $\mathbf b$, $\mathbf J$ from block 1.
- Outputs: 18 equality rows on $\mathbf z = (\ddot{\mathbf q}, \mathbf f, \boldsymbol\tau) \in \mathbb R^{42}$.

```cpp
Task buildRigidBodyDynamicsConstraint( const MeasuredModelTerms & measured )
{


    // pseudo-code:
    // A = zeros( 18, 42 )
    // A.block( 0, 0, 18, 18 )  =  M
    // A.block( 0, 18, 18, 12 ) = -J^T
    // A.block( 6, 30, 12, 12 ) = -I_12        (-S^T: the base rows have no actuation)
    //
    // b = -b_nle
    //
    // return Task{ A, b }
}
```

The first six rows say the base moves only through contact forces and gravity; the last twelve tie the joint torques to the rest of the solution.

## 3. Build the stance no-acceleration constraint

<a id="buildplannedstancezeroaccelerationconstraint-pseudocode"></a>

[eq:wbc-stance-foot-zero-acceleration](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#eq:wbc-stance-foot-zero-acceleration) · [`wbc_con` / `k_st`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildplannedstancezeroaccelerationconstraint) · [`terrain_aware_legged_wbc::buildPlannedStanceZeroAccelerationConstraint()`](../src/WbcConstraints.cpp#L185) · Exact · live custom path.


$$
\mathbf p_i = \text{const} \;\Rightarrow\; \ddot{\mathbf p}_i = \mathbf J_i\ddot{\mathbf q} + \dot{\mathbf J}_i\dot{\mathbf q} = \mathbf 0 \;\Longleftrightarrow\; \begin{bmatrix}\mathbf J_i & \mathbf 0 & \mathbf 0\end{bmatrix}\mathbf z = -\dot{\mathbf J}_i\dot{\mathbf q}, \qquad c_i = 1
$$

- Inputs: $\mathbf J$, $\dot{\mathbf J}\dot{\mathbf q}$ from block 1; $\mathbf c$, the contact flags of the planned mode $\mathrm{mode}^*(t)$.
- Outputs: $3N_{\mathrm{st}}$ equality rows.

```cpp
Task buildPlannedStanceZeroAccelerationConstraint( const MeasuredModelTerms & measured, const ContactFlags & contactFlags )
{


    // pseudo-code:
    // N_st = number of feet with c_i = 1
    // A = zeros( 3*N_st, 42 ), b = zeros( 3*N_st )
    //
    // row = 0
    // for each foot i with c_i = 1:
    //     A.block( row, 0, 3, 18 ) =  J_i
    //     b.segment( row, 3 )      = -JdotQdot_i
    //     row += 3
    //
    // return Task{ A, b }
}
```

Only the acceleration is constrained, so a foot velocity that already exists (slip, estimator error) is kept, not removed.

## 4. Build the swing zero-force constraint

<a id="buildplannedswingzeroforceconstraint-pseudocode"></a>

[eq:wbc-swing-force](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#eq:wbc-swing-force) · [`wbc_con` / `k_sw`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildplannedswingzeroforceconstraint) · [`terrain_aware_legged_wbc::buildPlannedSwingZeroForceConstraint()`](../src/WbcConstraints.cpp#L219) · Exact · live custom path.


$$
\begin{bmatrix}\mathbf 0 & \mathbf E_i & \mathbf 0\end{bmatrix}\mathbf z = \mathbf 0, \qquad c_i = 0
$$

- Inputs: $\mathbf c$, the contact flags; $\mathbf E_i \in \mathbb R^{3\times12}$ selects foot $i$'s force.
- Outputs: $3(4 - N_{\mathrm{st}})$ equality rows.

```cpp
Task buildPlannedSwingZeroForceConstraint( const ContactFlags & contactFlags )
{


    // pseudo-code:
    // A = zeros( 3*( 4 - N_st ), 42 ), b = zeros( 3*( 4 - N_st ) )
    //
    // row = 0
    // for each foot i with c_i = 0:
    //     A.block( row, 18 + 3*i, 3, 3 ) = I_3        (E_i)
    //     row += 3
    //
    // return Task{ A, b }
}
```

With blocks 2 and 3 this gives $18 + 3N_{\mathrm{st}} + 3(4 - N_{\mathrm{st}}) = 30$ equality rows in every mode.

## 5. Build the friction pyramid matrix

<a id="computefrictionpyramidmatrix-pseudocode"></a>

[eq:wbc-inner-pyramid-matrix](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#eq:wbc-inner-pyramid-matrix) · [`wbc_con` / `pyr`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefrictionpyramidmatrix) · [`terrain_aware_legged_wbc::computeFrictionPyramidMatrix()`](../src/WbcConstraints.cpp#L250) · Exact · live custom path.


$$
\mathbf D = \begin{bmatrix}1&0&-\tilde\mu\\-1&0&-\tilde\mu\\0&1&-\tilde\mu\\0&-1&-\tilde\mu\\0&0&-1\end{bmatrix}, \qquad \tilde\mu = \frac{\mu}{\sqrt2}
$$

- Inputs: $\mu$, the friction coefficient (0.3 on the Go2).
- Outputs: $\mathbf D \in \mathbb R^{5\times3}$, the four pyramid faces and the unilateral row, in the contact frame.

```cpp
Eigen::Matrix<double, 5, 3> computeFrictionPyramidMatrix( double frictionCoefficient )
{


    // pseudo-code:
    // mu_tilde = mu / sqrt( 2 )
    //
    // D = [  1,  0, -mu_tilde ]        (+t1 face)
    //     [ -1,  0, -mu_tilde ]        (-t1 face)
    //     [  0,  1, -mu_tilde ]        (+t2 face)
    //     [  0, -1, -mu_tilde ]        (-t2 face)
    //     [  0,  0, -1        ]        (f_n >= 0)
}
```

With $\mu/\sqrt2$ the pyramid lies inside the Coulomb cone, so a force the WBC accepts never violates the cone the MPC planned with.

## 6. Build the friction pyramid constraint

<a id="buildplannedstancefrictionpyramidconstraint-pseudocode"></a>

[contract:wbc-friction-rows](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-friction-rows) · [`wbc_con` / `k_fr`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildplannedstancefrictionpyramidconstraint) · [`terrain_aware_legged_wbc::buildPlannedStanceFrictionPyramidConstraint()`](../src/WbcConstraints.cpp#L293) · Exact · live custom path.


$$
\mathbf f_i^{C} = \mathbf R_{WC,i}^\top\mathbf E_i\,\mathbf f, \qquad \begin{bmatrix}\mathbf 0 & \mathbf D\,\mathbf R_{WC,i}^\top\mathbf E_i & \mathbf 0\end{bmatrix}\mathbf z \le \mathbf 0, \qquad c_i = 1
$$

- Inputs: $\mathbf D$ from block 5; $\mathbf R_{WC,i} = [\mathbf t_1\ \mathbf t_2\ \mathbf n]$, the contact frame of each foot; $\mathbf c$, the contact flags.
- Outputs: $5N_{\mathrm{st}}$ inequality rows, $\mathbf A_{\mathrm{ineq}}\mathbf z \le \mathbf b_{\mathrm{ineq}}$.

```cpp
InequalityTask buildPlannedStanceFrictionPyramidConstraint( const Eigen::Matrix<double, 5, 3> &     D,
                                               const std::array<Eigen::Matrix3d, 4> &  contactFrames,
                                               const ContactFlags &                    contactFlags )
{


    // pseudo-code:
    // A = zeros( 5*N_st, 42 ), b = zeros( 5*N_st )
    //
    // row = 0
    // for each foot i with c_i = 1:
    //     A.block( row, 18 + 3*i, 5, 3 ) = D * R_WC_i^T
    //     row += 5
    //
    // return InequalityTask{ A, b }        (A z <= b)
}
```

Identity frames give the proposed flat-ground inner pyramid. The legubiao reference uses world axes with the outer slope. Terrain-frame ownership remains open.

## 7. Build the torque limit bounds

<a id="buildtorquelimitbounds-pseudocode"></a>

[eq:wbc-joint-torque-bounds](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#eq:wbc-joint-torque-bounds) · [`wbc_con` / `k_tl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildtorquelimitbounds) · [`terrain_aware_legged_wbc::buildTorqueLimitBounds()`](../src/WbcConstraints.cpp#L326) · Exact · live custom path.


$$
-\boldsymbol\tau_{\max} \le \boldsymbol\tau \le \boldsymbol\tau_{\max}, \qquad \boldsymbol\tau_{\max} = (23.7,\ 23.7,\ 35.5)\ \text{N·m per leg (hip, thigh, calf)}
$$

- Inputs: $\boldsymbol\tau_{\max} \in \mathbb R^{12}$.
- Outputs: $\mathbf l, \mathbf u \in \mathbb R^{42}$, bounds on $\mathbf z$; unbounded for $\ddot{\mathbf q}$ and $\mathbf f$.

```cpp
VariableBounds buildTorqueLimitBounds( const Eigen::Matrix<double, 12, 1> & torqueLimits )
{


    // pseudo-code:
    // lower = -qpOASES::INFTY * ones( 42 ), upper = qpOASES::INFTY * ones( 42 )
    //
    // lower.segment( 30, 12 ) = -tau_max
    // upper.segment( 30, 12 ) =  tau_max
    //
    // return VariableBounds{ lower, upper }
}
```

Passed to qpOASES as variable bounds `lb`, `ub` rather than 24 constraint rows, which the active-set solver handles more cheaply.

## 8. Build the outer friction pyramid matrix

<a id="computeouterfrictionpyramidmatrix-pseudocode"></a>

[eq:wbc-outer-pyramid](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/proposed/01_legubiao_weighted_wbc.md#eq:wbc-outer-pyramid) · [`wbc_con` · proposed alternative beside `pyr`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeouterfrictionpyramidmatrix) · [`terrain_aware_legged_wbc::computeOuterFrictionPyramidMatrix()`](../src/WbcConstraints.cpp#L272) · Exact · live selectable alternative, reference matrix up to row permutation.


**Status:** implemented (fall audit 2026-12-06, F6; review R07), selected by `friction_pyramid`; `inner` stays the default.

$$
\mathbf D_{\mathrm{outer}} = \begin{bmatrix}1&0&-\mu\\-1&0&-\mu\\0&1&-\mu\\0&-1&-\mu\\0&0&-1\end{bmatrix}
$$

- Inputs: $\mu$, the friction coefficient (0.3 on the Go2).
- Outputs: $\mathbf D_{\mathrm{outer}} \in \mathbb R^{5\times3}$, the four faces of the pyramid that encloses the Coulomb cone, and the unilateral row, in the contact frame.

```cpp
Eigen::Matrix<double, 5, 3> computeOuterFrictionPyramidMatrix( double frictionCoefficient )
{


    // pseudo-code:
    // D = [  1,  0, -mu ]        (+t1 face)
    //     [ -1,  0, -mu ]        (-t1 face)
    //     [  0,  1, -mu ]        (+t2 face)
    //     [  0, -1, -mu ]        (-t2 face)
    //     [  0,  0, -1  ]        (f_n >= 0)
}
```

This is legubiao's `WbcBase::formulateFrictionConeTask` pyramid: it admits every force the MPC's cone allows (and some up to $\sqrt2\,\mu$ diagonally), where block 5's inner pyramid rejects planned tangential ratios between $\mu/\sqrt2$ and $\mu$. `friction_pyramid` (`inner` | `outer`) selects one at startup.

## Sources

- S. Kuindersma, F. Permenter, R. Tedrake, "An efficiently solvable quadratic program for stabilizing dynamic locomotion," IEEE ICRA, 2014. doi:10.1109/ICRA.2014.6907230
- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 4688-4695, 2021. doi:10.1109/LRA.2021.3068908
- C. D. Bellicoso, C. Gehring, J. Hwangbo, P. Fankhauser, M. Hutter, "Perception-less Terrain Adaptation through Whole Body Control and Hierarchical Optimization," IEEE-RAS Humanoids, 2016. doi:10.1109/HUMANOIDS.2016.7803330
- J. Carpentier et al., Pinocchio, https://github.com/stack-of-tasks/pinocchio
- Q. Liao et al., legged_control, https://github.com/qiayuanl/legged_control (`legged_wbc/src/WbcBase.cpp`)
- EECE555x_Project_Diagrams, `equations_reference/10_wbc/01_model_evaluation_and_constraints.md`, `10_wbc/proposed/01_legubiao_weighted_wbc.md` and `10_wbc/proposed/02_legged_control_wbc.md`.

## Notes

- `Task` holds $(\mathbf A, \mathbf b)$ for $\mathbf A\mathbf z = \mathbf b$; `InequalityTask` holds $(\mathbf A, \mathbf b)$ for $\mathbf A\mathbf z \le \mathbf b$; `VariableBounds` holds $(\mathbf l, \mathbf u)$; `MeasuredModelTerms` holds the block 1 outputs. All are declared in this header and shared by the WBC.
- The running code (legubiao, legged_control) uses a world-aligned pyramid with $\mu$ on each face and torque limits as 24 constraint rows.
- The no-acceleration rows assume firm, non-slipping contact; they are not an impact model, and row independence is not guaranteed.
