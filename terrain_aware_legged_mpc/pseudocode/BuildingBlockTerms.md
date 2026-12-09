# BuildingBlockTerms

[`BuildingBlockTerms.hpp`](../include/terrain_aware_legged_mpc/BuildingBlockTerms.hpp)

Each block below shows both interchangeable paths of one term of the optimal control problem: the **Building blocks** stub, made from this package's functions so every intermediate step of the equation reference runs in the solve, and the **OCS2** stub, the single library class it replaces. One field of `ProblemImplementation` picks a path, and the fields are set in one place, the implementation-choices block of `MpcNode`'s constructor (REVIEW). The default is OCS2 for every term.

## 1. Differentiate by central finite differences

<a id="computefinitedifferencejacobian-pseudocode"></a>

[contract:mpc-central-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-central-jacobian) · [`mpc_alt_pred_bb` / `der`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefinitedifferencejacobian) · [`terrain_aware_legged_mpc::computeFiniteDifferenceJacobian()`](../src/BuildingBlockTerms.cpp#L19) · Exact · live first-party derivative path.


$$
\frac{\partial \mathbf g}{\partial z_j}(\mathbf z) \approx \frac{\mathbf g(\mathbf z + \varepsilon \mathbf e_j) - \mathbf g(\mathbf z - \varepsilon \mathbf e_j)}{2\varepsilon}
$$

- Inputs: $\mathbf g$, a vector function; $\mathbf z$, the point; $\varepsilon$, the step ($10^{-6}$ by default).
- Outputs: $\partial \mathbf g / \partial \mathbf z$, shape (size of $\mathbf g$, size of $\mathbf z$).

```cpp
Eigen::MatrixXd computeFiniteDifferenceJacobian( const std::function<Eigen::VectorXd( const Eigen::VectorXd & )> & function,
                                                 const Eigen::VectorXd &                                            point,
                                                 double                                                             step = 1e-6 )
{


    // pseudo-code:
    // for each coordinate j of z:
    //     J[ :, j ] = ( g( z + eps * e_j ) - g( z - eps * e_j ) ) / ( 2 * eps )
}
```

The truncation error is $O(\varepsilon^2)$; OCS2's classes differentiate with CppAD instead, which is exact and, after code generation, several times faster.

The [shared central-difference reference](../../../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/07_time_discretization.md#mpc-fd1-central-difference-jacobian) gives adapter dimensions, units and exact-derivative exceptions.

## 2. Predict with the centroidal dynamics

$$
\dot{\mathbf x} = F(\mathbf x, \mathbf u), \qquad \mathbf A = \frac{\partial F}{\partial \mathbf x}, \qquad \mathbf B = \frac{\partial F}{\partial \mathbf u}
$$

- Inputs: $\mathbf x \in \mathbb R^{24}$, the centroidal state; $\mathbf u \in \mathbb R^{24}$, the input; the Pinocchio model; $m$ (kg); $\mathbf g$ (m/s², W).
- Outputs: $\dot{\mathbf x} \in \mathbb R^{24}$ and its linearization $(\mathbf A, \mathbf B)$.

**Building blocks** (`Implementation::BuildingBlocks`):

```cpp
class BuildingBlockCentroidalDynamics final : public ocs2::SystemDynamicsBase
{


    // pseudo-code:
    // flow map:     xdot = buildStateDerivative( x, u, model, m, g )
    // linearized:   A = d xdot / dx,  B = d xdot / du        (computeFiniteDifferenceJacobian)
}
```

**OCS2** (`Implementation::Ocs2`, default):

```cpp
// pseudo-code:
// dynamics = ocs2::legged_robot::LeggedRobotDynamicsAD( pinocchioInterface, centroidalModelInfo, "dynamics", modelSettings )
//     flow map and linearization from PinocchioCentroidalDynamicsAD, CppAD code generation
```

`buildStateDerivative` is PredictionModel block 8, built from blocks 1 to 7; both paths agree to 1e-5 in the linearization (`TestBuildingBlockTerms`).

## 3. Track the state and input references

$$
l(\mathbf x, \mathbf u, t) = \tfrac12 \delta\mathbf x^\top \mathbf Q\, \delta\mathbf x + \tfrac12 \delta\mathbf u^\top \mathbf R\, \delta\mathbf u, \qquad \delta\mathbf x = \mathbf x - \mathbf x_{\mathrm{ref}}(t), \qquad \delta\mathbf u = \mathbf u - \mathbf u_{\mathrm{ref}}(t)
$$

- Inputs: $\mathbf x$, $\mathbf u$; $\mathbf x_{\mathrm{ref}}(t)$ from the target trajectories; $\mathbf u_{\mathrm{ref}}(t)$, the weight-compensating input of the planned contact flags; $\mathbf Q \in \mathbb R^{24 \times 24}$, $\mathbf R \in \mathbb R^{24 \times 24}$.
- Outputs: $l$ and its exact quadratic approximation.

**Building blocks**:

```cpp
class BuildingBlockTrackingCost final : public ocs2::StateInputCost
{


    // pseudo-code:
    // c       = referenceManager.getContactFlags( t )
    // x_ref   = targetTrajectories.getDesiredState( t )
    // u_ref   = [ computeFootForceReference( c_i, N_st, m, g ) for each foot, 0 (12) ]        (as OCS2's weightCompensatingInput)
    // dx      = computeStateTrackingResidual( x, x_ref ),  du = computeInputTrackingResidual( u, u_ref )
    // l       = computeTrackingStageCost( dx, du, Q, R )
    // derivatives (exact): dl/dx = Q dx, dl/du = R du, d2l/dx2 = Q, d2l/du2 = R, d2l/dudx = 0
}
```

**OCS2** (default):

```cpp
// pseudo-code:
// cost = ocs2::legged_robot::LeggedRobotStateInputQuadraticCost( Q, R, centroidalModelInfo, referenceManager )
//     u_ref = weightCompensatingInput( centroidalModelInfo, contactFlags )
```

The residuals and the stage cost are CostManager blocks 1 to 4; both paths agree to 1e-9.

## 4. Keep a stance force inside the friction cone

[eq:mpc-friction-cone](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-friction-cone) · [eq:mpc-contact-frame-force](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-contact-frame-force) · [eq:mpc-contact-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-contact-normal)

$$
h_i = \mu f_{n,i} - \sqrt{f_{t1,i}^2 + f_{t2,i}^2 + \epsilon^2} \ge 0, \qquad (f_{t1,i}, f_{t2,i}, f_{n,i}) = \mathbf R_{WC}^\top \mathbf f_i, \qquad \mathbf R_{WC} = \mathrm{frame}(\mathbf e_x, \mathbf n_i(t))
$$

- Inputs: $\mathbf f_i \in \mathbb R^3$ (N, W), the force of foot $i$; $\mathbf n_i(t)$, the unit contact normal of foot $i$ at $t$ (W; ReferenceManager 19d2: the planned foothold normal after the foot's first planned touchdown, else the support-plane normal); $\mu$; $\epsilon$ (N), the regularization.
- Outputs: $h_i$, softened by the relaxed barrier of `StateInputSoftConstraint`.

**Building blocks**:

```cpp
class BuildingBlockFrictionConeConstraint final : public ocs2::StateInputConstraint
{


    // pseudo-code:
    // active when c_i = 1
    // n_i  = referenceManager.getContactNormal( i, t )             (eq:mpc-contact-normal; z on flat ground)
    // R_WC = buildContactFrame( x axis of W, n_i )                  (eq:mpc-contact-frame-force)
    // h_i  = computeFrictionConeValue( expressContactForceInContactFrame( R_WC, f_i ), mu, epsilon^2 )
    // dh/df_i   = R_WC computeFrictionConeGradient( f_C ),  dh/dx = 0          (analytic)
    // d2h/df_i2 = R_WC computeFrictionConeHessian( f_C ) R_WC^T                 (quadratic order, as OCS2's)
}
```

**OCS2** (`friction_cone: ocs2`; the Go2 `mpc.yaml` selects `building_blocks` since 2026-12-09):

```cpp
// pseudo-code:
// cone = ocs2::legged_robot::FrictionConeConstraint( referenceManager, { mu, regularization }, contactIndex, centroidalModelInfo )
//     n fixed to z (setSurfaceNormalInWorld is never called); quadratic approximation with the cone Hessian
```

Building-block path: ConstraintsManager blocks 4 to 8 with each foot's contact normal (ReferenceManager 19d2); on flat ground the two paths agree, and on a slope only the building-block cone tilts, foot by foot, with the surface each foot stands on.

## 5. Zero force on a swing foot

$$
\mathbf r_i = \mathbf f_i = \mathbf 0, \qquad c_i = 0
$$

- Inputs: $\mathbf f_i \in \mathbb R^3$ (N, W).
- Outputs: $\mathbf r_i \in \mathbb R^3$, an equality, with the exact selection matrix as $\partial \mathbf r_i / \partial \mathbf u$.

**Building blocks**:

```cpp
class BuildingBlockZeroForceConstraint final : public ocs2::StateInputConstraint
{


    // pseudo-code:
    // active when c_i = 0
    // r_i = computeZeroForceResidual( f_i ),   dr/du = selection of f_i (exact), dr/dx = 0
}
```

**OCS2** (default):

```cpp
// pseudo-code:
// zeroForce = ocs2::legged_robot::ZeroForceConstraint( referenceManager, contactIndex, centroidalModelInfo )
```

ConstraintsManager block 9; identical values and Jacobians.

## 6. Zero velocity on a stance foot

$$
\mathbf r_i = \mathbf J_i(\mathbf q)\, \dot{\mathbf q} + k_p \begin{bmatrix}0\\0\\p_{i,z}(\mathbf q)\end{bmatrix} = \mathbf 0, \qquad c_i = 1
$$

- Inputs: $\mathbf q \in \mathbb R^{18}$, $\dot{\mathbf q} \in \mathbb R^{18}$, from the state and input; $\mathbf J_i \in \mathbb R^{3 \times 18}$, the foot Jacobian (LOCAL_WORLD_ALIGNED); $p_{i,z}$ (m), the foot-frame height; $k_p$ (1/s), `positionErrorGain`.
- Outputs: $\mathbf r_i \in \mathbb R^3$ (m/s, W).

**Building blocks**:

```cpp
class BuildingBlockZeroVelocityConstraint final : public ocs2::StateInputConstraint
{


    // pseudo-code:
    // active when c_i = 1
    // q    = getConfigurationFromCentroidalState( x )
    // qdot = buildGeneralizedVelocityFromCentroidalState( x, u, model, m )
    // r_i  = computeZeroVelocityResidual( computeFootJacobian( model, q, i ), qdot )
    // r_i,z += k_p * FK_i( q )_z                             (positionErrorGain; 0 in the Go2 task.info)
    // linearized: dr/dx, dr/du by finite differences
}
```

**OCS2** (default):

```cpp
// pseudo-code:
// config = { b = 0, Av = I, Ax( 2, 2 ) = k_p }
// zeroVelocity = ocs2::legged_robot::ZeroVelocityConstraintCppAd( referenceManager, footKinematics, contactIndex, config )
```

$\dot{\mathbf q}$ is PredictionModel block 7a, $\mathbf J_i$ block 2b; the gain term pulls the foot frame toward $z = 0$ of W, which on terrain is not the ground (REVIEW, OptimalControlProblem block 5).

## 7. Follow the swing height along the normal

$$
r_i = v_{i,z} - \dot z_i^{\mathrm{swing}}(t) + k_p \big(p_{i,z} - z_i^{\mathrm{swing}}(t)\big) = 0, \qquad c_i = 0
$$

- Inputs: $v_{i,z}$ (m/s), the foot velocity along z of W; $z_i^{\mathrm{swing}}(t)$, $\dot z_i^{\mathrm{swing}}(t)$, from OCS2's swing planner (updated with the terrain-aware heights, ReferenceManager 19a); $k_p$.
- Outputs: $r_i \in \mathbb R$ (m/s).

**Building blocks**:

```cpp
class BuildingBlockNormalVelocityConstraint final : public ocs2::StateInputConstraint
{


    // pseudo-code:
    // active when c_i = 0
    // v_i     = computeFootJacobian( model, q, i ) * buildGeneralizedVelocityFromCentroidalState( x, u, model, m )
    // v_ref   = ( 0, 0, swingPlanner.getZvelocityConstraint( i, t ) )
    // r_i     = computeNormalVelocityResidual( v_i, v_ref, z )        (n = z, as OCS2's)
    // r_i    += k_p * ( FK_i( q )_z - swingPlanner.getZpositionConstraint( i, t ) )
    // linearized: dr/dx, dr/du by finite differences
}
```

**OCS2** (default):

```cpp
// pseudo-code:
// normalVelocity = ocs2::legged_robot::NormalVelocityConstraintCppAd( referenceManager, footKinematics, contactIndex )
//     configuration { b, Av, Ax } set each evaluation by LeggedRobotPreComputation from the swing planner
```

Both paths read the same swing planner, so the terrain-aware swing heights reach either one; ConstraintsManager block 11.

## Sources

- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2 (ros2 branch, 88ce706): `ocs2_legged_robot` dynamics, cost and constraint classes.
- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/`.

## Notes

- Timing on this machine (Go2, synthetic inputs, one SQP iteration per solve): LQ approximation about 24 ms with every term OCS2, about 73 ms with every term building blocks; see `docs/ocs2_equivalence_audit.md`.

## `terrain_aware_legged_mpc::BuildingBlockTrackingCost::computeDeviations()`

<a id="computedeviations-pseudocode"></a>

[contract:mpc-tracking-deviations](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-tracking-deviations) · [`mpc_alt_cost_bb` / `dev`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedeviations) · [`terrain_aware_legged_mpc::BuildingBlockTrackingCost::computeDeviations()`](../src/BuildingBlockTerms.cpp#L117) · Exact · live first-party tracking variant.

Sample the desired state and planned contact flags. Recompute input force references from the scheduled stance count and then form both tracking residuals.

## `terrain_aware_legged_mpc::BuildingBlockTrackingCost::getQuadraticApproximation()`

<a id="mpc-tracking-quadratic-pseudocode"></a>

[contract:mpc-tracking-quadratic](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-tracking-quadratic) · [`mpc_alt_cost_bb` / `qa`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-mpc-tracking-quadratic) · [`terrain_aware_legged_mpc::BuildingBlockTrackingCost::getQuadraticApproximation()`](../src/BuildingBlockTerms.cpp#L164) · Exact · first-party selected implementation substep.

Evaluate the tracking cost at the supplied state and input. Set first derivatives to $Q\Delta x$ and $R\Delta u$, Hessian blocks to $Q$ and $R$, and the mixed block to zero.

## `terrain_aware_legged_mpc::BuildingBlockZeroForceConstraint::getValue()`

<a id="mpc-swing-force-adapter-pseudocode"></a>

[contract:mpc-swing-force-adapter](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-force-adapter) · [`mpc_alt_contact_bb` / `zf`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-mpc-swing-force-adapter) · [`terrain_aware_legged_mpc::BuildingBlockZeroForceConstraint::getValue()`](../src/BuildingBlockTerms.cpp#L319) · Exact · first-party selected implementation substep.

Extract the force triple for the selected foot and return that triple as the zero-force residual. Mode activation belongs to the adapter activation method.

## `terrain_aware_legged_mpc::BuildingBlockZeroVelocityConstraint::getValue()`

<a id="mpc-stance-velocity-adapter-pseudocode"></a>

[contract:mpc-stance-velocity-adapter](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-stance-velocity-adapter) · [`mpc_alt_contact_bb` / `zv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-mpc-stance-velocity-adapter) · [`terrain_aware_legged_mpc::BuildingBlockZeroVelocityConstraint::getValue()`](../src/BuildingBlockTerms.cpp#L382) · Exact · first-party selected implementation substep.

Reconstruct $q,v$, evaluate the translational Jacobian, and return $J_i v+k_p p_{i,z}e_z$. The height contribution vanishes at zero gain.

## `terrain_aware_legged_mpc::BuildingBlockNormalVelocityConstraint::getValue()`

<a id="mpc-swing-velocity-adapter-pseudocode"></a>

[contract:mpc-swing-velocity-adapter](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-velocity-adapter) · [`mpc_alt_contact_bb` / `nv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-mpc-swing-velocity-adapter) · [`terrain_aware_legged_mpc::BuildingBlockNormalVelocityConstraint::getValue()`](../src/BuildingBlockTerms.cpp#L459) · Exact · first-party selected implementation substep.

Reconstruct the world foot velocity and subtract the swing planner’s vertical velocity. Add $k_p(p_{i,z}-p_{i,z}^{ref})$ when the supplied gain is nonzero.
