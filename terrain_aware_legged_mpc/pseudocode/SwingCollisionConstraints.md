# SwingCollisionConstraints

[`SwingCollisionConstraints.hpp`](../include/terrain_aware_legged_mpc/SwingCollisionConstraints.hpp)

![MPC: Optimal Control Problem](../../docs/diagrams/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.svg)

The swing-leg collision option of the MPC (`swing_collision_avoidance`): foot and knee spheres of a swing leg are kept a clearance away from obstacles described by a signed distance field, during the interior of the swing (`OptimalControlProblem.md`, `SphereCollisionConstraint`).

## 1. Trilinear signed distance (swing_collision_avoidance)

<a id="computesigneddistance-pseudocode"></a>

[eq:perceptive-sdf-trilinear](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-trilinear) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSignedDistance()`](../src/SwingCollisionConstraints.cpp#L20) · Exact · selectable MPC option, off by default.


$$
d(\mathbf c)=\sum_{(\iota,\kappa,\nu)\in\{0,1\}^3}w_\iota(\alpha)w_\kappa(\beta)w_\nu(\gamma)\,d_{a+\iota,b+\kappa,c+\nu}
$$

- Inputs: The SDF grid ($\mathbf g_0$, $\Delta$, size, $d_{abc}$); $\mathbf c$ (m, W).
- Outputs: $d$ (m), or none outside the grid (unknown is not clear).

```cpp
std::optional<double> computeSignedDistance( const SignedDistanceField & field,
                                             const Eigen::Vector3d &     point )
{


    // pseudo-code:
    // xi = ( c - g_0 ) / Delta;   none unless 0 <= xi_k <= size_k - 1 for k = x, y, z
    // ( a, b, c ) = min( floor( xi ), size - 2 ),   ( alpha, beta, gamma ) = xi - ( a, b, c )
    // d = sum over ( i, k, v ) in { 0, 1 }^3 of w_i( alpha ) w_k( beta ) w_v( gamma ) d_{a+i, b+k, c+v},
    //     w_0( s ) = 1 - s,  w_1( s ) = s
}
```

## 2. Trilinear signed distance gradient (swing_collision_avoidance)

<a id="computesigneddistancegradient-pseudocode"></a>

[eq:perceptive-sdf-trilinear-gradient](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-trilinear-gradient) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSignedDistanceGradient()`](../src/SwingCollisionConstraints.cpp#L81) · Exact · selectable MPC option, off by default.


$$
\nabla d=\tfrac1\Delta\sum d_{a+\iota,b+\kappa,c+\nu}\,(w'_\iota w_\kappa w_\nu,\ w_\iota w'_\kappa w_\nu,\ w_\iota w_\kappa w'_\nu)
$$

- Inputs: As block 19.
- Outputs: $\nabla d$ (dimensionless, W), or none outside the grid.

```cpp
std::optional<Eigen::Vector3d> computeSignedDistanceGradient( const SignedDistanceField & field,
                                                              const Eigen::Vector3d &     point )
{


    // pseudo-code:
    // xi, ( a, b, c ), ( alpha, beta, gamma ) as in computeSignedDistance;  none outside the grid
    // grad d = ( 1 / Delta ) sum over ( i, k, v ) of d_{a+i, b+k, c+v}
    //          ( w'_i w_k w_v,  w_i w'_k w_v,  w_i w_k w'_v ),   w'_0 = -1,  w'_1 = 1
}
```

## 3. Sphere collision value (swing_collision_avoidance)

<a id="computespherecollisionvalue-pseudocode"></a>

[eq:perceptive-link-sdf-clearance](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-link-sdf-clearance) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSphereCollisionValue()`](../src/SwingCollisionConstraints.cpp#L145) · Exact · selectable MPC option, off by default.


$$
h_\ell=d(\mathbf c_\ell)-r_\ell-m_{\rm clr}\ \ge0
$$

- Inputs: $d(\mathbf c_\ell)$, $r_\ell$, $m_{\rm clr}$ (m).
- Outputs: $h_\ell$ (m), feasible when $\ge0$.

```cpp
double computeSphereCollisionValue( double signedDistance,
                                    double sphereRadius,
                                    double clearance )
{


    // pseudo-code:
    // h_l = d( c_l ) - r_l - m_clr
}
```

## 4. Sphere collision Jacobian (swing_collision_avoidance)

<a id="computespherecollisionjacobian-pseudocode"></a>

[eq:perceptive-sdf-clearance-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-clearance-jacobian) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSphereCollisionJacobian()`](../src/SwingCollisionConstraints.cpp#L161) · Exact · selectable MPC option, off by default.


$$
\partial h_\ell/\partial\mathbf x=\nabla d(\mathbf c_\ell)^\top\mathbf J_\ell(\mathbf x)
$$

- Inputs: $\nabla d(\mathbf c_\ell)$; $\mathbf J_\ell$ ($3\times n_x$).
- Outputs: $1\times n_x$, Gauss-Newton (the SDF Hessian is dropped).

```cpp
Eigen::RowVectorXd computeSphereCollisionJacobian( const Eigen::Vector3d & distanceGradient,
                                                   const Eigen::MatrixXd & spherePositionJacobian )
{


    // pseudo-code:
    // dh_l/dx = grad d( c_l )^T J_l( x )
}
```

## 5. Swing phase of a leg (swing_collision_avoidance activation)

<a id="computeswingphase-pseudocode"></a>

[contract:mpc-swing-clearance](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-clearance) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSwingPhase()`](../src/SwingCollisionConstraints.cpp#L176) · Exact · selectable MPC option, off by default.


$$
s=\frac{t-t_{\rm lo}}{t_{\rm td}-t_{\rm lo}}
$$

- Inputs: The mode schedule; leg $i$; $t$ (s).
- Outputs: $s\in[0,1]$, or none in stance or when a switch is outside the schedule. The collision term is active for $s\in[0.2,0.8]$.

```cpp
std::optional<double> computeSwingPhase( const ocs2::ModeSchedule & modeSchedule,
                                         std::size_t                leg,
                                         double                     time )
{


    // pseudo-code:
    // none if leg is planned in stance at t
    // t_lo, t_td = the mode-schedule switches around t where leg changes to swing and back to stance
    // none if either switch is outside the schedule
    // s = ( t - t_lo ) / ( t_td - t_lo )
}
```

## Sources

- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md`, Sec. 7.

## Notes

- Moved from `ConstraintsManager.md` blocks 19 to 23 on Dec 7th, 2026, so that each file holds one diagram-level constraint group; the math and pseudocode are unchanged.
