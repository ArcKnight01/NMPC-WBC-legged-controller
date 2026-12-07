# ConstraintsManager

[`ConstraintsManager.hpp`](../include/terrain_aware_legged_mpc/ConstraintsManager.hpp)

![MPC: Optimal Control Problem](../../docs/diagrams/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.svg)

## 1. Select the active constraints of a foot

<a id="isfootinstance-pseudocode"></a>

[contract:mpc-stance-gate](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-stance-gate) · [`mpc_con` / `kact`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-isfootinstance) · [`terrain_aware_legged_mpc::isFootInStance()`](../src/ConstraintsManager.cpp#L16) · Exact · custom constraint selector.


$$
c_i(t) = \mathrm{flags}\big(\mathcal M(t)\big)_i, \qquad c_i = 1:\ \text{friction cone, zero velocity}, \qquad c_i = 0:\ \text{zero force, normal velocity}
$$

- Inputs: $\mathcal M$, the planned mode schedule; $i$, foot index (FL, FR, RL, RR); $t$ (s).
- Outputs: whether foot $i$ is in stance at $t$.

```cpp
bool isFootInStance( const ocs2::ModeSchedule & modeSchedule, std::size_t footIndex, double time )
{


    // pseudo-code:
    // c = computeContactFlagsFromMode( modeSchedule.modeAtTime( t ) )
    //
    // return c[ footIndex ] == 1
}
```

The planned schedule decides which constraints apply; contact is never decided inside the optimizer.

## 2. Get the surface normal under a foot

$$
\mathbf n_i \in \mathbb R^3, \qquad \|\mathbf n_i\| = 1
$$

- Inputs: the planned foothold of foot $i$, from the foothold planner.
- Outputs: $\mathbf n_i$, the unit surface normal in W.

```cpp
Eigen::Vector3d getSurfaceNormal( const Foothold & foothold )
{


    // pseudo-code:
    // n_i = foothold_i.normal        (unit, W; from terrain processing via the foothold planner)
}
```

This is the future contact geometry at the planned foothold, kept separate from the current contact geometry the WBC uses.

Not yet called in the solve: `BuildingBlockFrictionConeConstraint` takes one normal for all feet, the terrain-plane normal (`ReferenceManager.md` block 4f); a per-foot normal from the foothold plan is the next refinement (REVIEW).

## 3. Get the friction coefficient

$$
\mu \in \mathbb R_{>0}
$$

- Inputs: the constraint parameters.
- Outputs: $\mu$, the Coulomb friction coefficient (0.3 on the Go2).

```cpp
double getFrictionCoefficient( const ConstraintParameters & parameters )
{


    // pseudo-code:
    // mu = configured friction coefficient
}
```

A surface normal describes orientation, not grip: $\mu$ is configured, not measured.

## 4. Compute the first tangent of the contact frame

<a id="computefirstcontactframetangent-pseudocode"></a>

[contract:mpc-contact-tangent-one](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-contact-tangent-one) · [`mpc_con` / `t1b`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefirstcontactframetangent) · [`terrain_aware_legged_mpc::computeFirstContactFrameTangent()`](../src/ConstraintsManager.cpp#L61) · Exact · custom friction substep.


$$
\mathbf t_1 = \frac{\mathbf a - (\mathbf a^\top\mathbf n)\,\mathbf n}{\big\|\mathbf a - (\mathbf a^\top\mathbf n)\,\mathbf n\big\|}
$$

- Inputs: $\mathbf a \in \mathbb R^3$, a reference axis in W (for example the robot heading); $\mathbf n \in \mathbb R^3$, the unit surface normal.
- Outputs: $\mathbf t_1 \in \mathbb R^3$, the unit first tangent.

```cpp
Eigen::Vector3d computeFirstContactFrameTangent( const Eigen::Vector3d & referenceAxis,
                                     const Eigen::Vector3d & normal )
{


    // pseudo-code:
    // a_t = a - ( a^T n ) n
    // t_1 = a_t / || a_t ||
}
```

The projection is undefined when $\mathbf a$ is parallel to $\mathbf n$; a heading axis is never vertical on walkable terrain.

## 5. Compute the second tangent of the contact frame

<a id="computesecondcontactframetangent-pseudocode"></a>

[contract:mpc-contact-tangent-two](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-contact-tangent-two) · [`mpc_con` / `t2b`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computesecondcontactframetangent) · [`terrain_aware_legged_mpc::computeSecondContactFrameTangent()`](../src/ConstraintsManager.cpp#L80) · Exact · custom friction substep.


$$
\mathbf t_2 = \mathbf n \times \mathbf t_1
$$

- Inputs: $\mathbf n$, the unit surface normal; $\mathbf t_1$, the unit first tangent.
- Outputs: $\mathbf t_2 \in \mathbb R^3$, the unit second tangent.

```cpp
Eigen::Vector3d computeSecondContactFrameTangent( const Eigen::Vector3d & normal,
                                      const Eigen::Vector3d & firstTangent )
{


    // pseudo-code:
    // t_2 = n x t_1
}
```

$(\mathbf t_1, \mathbf t_2, \mathbf n)$ is right-handed, so the frame is a proper rotation.

## 6. Build the contact frame

<a id="buildcontactframe-pseudocode"></a>

[contract:mpc-contact-frame](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-contact-frame) · [`mpc_con` / `cfr`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildcontactframe) · [`terrain_aware_legged_mpc::buildContactFrame()`](../src/ConstraintsManager.cpp#L95) · Exact · custom friction substep.


$$
\mathbf R_{WC,i} = \begin{bmatrix}\mathbf t_1 & \mathbf t_2 & \mathbf n_i\end{bmatrix} \in SO(3)
$$

- Inputs: $\mathbf a$, the reference axis; $\mathbf n_i$, the surface normal under foot $i$.
- Outputs: $\mathbf R_{WC,i}$, the contact frame of foot $i$ in W.

```cpp
Eigen::Matrix3d buildContactFrame( const Eigen::Vector3d & referenceAxis,
                                   const Eigen::Vector3d & normal )
{


    // pseudo-code:
    // t_1 = computeFirstContactFrameTangent( a, n )
    // t_2 = computeSecondContactFrameTangent( n, t_1 )
    //
    // R_WC = [ t_1  t_2  n ]
}
```

On flat ground $\mathbf n_i = \mathbf e_z$ and $\mathbf R_{WC,i}$ reduces to a yaw rotation, which leaves the cone unchanged.

## 7. Express the contact force in the contact frame

<a id="expresscontactforceincontactframe-pseudocode"></a>

[contract:mpc-contact-force-coordinates](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-contact-force-coordinates) · [`mpc_con` / `cff`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-expresscontactforceincontactframe) · [`terrain_aware_legged_mpc::expressContactForceInContactFrame()`](../src/ConstraintsManager.cpp#L123) · Exact · custom friction substep.


$$
\mathbf f_i^C = \mathbf R_{WC,i}^\top\,\mathbf f_i
$$

- Inputs: $\mathbf R_{WC,i}$, the contact frame; $\mathbf f_i \in \mathbb R^3$ (N), the contact force in W (from the MPC input).
- Outputs: $\mathbf f_i^C = (f^C_{i,x}, f^C_{i,y}, f^C_{i,z})$ (N), tangential then normal components.

```cpp
Eigen::Vector3d expressContactForceInContactFrame( const Eigen::Matrix3d & contactFrame,
                                          const Eigen::Vector3d & force )
{


    // pseudo-code:
    // f_C = R_WC^T * f_W
}
```

The only change the terrain-aware cone needs: the running controller uses the world frame, $\mathbf R_{WC,i} = \mathbf I$.

## 8. Compute the friction cone value

<a id="computefrictionconevalue-pseudocode"></a>

[eq:mpc-friction-cone](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-friction-cone) · [`mpc_con` / `k_fr`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefrictionconevalue) · [`terrain_aware_legged_mpc::computeFrictionConeValue()`](../src/ConstraintsManager.cpp#L138) · Exact · custom implementation substep.


**Exact (Coulomb cone and unilateral contact).**

$$
\sqrt{(f^C_{i,x})^2 + (f^C_{i,y})^2} \le \mu\,f^C_{i,z}, \qquad f^C_{i,z} \ge 0
$$

**Smoothed (as computed).**

$$
h_i = \mu\,f^C_{i,z} - \sqrt{(f^C_{i,x})^2 + (f^C_{i,y})^2 + \epsilon^2} \ge 0
$$

- Inputs: $\mathbf f_i^C$ (N), the contact-frame force; $\mu$, the friction coefficient; $\epsilon^2$ (N²), the regularization (25).
- Outputs: $h_i$ (N), feasible when $h_i \ge 0$; `CostManager.hpp` turns it into a soft cost.

```cpp
double computeFrictionConeValue( const Eigen::Vector3d & contactFrameForce,
                                 double                  frictionCoefficient,
                                 double                  coneRegularization )
{


    // pseudo-code:
    // h_i = mu * f_C,z - sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )
}
```

$\epsilon^2$ keeps the square root differentiable at zero force and moves the zero tangential-force crossing to $f^C_{i,z} = \epsilon/\mu = 16.7$ N, a margin.

Interchangeable in the solve: blocks 4 to 8 with the terrain normal run as `BuildingBlockFrictionConeConstraint` (`BuildingBlockTerms.md` block 4), or OCS2's `FrictionConeConstraint` evaluates the cone with the normal fixed to z.

## 9. Zero force on a swing foot

<a id="computezeroforceresidual-pseudocode"></a>

[eq:mpc-zero-force-residual](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-zero-force-residual) · [`mpc_con` / `k_sw`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computezeroforceresidual) · [`terrain_aware_legged_mpc::computeZeroForceResidual()`](../src/ConstraintsManager.cpp#L196) · Exact · custom implementation substep.


$$
\mathbf f_i = \mathbf 0, \qquad c_i = 0
$$

- Inputs: $\mathbf f_i$ (N), the contact force of foot $i$.
- Outputs: the residual $\mathbf r_i = \mathbf f_i$ (N), 3 rows.

```cpp
Eigen::Vector3d computeZeroForceResidual( const Eigen::Vector3d & force )
{


    // pseudo-code:
    // r_i = f_i        (required: r_i = 0 when c_i = 0)
}
```

A hard equality; OCS2 projects it out of each QP.

Interchangeable: `BuildingBlockZeroForceConstraint` or OCS2's `ZeroForceConstraint` (`BuildingBlockTerms.md` block 5).

## 10. Zero velocity on a stance foot

<a id="computezerovelocityresidual-pseudocode"></a>

[contract:mpc-stance-velocity-kernel](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-stance-velocity-kernel) · [`mpc_con` / `k_st`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computezerovelocityresidual) · [`terrain_aware_legged_mpc::computeZeroVelocityResidual()`](../src/ConstraintsManager.cpp#L210) · Exact · custom constraint kernel.


$$
\dot{\mathbf p}_i = \mathbf J_i(\mathbf q)\,\dot{\mathbf q} = \mathbf 0, \qquad c_i = 1
$$

- Inputs: $\mathbf J_i \in \mathbb R^{3\times 18}$, the translational Jacobian of foot $i$; $\dot{\mathbf q} \in \mathbb R^{18}$, base then joint velocities.
- Outputs: the residual $\mathbf r_i = \mathbf J_i\dot{\mathbf q}$ (m/s), 3 rows.

```cpp
Eigen::Vector3d computeZeroVelocityResidual( const Eigen::MatrixXd & footJacobian,
                                             const Eigen::VectorXd & generalizedVelocity )
{


    // pseudo-code:
    // r_i = J_i( q ) * qdot        (required: r_i = 0 when c_i = 1)
}
```

A hard equality: a stance foot neither slides nor lifts.

Interchangeable: `BuildingBlockZeroVelocityConstraint` (with $\mathbf J_i$ from `computeFootJacobian` and $\dot{\mathbf q}$ from `buildGeneralizedVelocityFromCentroidalState`) or OCS2's `ZeroVelocityConstraintCppAd` (`BuildingBlockTerms.md` block 6); both add the `positionErrorGain` term on z.

## 11. Track the swing curve along the normal

<a id="computenormalvelocityresidual-pseudocode"></a>

[contract:mpc-normal-velocity-kernel](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-normal-velocity-kernel) · [`mpc_con` / `k_nv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computenormalvelocityresidual) · [`terrain_aware_legged_mpc::computeNormalVelocityResidual()`](../src/ConstraintsManager.cpp#L225) · Exact · custom constraint kernel.


$$
\mathbf n^\top\dot{\mathbf p}_i - \mathbf n^\top\dot{\mathbf p}_i^{\mathrm{ref}}(t) = 0, \qquad c_i = 0
$$

- Inputs: $\dot{\mathbf p}_i$ (m/s), the foot velocity; $\dot{\mathbf p}_i^{\mathrm{ref}}(t)$ (m/s), the swing-curve velocity; $\mathbf n$, the surface normal.
- Outputs: the residual (m/s), 1 row.

```cpp
double computeNormalVelocityResidual( const Eigen::Vector3d & footVelocity,
                                      const Eigen::Vector3d & referenceFootVelocity,
                                      const Eigen::Vector3d & normal )
{


    // pseudo-code:
    // r_i = n^T v_i - n^T v_i_ref( t )        (required: r_i = 0 when c_i = 0; running code: n = z)
}
```

The running controller enforces only the vertical component, $\mathbf n = \mathbf e_z$.

Interchangeable: `BuildingBlockNormalVelocityConstraint` or OCS2's `NormalVelocityConstraintCppAd` (`BuildingBlockTerms.md` block 7); both use $\mathbf n = \mathbf e_z$ and the swing planner's terrain-aware heights.

## 12. Touch down at the planned foothold (tentative)

<a id="computetouchdownresidual-pseudocode"></a>

[contract:mpc-touchdown-residual](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-touchdown-residual) · [`mpc_con` / `k_td`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computetouchdownresidual) · [`terrain_aware_legged_mpc::computeTouchdownResidual()`](../src/ConstraintsManager.cpp#L243) · Exact · available helper; equality is a target design.


$$
FK_i\big(\mathbf q(t_{\mathrm{td},i})\big) = \mathbf p_{\mathrm{td},i}
$$

- Inputs: $FK_i(\mathbf q)$ (m), the foot position at the touchdown time $t_{\mathrm{td},i}$; $\mathbf p_{\mathrm{td},i}$ (m), the planned foothold.
- Outputs: the residual (m), 3 rows.

```cpp
Eigen::Vector3d computeTouchdownResidual( const Eigen::Vector3d & footPosition,
                                          const Eigen::Vector3d & footholdPosition )
{


    // pseudo-code:
    // r_i = FK_i( q( t_td,i ) ) - p_td,i        (required: r_i = 0 at touchdown)
}
```

A target-design addition, not in the running controller.

The foot position comes from `computeFootPositions` (`PredictionModel.md` block 2) or, inside OCS2, from the foot kinematics of `buildFootKinematics` (`OptimalControlProblem.md` block 3); this residual consumes it and does no FK itself.

## 13. Keep the swing foot clear of the terrain (tentative)

<a id="computeswingclearancevalue-pseudocode"></a>

[contract:mpc-swing-clearance](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-clearance) · [`mpc_con` / `k_cl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeswingclearancevalue) · [`terrain_aware_legged_mpc::computeSwingClearanceValue()`](../src/ConstraintsManager.cpp#L258) · Exact · available helper; constraint is a target design.


$$
p_{i,z} - h_{\mathrm{terrain}}(\mathbf p_{i,xy}) - d_i(t) \ge 0
$$

- Inputs: $\mathbf p_i$ (m), the foot position; $h_{\mathrm{terrain}}(\mathbf p_{i,xy})$ (m), the terrain height under it; $d_i(t)$ (m), the required clearance.
- Outputs: the clearance margin (m), feasible when $\ge 0$.

```cpp
double computeSwingClearanceValue( const Eigen::Vector3d & footPosition,
                                   double                  terrainHeight,
                                   double                  clearance )
{


    // pseudo-code:
    // h_i = p_i,z - h_terrain( p_i,xy ) - d_i( t )
}
```

A target-design addition; as an inequality it would be softened with the relaxed barrier in `CostManager.hpp`.

## 14. Express a point in the region's plane chart (convex_region)

<a id="computeplanechartcoordinates-pseudocode"></a>

[eq:perceptive-plane-chart](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-plane-chart) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computePlaneChartCoordinates()`](../src/ConstraintsManager.cpp#L277) · Exact · selectable MPC option, off by default.


$$
\mathbf u = \mathbf U^\top(\mathbf p - \mathbf o)
$$

- Inputs: $\mathbf p$, $\mathbf o$ (m, W); $\mathbf U=[\mathbf t_1\ \mathbf t_2]$.
- Outputs: $\mathbf u$ (m), chart coordinates; $r_n=0$ because only the tangent position is used.

```cpp
Eigen::Vector2d computePlaneChartCoordinates( const Eigen::Vector3d &             point,
                                              const Eigen::Vector3d &             origin,
                                              const Eigen::Matrix<double, 3, 2> & tangentBasis )
{


    // pseudo-code:
    // u = U^T ( p - o )
}
```

## 15. Outward normal of a region edge (convex_region)

<a id="computepolygonedgenormal-pseudocode"></a>

[eq:perceptive-polygon-edge-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-polygon-edge-normal) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computePolygonEdgeNormal()`](../src/ConstraintsManager.cpp#L293) · Exact · selectable MPC option, off by default.


$$
\boldsymbol\delta_j=\mathbf u_{j+1}-\mathbf u_j,\qquad \mathbf a_j=\frac{(\delta_{j,2},\,-\delta_{j,1})}{\|\boldsymbol\delta_j\|_2}
$$

- Inputs: $\mathbf u_j$, $\mathbf u_{j+1}$ (m), consecutive counter-clockwise chart vertices.
- Outputs: $\mathbf a_j$, unit outward normal.

```cpp
Eigen::Vector2d computePolygonEdgeNormal( const Eigen::Vector2d & vertex,
                                          const Eigen::Vector2d & nextVertex )
{


    // pseudo-code:
    // delta = u_{j+1} - u_j
    // a_j   = ( delta_2, -delta_1 ) / || delta ||
}
```

## 16. Build a foothold's convex region (convex_region)

<a id="buildfootholdregion-pseudocode"></a>

[eq:perceptive-polygon-edge-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-polygon-edge-normal) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::buildFootholdRegion()`](../src/ConstraintsManager.cpp#L312) · Exact · selectable MPC option, off by default.


$$
\mathbf U=[\mathbf t_1\ \mathbf t_2],\quad \mathbf u_j=\mathbf U^\top(\mathbf v_j-\mathbf o),\quad \mathbf a_j \text{ from } (\mathbf u_j,\mathbf u_{j+1})
$$

- Inputs: $\mathbf v_j$ (m, W), counter-clockwise about $\mathbf n$; $\mathbf o$, the planned foothold; $\mathbf n$, unit normal not parallel to $\mathbf e_x$.
- Outputs: The region $\{\mathbf o,\mathbf U,\mathbf u_j,\mathbf a_j\}$, or none for $N<3$ or a zero-length edge. A higher-level function made of blocks 4, 5, 14 and 15.

```cpp
std::optional<FootholdRegion> buildFootholdRegion( const std::vector<Eigen::Vector3d> & polygonVertices,
                                                   const Eigen::Vector3d &              origin,
                                                   const Eigen::Vector3d &              normal )
{


    // pseudo-code:
    // none if N < 3
    // t_1 = computeFirstContactFrameTangent( e_x, n ),  t_2 = computeSecondContactFrameTangent( n, t_1 ),  U = [ t_1  t_2 ]
    // for j = 1, ..., N:  u_j = computePlaneChartCoordinates( v_j, o, U )
    // for j = 1, ..., N:  none if u_{j+1} = u_j;  a_j = computePolygonEdgeNormal( u_j, u_{j+1} )        (j + 1 modulo N)
    // return { o, U, u, a }
}
```

## 17. Foot-placement constraint values (convex_region)

<a id="computeregionconstraintvalues-pseudocode"></a>

[eq:perceptive-region-constraint-value](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-region-constraint-value) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeRegionConstraintValues()`](../src/ConstraintsManager.cpp#L362) · Exact · selectable MPC option, off by default.


$$
h_{i,j}=-\big[\mathbf a_j^\top(\mathbf u-\mathbf u_j)+r_{\rm patch}+m_{\rm edge}\big]\ \ge 0
$$

- Inputs: $\mathbf u$ (m), the foot centre in the chart; the region; $r_{\rm patch}$, $m_{\rm edge}$ (m).
- Outputs: $\mathbf h_i$ (m), $N$ rows, feasible when every row is $\ge0$.

```cpp
Eigen::VectorXd computeRegionConstraintValues( const Eigen::Vector2d & chartPosition,
                                               const FootholdRegion &  region,
                                               double                  footprintRadius,
                                               double                  edgeMargin )
{


    // pseudo-code:
    // h_j = -( a_j^T ( u - u_j ) + r_patch + m_edge ),   j = 1, ..., N
}
```

## 18. Foot-placement constraint Jacobian (convex_region)

<a id="computeregionconstraintjacobian-pseudocode"></a>

[eq:perceptive-region-constraint-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-region-constraint-jacobian) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeRegionConstraintJacobian()`](../src/ConstraintsManager.cpp#L387) · Exact · selectable MPC option, off by default.


$$
\partial\mathbf h_i/\partial\mathbf x=-\mathbf A\,\mathbf U^\top\mathbf J_i(\mathbf x)
$$

- Inputs: The region; $\mathbf J_i$, the foot-position Jacobian ($3\times n_x$).
- Outputs: $N\times n_x$; exact, the values are affine in the foot position.

```cpp
Eigen::MatrixXd computeRegionConstraintJacobian( const FootholdRegion &  region,
                                                 const Eigen::MatrixXd & footPositionJacobian )
{


    // pseudo-code:
    // A = [ a_1 ... a_N ]^T
    // dh/dx = -A U^T J_i( x )
}
```

## 19. Trilinear signed distance (swing_collision_avoidance)

<a id="computesigneddistance-pseudocode"></a>

[eq:perceptive-sdf-trilinear](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-trilinear) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSignedDistance()`](../src/ConstraintsManager.cpp#L413) · Exact · selectable MPC option, off by default.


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

## 20. Trilinear signed distance gradient (swing_collision_avoidance)

<a id="computesigneddistancegradient-pseudocode"></a>

[eq:perceptive-sdf-trilinear-gradient](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-trilinear-gradient) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSignedDistanceGradient()`](../src/ConstraintsManager.cpp#L461) · Exact · selectable MPC option, off by default.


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

## 21. Sphere collision value (swing_collision_avoidance)

<a id="computespherecollisionvalue-pseudocode"></a>

[eq:perceptive-link-sdf-clearance](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-link-sdf-clearance) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSphereCollisionValue()`](../src/ConstraintsManager.cpp#L512) · Exact · selectable MPC option, off by default.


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

## 22. Sphere collision Jacobian (swing_collision_avoidance)

<a id="computespherecollisionjacobian-pseudocode"></a>

[eq:perceptive-sdf-clearance-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-clearance-jacobian) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSphereCollisionJacobian()`](../src/ConstraintsManager.cpp#L528) · Exact · selectable MPC option, off by default.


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

## 23. Swing phase of a leg (swing_collision_avoidance activation)

<a id="computeswingphase-pseudocode"></a>

[contract:mpc-swing-clearance](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-clearance) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeSwingPhase()`](../src/ConstraintsManager.cpp#L543) · Exact · selectable MPC option, off by default.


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
- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- R. Tedrake, Underactuated Robotics, Appendix B (multibody dynamics and contact), https://underactuated.csail.mit.edu
- EECE555x_Project_Diagrams, `equations_reference/00_foundations/03_contact_and_friction.md`, `06_terrain_processing/01_terrain_geometry.md`, `09_mpc/02_optimal_control_problem.md`, `09_mpc/06_ocs2_component_interfaces.md` and `09_mpc/proposed/03_ocs2_legged_robot_components.md`.

## Notes

- OCS2's `FrictionConeConstraint::setSurfaceNormalInWorld` throws "not implemented", so the terrain-normal cone is `BuildingBlockFrictionConeConstraint`.
