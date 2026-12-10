# FootholdRegionConstraints

[`FootholdRegionConstraints.hpp`](../include/terrain_aware_legged_mpc/FootholdRegionConstraints.hpp)

![MPC: Optimal Control Problem](../../docs/diagrams/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.svg)

The convex foothold region option of the MPC (`foothold_mode convex_region`): the planner supplies a convex polygon on the landing plane, and the touchdown foot position is kept inside it by one half-space per edge, applied as a relaxed barrier at the touchdown event (`OptimalControlProblem.md`, `RegionPlacementConstraint`). The contact tangents come from `ConstraintsManager.md` blocks 4 and 5.

## 1. Express a point in the region's plane chart (convex_region)

<a id="computeplanechartcoordinates-pseudocode"></a>

[eq:perceptive-plane-chart](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-plane-chart) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computePlaneChartCoordinates()`](../src/FootholdRegionConstraints.cpp#L16) · Exact · selectable MPC option, off by default.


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

## 2. Outward normal of a region edge (convex_region)

<a id="computepolygonedgenormal-pseudocode"></a>

[eq:perceptive-polygon-edge-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-polygon-edge-normal) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computePolygonEdgeNormal()`](../src/FootholdRegionConstraints.cpp#L32) · Exact · selectable MPC option, off by default.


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

## 3. Build a foothold's convex region (convex_region)

<a id="buildfootholdregion-pseudocode"></a>

[eq:perceptive-polygon-edge-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-polygon-edge-normal) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::buildFootholdRegion()`](../src/FootholdRegionConstraints.cpp#L51) · Exact · selectable MPC option, off by default.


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

## 4. Foot-placement constraint values (convex_region)

<a id="computeregionconstraintvalues-pseudocode"></a>

[eq:perceptive-region-constraint-value](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-region-constraint-value) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeRegionConstraintValues()`](../src/FootholdRegionConstraints.cpp#L101) · Exact · selectable MPC option, off by default.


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

## 5. Foot-placement constraint Jacobian (convex_region)

<a id="computeregionconstraintjacobian-pseudocode"></a>

[eq:perceptive-region-constraint-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-region-constraint-jacobian) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::computeRegionConstraintJacobian()`](../src/FootholdRegionConstraints.cpp#L126) · Exact · selectable MPC option, off by default.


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

## Sources

- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md`, Sec. 7.

## Notes

- Moved from `ConstraintsManager.md` blocks 14 to 18 on Dec 7th, 2026, so that each file holds one diagram-level constraint group; the math and pseudocode are unchanged.
