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

## Sources

- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- R. Tedrake, Underactuated Robotics, Appendix B (multibody dynamics and contact), https://underactuated.csail.mit.edu
- EECE555x_Project_Diagrams, `equations_reference/00_foundations/03_contact_and_friction.md`, `06_terrain_processing/01_terrain_geometry.md`, `09_mpc/02_optimal_control_problem.md`, `09_mpc/06_ocs2_component_interfaces.md` and `09_mpc/proposed/03_ocs2_legged_robot_components.md`.

## Notes

- Blocks 14 to 18 (convex foothold regions) moved to `FootholdRegionConstraints.md` and blocks 19 to 23 (signed distance field collision) to `SwingCollisionConstraints.md` on Dec 7th, 2026.

- OCS2's `FrictionConeConstraint::setSurfaceNormalInWorld` throws "not implemented", so the terrain-normal cone is `BuildingBlockFrictionConeConstraint`.
