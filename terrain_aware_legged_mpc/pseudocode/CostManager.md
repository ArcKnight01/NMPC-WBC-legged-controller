# CostManager

[`CostManager.hpp`](../include/terrain_aware_legged_mpc/CostManager.hpp)

![MPC: Optimal Control Problem](../../docs/diagrams/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.svg)

## 1. Compute the state deviation

<a id="computestatetrackingresidual-pseudocode"></a>

[contract:mpc-state-deviation](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-state-deviation) · [`mpc_cost` / `sdev`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computestatetrackingresidual) · [`terrain_aware_legged_mpc::computeStateTrackingResidual()`](../src/CostManager.cpp#L16) · Exact · custom substep.


$$
\delta\mathbf x = \mathbf x - \mathbf x_{\mathrm{ref}}(t)
$$

- Inputs: $\mathbf x \in \mathbb R^{24}$, the candidate state; $\mathbf x_{\mathrm{ref}}(t) \in \mathbb R^{24}$, the state reference from `ReferenceManager.hpp`.
- Outputs: $\delta\mathbf x \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd computeStateTrackingResidual( const Eigen::VectorXd & state,
                                       const Eigen::VectorXd & stateReference )
{


    // pseudo-code:
    // dx = x - x_ref( t )
}
```

A plain difference works for the Euler angles because the observation unwraps the yaw.

## 2. Compute the input deviation

<a id="computeinputtrackingresidual-pseudocode"></a>

[contract:mpc-input-deviation](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-input-deviation) · [`mpc_cost` / `idev`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeinputtrackingresidual) · [`terrain_aware_legged_mpc::computeInputTrackingResidual()`](../src/CostManager.cpp#L31) · Exact · custom substep.


$$
\delta\mathbf u = \mathbf u - \mathbf u_{\mathrm{nom}}(t)
$$

- Inputs: $\mathbf u \in \mathbb R^{24}$, the candidate input; $\mathbf u_{\mathrm{nom}}(t) \in \mathbb R^{24}$, the weight-compensating input reference.
- Outputs: $\delta\mathbf u \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd computeInputTrackingResidual( const Eigen::VectorXd & input,
                                       const Eigen::VectorXd & inputReference )
{


    // pseudo-code:
    // du = u - u_nom( t )
}
```

$\mathbf u_{\mathrm{nom}}$ shares $mg$ over the planned stance feet ($mg/N_{\mathrm{st}}$ each, 37.0 N per foot in four-foot stance on the Go2).

## 3. Compute the input weight

<a id="computeinputweightmatrix-pseudocode"></a>

[contract:mpc-input-weight](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-input-weight) · [`mpc_cost` / `iw`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeinputweightmatrix) · [`terrain_aware_legged_mpc::computeInputWeightMatrix()`](../src/CostManager.cpp#L46) · Exact · custom substep.


$$
\mathbf R = \begin{bmatrix}\mathbf R_f & \mathbf 0 \\ \mathbf 0 & \mathbf J^\top\mathbf R_v\,\mathbf J\end{bmatrix}, \qquad \mathbf J = \begin{bmatrix}\mathbf J_1 \\ \vdots \\ \mathbf J_4\end{bmatrix} \in \mathbb R^{12\times 12}
$$

- Inputs: $\mathbf R_f = 10^{-3}\mathbf I_{12}$, the force weight; $\mathbf R_v = 5\,\mathbf I_{12}$, the foot-velocity weight; $\mathbf J$, the stacked foot Jacobians at the nominal posture.
- Outputs: $\mathbf R \in \mathbb R^{24\times 24}$.

```cpp
Eigen::MatrixXd computeInputWeightMatrix( const Eigen::MatrixXd & forceWeight,
                                    const Eigen::MatrixXd & footVelocityWeight,
                                    const Eigen::MatrixXd & footJacobian )
{


    // pseudo-code:
    // R = [ R_f   0           ]
    //     [ 0     J^T R_v J   ]
    //
    // J = [ J_1; J_2; J_3; J_4 ]        (12 x 12, foot Jacobians at the nominal posture)
}
```

$\tfrac12\mathbf u_j^\top\mathbf J^\top\mathbf R_v\mathbf J\,\mathbf u_j = \tfrac52\sum_i\|\mathbf J_i\mathbf u_j\|^2$ penalizes foot speed relative to the base, not raw joint speed.

## 3a. Pull the foot-velocity weight back to the joint rates

Implemented inline in `computeInputWeightMatrix`. Proposed extraction:

```cpp
Eigen::MatrixXd computeJointVelocityWeightMatrix( const Eigen::MatrixXd & footVelocityWeight,
                                                 const Eigen::MatrixXd & footJacobian );
```

Inputs are $R_v\in\mathbb R^{12\times12}$ in cost per squared m/s and the world-aligned joint-column foot Jacobian $J\in\mathbb R^{12\times12}$ at the nominal posture, mapping rad/s to m/s. Return $J^\top R_v J\in\mathbb R^{12\times12}$ in cost per squared rad/s. The wrapper joins it with the force weight in the existing 24 × 24 block diagonal input matrix.

## 4. Compute the tracking stage cost

<a id="computetrackingstagecost-pseudocode"></a>

[eq:mpc-stage-cost](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-stage-cost) · [`mpc_cost` / `ct`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computetrackingstagecost) · [`terrain_aware_legged_mpc::computeTrackingStageCost()`](../src/CostManager.cpp#L70) · Exact · custom implementation substep.


$$
\ell(\mathbf x, \mathbf u, t) = \tfrac12\,\delta\mathbf x^\top\mathbf Q\,\delta\mathbf x + \tfrac12\,\delta\mathbf u^\top\mathbf R\,\delta\mathbf u
$$

- Inputs: $\delta\mathbf x$, $\delta\mathbf u$; $\mathbf Q \in \mathbb R^{24\times 24}$, the diagonal state weight; $\mathbf R$ from block 3.
- Outputs: $\ell$, the stage cost.

```cpp
double computeTrackingStageCost( const Eigen::VectorXd & stateDeviation,
                         const Eigen::VectorXd & inputDeviation,
                         const Eigen::MatrixXd & stateWeight,
                         const Eigen::MatrixXd & inputWeight )
{


    // pseudo-code:
    // l = 1/2 * dx^T Q dx + 1/2 * du^T R du
}
```

Its quadratic model is exact: gradient $\mathbf Q\delta\mathbf x$, $\mathbf R\delta\mathbf u$ and Hessian $\mathbf Q$, $\mathbf R$.

Interchangeable in the solve: blocks 1 to 4 run as `QuadraticStateInputTrackingCost` (`MpcProblemTerms.md` block 3), or OCS2's `LeggedRobotStateInputQuadraticCost` computes the same cost in one class (`OptimalControlProblem.md` block 2).

## 5. Track the swing-foot positions (tentative)

<a id="computeswingfootcost-pseudocode"></a>

[contract:mpc-swing-position-cost](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-position-cost) · [`mpc_cost` / `cs`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeswingfootcost) · [`terrain_aware_legged_mpc::computeSwingFootCost()`](../src/CostManager.cpp#L87) · Exact · available helper for the tentative cost.


$$
\ell_{\mathrm{swing}} = \tfrac12\sum_{i:\,c_i = 0}\big\|FK_i(\mathbf q) - \mathbf p_i^{\mathrm{ref}}(t)\big\|^2_{\mathbf W_i}
$$

- Inputs: $FK_i(\mathbf q)$ (m), the foot positions; $\mathbf p_i^{\mathrm{ref}}(t)$ (m), the swing-curve positions; $c_i$, the planned contact flags; $\mathbf W_i \in \mathbb R^{3\times 3}$.
- Outputs: $\ell_{\mathrm{swing}}$.

```cpp
double computeSwingFootCost( const std::array<Eigen::Vector3d, 4> & footPositions,
                             const std::array<Eigen::Vector3d, 4> & referenceFootPositions,
                             const ContactFlags &                   contactFlags,
                             const Eigen::Matrix3d &                footPositionWeight )
{


    // pseudo-code:
    // l_swing = 1/2 * sum over i with c_i = 0 of ( p_i - p_i_ref )^T W_i ( p_i - p_i_ref )
}
```

A target-design addition; the running controller tracks only the vertical swing velocity, as a constraint.

$FK_i(\mathbf q)$ comes from `computeFootPositions` (`PredictionModel.md` block 2) or `buildFootKinematics` (`OptimalControlProblem.md` block 3); this cost consumes the positions and does no FK itself.

## 6. Penalize an inequality (relaxed barrier)

<a id="computerelaxedbarrierpenalty-pseudocode"></a>

[contract:mpc-relaxed-barrier](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-relaxed-barrier) · [`mpc_cost` / `rbp`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computerelaxedbarrierpenalty) · [`terrain_aware_legged_mpc::computeRelaxedBarrierPenalty()`](../src/CostManager.cpp#L118) · Exact · custom kernel.


$$
p(h) = \begin{cases} -w\ln h, & h > \delta \\ w\Big(-\ln\delta + \tfrac12\big(\tfrac{h - 2\delta}{\delta}\big)^2 - \tfrac12\Big), & h \le \delta \end{cases}
$$

- Inputs: $h$, an inequality value from `ConstraintsManager.hpp` (the friction cone value); $w$, the barrier weight (0.1); $\delta$, the relaxation (5.0).
- Outputs: $p(h)$, a cost.

```cpp
double computeRelaxedBarrierPenalty( double value, double barrierWeight, double barrierRelaxation )
{


    // pseudo-code:
    // p( h ) = -w * ln( h ),                                                        h > delta
    // p( h ) =  w * ( -ln( delta ) + 1/2 * ( ( h - 2*delta ) / delta )^2 - 1/2 ),   h <= delta
}
```

Value, slope and curvature are continuous at $h = \delta$, so a violated cone costs a finite quadratic amount; $w$ is not the friction coefficient.

In the solve, both friction cone paths are softened by OCS2's `RelaxedBarrierPenalty` inside `StateInputSoftConstraint`, which is this function; this block is the reference for tests.

## 7. Sum the friction cone cost over the stance feet

<a id="computecombinedfrictionconecost-pseudocode"></a>

[contract:mpc-stance-barrier-sum](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-stance-barrier-sum) · [`mpc_cost` / `fcc`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computecombinedfrictionconecost) · [`terrain_aware_legged_mpc::computeCombinedFrictionConeCost()`](../src/CostManager.cpp#L135) · Exact · available custom helper.


$$
\ell_{\mathrm{cone}}(t) = \sum_{i:\,c_i(t) = 1} p\big(h_i(\mathbf x, \mathbf u)\big)
$$

- Inputs: $p(h_i)$, the penalties of the four feet; $\mathbf c$, the planned contact flags at $t$.
- Outputs: $\ell_{\mathrm{cone}}$, the friction cone cost at $t$.

```cpp
double computeCombinedFrictionConeCost( const std::array<double, 4> & penalties,
                                const ContactFlags &          contactFlags )
{


    // pseudo-code:
    // l_cone = sum over i with c_i = 1 of p( h_i )
}
```

Under SQP the cone is soft: a solution may violate it slightly, and the hard form is enforced only by the IPM solver.

OCS2 forms the same sum by adding one `"<foot>_frictionCone"` soft term per foot (`OptimalControlProblem.md` block 4).

## 8. Compute the cost over the horizon

**Analytical (continuous).**

$$
J = \int_{t_0}^{t_0 + T_h}\Big(\ell(\mathbf x, \mathbf u, t) + \ell_{\mathrm{cone}}(t)\Big)\,dt
$$

**Discrete (as computed, rectangle rule over the shooting nodes).**

$$
J \approx \sum_{k=0}^{N-1}\Delta t_k\,\Big(\ell(\mathbf x_k, \mathbf u_k, t_k) + \ell_{\mathrm{cone}}(t_k)\Big), \qquad \Delta t_k = t_{k+1} - t_k
$$

- Inputs: $\ell_k$, the stage costs at the nodes; $\Delta t_k$ (s), the node spacing (about 0.015 s).
- Outputs: $J$, the cost of the horizon ($T_h = 1$ s).

```cpp
double computeHorizonCost( const std::vector<double> & stageCosts,
                           const std::vector<double> & timeSteps )
{


    // pseudo-code:
    // J = sum over k = 0, ..., N - 1 of dt_k * l_k        (no terminal cost)
}
```

There is no terminal cost.

## Sources

- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- C. Feller, C. Ebenbauer, "Relaxed Logarithmic Barrier Function Based Model Predictive Control of Linear Systems," IEEE TAC, 62(3), 1223-1238, 2017. doi:10.1109/TAC.2016.2582040
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/02_optimal_control_problem.md`, `09_mpc/03_sqp_and_hpipm.md`, `09_mpc/proposed/03_ocs2_legged_robot_components.md` and `09_mpc/proposed/06_ocs2_penalties_and_soft_constraints.md`.

## Notes

- Weight values are the Go2 `task.info` ones; $\mathbf Q$ diagonal: $\mathbf h_G/m$ 15, 15, 100, 10, 30, 30; $\mathbf p_b$ 1000, 1000, 1500; $(\psi, \theta, \phi)$ 100, 300, 300; each leg 5, 5, 2.5.
