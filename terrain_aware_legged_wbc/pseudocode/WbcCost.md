# WbcCost

Implementation: [`WbcCost.cpp`](../src/WbcCost.cpp). See [implementation review](ImplementationReview.md) for unresolved decisions and caller preconditions.

[`WbcCost.hpp`](../include/terrain_aware_legged_wbc/WbcCost.hpp)

Diagram key `wbc_cost` under `wbc` (Cost). The updated export is pending.

The implemented motion helpers feed the proposed [desired-motion branch](wbc_pseudo.md#wbc-d1-finish-desired-motion). [WbcModelEvaluation](WbcModelEvaluation.md#wbc-m2-desired-reconstruction) specifies the preceding configuration-only map. The implemented task builders and weighting helper feed proposed [`buildWbcCost`](wbc_pseudo.md#wbc-q1-compose-solve-and-validate).

## 1. Compute the desired configuration

<a id="getdesiredconfigurationfromplannedstate-pseudocode"></a>

[eq:wbc-desired-configuration](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#eq:wbc-desired-configuration) · [`wbc_model` / `drec`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-getdesiredconfigurationfromplannedstate) · [`terrain_aware_legged_wbc::getDesiredConfigurationFromPlannedState()`](../src/WbcCost.cpp#L24) · Exact · live custom path.


$$
\mathbf q^* = \mathbf x^*_{6:24} = (\mathbf p_b^*,\ \boldsymbol\theta_b^*,\ \mathbf q_j^*)
$$

- Inputs: $\mathbf x^*(t)$, the planned centroidal state at the WBC tick, from the `mpc_policy` message.
- Outputs: $\mathbf q^* \in \mathbb R^{18}$.

```cpp
Eigen::VectorXd getDesiredConfigurationFromPlannedState( const Eigen::VectorXd & plannedState )
{


    // pseudo-code:
    // q_star = x_star.segment( 6, 18 )        (base position, ZYX Euler angles, 12 joints)
}
```

The MPC and WBC are two nodes, so $\mathbf x^*(t)$ and $\mathbf u^*(t)$ come from the WBC node interpolating the received policy at its own tick time.

## 2. Compute the desired generalized velocity

<a id="computedesiredgeneralizedvelocity-pseudocode"></a>

[eq:wbc-desired-generalized-velocity](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#eq:wbc-desired-generalized-velocity) · [`wbc_model` / `dvel`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredgeneralizedvelocity) · [`terrain_aware_legged_wbc::computeDesiredGeneralizedVelocity()`](../src/WbcCost.cpp#L98) · Exact · live custom path.


$$
\dot{\mathbf q}^* = \Big(\mathbf A_b^{-1}\big(m\,\mathbf x^*_{0:6} - \mathbf A_j\,\mathbf u^*_{12:24}\big),\ \mathbf u^*_{12:24}\Big), \qquad \mathbf A_G(\mathbf q^*) = [\mathbf A_b\ \mathbf A_j]
$$

- Inputs: $\mathbf x^*$, $\mathbf u^*$ from the policy; $\mathbf A_G(\mathbf q^*)$, the centroidal momentum matrix at the desired configuration (`pinocchio::computeCentroidalMap`); $m$, the total mass.
- Outputs: $\dot{\mathbf q}^* \in \mathbb R^{18}$.

```cpp
Eigen::VectorXd computeDesiredGeneralizedVelocity( const Eigen::VectorXd &              plannedState,
                                        const Eigen::VectorXd &              plannedInput,
                                        const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                        double                               totalMass )
{


    // pseudo-code:
    // A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
    // qdot_j_star = u_star.segment( 12, 12 )
    //
    // qdot_b_star = A_b.inverse() * ( m * x_star.segment( 0, 6 ) - A_j * qdot_j_star )
    //
    // return [ qdot_b_star, qdot_j_star ]
}
```

The MPC state carries normalized momentum $\mathbf h_G/m$, not a base velocity, so the base velocity is recovered from the momentum.

## 3. Compute the desired model terms

<a id="computedesiredmodelterms-pseudocode"></a>

[contract:wbc-desired-model](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#contract:wbc-desired-model) · [`wbc_model` / `dmt`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredmodelterms) · [`terrain_aware_legged_wbc::computeDesiredModelTerms()`](../src/WbcCost.cpp#L123) · Exact · live custom path.


$$
\mathbf A_G(\mathbf q^*), \qquad \dot{\mathbf A}_G(\mathbf q^*, \dot{\mathbf q}^*), \qquad \mathbf p_G^* = \mathbf p_G(\mathbf q^*), \qquad \mathbf p_i^* = FK_i(\mathbf q^*), \qquad \dot{\mathbf p}_i^* = \mathbf J_i(\mathbf q^*)\,\dot{\mathbf q}^*
$$

- Inputs: the Pinocchio model; a second Pinocchio data for the desired state; $\mathbf q^*$, $\dot{\mathbf q}^*$ from blocks 1 and 2.
- Outputs: the centroidal momentum matrix and its rate, the desired centre of mass, and the desired foot positions and velocities.

```cpp
DesiredModelTerms computeDesiredModelTerms( const pinocchio::Model & model,
                                            pinocchio::Data &        data,
                                            const Eigen::VectorXd &  qStar,
                                            const Eigen::VectorXd &  qdotStar )
{


    // pseudo-code:
    // pinocchio::forwardKinematics( model, data, q_star, qdot_star )
    // pinocchio::computeJointJacobians( model, data, q_star )
    // pinocchio::updateFramePlacements( model, data )
    //
    // pinocchio::dccrba( model, data, q_star, qdot_star )
    // A_G    = data.Ag
    // Adot_G = data.dAg
    // p_G    = pinocchio::centerOfMass( model, data, q_star )
    //
    // for each foot i ( FL, FR, RL, RR ):
    //     p_i_star    = data.oMf[ footFrame_i ].translation()
    //     pdot_i_star = rows 0:3 of pinocchio::getFrameJacobian( model, data, footFrame_i, LOCAL_WORLD_ALIGNED ) * qdot_star
}
```

The desired model has its own Pinocchio data, so evaluating it never overwrites the measured terms the constraints use.

## 4. Compute the desired momentum rate

<a id="computedesiredcentroidalmomentumratefromplannedcontactforces-pseudocode"></a>

[eq:wbc-desired-momentum-rate](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-desired-momentum-rate) · [`wbc_desired_motion` / `dmr`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredcentroidalmomentumratefromplannedcontactforces) · [`terrain_aware_legged_wbc::computeDesiredCentroidalMomentumRateFromPlannedContactForces()`](../src/WbcCost.cpp#L210) · Exact · live custom path.


$$
\dot{\mathbf h}_G^* = \begin{bmatrix} m\mathbf g + \sum_i\mathbf f_i^* \\ \sum_i(\mathbf p_i^* - \mathbf p_G^*)\times\mathbf f_i^* \end{bmatrix}
$$

- Inputs: $\mathbf f_i^* = \mathbf u^*_{3i:3i+3}$, the planned contact forces; $\mathbf p_i^*$, $\mathbf p_G^*$, the desired foot positions and centre of mass from block 3; $m$; $\mathbf g = (0, 0, -9.81)$.
- Outputs: $\dot{\mathbf h}_G^* \in \mathbb R^6$, linear then angular, unnormalized.

```cpp
Eigen::Matrix<double, 6, 1> computeDesiredCentroidalMomentumRateFromPlannedContactForces( const Eigen::VectorXd &                plannedInput,
                                                        const std::array<Eigen::Vector3d, 4> & desiredFootPositions,
                                                        const Eigen::Vector3d &                desiredComPosition,
                                                        double                                 totalMass )
{


    // pseudo-code:
    // hdot_lin = m * g
    // hdot_ang = 0
    //
    // for each foot i:
    //     f_i       = u_star.segment( 3*i, 3 )
    //     hdot_lin += f_i
    //     hdot_ang += ( p_i_star - p_G_star ).cross( f_i )
    //
    // return [ hdot_lin, hdot_ang ]
}
```

A swing foot has $\mathbf f_i^* = \mathbf 0$ in the plan, so every foot can be summed.

## 5. Compute the desired joint acceleration

<a id="computedesiredjointacceleration-pseudocode"></a>

[eq:wbc-joint-rate-difference](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-joint-rate-difference) · [`wbc_desired_motion` / `joint`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredjointacceleration) · [`terrain_aware_legged_wbc::computeDesiredJointAcceleration()`](../src/WbcCost.cpp#L234) · Exact · live after predecessor admission.


**Analytical (continuous).**

$$
\ddot{\mathbf q}_j^*(t) = \frac{d}{dt}\dot{\mathbf q}_j^*(t)
$$

**Discrete (as computed, backward difference).**

$$
\ddot{\mathbf q}_j^* \approx \frac{\dot{\mathbf q}_j^*(t) - \dot{\mathbf q}_j^*(t - \Delta t)}{\Delta t}
$$

- Inputs: $\dot{\mathbf q}_j^*(t) = \mathbf u^*_{12:24}$; $\dot{\mathbf q}_j^*(t - \Delta t)$, the value kept from the previous tick; $\Delta t$, the supplied interval (s).
- Outputs: $\ddot{\mathbf q}_j^* \in \mathbb R^{12}$.

```cpp
Eigen::Matrix<double, 12, 1> computeDesiredJointAcceleration( const Eigen::Matrix<double, 12, 1> & desiredJointVelocity,
                                                              const Eigen::Matrix<double, 12, 1> & previousDesiredJointVelocity,
                                                              double                               period )
{


    // pseudo-code:
    // qddot_j_star = ( qdot_j_star - qdot_j_star_prev ) / dt        (dt > 0, finite; otherwise rejected)
    //
    // return qddot_j_star
}
```

As of 2026-12-06 the helper is pure: the node keeps the previous accepted sample (time, mode, rates), advances it on every admitted policy sample, and calls this only for a same-mode, same-phase predecessor within `state_max_age`.

A discontinuous policy change can produce a large difference. The proposed history owner and its open decisions are described in [WBC-D1](wbc_pseudo.md#wbc-d1-finish-desired-motion).

## 6. Compute the desired base acceleration

<a id="computedesiredbaseacceleration-pseudocode"></a>

[eq:wbc-base-acceleration](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-base-acceleration) · [`wbc_desired_motion` / `dba`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computedesiredbaseacceleration) · [`terrain_aware_legged_wbc::computeDesiredBaseAcceleration()`](../src/WbcCost.cpp#L255) · Exact · live custom path.


$$
\dot{\mathbf h}_G = \mathbf A_b\ddot{\mathbf q}_b + \mathbf A_j\ddot{\mathbf q}_j + \dot{\mathbf A}_G\dot{\mathbf q} \;\Rightarrow\; \ddot{\mathbf q}_b^* = \mathbf A_b^{-1}\big(\dot{\mathbf h}_G^* - \dot{\mathbf A}_G\,\dot{\mathbf q}^* - \mathbf A_j\,\ddot{\mathbf q}_j^*\big)
$$

- Inputs: $\dot{\mathbf h}_G^*$ from block 4; $\ddot{\mathbf q}_j^*$ from block 5; $\dot{\mathbf q}^*$ from block 2; $\mathbf A_G$, $\dot{\mathbf A}_G$ from block 3.
- Outputs: $\ddot{\mathbf q}_b^* \in \mathbb R^6$.

```cpp
Eigen::Matrix<double, 6, 1> computeDesiredBaseAcceleration( const Eigen::Matrix<double, 6, 1> &  desiredMomentumRate,
                                                            const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                                            const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrixRate,
                                                            const Eigen::VectorXd &              desiredVelocity,
                                                            const Eigen::Matrix<double, 12, 1> & desiredJointAcceleration )
{


    // pseudo-code:
    // A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
    //
    // qddot_b_star = A_b.inverse() * ( hdot_G_star - Adot_G * qdot_star - A_j * qddot_j_star )
}
```

$\mathbf A_b$ is invertible, so the base acceleration that reproduces the planned momentum rate is unique.

## 7. Build the base acceleration task

<a id="buildbaseaccelerationtrackingtask-pseudocode"></a>

[eq:wbc-base-acceleration-task](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-base-acceleration-task) · [`wbc_cost` / `t_b`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildbaseaccelerationtrackingtask) · [`terrain_aware_legged_wbc::buildBaseAccelerationTrackingTask()`](../src/WbcCost.cpp#L274) · Exact · live custom path.


$$
\begin{bmatrix}\mathbf I_6 & \mathbf 0_{6\times36}\end{bmatrix}\mathbf z = \ddot{\mathbf q}_b^*
$$

- Inputs: $\ddot{\mathbf q}_b^*$ from block 6.
- Outputs: 6 task rows.

```cpp
Task buildBaseAccelerationTrackingTask( const Eigen::Matrix<double, 6, 1> & desiredBaseAcceleration )
{


    // pseudo-code:
    // A = zeros( 6, 42 )
    // A.block( 0, 0, 6, 6 ) = I_6
    //
    // b = qddot_b_star
    //
    // return Task{ A, b }
}
```

This is how the planned momentum, which the MPC optimized, reaches the torques.

## 8. Compute the swing foot acceleration command

<a id="computeswingfootaccelerationcommand-pseudocode"></a>

[eq:wbc-swing-acceleration-command](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-swing-acceleration-command) · [`wbc_cost` / `cpd`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeswingfootaccelerationcommand) · [`terrain_aware_legged_wbc::computeSwingFootAccelerationCommand()`](../src/WbcCost.cpp#L293) · Exact · live custom path.


$$
\mathbf a_i^{\mathrm{cmd}} = k_p\,(\mathbf p_i^* - \mathbf p_i) + k_d\,(\dot{\mathbf p}_i^* - \dot{\mathbf p}_i), \qquad \mathbf p_i^* = FK_i(\mathbf q^*), \quad \dot{\mathbf p}_i^* = \mathbf J_i(\mathbf q^*)\,\dot{\mathbf q}^*
$$

- Inputs: $\mathbf p_i^*$, $\dot{\mathbf p}_i^*$ from block 3; $\mathbf p_i$, $\dot{\mathbf p}_i = \mathbf J_i\dot{\mathbf q}$ from the measured model; $k_p$ (s⁻²), $k_d$ (s⁻¹), both supplied by the caller.
- Outputs: $\mathbf a_i^{\mathrm{cmd}} \in \mathbb R^3$ (m/s²).

```cpp
Eigen::Vector3d computeSwingFootAccelerationCommand( const Eigen::Vector3d & desiredFootPosition,
                                                     const Eigen::Vector3d & desiredFootVelocity,
                                                     const Eigen::Vector3d & footPosition,
                                                     const Eigen::Vector3d & footVelocity,
                                                     double                  kp,
                                                     double                  kd )
{


    // pseudo-code:
    // a_cmd = kp * ( p_i_star - p_i ) + kd * ( pdot_i_star - pdot_i )        (no feedforward pddot_i_star)
}
```

For the legubiao reference gains $k_p=350$ and $k_d=37$, and with the task held exactly, the foot error has $\omega_n = \sqrt{k_p} \approx 18.7$ rad/s and $\zeta = k_d/(2\sqrt{k_p}) \approx 0.99$.

## 9. Build the swing foot task

<a id="buildswingfootaccelerationtrackingtask-pseudocode"></a>

[eq:wbc-swing-acceleration-task](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-swing-acceleration-task) · [`wbc_cost` / `t_sw`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildswingfootaccelerationtrackingtask) · [`terrain_aware_legged_wbc::buildSwingFootAccelerationTrackingTask()`](../src/WbcCost.cpp#L312) · Exact · live custom path.


$$
\ddot{\mathbf p}_i = \mathbf J_i\ddot{\mathbf q} + \dot{\mathbf J}_i\dot{\mathbf q} = \mathbf a_i^{\mathrm{cmd}} \;\Longleftrightarrow\; \begin{bmatrix}\mathbf J_i & \mathbf 0 & \mathbf 0\end{bmatrix}\mathbf z = \mathbf a_i^{\mathrm{cmd}} - \dot{\mathbf J}_i\dot{\mathbf q}, \qquad c_i = 0
$$

- Inputs: $\mathbf J_i$, $\dot{\mathbf J}_i\dot{\mathbf q}$ from the measured model; $\mathbf a_i^{\mathrm{cmd}}$ from block 8; $\mathbf c$, the contact flags of $\mathrm{mode}^*(t)$.
- Outputs: $3(4 - N_{\mathrm{st}})$ task rows.

```cpp
Task buildSwingFootAccelerationTrackingTask( const MeasuredModelTerms &              measured,
                         const std::array<Eigen::Vector3d, 4> &  accelerationCommands,
                         const ContactFlags &                    contactFlags )
{


    // pseudo-code:
    // A = zeros( 3*( 4 - N_st ), 42 ), b = zeros( 3*( 4 - N_st ) )
    //
    // row = 0
    // for each foot i with c_i = 0:
    //     A.block( row, 0, 3, 18 ) = J_i
    //     b.segment( row, 3 )      = a_cmd_i - JdotQdot_i
    //     row += 3
    //
    // return Task{ A, b }
}
```

Stance feet are held by the hard no-acceleration constraint instead, so only swing feet get a task.

## 10. Build the contact force task

<a id="buildcontactforcetrackingtask-pseudocode"></a>

[eq:wbc-contact-force-task](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-contact-force-task) · [`wbc_cost` / `t_f`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildcontactforcetrackingtask) · [`terrain_aware_legged_wbc::buildContactForceTrackingTask()`](../src/WbcCost.cpp#L347) · Exact · live custom path.


$$
\begin{bmatrix}\mathbf 0_{12\times18} & \mathbf I_{12} & \mathbf 0_{12\times12}\end{bmatrix}\mathbf z = \mathbf f^* = \mathbf u^*_{0:12}
$$

- Inputs: $\mathbf u^*$, the planned input.
- Outputs: 12 task rows.

```cpp
Task buildContactForceTrackingTask( const Eigen::VectorXd & plannedInput )
{


    // pseudo-code:
    // A = zeros( 12, 42 )
    // A.block( 0, 18, 12, 12 ) = I_12
    //
    // b = u_star.segment( 0, 12 )
    //
    // return Task{ A, b }
}
```

A small weight keeps the forces near the plan without overriding the base and swing tasks.

## 11. Weight a task

<a id="computeweightedtask-pseudocode"></a>

[eq:wbc-weighted-task-stack](../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/02_tasks_and_weighted_qp.md#eq:wbc-weighted-task-stack) · [`wbc_cost` / `wt`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeweightedtask) · [`terrain_aware_legged_wbc::computeWeightedTask()`](../src/WbcCost.cpp#L366) · Exact · live custom path.


$$
\min_{\mathbf z}\ \sum_r w_r\,\big\|\mathbf A_r\mathbf z - \mathbf b_r\big\|^2 = \min_{\mathbf z}\ \sum_r \big\|\sqrt{w_r}\,\mathbf A_r\mathbf z - \sqrt{w_r}\,\mathbf b_r\big\|^2
$$

- Inputs: a task $(\mathbf A_r, \mathbf b_r)$; $w_r$, its cost weight.
- Outputs: the task with both sides scaled by $\sqrt{w_r}$.

```cpp
Task computeWeightedTask( const Task & task, double weight )
{


    // pseudo-code:
    // s = sqrt( w_r )
    //
    // return Task{ s * A_r, s * b_r }
}
```

Reference parity converts legubiao row multipliers to cost weights: swing foot $10^4$, base acceleration 1, contact force 0.0025. Custom runtime weights remain open.

## Sources

- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 4688-4695, 2021. doi:10.1109/LRA.2021.3068908
- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 3402-3421, 2023. doi:10.1109/TRO.2023.3275384
- S. Kuindersma, F. Permenter, R. Tedrake, "An efficiently solvable quadratic program for stabilizing dynamic locomotion," IEEE ICRA, 2014. doi:10.1109/ICRA.2014.6907230
- J. Carpentier et al., Pinocchio, https://github.com/stack-of-tasks/pinocchio (`dccrba`)
- Q. Liao et al., legged_control, https://github.com/qiayuanl/legged_control (`legged_wbc/src/WbcBase.cpp`, `WeightedWbc.cpp`)
- EECE555x_Project_Diagrams, `equations_reference/10_wbc/01_model_evaluation_and_constraints.md`, `10_wbc/02_tasks_and_weighted_qp.md` and `10_wbc/proposed/01_legubiao_weighted_wbc.md`.

## Notes

- The legubiao reference uses direct row multipliers, so its values 100, 1, 0.05 are cost weights $10^4$, 1, 0.0025; weights are not interchangeable between the two conventions.
- Blocks 1 to 6 evaluate the desired model; blocks 7 to 10 are the tasks; `DesiredModelTerms` holds the block 3 outputs; the stacked weighted tasks become $\mathbf H$ and $\mathbf g$ in `WbcQpAssembly.md`.
