# OptimalControlProblem

[`OptimalControlProblem.hpp`](../include/terrain_aware_legged_mpc/OptimalControlProblem.hpp)

![MPC: Optimal Control Problem](../../docs/diagrams/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.svg)

## 1. Set the prediction model

$$
\dot{\mathbf x} = \mathbf f(\mathbf x, \mathbf u) = \Big(\frac{d}{dt}\frac{\mathbf h_G}{m},\ \dot{\mathbf q}_b,\ \dot{\mathbf q}_j\Big)
$$

- Inputs: the problem; the robot model; the centroidal model information (24 states, 24 inputs, $m$, foot frames); the model settings (CppAD folder, recompile flag).
- Outputs: `problem.dynamicsPtr`, the flow map of `PredictionModel.hpp` with generated derivatives.

```cpp
void setPredictionModel( ocs2::OptimalControlProblem &             problem,
                         const ocs2::PinocchioInterface &          pinocchioInterface,
                         const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                         const ocs2::legged_robot::ModelSettings & modelSettings )
{


    // pseudo-code:
    // problem.dynamicsPtr.reset( new ocs2::legged_robot::LeggedRobotDynamicsAD( pinocchioInterface,
    //                                                                           centroidalModelInfo,
    //                                                                           "dynamics",
    //                                                                           modelSettings ) );
}
```

With `recompileLibrariesCppAd` false a changed URDF or mass silently loads the old generated library; delete the folder after any model change.

## 2. Set the tracking cost

$$
\ell(\mathbf x, \mathbf u, t) = \tfrac12\big(\mathbf x - \mathbf x_{\mathrm{ref}}(t)\big)^\top\mathbf Q\big(\mathbf x - \mathbf x_{\mathrm{ref}}(t)\big) + \tfrac12\big(\mathbf u - \mathbf u_{\mathrm{nom}}(t)\big)^\top\mathbf R\big(\mathbf u - \mathbf u_{\mathrm{nom}}(t)\big)
$$

- Inputs: the problem; $\mathbf Q$, $\mathbf R \in \mathbb R^{24\times 24}$; the centroidal model information; the reference manager.
- Outputs: `problem.costPtr` with the term `"baseTrackingCost"`, the stage cost of `CostManager.hpp`.

```cpp
void setTrackingCost( ocs2::OptimalControlProblem &                              problem,
                      const Eigen::MatrixXd &                                    stateWeight,
                      const Eigen::MatrixXd &                                    inputWeight,
                      const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                      const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager )
{


    // pseudo-code:
    // problem.costPtr->add( "baseTrackingCost",
    //                       std::make_unique<ocs2::legged_robot::LeggedRobotStateInputQuadraticCost>( Q, R,
    //                                                                                                 centroidalModelInfo,
    //                                                                                                 referenceManager ) );
}
```

`LeggedRobotStateInputQuadraticCost` builds $\mathbf u_{\mathrm{nom}}$ itself from the planned contact flags and ignores the input knots of the targets.

## 3. Build the foot kinematics

$$
\mathbf p_i = FK_i\big(\mathbf q(\mathbf x)\big), \qquad \dot{\mathbf p}_i = \mathbf J_i\big(\mathbf q(\mathbf x)\big)\,\mathbf v(\mathbf x, \mathbf u)
$$

- Inputs: the robot model; the centroidal model information; the model settings; the foot frame name.
- Outputs: the foot position and velocity as functions of $(\mathbf x, \mathbf u)$, with CppAD derivatives.

```cpp
std::unique_ptr<ocs2::EndEffectorKinematics<ocs2::scalar_t>> buildFootKinematics( const ocs2::PinocchioInterface &          pinocchioInterface,
                                                                                  const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                                                                                  const ocs2::legged_robot::ModelSettings & modelSettings,
                                                                                  const std::string &                       footName )
{


    // pseudo-code:
    // infoCppAd             = centroidalModelInfo.toCppAd()
    // pinocchioMappingCppAd = ocs2::CentroidalModelPinocchioMappingCppAd( infoCppAd )
    // velocityUpdate        = [ & ]( state, pinocchioInterfaceAd )
    //                         {
    //                             q = ocs2::centroidal_model::getGeneralizedCoordinates( state, infoCppAd )
    //                             ocs2::updateCentroidalDynamics( pinocchioInterfaceAd, infoCppAd, q )
    //                         }
    //
    // return std::make_unique<ocs2::PinocchioEndEffectorKinematicsCppAd>( pinocchioInterface, pinocchioMappingCppAd,
    //                                                                    { footName }, stateDim, inputDim,
    //                                                                    velocityUpdate, footName,
    //                                                                    modelFolderCppAd, recompileLibrariesCppAd,
    //                                                                    verboseCppAd )
}
```

$\mathbf v(\mathbf x, \mathbf u)$ is the generalized velocity recovered from the momentum, so the foot velocity depends on the forces through $\mathbf h_G$.

## 4. Set the soft friction cone

$$
\ell_{\mathrm{cone}} = \sum_{i:\,c_i = 1} p\Big(\mu\,f^C_{i,z} - \sqrt{(f^C_{i,x})^2 + (f^C_{i,y})^2 + \epsilon^2}\Big)
$$

- Inputs: the problem; the reference manager; the centroidal model information; $\mu = 0.3$, $\epsilon^2 = 25$ N², $w = 0.1$, $\delta = 5.0$; the foot index and name.
- Outputs: `problem.softConstraintPtr` with the term `"<foot>_frictionCone"`: the cone of `ConstraintsManager.hpp` penalized by the barrier of `CostManager.hpp`.

```cpp
void setFrictionConeConstraint( ocs2::OptimalControlProblem &                              problem,
                                const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                                const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                const OptimalControlProblemParameters &                    parameters,
                                std::size_t                                                contactIndex,
                                const std::string &                                        footName )
{


    // pseudo-code:
    // frictionCone = std::make_unique<ocs2::legged_robot::FrictionConeConstraint>(
    //                    referenceManager,
    //                    ocs2::legged_robot::FrictionConeConstraint::Config( mu, epsilon^2 ),
    //                    contactIndex, centroidalModelInfo )
    //
    // penalty      = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( w, delta ) )
    //
    // problem.softConstraintPtr->add( footName + "_frictionCone",
    //                                 std::make_unique<ocs2::StateInputSoftConstraint>( std::move( frictionCone ),
    //                                                                                   std::move( penalty ) ) )
    //
    // terrain-aware target: our own cone in the contact frame R_WC from the planned normal,
    // because FrictionConeConstraint::setSurfaceNormalInWorld throws "not implemented"
}
```

The OCS2 class evaluates the cone in the world frame; the terrain-aware cone needs our own constraint class.

## 5. Set the contact equalities

$$
c_i = 0:\ \ \mathbf f_i = \mathbf 0,\ \ \dot p_{i,z} - \dot p^{\mathrm{ref}}_{i,z}(t) = 0, \qquad c_i = 1:\ \ \mathbf J_i(\mathbf q)\,\dot{\mathbf q} = \mathbf 0
$$

- Inputs: the problem; the reference manager; the centroidal model information; the foot kinematics; the foot index and name.
- Outputs: `problem.equalityConstraintPtr` with `"<foot>_zeroForce"`, `"<foot>_zeroVelocity"` and `"<foot>_normalVelocity"`.

```cpp
void setContactConstraints( ocs2::OptimalControlProblem &                              problem,
                            const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                            const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                            const ocs2::EndEffectorKinematics<ocs2::scalar_t> &        footKinematics,
                            std::size_t                                                contactIndex,
                            const std::string &                                        footName )
{


    // pseudo-code:
    // problem.equalityConstraintPtr->add( footName + "_zeroForce",
    //     std::make_unique<ocs2::legged_robot::ZeroForceConstraint>( referenceManager, contactIndex,
    //                                                                centroidalModelInfo ) )
    //
    // problem.equalityConstraintPtr->add( footName + "_zeroVelocity",
    //     std::make_unique<ocs2::legged_robot::ZeroVelocityConstraintCppAd>( referenceManager, footKinematics,
    //                                                                        contactIndex ) )
    //
    // problem.equalityConstraintPtr->add( footName + "_normalVelocity",
    //     std::make_unique<ocs2::legged_robot::NormalVelocityConstraintCppAd>( referenceManager, footKinematics,
    //                                                                          contactIndex ) )
}
```

Each term asks the reference manager for $c_i(t)$, so a foot contributes 3 equality rows in stance and 4 in swing.

## 6. Set the shared pre-computation

$$
\big\{\mathbf p_i(\mathbf q),\ \dot{\mathbf p}_i,\ \dot p^{\mathrm{ref}}_{i,z}(t)\big\}_{i=1}^{4}\ \ \text{computed once per node and shared by the terms}
$$

- Inputs: the problem; the robot model; the centroidal model information; the reference manager (its swing trajectory planner); the model settings.
- Outputs: `problem.preComputationPtr`.

```cpp
void setPreComputation( ocs2::OptimalControlProblem &                              problem,
                        const ocs2::PinocchioInterface &                           pinocchioInterface,
                        const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                        const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                        const ocs2::legged_robot::ModelSettings &                  modelSettings )
{


    // pseudo-code:
    // problem.preComputationPtr.reset( new ocs2::legged_robot::LeggedRobotPreComputation(
    //                                      pinocchioInterface, centroidalModelInfo,
    //                                      *referenceManager.getSwingTrajectoryPlanner(), modelSettings ) );
}
```

It also rebuilds the normal-velocity constraint configuration from the swing splines at every request.

## 7. Build the optimal control problem

**Analytical (continuous).**

$$
\begin{aligned}
\min_{\mathbf x(\cdot),\,\mathbf u(\cdot)}\ \ & \int_{t_0}^{t_0 + T_h}\Big(\ell(\mathbf x, \mathbf u, t) + \ell_{\mathrm{cone}}(\mathbf x, \mathbf u, t)\Big)\,dt \\
\text{s.t.}\ \ & \mathbf x(t_0) = \mathbf x_{\mathrm{est}}, \qquad \dot{\mathbf x} = \mathbf f(\mathbf x, \mathbf u), \qquad \mathbf g_1(\mathbf x, \mathbf u, t) = \mathbf 0
\end{aligned}
$$

**Discrete (as computed by SQP, multiple shooting with RK2).**

$$
\begin{aligned}
\min_{\mathbf x_{0:N},\,\mathbf u_{0:N-1}}\ \ & \sum_{k=0}^{N-1}\Delta t_k\Big(\ell(\mathbf x_k, \mathbf u_k, t_k) + \ell_{\mathrm{cone}}(\mathbf x_k, \mathbf u_k, t_k)\Big) \\
\text{s.t.}\ \ & \mathbf x_0 = \mathbf x_{\mathrm{est}}, \qquad \mathbf x_{k+1} = \mathbf F_k(\mathbf x_k, \mathbf u_k), \qquad \mathbf g_1(\mathbf x_k, \mathbf u_k, t_k) = \mathbf 0
\end{aligned}
$$

- Inputs: the robot model; the centroidal model information; the reference manager; the model settings; $\mathbf Q$, $\mathbf R$, $\mu$, $\epsilon^2$, $w$, $\delta$.
- Outputs: `ocs2::OptimalControlProblem`, handed to `ocs2::SqpMpc` with the initializer and the reference manager.

```cpp
ocs2::OptimalControlProblem buildOptimalControlProblem( const ocs2::PinocchioInterface &                           pinocchioInterface,
                                                        const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                                        const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                                                        const ocs2::legged_robot::ModelSettings &                  modelSettings,
                                                        const OptimalControlProblemParameters &                    parameters )
{


    // pseudo-code:
    // ocs2::OptimalControlProblem problem
    //
    // setPredictionModel( problem, pinocchioInterface, centroidalModelInfo, modelSettings )
    // setTrackingCost( problem, Q, R, centroidalModelInfo, referenceManager )
    //
    // for i = 0, ..., 3 ( FL, FR, RL, RR ):
    //     footKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo, modelSettings, foot_i )
    //     setFrictionConeConstraint( problem, referenceManager, centroidalModelInfo, parameters, i, foot_i )
    //     setContactConstraints( problem, referenceManager, centroidalModelInfo, *footKinematics, i, foot_i )
    //
    // setPreComputation( problem, pinocchioInterface, centroidalModelInfo, referenceManager, modelSettings )
    //
    // no final cost; the solver points problem.targetTrajectoriesPtr at the reference manager's targets
}
```

The solver copies the problem once per thread, so every term must be cloneable and read run-time data only through the reference manager.

## Sources

- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- OCS2 `ocs2_legged_robot/src/LeggedRobotInterface.cpp`, `setupOptimalConrolProblem`, the upstream assembly these stubs follow.
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/02_optimal_control_problem.md`, `09_mpc/03_sqp_and_hpipm.md` and `09_mpc/05_ocs2_problem_setup.md`.

## Notes

- Self-collision (`stateSoftConstraintPtr`) is in the running controller but not in upstream `ocs2_legged_robot`; it is left out here.
