# OptimalControlProblem

[`OptimalControlProblem.hpp`](../include/terrain_aware_legged_mpc/OptimalControlProblem.hpp)

![MPC: Optimal Control Problem](../../docs/diagrams/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.svg)

Every term has two interchangeable implementations, picked per term by `ProblemImplementation` (set in the implementation-choices block of `MpcNode`'s constructor, REVIEW; OCS2 by default): OCS2's class, or the building-block class of [`BuildingBlockTerms.md`](BuildingBlockTerms.md), which runs this package's functions step by step.

## 1. Set the prediction model

<a id="setpredictionmodel-pseudocode"></a>

[contract:mpc-dynamics-selection](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-dynamics-selection) · [`mpc_ocp` / `pm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-setpredictionmodel) · [`terrain_aware_legged_mpc::setPredictionModel()`](../src/OptimalControlProblem.cpp#L250) · Exact · live selectable implementations.


$$
\dot{\mathbf x} = \mathbf f(\mathbf x, \mathbf u) = \Big(\frac{d}{dt}\frac{\mathbf h_G}{m},\ \dot{\mathbf q}_b,\ \dot{\mathbf q}_j\Big)
$$

- Inputs: the problem; the robot model; the centroidal model information (24 states, 24 inputs, $m$, foot frames); the model settings (CppAD folder, recompile flag); $\mathbf g$ (m/s², W); the implementation.
- Outputs: `problem.dynamicsPtr`, the flow map of `PredictionModel.hpp`, with CppAD derivatives (OCS2) or finite differences (building blocks).

```cpp
void setPredictionModel( ocs2::OptimalControlProblem &             problem,
                         const ocs2::PinocchioInterface &          pinocchioInterface,
                         const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                         const ocs2::legged_robot::ModelSettings & modelSettings,
                         const Eigen::Vector3d &                   gravity,
                         Implementation                            implementation )
{


    // pseudo-code:
    // Ocs2:            problem.dynamicsPtr = std::make_unique<ocs2::legged_robot::LeggedRobotDynamicsAD>( pinocchioInterface,
    //                                                                                                    centroidalModelInfo,
    //                                                                                                    "dynamics", modelSettings )
    // BuildingBlocks:  problem.dynamicsPtr = std::make_unique<BuildingBlockCentroidalDynamics>( pinocchioInterface, m, g )
    //                  (buildStateDerivative, finite-difference linearization)
}
```

With `recompileLibrariesCppAd` false a changed URDF or mass silently loads the old generated library; delete the folder after any model change (OCS2 path only).

## 2. Set the tracking cost

<a id="settrackingcost-pseudocode"></a>

[contract:mpc-cost-selection](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-cost-selection) · [`mpc_ocp` / `cst`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-settrackingcost) · [`terrain_aware_legged_mpc::setTrackingCost()`](../src/OptimalControlProblem.cpp#L278) · Exact · live selectable implementations.


$$
\ell(\mathbf x, \mathbf u, t) = \tfrac12\big(\mathbf x - \mathbf x_{\mathrm{ref}}(t)\big)^\top\mathbf Q\big(\mathbf x - \mathbf x_{\mathrm{ref}}(t)\big) + \tfrac12\big(\mathbf u - \mathbf u_{\mathrm{nom}}(t)\big)^\top\mathbf R\big(\mathbf u - \mathbf u_{\mathrm{nom}}(t)\big)
$$

- Inputs: the problem; $\mathbf Q$, $\mathbf R \in \mathbb R^{24\times 24}$; the centroidal model information; the reference manager; $\mathbf g$; the implementation.
- Outputs: `problem.costPtr` with the term `"baseTrackingCost"`, the stage cost of `CostManager.hpp`.

```cpp
void setTrackingCost( ocs2::OptimalControlProblem &   problem,
                      const Eigen::MatrixXd &         stateWeight,
                      const Eigen::MatrixXd &         inputWeight,
                      const ocs2::CentroidalModelInfo & centroidalModelInfo,
                      const TerrainAwareReferenceManager & referenceManager,
                      const Eigen::Vector3d &         gravity,
                      Implementation                  implementation )
{


    // pseudo-code:
    // Ocs2:            cost = std::make_unique<ocs2::legged_robot::LeggedRobotStateInputQuadraticCost>( Q, R, centroidalModelInfo,
    //                                                                                                  referenceManager )
    // BuildingBlocks:  cost = std::make_unique<BuildingBlockTrackingCost>( Q, R, m, g, referenceManager )
    //
    // problem.costPtr->add( "baseTrackingCost", cost )
}
```

Both classes build $\mathbf u_{\mathrm{nom}}$ from the planned contact flags ($-m\mathbf g/N_{\mathrm{st}}$ per stance foot) and ignore the input knots of the targets.

## 3. Build the foot kinematics

<a id="buildfootkinematics-pseudocode"></a>

[contract:mpc-foot-kinematics-adapter](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-foot-kinematics-adapter) · [`mpc_ocp` / `fkad`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildfootkinematics) · [`terrain_aware_legged_mpc::buildFootKinematics()`](../src/OptimalControlProblem.cpp#L311) · Exact · live library adapter.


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

The CppAD counterpart of `computeFootPositions` (`PredictionModel.md` block 2): the same $FK_i$, differentiated by CppAD, used by the contact constraints (`ConstraintsManager.md` blocks 10 to 12).

## 4. Set the soft friction cone

<a id="setfrictionconeconstraint-pseudocode"></a>

[contract:mpc-friction-registration](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-friction-registration) · [`mpc_ocp` · proposed friction registration beside `con`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-setfrictionconeconstraint) · [`terrain_aware_legged_mpc::setFrictionConeConstraint()`](../src/OptimalControlProblem.cpp#L355) · Exact · live selectable soft constraint adapter.


$$
\ell_{\mathrm{cone}} = \sum_{i:\,c_i = 1} p\Big(\mu\,f^C_{i,z} - \sqrt{(f^C_{i,x})^2 + (f^C_{i,y})^2 + \epsilon^2}\Big)
$$

- Inputs: the problem; the reference manager; the centroidal model information; $\mu = 0.3$, $\epsilon^2 = 25$ N², $w = 0.1$, $\delta = 5.0$; the foot index and name; the implementation.
- Outputs: `problem.softConstraintPtr` with the term `"<foot>_frictionCone"`: the cone of `ConstraintsManager.hpp` penalized by the barrier of `CostManager.hpp`.

```cpp
void setFrictionConeConstraint( ocs2::OptimalControlProblem &           problem,
                                const TerrainAwareReferenceManager &    referenceManager,
                                const ocs2::CentroidalModelInfo &       centroidalModelInfo,
                                const OptimalControlProblemParameters & parameters,
                                std::size_t                             contactIndex,
                                const std::string &                     footName,
                                Implementation                          implementation )
{


    // pseudo-code:
    // Ocs2:            frictionCone = std::make_unique<ocs2::legged_robot::FrictionConeConstraint>(
    //                                     referenceManager,
    //                                     ocs2::legged_robot::FrictionConeConstraint::Config( mu, epsilon^2 ),
    //                                     contactIndex, centroidalModelInfo )                       (normal fixed to z)
    // BuildingBlocks:  frictionCone = std::make_unique<BuildingBlockFrictionConeConstraint>( referenceManager, ( mu, epsilon^2 ),
    //                                                                                        contactIndex )   (terrain normal)
    //
    // penalty      = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( w, delta ) )
    //
    // problem.softConstraintPtr->add( footName + "_frictionCone",
    //                                 std::make_unique<ocs2::StateInputSoftConstraint>( std::move( frictionCone ),
    //                                                                                   std::move( penalty ) ) )
    //
    // OCS2's FrictionConeConstraint::setSurfaceNormalInWorld throws "not implemented", so the terrain-normal cone
    // is the building-block class
}
```

The OCS2 class evaluates the cone with the normal fixed to z of W; the building-block class tilts it with the terrain-plane normal from the reference manager.

## 5. Set the contact equalities

<a id="setcontactconstraints-pseudocode"></a>

[contract:mpc-contact-equality-selection](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-contact-equality-selection) · [`mpc_ocp` / `con`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-setcontactconstraints) · [`terrain_aware_legged_mpc::setContactConstraints()`](../src/OptimalControlProblem.cpp#L401) · Exact · live selectable implementations.


$$
c_i = 0:\ \ \mathbf f_i = \mathbf 0,\ \ \dot p_{i,z} - \dot p^{\mathrm{ref}}_{i,z}(t) + k_p\big(p_{i,z} - p^{\mathrm{ref}}_{i,z}(t)\big) = 0, \qquad c_i = 1:\ \ \mathbf J_i(\mathbf q)\,\dot{\mathbf q} + k_p\,(0, 0, p_{i,z})^\top = \mathbf 0
$$

- Inputs: the problem; the reference manager; the centroidal model information; the robot model (building blocks); the foot kinematics (OCS2); $k_p$, `positionErrorGain` from `task.info` (0 for the Go2); the foot index and name; the implementation.
- Outputs: `problem.equalityConstraintPtr` with `"<foot>_zeroForce"`, `"<foot>_zeroVelocity"` and `"<foot>_normalVelocity"`.

```cpp
void setContactConstraints( ocs2::OptimalControlProblem &                       problem,
                            TerrainAwareReferenceManager &                      referenceManager,
                            const ocs2::CentroidalModelInfo &                   centroidalModelInfo,
                            const ocs2::PinocchioInterface &                    pinocchioInterface,
                            const ocs2::EndEffectorKinematics<ocs2::scalar_t> & footKinematics,
                            double                                              positionErrorGain,
                            std::size_t                                         contactIndex,
                            const std::string &                                 footName,
                            Implementation                                      implementation )
{


    // pseudo-code:
    // zero-velocity configuration g = Ax * p_foot + Av * v_foot + b:
    //     b = 0, Av = I, Ax( 2, 2 ) = k_p when positionErrorGain k_p != 0 (as OCS2's LeggedRobotInterface and legubiao)
    //
    // Ocs2:
    //     problem.equalityConstraintPtr->add( footName + "_zeroForce",
    //         std::make_unique<ocs2::legged_robot::ZeroForceConstraint>( referenceManager, contactIndex, centroidalModelInfo ) )
    //     problem.equalityConstraintPtr->add( footName + "_zeroVelocity",
    //         std::make_unique<ocs2::legged_robot::ZeroVelocityConstraintCppAd>( referenceManager, footKinematics,
    //                                                                            contactIndex, configuration ) )
    //     problem.equalityConstraintPtr->add( footName + "_normalVelocity",
    //         std::make_unique<ocs2::legged_robot::NormalVelocityConstraintCppAd>( referenceManager, footKinematics, contactIndex ) )
    //
    // BuildingBlocks: the same three names with
    //     BuildingBlockZeroForceConstraint( referenceManager, contactIndex )
    //     BuildingBlockZeroVelocityConstraint( referenceManager, pinocchioInterface, m, k_p, contactIndex )
    //     BuildingBlockNormalVelocityConstraint( referenceManager, pinocchioInterface, m, k_p, contactIndex )
    //
    // OCS2's default Config is empty, which leaves the zero-velocity constraint without coefficients, so b and Av
    // must be given. With k_p != 0 the stance term pulls the foot frame to z = 0 of W (flat ground, and 0.02 m
    // below where the Go2 foot frame stands): REVIEW before raising k_p above the Go2 task.info value 0.
}
```

Each term asks the reference manager for $c_i(t)$, so a foot contributes 3 equality rows in stance and 4 in swing; REVIEW: with $k_p \ne 0$ the stance term pulls the foot frame to $z = 0$ of W, which is 0.02 m below where the Go2 foot frame stands on flat ground and wrong on terrain.

## 6. Set the shared pre-computation

<a id="setprecomputation-pseudocode"></a>

[contract:mpc-precomputation-registration](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-precomputation-registration) · [`mpc_ocp` · proposed installation adjacent to `pre`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-setprecomputation) · [`terrain_aware_legged_mpc::setPreComputation()`](../src/OptimalControlProblem.cpp#L463) · Exact · live library adapter.


$$
\big\{\mathbf p_i(\mathbf q),\ \dot{\mathbf p}_i,\ \dot p^{\mathrm{ref}}_{i,z}(t)\big\}_{i=1}^{4}\ \ \text{computed once per node and shared by the terms}
$$

- Inputs: the problem; the robot model; the centroidal model information; the reference manager (its swing trajectory planner); the model settings.
- Outputs: `problem.preComputationPtr`.

```cpp
void setPreComputation( ocs2::OptimalControlProblem &             problem,
                        const ocs2::PinocchioInterface &          pinocchioInterface,
                        const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                        TerrainAwareReferenceManager &            referenceManager,
                        const ocs2::legged_robot::ModelSettings & modelSettings )
{


    // pseudo-code:
    // problem.preComputationPtr.reset( new ocs2::legged_robot::LeggedRobotPreComputation(
    //                                      pinocchioInterface, centroidalModelInfo,
    //                                      *referenceManager.getSwingTrajectoryPlanner(), modelSettings ) );
    //
    // always set: the OCS2 contact constraints read their configurations from it; the building-block terms
    // ignore it
}
```

It also rebuilds the normal-velocity constraint configuration from the swing splines at every request; always set, since the OCS2 contact constraints read it and the building-block terms ignore it.

## 7. Build the optimal control problem

<a id="buildoptimalcontrolproblem-pseudocode"></a>

[contract:mpc-problem-assembly](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-problem-assembly) · [`mpc_ocp` / `ocpa`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildoptimalcontrolproblem) · [`terrain_aware_legged_mpc::buildOptimalControlProblem()`](../src/OptimalControlProblem.cpp#L717) · Exact · live assembly.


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

- Inputs: the robot model; the centroidal model information; the reference manager; the model settings; $\mathbf Q$, $\mathbf R$, $\mu$, $\epsilon^2$, $w$, $\delta$, $\mathbf g$; the implementation of each term.
- Outputs: `ocs2::OptimalControlProblem`, handed to `ocs2::SqpMpc` with the initializer and the reference manager.

```cpp
ocs2::OptimalControlProblem buildOptimalControlProblem( const ocs2::PinocchioInterface &          pinocchioInterface,
                                                        const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                                                        TerrainAwareReferenceManager &            referenceManager,
                                                        const ocs2::legged_robot::ModelSettings & modelSettings,
                                                        const OptimalControlProblemParameters &   parameters,
                                                        const ProblemImplementation &             implementation = ProblemImplementation() )
{


    // pseudo-code:
    // ocs2::OptimalControlProblem problem
    //
    // setPredictionModel( problem, pinocchioInterface, centroidalModelInfo, modelSettings, g, implementation.predictionModel )
    // setTrackingCost( problem, Q, R, centroidalModelInfo, referenceManager, g, implementation.trackingCost )
    //
    // for i = 0, ..., 3 ( FL, FR, RL, RR ):
    //     footKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo, modelSettings, foot_i )
    //     if touchdownWeight > 0:  problem.preJumpCost += TouchdownPositionCost( referenceManager, footKinematics, i, w_td )
    //     if isTerrainClearanceUsed:
    //         problem.stateSoftConstraint += RelaxedBarrier( w, delta ) on TerrainClearanceConstraint( referenceManager, footKinematics, i, d )
    //     if isRegionConstraintUsed:
    //         problem.preJumpSoftConstraint += RelaxedBarrier( w, delta ) on RegionPlacementConstraint( referenceManager, footKinematics, i, r_patch, m_edge )
    //     if isSwingCollisionUsed:
    //         for ( frame, r ) in ( foot_i, r_foot ), ( knee_i, r_knee ):
    //             problem.stateSoftConstraint += RelaxedBarrier( w, delta ) on SphereCollisionConstraint( referenceManager,
    //                 buildFootKinematics( ..., frame ), i, r, m_clr )
    //     setFrictionConeConstraint( problem, referenceManager, centroidalModelInfo, parameters, i, foot_i, implementation.frictionCone )
    //     setContactConstraints( problem, referenceManager, centroidalModelInfo, pinocchioInterface, *footKinematics,
    //                            positionErrorGain, i, foot_i, implementation.contactConstraints )
    //
    // setPreComputation( problem, pinocchioInterface, centroidalModelInfo, referenceManager, modelSettings )
    //
    // no final cost; the solver points problem.targetTrajectoriesPtr at the reference manager's targets
}
```

The solver copies the problem once per thread, so every term must be cloneable and read run-time data only through the reference manager.

`buildOptimalControlProblem` installs prediction, tracking, stance friction, switched contact equalities and precomputation. The custom assembly has no self-collision registration. The vendor legged-control self-collision soft constraint remains a reference path.

## 7a. Add the XY touchdown cost (optional, R17)

When `touchdown_xy_tracking` is true (it requires `terrain_source: foothold_plan` and a positive finite `touchdown_xy_weight`, which has no default), `buildOptimalControlProblem` adds one `TouchdownPositionCost` per foot to `problem.preJumpCostPtr` as `<foot>_touchdown_xy`. OCS2's SQP evaluates pre-jump state costs at the pre-event state at the exact event time.

$$
\phi_i(t,x) = \tfrac12\, w_{td}\, \lVert p_{i,xy}(x) - p^{fh}_{i,xy} \rVert^2 ,\qquad
\nabla_x\phi_i = w_{td} J_{i,xy}^\top e,\quad \nabla_x^2\phi_i \approx w_{td} J_{i,xy}^\top J_{i,xy}
$$

- Active only when `TerrainAwareReferenceManager::getTouchdownTarget(leg, t)` returns a target: the foothold is valid, its `touchdownTime` equals `t` exactly, `t` is an event of the current mode schedule, and leg $i$ goes from swing to stance at that event.
- $p_{i,xy}$ is the foot-centre XY from the OCS2 end-effector kinematics (odom, m); $w_{td}$ is cost per m²; Gauss-Newton Hessian.
- `MpcNode::mpcUpdate` sets `touchdownTime` only after matching the foothold's `touchdown_phase_id` and `touchdown_time` against the same gait session and revision; a mismatch rejects the tick.
- A soft cost: it pulls the touchdown toward the plan, it does not make them equal. Vertical swing behaviour is unchanged. Off in `config/mpc.yaml`; the overlay `config/mpc_touchdown_xy.yaml` turns it on with a `.nan` weight to be filled in commissioning.

## 7b. Choose the landing point inside a convex region (optional, foothold_mode convex_region)

<a id="regionplacementconstraint-pseudocode"></a>

The paper's foot-placement formulation (Grandia et al., Sec. IV-C), the alternative to the selected-point cost of 7a. With `foothold_mode: convex_region` (default `selected_point`), `buildOptimalControlProblem` adds one `RegionPlacementConstraint` per foot to `problem.preJumpSoftConstraintPtr` as `<foot>_foothold_region`, through a relaxed barrier. It requires `terrain_source: foothold_plan`, `touchdown_xy_tracking: false`, and finite `foothold_region_footprint_radius`, `foothold_region_edge_margin`, `foothold_region_barrier_weight` and `foothold_region_barrier_relaxation` (no defaults).

$$
h_{i,j}(\mathbf x)=-\Big[\mathbf a_j^\top\big(\mathbf U^\top(FK_i(\mathbf x)-\mathbf o)-\mathbf u_j\big)+r_{\rm patch}+m_{\rm edge}\Big]\ge0,\qquad
\partial\mathbf h_i/\partial\mathbf x=-\mathbf A\mathbf U^\top\mathbf J_i
$$

[eq:perceptive-region-constraint-value](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-region-constraint-value), [eq:perceptive-region-constraint-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-region-constraint-jacobian). Blocks: `FootholdRegionConstraints.md` 1, 4 and 5.

- Active only when `getTouchdownRegion(leg, t)` returns a region: the same event checks as 7a, and the planner sent a `support_region` of at least three distinct vertices in `FootholdPlan`. The foothold planner does not fill `support_region` yet, so the constraint is inactive until it does.
- Tangent placement only; touchdown height stays with the swing-height references (the paper's terrain-height equality is not added).

## 7c. Keep swing feet and knees out of the signed distance field (optional, swing_collision_avoidance)

<a id="spherecollisionconstraint-pseudocode"></a>

The paper's collision-avoidance formulation (Grandia et al., Sec. IV-D). With `swing_collision_avoidance: true`, two `SphereCollisionConstraint`s per leg (the foot frame and `swing_collision_knee_frames[i]`) go to `problem.stateSoftConstraintPtr` as `<frame>_sdf_collision`, through a relaxed barrier; radii, clearance and barrier parameters have no defaults.

$$
h_\ell(\mathbf x)=d(\mathbf c_\ell(\mathbf x))-r_\ell-m_{\rm clr}\ge0,\qquad \partial h_\ell/\partial\mathbf x=\nabla d(\mathbf c_\ell)^\top\mathbf J_\ell
$$

[eq:perceptive-sdf-clearance-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-clearance-jacobian). Blocks: `SwingCollisionConstraints.md` 1–5.

- Active in the middle 60 % of each planned swing of leg $i$ (`computeSwingPhase`), and only while the reference manager holds an SDF. Rows are dropped where a sphere centre is outside the field.
- No node input sets the SDF yet (`TerrainAwareReferenceManager::setSignedDistanceField`); MpcNode warns at startup and the constraint stays inactive.
- Each knee frame compiles its own CppAD kinematics library on the first start.

## Sources

- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- OCS2 `ocs2_legged_robot/src/LeggedRobotInterface.cpp`, `setupOptimalConrolProblem`, the upstream assembly these stubs follow.
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/02_optimal_control_problem.md`, `09_mpc/03_sqp_and_hpipm.md` and `09_mpc/05_ocs2_problem_setup.md`.

## Notes

- Self-collision (`stateSoftConstraintPtr`) is in the running controller but not in upstream `ocs2_legged_robot`; it is left out here.
- Timing (Go2, synthetic inputs): LQ approximation about 24 ms per SQP iteration with every term OCS2, about 73 ms with every term building blocks.
