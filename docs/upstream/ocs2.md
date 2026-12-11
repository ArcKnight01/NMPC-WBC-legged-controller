# ocs2

[`traversability/src/ocs2`](../../../traversability/src/ocs2) (third-party, vendored; project-owned companion, the vendor files are not modified by this document).

Pinned revision: upstream `https://github.com/leggedrobotics/ocs2.git`, branch `ros2`, commit `88ce706c17fcc4591b6c24c87a4a85ff6ed9e92d`, vendored in traversability commit `dc4b362` ("Vendor modified third-party packages", which names `ocs2 (88ce706)` and records the pin in the removed `traversability.repos` entry) with the workspace patches `patches/ocs2-coal-collision-types.patch` and the `TrajectorySpreading` search-bound fix of traversability commit `356a589`; read at traversability commit `7a19f47`. The vendored `package.xml` files carry no release number (`ocs2_sqp` `0.0.1`, `ocs2_mpc` and `ocs2_legged_robot` `0.0.0`) and the tree has no `CHANGELOG`.

The blocks follow the boxes of the diagram views `mpc_alt_pred_ocs2`, `mpc_pred`, `mpc_alt_cost_ocs2`, `mpc_alt_fric_ocs2`, `mpc_alt_contact_ocs2`, `mpc_ocp`, `mpc_swing`, `mpc_sqp`, `mpc_mrt` ([`d_mpc.py`](../../../EECE555x_Project_Diagrams/tools/diagram_gen/d_mpc.py)) and `hl` ([`d_hl.py`](../../../EECE555x_Project_Diagrams/tools/diagram_gen/d_hl.py)). Notation is that of [00.01](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/01_notation_and_frames.md) and [09 MPC](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/README.md). Throughout, the centroidal state and input are

$$
\mathbf x = \big(\mathbf h_G/m,\ \mathbf p_b,\ \boldsymbol\theta_b,\ \mathbf q_j\big) \in \mathbb R^{24},
\qquad
\mathbf u = \big(\mathbf f_1,\ \mathbf f_2,\ \mathbf f_3,\ \mathbf f_4,\ \dot{\mathbf q}_j\big) \in \mathbb R^{24}
$$

- $\mathbf h_G/m \in \mathbb R^6$ — mass-normalized centroidal momentum, linear part in m/s and angular part in m²/s, about the centre of mass $G$, world axes $W$.
- $\mathbf p_b \in \mathbb R^3$ — base position, m, $W$; $\boldsymbol\theta_b = (\psi, \theta, \phi) \in \mathbb R^3$ — ZYX Euler angles, rad.
- $\mathbf q_j \in \mathbb R^{12}$ — joint angles, rad, legs FL, FR, RL, RR, each hip, thigh, calf; $\mathbf q = (\mathbf p_b, \boldsymbol\theta_b, \mathbf q_j) = \mathbf x[6{:}24] \in \mathbb R^{18}$.
- $\mathbf f_i \in \mathbb R^3$ — contact force of foot $i \in \{1, 2, 3, 4\}$ (FL, FR, RL, RR), N, $W$; $\dot{\mathbf q}_j \in \mathbb R^{12}$ — joint rates, rad/s.
- $c_i(t) \in \{0, 1\}$ — stance flag of foot $i$ from the mode schedule (`getContactFlags(t)`); $m \in \mathbb R$ — robot mass, kg.

The centroidal model type is `FullCentroidalDynamics` (`centroidalModelType 0`, [`task.info:1`](../../../traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info#L1)); every block below describes that branch only.


## 1. Get the configuration from the centroidal state
<a id="ocs2-mpc_alt_pred_ocs2-gq"></a>

$$
\mathbf q = \mathbf x[6{:}24]
$$

- Inputs: $\mathbf x$, centroidal state, (24,), mixed units as above, $W$.
- Outputs: $\mathbf q$, generalized coordinates in OCS2's Pinocchio model (free-flyer replaced by translation and ZYX joints), (18,), m and rad, $W$.
- Upstream: `ocs2::CentroidalModelPinocchioMappingTpl<SCALAR>::getPinocchioJointPosition` at [`CentroidalModelPinocchioMapping.cpp:76`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/CentroidalModelPinocchioMapping.cpp#L76), which returns `centroidal_model::getGeneralizedCoordinates(state, info)`; in the prediction model it runs on CppAD scalars inside the taped flow map, [`PinocchioCentroidalDynamicsAD.cpp:81`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L81).
- Wrapper: no direct call; reached through `setPredictionModel` (`prediction_model: ocs2`), [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502), and through the foot-kinematics adapter `buildFootKinematics`, [`OptimalControlProblem.cpp:571`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L571).
- Test: `PredictionModel.StateDerivativeMatchesOcs2CentroidalDynamics`, [`TestPredictionModel.cpp:43`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L43) (through the double-scalar `PinocchioCentroidalDynamics`).
- Contract: [`contract:mpc-state-configuration`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-state-configuration).
- Selection: `prediction_model: ocs2` (package [`mpc.yaml`](../../terrain_aware_legged_mpc/config/mpc.yaml)); no profile overrides the key, so all 18 profiles in `legged_controller_bringup/config/profiles` select it.
- Difference from building blocks: `getConfigurationFromCentroidalState`, [`PredictionModel.cpp:22`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L22), performs the same slice in double precision; the two are identical.

```cpp
auto CentroidalModelPinocchioMappingTpl<SCALAR>::getPinocchioJointPosition(const vector_t& state) const -> vector_t
{


    // pseudo-code:
    // q = state.tail( 18 )        (generalizedCoordinatesNum = 18)
    // return q
}
```

The slice is the boundary between OCS2's centroidal state and the Pinocchio model, so every kinematic quantity below is a function of $\mathbf q$ alone.


## 2. Compute the centroidal momentum matrix (prediction model)
<a id="ocs2-mpc_alt_pred_ocs2-cmm"></a>

$$
\mathbf A_G(\mathbf q) = \big[\mathbf A_b\ \ \mathbf A_j\big] \in \mathbb R^{6\times18},
\qquad
\mathbf h_G = \mathbf A_G(\mathbf q)\,\dot{\mathbf q}
$$

- Inputs: $\mathbf q$, (18,), m and rad, $W$; the Pinocchio model of the Go2.
- Outputs: $\mathbf A_G$, (6, 18), maps $\dot{\mathbf q}$ to momentum in kg·m/s (rows 1–3) and kg·m²/s (rows 4–6), about $G$, $W$ axes; $\mathbf A_b = \mathbf A_G[:, 0{:}6]$, $\mathbf A_j = \mathbf A_G[:, 6{:}18]$; side effect: `data.com[0]` $= \mathbf p_G$ and the frame placements `data.oMf`.
- Upstream: `ocs2::updateCentroidalDynamics` at [`ModelHelperFunctions.cpp:46`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L46), branch `FullCentroidalDynamics` calling `pinocchio::computeCentroidalMap` and `pinocchio::updateFramePlacements` ([`:57-58`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L57)); read back by `getCentroidalMomentumMatrix` ([`:133`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L133)); taped at [`PinocchioCentroidalDynamicsAD.cpp:82`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L82).
- Wrapper: inside `LeggedRobotDynamicsAD` registered at [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502); called explicitly by the foot-kinematics velocity update, [`OptimalControlProblem.cpp:572`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L572).
- Test: [`TestPredictionModel.cpp:43`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L43), [`TestBuildingBlockTerms.cpp:86`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L86).
- Contract: [`contract:mpc-centroidal-map`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-centroidal-map).
- Selection: `prediction_model: ocs2`; all profiles.
- Difference from building blocks: `computeCentroidalMomentumMatrix`, [`CentroidalObservation.cpp:93`](../../terrain_aware_legged_mpc/src/CentroidalObservation.cpp#L93), calls the same `pinocchio::computeCentroidalMap` in double precision and does not update the frame placements (the building-block path computes foot positions separately).

```cpp
template <typename SCALAR_T>
void updateCentroidalDynamics(PinocchioInterfaceTpl<SCALAR_T>& interface, const CentroidalModelInfoTpl<SCALAR_T>& info,
                              const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& q)
{


    // pseudo-code:
    // case FullCentroidalDynamics:
    //     data.Ag = pinocchio::computeCentroidalMap( model, data, q )        (also data.com[ 0 ] = p_G)
    //     pinocchio::updateFramePlacements( model, data )                    (data.oMf: foot positions p_i)
}
```

The function returns nothing; $\mathbf A_G$, $\mathbf p_G$ and the frame placements are left in the Pinocchio data and read by blocks 3 and 4.


## 3. Compute the mass-normalized centroidal momentum rate
<a id="ocs2-mpc_alt_pred_ocs2-mr"></a>

$$
\frac{d}{dt}\frac{\mathbf h_G}{m} = \frac{1}{m}\begin{bmatrix} m\mathbf g + \sum_{i=1}^{4}\mathbf f_i \\ \sum_{i=1}^{4}(\mathbf p_i - \mathbf p_G)\times\mathbf f_i \end{bmatrix},
\qquad \mathbf g = (0,\ 0,\ -9.81)
$$

- Inputs: $\mathbf u$, (24,), of which $\mathbf f_i$, (3,) ×4, N, $W$; $\mathbf p_i - \mathbf p_G$, (3,) ×4, m, $W$ (`getPositionComToContactPointInWorldFrame`, [`ModelHelperFunctions.cpp:141`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L141), from `data.oMf` and `data.com[0]` of block 2); $m$, kg.
- Outputs: $\frac{d}{dt}(\mathbf h_G/m)$, (6,), m/s² (linear) and m²/s² (angular), about $G$, $W$.
- Upstream: `ocs2::getNormalizedCentroidalMomentumRate` at [`ModelHelperFunctions.cpp:167`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L167); gravity is hard-coded at [`:170`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L170); six-DoF contacts (`:180-187`) are absent on the Go2 (`numSixDofContacts = 0`); taped at [`PinocchioCentroidalDynamicsAD.cpp:87-88`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L87).
- Wrapper: inside `LeggedRobotDynamicsAD`, [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502).
- Test: [`TestPredictionModel.cpp:43`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L43) (tolerance $10^{-8}$ against the double-scalar OCS2 model).
- Equation reference: [`eq:mpc-momentum-rate`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-momentum-rate).
- Selection: `prediction_model: ocs2`; all profiles.
- Difference from building blocks: `computeCentroidalMomentumRateFromContactForces`, [`PredictionModel.cpp:146`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L146), takes $\mathbf g$ as a parameter (`parameters.gravity`) instead of the constant $-9.81$ m/s².

```cpp
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 6, 1> getNormalizedCentroidalMomentumRate(const PinocchioInterfaceTpl<SCALAR_T>& interface,
                                                                  const CentroidalModelInfoTpl<SCALAR_T>& info,
                                                                  const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& input)
{


    // pseudo-code:
    // hdot = [ m g ; 0 ],  g = ( 0, 0, -9.81 )
    // for i = 1 .. 4:
    //     f_i   = input[ 3 i : 3 i + 3 ]
    //     r_i   = p_i - p_G                     (data.oMf[ foot_i ].translation() - data.com[ 0 ])
    //     hdot += [ f_i ; r_i x f_i ]
    // return hdot / m
}
```

The linear row is Newton's law for the centre of mass and the angular row is Euler's law about $G$; the contact forces are the only external wrenches besides gravity.


## 4. Reconstruct the base velocity from the momentum
<a id="ocs2-mpc_alt_pred_ocs2-vb"></a>

$$
\dot{\mathbf q}_b = \mathbf A_b^{-1}\big(\mathbf h_G - \mathbf A_j\,\dot{\mathbf q}_j\big),
\qquad
\mathbf A_b^{-1} = \begin{bmatrix} \tfrac{1}{m}\mathbf I_3 & -\tfrac{1}{m}\mathbf A_{b,12}\mathbf A_{b,22}^{-1} \\ \mathbf 0 & \mathbf A_{b,22}^{-1} \end{bmatrix}
$$

- Inputs: $\mathbf x$, (24,), of which $\mathbf h_G/m$, (6,); $\mathbf u$, of which $\dot{\mathbf q}_j$, (12,), rad/s; $\mathbf A_G$ of block 2; $m$, kg.
- Outputs: generalized velocity $\dot{\mathbf q} = (\dot{\mathbf q}_b, \dot{\mathbf q}_j)$, (18,), with $\dot{\mathbf q}_b = (\dot{\mathbf p}_b, \dot{\boldsymbol\theta}_b)$ in m/s ($W$) and rad/s (Euler-angle rates).
- Upstream: `ocs2::CentroidalModelPinocchioMappingTpl<SCALAR>::getPinocchioJointVelocity` at [`CentroidalModelPinocchioMapping.cpp:84`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/CentroidalModelPinocchioMapping.cpp#L84), with the closed-form inverse `computeFloatingBaseCentroidalMomentumMatrixInverse` at [`ModelHelperFunctionsImpl.h:40`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/include/ocs2_centroidal_model/implementation/ModelHelperFunctionsImpl.h#L40); taped at [`PinocchioCentroidalDynamicsAD.cpp:91`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L91).
- Wrapper: inside `LeggedRobotDynamicsAD`, [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502); also inside the CppAD foot velocity of block 17.
- Test: [`TestPredictionModel.cpp:43`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L43); `PredictionModel.ClosedFormBaseInverseMatchesTheNumericalInverse`, [`TestPredictionModel.cpp:66`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L66) (building-block side).
- Equation reference: [`eq:mpc-base-pose-rate`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-base-pose-rate), [`contract:mpc-inverse-base-block`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-inverse-base-block), [`contract:mpc-velocity-reconstruction`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-velocity-reconstruction).
- Selection: `prediction_model: ocs2`; all profiles.
- Difference from building blocks: `computeBaseMomentumMatrixInverse` ([`PredictionModel.cpp:181`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L181)) and `computeBasePoseRateFromCentroidalKinematics` ([`:212`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L212)) split the same computation into two blocks; OCS2 reads $m$ from $\mathbf A_b(0, 0)$ while ours takes it as an argument.

```cpp
auto CentroidalModelPinocchioMappingTpl<SCALAR>::getPinocchioJointVelocity(const vector_t& state, const vector_t& input) const -> vector_t
{


    // pseudo-code:
    // A      = data.Ag                                  (block 2 must have run)
    // A_b    = A[ :, 0:6 ],  A_b^-1 = closed form ( m = A_b( 0, 0 ) )
    // qdot_j = input[ 12:24 ]
    // h      = m * state[ 0:6 ] - A[ :, 6:18 ] * qdot_j  (FullCentroidalDynamics)
    // return [ A_b^-1 h ; qdot_j ]
}
```

The block inverse is exact because $\mathbf A_{b,11} = m\mathbf I_3$ and $\mathbf A_{b,21} = \mathbf 0$ for a centroidal map expressed at $G$.


## 5. Assemble the flow map
<a id="ocs2-mpc_alt_pred_ocs2-fm"></a>

$$
\dot{\mathbf x} = \mathbf f(\mathbf x, \mathbf u) = \Big(\frac{d}{dt}\frac{\mathbf h_G}{m},\ \dot{\mathbf q}_b,\ \dot{\mathbf q}_j\Big)
$$

- Inputs: $\mathbf x$, (24,); $\mathbf u$, (24,); $t$, s (unused).
- Outputs: $\dot{\mathbf x}$, (24,), units of $\mathbf x$ per second.
- Upstream: `ocs2::legged_robot::LeggedRobotDynamicsAD::computeFlowMap` at [`LeggedRobotDynamicsAD.cpp:46`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/dynamics/LeggedRobotDynamicsAD.cpp#L46), which evaluates `ocs2::PinocchioCentroidalDynamicsAD::getValue` ([`PinocchioCentroidalDynamicsAD.cpp:99`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L99)), the compiled form of the taped `getValueCppAd` ([`:75-94`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L75)).
- Wrapper: `setPredictionModel`, [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502) (`problem.dynamicsPtr = LeggedRobotDynamicsAD( pinocchioInterface, centroidalModelInfo, "dynamics", modelSettings )`); companion [`OptimalControlProblem.md#setpredictionmodel-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#setpredictionmodel-pseudocode).
- Test: `MpcSolve.Ocs2StandingPolicyCarriesTheWeightAndHoldsStill`, [`TestMpcSolve.cpp:189`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L189); `MpcSolve.BuildingBlockImplementationsReachTheOcs2Policy`, [`TestMpcSolve.cpp:216`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L216).
- Equation reference: [`eq:mpc-state-derivative`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-state-derivative); contract [`contract:mpc-dynamics-selection`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-dynamics-selection).
- Selection: `prediction_model: ocs2`; all profiles.
- Difference from building blocks: `BuildingBlockCentroidalDynamics::computeFlowMap` → `buildStateDerivative`, [`PredictionModel.cpp:282`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L282), evaluates the same composition in double precision on every call instead of a compiled CppAD library.

```cpp
vector_t LeggedRobotDynamicsAD::computeFlowMap(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp)
{


    // pseudo-code:
    // return pinocchioCentroidalDynamicsAd_.getValue( time, state, input )
    //     taped once as: q = block 1, block 2, hdot/m = block 3, qdot = block 4, return [ hdot/m ; qdot ]
}
```

`PreComputation` is ignored by this term; all kinematics are recomputed inside the tape.


## 6. Evaluate the compiled dynamics derivatives
<a id="ocs2-mpc_alt_pred_ocs2-der"></a>

$$
\mathbf f(\mathbf x, \mathbf u) \approx \mathbf f(\bar{\mathbf x}, \bar{\mathbf u}) + \mathbf A\,\delta\mathbf x + \mathbf B\,\delta\mathbf u,
\qquad
\big[\mathbf A\ \ \mathbf B\big] = \frac{\partial \mathbf f}{\partial(\mathbf x, \mathbf u)}\Big|_{(\bar{\mathbf x}, \bar{\mathbf u})}
$$

- Inputs: $(\bar{\mathbf x}, \bar{\mathbf u})$, (48,) concatenated (`stateInput`).
- Outputs: `VectorFunctionLinearApproximation` with $\mathbf f$, (24,); $\mathbf A$, (24, 24); $\mathbf B$, (24, 24).
- Upstream: `ocs2::PinocchioCentroidalDynamicsAD::getLinearApproximation` at [`PinocchioCentroidalDynamicsAD.cpp:107`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L107) → `ocs2::CppAdInterface::getJacobian` at [`CppAdInterface.cpp:165`](../../../traversability/src/ocs2/ocs2_core/src/automatic_differentation/CppAdInterface.cpp#L165) (sparse Jacobian of the generated model); reached via `LeggedRobotDynamicsAD::linearApproximation`, [`LeggedRobotDynamicsAD.cpp:53`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/dynamics/LeggedRobotDynamicsAD.cpp#L53).
- Wrapper: [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502); the library folder is `model_folder_cpp_ad` of [`mpc.yaml`](../../terrain_aware_legged_mpc/config/mpc.yaml), assigned at [`MpcNode.cpp:369`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L369).
- Test: [`TestBuildingBlockTerms.cpp:86`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L86) compares our finite-difference Jacobian with OCS2's analytic `PinocchioCentroidalDynamics::getLinearApproximation` (tolerance $10^{-5}$), not with the CppAD library itself.
- Contract: [`contract:mpc-dynamics-selection`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-dynamics-selection); [`contract:mpc-central-jacobian`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-central-jacobian) for the alternative.
- Selection: `prediction_model: ocs2`; all profiles.
- Difference from building blocks: `BuildingBlockCentroidalDynamics::linearApproximation`, [`BuildingBlockTerms.cpp:81`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L81), uses `computeFiniteDifferenceJacobian` ([`:19`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L19), central differences), which is approximate to the step size and about 48 flow-map evaluations per call.

```cpp
VectorFunctionLinearApproximation PinocchioCentroidalDynamicsAD::getLinearApproximation(scalar_t time, const vector_t& state,
                                                                                        const vector_t& input) const
{


    // pseudo-code:
    // z      = [ state ; input ]
    // f      = systemFlowMapCppAdInterface.getFunctionValue( z )
    // J      = systemFlowMapCppAdInterface.getJacobian( z )      (24 x 48)
    // A, B   = J[ :, 0:24 ], J[ :, 24:48 ]
}
```

The Jacobian is exact to machine precision because it is the derivative of the taped expression, not a numerical difference.


## 7. Compute the centroidal momentum matrix (prediction model view)
<a id="ocs2-mpc_pred-cmm"></a>

$$
\mathbf A_G(\mathbf q) = \big[\mathbf A_b\ \ \mathbf A_j\big] \in \mathbb R^{6\times18}
$$

- Inputs: $\mathbf q$, (18,), m and rad, $W$.
- Outputs: $\mathbf A_G$, (6, 18), about $G$, $W$ axes.
- Upstream: as [block 2](#ocs2-mpc_alt_pred_ocs2-cmm): `ocs2::updateCentroidalDynamics`, [`ModelHelperFunctions.cpp:46`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L46) → `pinocchio::computeCentroidalMap` ([`:57`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/ModelHelperFunctions.cpp#L57)).
- Wrapper: [`OptimalControlProblem.cpp:572`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L572) (foot-kinematics velocity update) and, through `LeggedRobotDynamicsAD`, [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502).
- Test: [`TestPredictionModel.cpp:43`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L43).
- Contract: [`contract:mpc-centroidal-map`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-centroidal-map).
- Selection: the `mpc_pred` view shows the target composition, in which this box is a library call in either implementation: with `prediction_model: ocs2` it runs in the CppAD tape (all profiles); with `building_blocks` our `computeCentroidalMomentumMatrix` ([`CentroidalObservation.cpp:93`](../../terrain_aware_legged_mpc/src/CentroidalObservation.cpp#L93)) calls `pinocchio::computeCentroidalMap` directly. The foot-kinematics update at `:572` runs in every profile.
- Difference from building blocks: none in the mathematics; the building-block path calls Pinocchio, not OCS2, so only the scalar type and the frame-placement side effect differ.

```cpp
template <typename SCALAR_T>
void updateCentroidalDynamics(PinocchioInterfaceTpl<SCALAR_T>& interface, const CentroidalModelInfoTpl<SCALAR_T>& info,
                              const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& q)
{


    // pseudo-code:
    // data.Ag = pinocchio::computeCentroidalMap( model, data, q )
    // pinocchio::updateFramePlacements( model, data )
}
```

This block is the same callable as block 2, documented again because the `mpc_pred` diagram carries its own box for it.


## 8. Compute the weight-compensating input reference
<a id="ocs2-mpc_alt_cost_ocs2-ur"></a>

$$
\mathbf f_{\mathrm{ref},i}(t) = \begin{cases} \big(0,\ 0,\ \tfrac{9.81\,m}{N_{\mathrm{st}}(t)}\big), & c_i(t) = 1 \\ \mathbf 0, & c_i(t) = 0 \end{cases},
\qquad
\dot{\mathbf q}_{j,\mathrm{ref}} = \mathbf 0,
\qquad
N_{\mathrm{st}}(t) = \sum_{i=1}^{4} c_i(t)
$$

- Inputs: $c_i(t)$, (4,) booleans (`contact_flag_t`); $m$, kg (`info.robotMass`).
- Outputs: $\mathbf u_{\mathrm{ref}}(t)$, (24,), N ($W$) and rad/s; all zero when $N_{\mathrm{st}} = 0$.
- Upstream: `ocs2::legged_robot::weightCompensatingInput` at [`utils.h:63`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/include/ocs2_legged_robot/common/utils.h#L63); the constant 9.81 is at `:66`.
- Wrapper: called by the OCS2 cost of block 9, registered in `setTrackingCost`, [`OptimalControlProblem.cpp:535`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L535); also by the initializer `LeggedRobotInitializer` built in `buildInitializer`, [`MpcSolver.cpp:28`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L28) (all profiles).
- Test: `BuildingBlockTerms.TrackingCostMatchesOcs2`, [`TestBuildingBlockTerms.cpp:114`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L114).
- Equation reference: [`eq:mpc-stance-force-reference`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stance-force-reference), [`eq:mpc-stance-count`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stance-count).
- Selection: `tracking_cost: ocs2`; no profile overrides the key, so all profiles.
- Difference from building blocks: `computeFootForceReference`, [`ReferenceManager.cpp:1125`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1125), uses $-m\mathbf g/N_{\mathrm{st}}$ with the configured $\mathbf g$ instead of the literal 9.81 m/s²; the input reference carried in our `TargetTrajectories` is ignored by both costs, which rebuild $\mathbf u_{\mathrm{ref}}$ from the contact flags.

```cpp
inline vector_t weightCompensatingInput(const CentroidalModelInfoTpl<scalar_t>& info, const contact_flag_t& contactFlags)
{


    // pseudo-code:
    // N_st = number of true flags
    // u    = 0 (24)
    // if N_st > 0:  for each i with c_i:  u[ 3 i : 3 i + 3 ] = ( 0, 0, m * 9.81 / N_st )
    // return u
}
```

The reference distributes the weight equally over the stance feet and requests zero joint rates, which is the static equilibrium on flat ground.


## 9. Compute the tracking deviations
<a id="ocs2-mpc_alt_cost_ocs2-dev"></a>

$$
\delta\mathbf x = \mathbf x - \mathbf x_{\mathrm{ref}}(t),
\qquad
\delta\mathbf u = \mathbf u - \mathbf u_{\mathrm{ref}}(t)
$$

- Inputs: $\mathbf x$, $\mathbf u$, (24,) each; $t$, s; `TargetTrajectories` (`getDesiredState(t)`, linear interpolation of our state knots); $c_i(t)$ from the reference manager.
- Outputs: $(\delta\mathbf x, \delta\mathbf u)$, (24,) each, units of $\mathbf x$ and $\mathbf u$.
- Upstream: `ocs2::legged_robot::LeggedRobotStateInputQuadraticCost::getStateInputDeviation` at [`LeggedRobotQuadraticTrackingCost.h:57`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/include/ocs2_legged_robot/cost/LeggedRobotQuadraticTrackingCost.h#L57) (private override of `QuadraticStateInputCost`).
- Wrapper: `setTrackingCost`, [`OptimalControlProblem.cpp:535`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L535), term name `baseTrackingCost`; companion [`OptimalControlProblem.md#settrackingcost-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#settrackingcost-pseudocode).
- Test: [`TestBuildingBlockTerms.cpp:114`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L114).
- Contract: [`contract:mpc-tracking-deviations`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-tracking-deviations), [`contract:mpc-state-deviation`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-state-deviation), [`contract:mpc-input-deviation`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-input-deviation).
- Selection: `tracking_cost: ocs2`; all profiles.
- Difference from building blocks: `BuildingBlockTrackingCost::computeDeviations`, [`BuildingBlockTerms.cpp:117`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L117), is the same subtraction; yaw is subtracted without wrapping in both, so yaw continuity is the reference manager's responsibility.

```cpp
std::pair<vector_t, vector_t> getStateInputDeviation(scalar_t time, const vector_t& state, const vector_t& input,
                                                     const TargetTrajectories& targetTrajectories) const override
{


    // pseudo-code:
    // c     = referenceManager.getContactFlags( t )
    // x_ref = targetTrajectories.getDesiredState( t )
    // u_ref = weightCompensatingInput( info, c )            (block 8)
    // return ( x - x_ref, u - u_ref )
}
```

The state reference comes from our reference generator; only the input reference is constructed inside OCS2.


## 10. Evaluate the tracking cost
<a id="ocs2-mpc_alt_cost_ocs2-val"></a>

$$
\ell_{\mathrm{tracking}}(\mathbf x, \mathbf u, t) = \tfrac12\,\delta\mathbf x^{\top}\mathbf Q\,\delta\mathbf x + \tfrac12\,\delta\mathbf u^{\top}\mathbf R\,\delta\mathbf u
$$

- Inputs: $(\delta\mathbf x, \delta\mathbf u)$ of block 9; $\mathbf Q \in \mathbb R^{24\times24}$ from `task.info` `Q`; $\mathbf R \in \mathbb R^{24\times24}$ built by `computeInputWeightMatrix` ([`MpcNode.cpp:409`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L409)) from `task.info` `R` with the joint block mapped from foot velocities at the nominal posture; no cross term ($\mathbf P$ empty).
- Outputs: $\ell_{\mathrm{tracking}} \in \mathbb R$, dimensionless cost rate (weights carry the units).
- Upstream: `ocs2::QuadraticStateInputCost::getValue` at [`QuadraticStateInputCost.cpp:55`](../../../traversability/src/ocs2/ocs2_core/src/cost/QuadraticStateInputCost.cpp#L55) (branch `P_.size() == 0`, line 61).
- Wrapper: [`OptimalControlProblem.cpp:535`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L535).
- Test: [`TestBuildingBlockTerms.cpp:114`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L114).
- Equation reference: [`eq:mpc-stage-cost`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-stage-cost); [`contract:mpc-input-weight`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-input-weight); [`contract:mpc-cost-selection`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-cost-selection).
- Selection: `tracking_cost: ocs2`; all profiles.
- Difference from building blocks: `BuildingBlockTrackingCost::getValue` ([`BuildingBlockTerms.cpp:148`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L148)) → `computeTrackingStageCost` ([`CostManager.cpp:70`](../../terrain_aware_legged_mpc/src/CostManager.cpp#L70)); identical value.

```cpp
scalar_t QuadraticStateInputCost::getValue(scalar_t time, const vector_t& state, const vector_t& input,
                                           const TargetTrajectories& targetTrajectories, const PreComputation&) const
{


    // pseudo-code:
    // ( dx, du ) = getStateInputDeviation( t, x, u, targets )      (block 9)
    // return 0.5 dx^T Q dx + 0.5 du^T R du
}
```

The SQP transcription multiplies this rate by the interval length (block 30), so the horizon cost is a forward-Euler sum.


## 11. Form the quadratic approximation of the tracking cost
<a id="ocs2-mpc_alt_cost_ocs2-qa"></a>

$$
\nabla_{\mathbf x}\ell = \mathbf Q\,\delta\mathbf x,\quad
\nabla_{\mathbf u}\ell = \mathbf R\,\delta\mathbf u,\quad
\nabla^2_{\mathbf x\mathbf x}\ell = \mathbf Q,\quad
\nabla^2_{\mathbf u\mathbf u}\ell = \mathbf R,\quad
\nabla^2_{\mathbf u\mathbf x}\ell = \mathbf 0
$$

- Inputs: as block 10.
- Outputs: `ScalarFunctionQuadraticApproximation` with `f` (scalar), `dfdx` (24,), `dfdu` (24,), `dfdxx` (24, 24), `dfduu` (24, 24), `dfdux` (24, 24).
- Upstream: `ocs2::QuadraticStateInputCost::getQuadraticApproximation` at [`QuadraticStateInputCost.cpp:71`](../../../traversability/src/ocs2/ocs2_core/src/cost/QuadraticStateInputCost.cpp#L71) (lines 78–86).
- Wrapper: [`OptimalControlProblem.cpp:535`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L535); evaluated by `approximateCost` in the transcription, [`Transcription.cpp:62`](../../../traversability/src/ocs2/ocs2_oc/src/multiple_shooting/Transcription.cpp#L62).
- Test: [`TestBuildingBlockTerms.cpp:114`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L114) (compares the full approximation).
- Contract: [`contract:mpc-tracking-quadratic`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-tracking-quadratic).
- Selection: `tracking_cost: ocs2`; all profiles.
- Difference from building blocks: `BuildingBlockTrackingCost::getQuadraticApproximation`, [`BuildingBlockTerms.cpp:164`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L164), is analytic as well; both treat $\mathbf u_{\mathrm{ref}}$ as independent of $\mathbf x$ (it depends only on $t$).

```cpp
ScalarFunctionQuadraticApproximation QuadraticStateInputCost::getQuadraticApproximation(scalar_t time, const vector_t& state,
                                                                                        const vector_t& input,
                                                                                        const TargetTrajectories& targetTrajectories,
                                                                                        const PreComputation&) const
{


    // pseudo-code:
    // ( dx, du ) = getStateInputDeviation( t, x, u, targets )
    // dfdxx = Q;  dfduu = R;  dfdx = Q dx;  dfdu = R du;  dfdux = 0
    // f     = 0.5 dx^T dfdx + 0.5 du^T dfdu
}
```

Because the cost is exactly quadratic in $(\mathbf x, \mathbf u)$, this approximation is exact.


## 12. Use world up as the contact normal (OCS2 friction cone)
<a id="ocs2-mpc_alt_fric_ocs2-n"></a>

$$
\mathbf n = \mathbf e_z = (0, 0, 1)
$$

- Inputs: none (no terrain input reaches the class).
- Outputs: $\mathbf n \in \mathbb R^3$, unit, $W$.
- Upstream: implicit in `ocs2::legged_robot::FrictionConeConstraint`: the member `t_R_w` is initialized to the identity ([`FrictionConeConstraint.h:143`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/include/ocs2_legged_robot/constraint/FrictionConeConstraint.h#L143)), so the cone axis is the world $z$ axis; `setSurfaceNormalInWorld` throws "not implemented" ([`FrictionConeConstraint.cpp:51-54`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L51)).
- Wrapper: `setFrictionConeConstraint`, ocs2 branch, [`OptimalControlProblem.cpp:615`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L615); companion [`OptimalControlProblem.md#setfrictionconeconstraint-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#setfrictionconeconstraint-pseudocode).
- Test: `BuildingBlockTerms.FrictionConeAndZeroForceMatchOcs2OnFlatGround`, [`TestBuildingBlockTerms.cpp:144`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L144).
- Equation reference: [`eq:mpc-contact-normal`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-contact-normal) (the per-foot normal this block replaces by $\mathbf e_z$); [`contract:mpc-friction-registration`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-friction-registration).
- Selection: `friction_cone: ocs2`. The package [`mpc.yaml`](../../terrain_aware_legged_mpc/config/mpc.yaml) sets `friction_cone: building_blocks` and no profile overrides the key, so no profile selects this block; it runs only when the key is set to `ocs2` (or in tests, where `ProblemImplementation` defaults to `Ocs2`).
- Difference from building blocks: `BuildingBlockFrictionConeConstraint` reads `referenceManager.getContactNormal(i, t)` ([`BuildingBlockTerms.cpp:221`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L221)), the foothold-plan normal after the foot's first touchdown and the terrain-plane normal before it.

```cpp
class FrictionConeConstraint final : public StateInputConstraint
{


    // pseudo-code:
    // t_R_w = I_3                       (member, never changed)
    // n     = t_R_w^T e_z = e_z
}
```

On flat ground the OCS2 and building-block cones coincide, which the test at `:144` checks.


## 13. Build the contact frame (OCS2 friction cone)
<a id="ocs2-mpc_alt_fric_ocs2-fr"></a>

$$
\mathbf R_{WC} = \mathbf I_3
$$

- Inputs: none.
- Outputs: $\mathbf R_{WC} \in SO(3)$, maps contact-frame coordinates to $W$; stored as its transpose `t_R_w` (world to contact).
- Upstream: the same member `t_R_w`, [`FrictionConeConstraint.h:143`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/include/ocs2_legged_robot/constraint/FrictionConeConstraint.h#L143); its derivative `computeLocalForceDerivatives` returns `dF_du = t_R_w` ([`FrictionConeConstraint.cpp:119`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L119)).
- Wrapper: [`OptimalControlProblem.cpp:615`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L615).
- Test: [`TestBuildingBlockTerms.cpp:144`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L144).
- Contract: [`contract:mpc-contact-frame`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-contact-frame).
- Selection: `friction_cone: ocs2`; no profile (see block 12).
- Difference from building blocks: `buildContactFrame`, [`ConstraintsManager.cpp:95`](../../terrain_aware_legged_mpc/src/ConstraintsManager.cpp#L95), builds $\mathbf R_{WC} = [\mathbf t_1\ \mathbf t_2\ \mathbf n]$ with $\mathbf t_1 \perp \mathbf n$ from $\mathbf e_x$ ([`contract:mpc-contact-tangent-one`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-contact-tangent-one)); OCS2 has no frame construction.

```cpp
matrix3_t t_R_w = matrix3_t::Identity();
{


    // pseudo-code:
    // R_WC = t_R_w^T = I_3        (fixed identity, no terrain input)
}
```

The diagram box exists for alignment with the building-block view; OCS2 performs no computation here. Reference gap: OCS2 provides no API to set a contact frame (the only setter throws).


## 14. Express the contact force in the contact frame
<a id="ocs2-mpc_alt_fric_ocs2-fc"></a>

$$
\mathbf f_i^C = \mathbf R_{WC}^{\top}\,\mathbf f_i = \mathbf f_i
$$

- Inputs: $\mathbf u$, (24,), of which $\mathbf f_i$, (3,), N, $W$ (`centroidal_model::getContactForces(input, i, info)`, [`AccessHelperFunctionsImpl.h:49`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/include/ocs2_centroidal_model/implementation/AccessHelperFunctionsImpl.h#L49)).
- Outputs: $\mathbf f_i^C$, (3,), N, contact frame $C_i$ (numerically equal to $W$ here).
- Upstream: `ocs2::legged_robot::FrictionConeConstraint::getValue` at [`FrictionConeConstraint.cpp:66`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L66), lines 68–69.
- Wrapper: [`OptimalControlProblem.cpp:615`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L615).
- Test: [`TestBuildingBlockTerms.cpp:144`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L144).
- Equation reference: [`eq:mpc-contact-frame-force`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-contact-frame-force); [`contract:mpc-contact-force-coordinates`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-contact-force-coordinates).
- Selection: `friction_cone: ocs2`; no profile.
- Difference from building blocks: `expressContactForceInContactFrame`, [`ConstraintsManager.cpp:123`](../../terrain_aware_legged_mpc/src/ConstraintsManager.cpp#L123), applies the terrain-dependent $\mathbf R_{WC}^{\top}$.

```cpp
vector_t FrictionConeConstraint::getValue(scalar_t time, const vector_t& state, const vector_t& input,
                                          const PreComputation& preComp) const
{


    // pseudo-code:
    // f_W = input[ 3 i : 3 i + 3 ]
    // f_C = t_R_w * f_W                 (= f_W)
    // return coneConstraint( f_C )      (block 15)
}
```

The force is the input itself, so the cone is a function of $\mathbf u$ only.


## 15. Evaluate the smoothed friction cone
<a id="ocs2-mpc_alt_fric_ocs2-h"></a>

$$
h_i = \mu\,\big(f^C_{i,z} + f_{\mathrm{grip}}\big) - \sqrt{(f^C_{i,x})^2 + (f^C_{i,y})^2 + \epsilon^2} \ \ge\ 0,
\qquad \text{active when } c_i(t) = 1
$$

- Inputs: $\mathbf f_i^C$, (3,), N; $\mu = 0.3$ (`frictionConeSoftConstraint.frictionCoefficient`, [`task.info:174`](../../../traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info#L174)); $\epsilon^2 = 25$ N² (`friction_cone_regularization`, [`mpc.yaml`](../../terrain_aware_legged_mpc/config/mpc.yaml)); $f_{\mathrm{grip}} = 0$ N (Config default).
- Outputs: $h_i \in \mathbb R$, N; then penalized by `RelaxedBarrierPenalty` with $w = 0.1$, $\delta = 5.0$ N (`frictionConeSoftConstraint.mu`, `.delta`).
- Upstream: `ocs2::legged_robot::FrictionConeConstraint::coneConstraint` at [`FrictionConeConstraint.cpp:157`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L157); activity `isActive` at [`:59`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L59); `Config` at [`FrictionConeConstraint.h:65`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/include/ocs2_legged_robot/constraint/FrictionConeConstraint.h#L65).
- Wrapper: [`OptimalControlProblem.cpp:615-627`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L615) (constraint, barrier, `softConstraintPtr->add( footName + "_frictionCone", StateInputSoftConstraint )`).
- Test: [`TestBuildingBlockTerms.cpp:144`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L144).
- Equation reference: [`eq:mpc-friction-cone`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-friction-cone); [`contract:mpc-relaxed-barrier`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-relaxed-barrier).
- Selection: `friction_cone: ocs2`; no profile.
- Difference from building blocks: `computeFrictionConeValue`, [`ConstraintsManager.cpp:138`](../../terrain_aware_legged_mpc/src/ConstraintsManager.cpp#L138), has no gripper-force term (equivalent at $f_{\mathrm{grip}} = 0$).

```cpp
vector_t FrictionConeConstraint::coneConstraint(const vector3_t& localForces) const
{


    // pseudo-code:
    // s = sqrt( f_x^2 + f_y^2 + epsilon^2 )
    // return mu * ( f_z + f_grip ) - s
}
```

The regularization $\epsilon^2$ keeps the gradient finite at zero tangential force and moves the zero crossing to $f_z = \epsilon/\mu$ when $f_x = f_y = 0$ ([`FrictionConeConstraint.h:50-52`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/include/ocs2_legged_robot/constraint/FrictionConeConstraint.h#L50)).


## 16. Differentiate the friction cone analytically
<a id="ocs2-mpc_alt_fric_ocs2-der"></a>

$$
\frac{\partial h_i}{\partial \mathbf f^C} = \Big(-\frac{f_x}{s},\ -\frac{f_y}{s},\ \mu\Big),
\qquad
\frac{\partial^2 h_i}{\partial (\mathbf f^C)^2} = -\frac{1}{s^3}\begin{bmatrix} f_y^2 + \epsilon^2 & -f_x f_y & 0 \\ -f_x f_y & f_x^2 + \epsilon^2 & 0 \\ 0 & 0 & 0 \end{bmatrix},
\qquad s = \sqrt{f_x^2 + f_y^2 + \epsilon^2}
$$

$$
\frac{\partial h_i}{\partial \mathbf u} = \frac{\partial h_i}{\partial \mathbf f^C}\,\mathbf R_{WC}^{\top}\,\mathbf S_i,
\qquad
\frac{\partial^2 h_i}{\partial \mathbf u^2} = \mathbf S_i^{\top}\mathbf R_{WC}\,\frac{\partial^2 h_i}{\partial (\mathbf f^C)^2}\,\mathbf R_{WC}^{\top}\mathbf S_i - \eta\,\mathbf I_{24},
\qquad
\frac{\partial h_i}{\partial \mathbf x} = \mathbf 0,\quad
\frac{\partial^2 h_i}{\partial \mathbf x^2} = -\eta\,\mathbf I_{24}
$$

- Inputs: $\mathbf f_i^C$, (3,), N; $\mu$; $\epsilon^2$; $\eta = 10^{-6}$ (`hessianDiagonalShift`, Config default); $\mathbf S_i \in \mathbb R^{3\times24}$ — selector of $\mathbf f_i$ in $\mathbf u$.
- Outputs: `VectorFunctionQuadraticApproximation` with `f` (1,), `dfdx` (1, 24) zero, `dfdu` (1, 24), `dfdxx` (24, 24), `dfduu` (24, 24), `dfdux` (24, 24) zero.
- Upstream: `ocs2::legged_robot::FrictionConeConstraint::getQuadraticApproximation` at [`FrictionConeConstraint.cpp:96`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L96), using `computeConeLocalDerivatives` ([`:129`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L129)), `computeConeConstraintDerivatives` ([`:167`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L167)), `frictionConeSecondDerivativeInput` ([`:192`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L192)) and `frictionConeSecondDerivativeState` ([`:202`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/FrictionConeConstraint.cpp#L202)); the barrier composes it in `MultidimensionalPenalty::getQuadraticApproximation` ([`MultidimensionalPenalty.cpp:169`](../../../traversability/src/ocs2/ocs2_core/src/penalties/MultidimensionalPenalty.cpp#L169)) through `StateInputSoftConstraint::getQuadraticApproximation` ([`StateInputSoftConstraint.cpp:86`](../../../traversability/src/ocs2/ocs2_core/src/soft_constraint/StateInputSoftConstraint.cpp#L86), `ConstraintOrder::Quadratic`).
- Wrapper: [`OptimalControlProblem.cpp:615`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L615).
- Test: [`TestBuildingBlockTerms.cpp:144`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L144) (value and derivatives on flat ground); `FrictionCone.GradientAndHessianMatchFiniteDifferences`, [`TestConstraintsAndCost.cpp:116`](../../terrain_aware_legged_mpc/test/TestConstraintsAndCost.cpp#L116) (building-block side).
- Equation reference: [`eq:mpc-friction-cone`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-friction-cone).
- Selection: `friction_cone: ocs2`; no profile.
- Difference from building blocks: `BuildingBlockFrictionConeConstraint::getQuadraticApproximation`, [`BuildingBlockTerms.cpp:263`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L263), is analytic with the terrain $\mathbf R_{WC}$ and applies no Hessian diagonal shift ($\eta = 0$, `dfdxx` zero).

```cpp
VectorFunctionQuadraticApproximation FrictionConeConstraint::getQuadraticApproximation(scalar_t time, const vector_t& state,
                                                                                       const vector_t& input,
                                                                                       const PreComputation& preComp) const
{


    // pseudo-code:
    // f_C   = t_R_w f_W
    // g_F   = dh/df_C,  H_F = d2h/df_C2                      (computeConeLocalDerivatives)
    // dhdu  = g_F t_R_w  placed at columns 3 i .. 3 i + 2
    // ddhdu = t_R_w^T H_F t_R_w  placed at block ( 3 i, 3 i ),  then diagonal -= eta
    // dhdx  = 0,  ddhdx = -eta I,  ddhdux = 0
}
```

The diagonal shift makes the barrier-composed Hessian strictly convex; it is the one numerical difference from the building-block cone.


## 17. Evaluate the foot kinematics (CppAD)
<a id="ocs2-mpc_alt_contact_ocs2-vel"></a>

$$
\mathbf p_i(\mathbf x) = FK_i(\mathbf q),
\qquad
\mathbf v_i(\mathbf x, \mathbf u) = \mathbf J_i(\mathbf q)\,\dot{\mathbf q}(\mathbf x, \mathbf u)
$$

- Inputs: $\mathbf x$, (24,); $\mathbf u$, (24,); foot frame name.
- Outputs: $\mathbf p_i$, (3,), m, $W$; $\mathbf v_i$, (3,), m/s, `LOCAL_WORLD_ALIGNED` (origin at the foot, $W$ axes); and their linear approximations (Jacobians (3, 24) in $\mathbf x$ and $\mathbf u$).
- Upstream: `ocs2::PinocchioEndEffectorKinematicsCppAd`: `getPositionCppAd` [`PinocchioEndEffectorKinematicsCppAd.cpp:141`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioEndEffectorKinematicsCppAd.cpp#L141) and `getVelocityCppAd` [`:193`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioEndEffectorKinematicsCppAd.cpp#L193) (taped), evaluated through `getPositionLinearApproximation` [`:175`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioEndEffectorKinematicsCppAd.cpp#L175) and `getVelocityLinearApproximation` [`:230`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioEndEffectorKinematicsCppAd.cpp#L230); $\dot{\mathbf q}$ from block 4 after the velocity-update callback.
- Wrapper: `buildFootKinematics`, [`OptimalControlProblem.cpp:576`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L576), with the callback at `:569-573` (`getGeneralizedCoordinates`, `updateCentroidalDynamics`); one instance per foot at [`:765`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L765); companion [`OptimalControlProblem.md#buildfootkinematics-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#buildfootkinematics-pseudocode).
- Test: `BuildingBlockTerms.ZeroVelocityIsTheFootVelocityFromOcs2sMapping`, [`TestBuildingBlockTerms.cpp:236`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L236).
- Contract: [`contract:mpc-foot-kinematics-adapter`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-foot-kinematics-adapter); [`contract:mpc-model-foot-positions`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-model-foot-positions); [`contract:mpc-world-foot-jacobian`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-world-foot-jacobian).
- Selection: `contact_constraints: ocs2` consumes it in blocks 19–21. Profiles with `ocs2` (package default): diag_board_strict, diag_board_strict_ours, diag_cupy_rough_gt_odom, diag_gt_map, diag_gt_odom, sim_blind, sim_blind_robust, sim_blind_robust_foot_height, sim_blind_threads8, sim_cupy_rough_ocs2_swing, sim_cupy_rough_touchdown_xy, sim_flat_gt_odom, sim_flat_robust, sim_terrain_robust, sim_terrain_robust_map; `building_blocks` in sim_cupy_rough, diag_board_strict_bb, diag_board_strict_swing_ours. The kinematics object itself is built in every profile (it also serves the optional touchdown, clearance, region and collision terms).
- Difference from building blocks: `computeFootJacobian` ([`PredictionModel.cpp:101`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L101)) times `buildGeneralizedVelocityFromCentroidalState`, in double precision, with derivatives by finite differences (block 21).

```cpp
ad_vector_t PinocchioEndEffectorKinematicsCppAd::getVelocityCppAd(PinocchioInterfaceCppAd& pinocchioInterfaceCppAd,
                                                                  const PinocchioStateInputMapping<ad_scalar_t>& mapping,
                                                                  const ad_vector_t& state, const ad_vector_t& input)
{


    // pseudo-code:
    // q = mapping.getPinocchioJointPosition( x )            (block 1)
    // v = mapping.getPinocchioJointVelocity( x, u )         (block 4; needs the velocity update callback)
    // pinocchio::forwardKinematics( model, data, q, v )
    // return getFrameVelocity( foot, LOCAL_WORLD_ALIGNED ).linear()
}
```

The taped functions are compiled once per foot (block 29) and evaluated with exact Jacobians at run time.


## 18. Constrain the swing-foot force to zero
<a id="ocs2-mpc_alt_contact_ocs2-zf"></a>

$$
\mathbf g_{\mathrm{zf},i}(\mathbf u) = \mathbf f_i = \mathbf 0,
\qquad \text{active when } c_i(t) = 0
$$

- Inputs: $\mathbf u$, (24,); $c_i(t)$.
- Outputs: $\mathbf g_{\mathrm{zf},i}$, (3,), N, $W$; linearization $\partial\mathbf g/\partial\mathbf x = \mathbf 0$, $\partial\mathbf g/\partial\mathbf u = \mathbf S_i$.
- Upstream: `ocs2::legged_robot::ZeroForceConstraint`: `isActive` [`ZeroForceConstraint.cpp:50`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroForceConstraint.cpp#L50), `getValue` [`:57`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroForceConstraint.cpp#L57), `getLinearApproximation` [`:64`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroForceConstraint.cpp#L64).
- Wrapper: `setContactConstraints`, [`OptimalControlProblem.cpp:680`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L680), term `footName + "_zeroForce"` in `equalityConstraintPtr`; companion [`OptimalControlProblem.md#setcontactconstraints-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#setcontactconstraints-pseudocode).
- Test: [`TestBuildingBlockTerms.cpp:144`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L144); `MpcSolve.ImplementationMixesUnderAPlannedTrot`, [`TestMpcSolve.cpp:288`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L288).
- Equation reference: [`eq:mpc-zero-force-residual`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-zero-force-residual); [`contract:mpc-swing-force-adapter`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-force-adapter); [`contract:mpc-contact-equality-selection`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-contact-equality-selection).
- Selection: `contact_constraints: ocs2`; the 15 profiles listed in block 17.
- Difference from building blocks: `BuildingBlockZeroForceConstraint`, [`BuildingBlockTerms.cpp:320`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L320), is identical including the exact selector Jacobian.

```cpp
vector_t ZeroForceConstraint::getValue(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const
{


    // pseudo-code:
    // active only if not c_i( t )
    // return input[ 3 i : 3 i + 3 ]
}
```

The SQP removes this equality by projection (block 31), so swing forces are eliminated from the QP rather than penalized.


## 19. Constrain the stance-foot velocity
<a id="ocs2-mpc_alt_contact_ocs2-zv"></a>

$$
\mathbf g_{\mathrm{zv},i}(\mathbf x, \mathbf u) = \mathbf A_v\,\mathbf v_i + \mathbf A_x\,\mathbf p_i + \mathbf b = \mathbf v_i + k_p\,p_{i,z}\,\mathbf e_z = \mathbf 0,
\qquad \text{active when } c_i(t) = 1
$$

- Inputs: $\mathbf v_i$, $\mathbf p_i$ of block 17; $\mathbf A_v = \mathbf I_3$, $\mathbf b = \mathbf 0$, $\mathbf A_x = k_p\,\mathbf e_z\mathbf e_z^{\top}$ only when $k_p \ne 0$; $k_p$ = `positionErrorGain` = 0.0 1/s ([`task.info:10`](../../../traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info#L10)), so the running constraint is $\mathbf v_i = \mathbf 0$.
- Outputs: $\mathbf g_{\mathrm{zv},i}$, (3,), m/s, $W$.
- Upstream: `ocs2::legged_robot::ZeroVelocityConstraintCppAd` (ctor [`ZeroVelocityConstraintCppAd.cpp:38`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroVelocityConstraintCppAd.cpp#L38), `isActive` [`:58`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroVelocityConstraintCppAd.cpp#L58), `getValue` [`:65`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroVelocityConstraintCppAd.cpp#L65)) delegating to `EndEffectorLinearConstraint::getValue` ([`EndEffectorLinearConstraint.cpp:74`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/EndEffectorLinearConstraint.cpp#L74)).
- Wrapper: [`OptimalControlProblem.cpp:669-676`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L669) (configuration) and [`:683`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L683) (term `footName + "_zeroVelocity"`).
- Test: [`TestBuildingBlockTerms.cpp:236`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L236) (building-block value equals OCS2's mapped foot velocity, and the $k_p$ term).
- Contract: [`contract:mpc-stance-velocity-kernel`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-stance-velocity-kernel), [`contract:mpc-stance-velocity-adapter`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-stance-velocity-adapter).
- Selection: `contact_constraints: ocs2`; the 15 profiles of block 17.
- Difference from building blocks: `BuildingBlockZeroVelocityConstraint`, [`BuildingBlockTerms.cpp:383`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L383), computes the same value in double precision with finite-difference Jacobians.

```cpp
vector_t EndEffectorLinearConstraint::getValue(scalar_t time, const vector_t& state, const vector_t& input,
                                               const PreComputation& preComp) const
{


    // pseudo-code:
    // g = b
    // if A_x set:  g += A_x * p_i( x )
    // if A_v set:  g += A_v * v_i( x, u )
    // return g
}
```

The position term, when enabled, stabilizes the stance-foot height towards $z = 0$ in $W$, which is a flat-ground assumption; it is disabled on the Go2.


## 20. Constrain the swing-foot normal velocity
<a id="ocs2-mpc_alt_contact_ocs2-nv"></a>

$$
g_{\mathrm{nv},i}(\mathbf x, \mathbf u, t) = \mathbf e_z^{\top}\mathbf v_i - \dot z_i^{\mathrm{ref}}(t) + k_p\big(p_{i,z} - z_i^{\mathrm{ref}}(t)\big) = 0,
\qquad \text{active when } c_i(t) = 0
$$

- Inputs: $\mathbf v_i$, $\mathbf p_i$ of block 17; $z_i^{\mathrm{ref}}(t)$, m, and $\dot z_i^{\mathrm{ref}}(t)$, m/s, $W$, from OCS2's swing planner (blocks 23–27) through the pre-computation (block 22); $k_p = 0$.
- Outputs: $g_{\mathrm{nv},i} \in \mathbb R$, m/s.
- Upstream: `ocs2::legged_robot::NormalVelocityConstraintCppAd` (ctor [`NormalVelocityConstraintCppAd.cpp:39`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/NormalVelocityConstraintCppAd.cpp#L39), `isActive` [`:59`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/NormalVelocityConstraintCppAd.cpp#L59), `getValue` [`:66`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/NormalVelocityConstraintCppAd.cpp#L66)), which reconfigures its `EndEffectorLinearConstraint` from `LeggedRobotPreComputation::getEeNormalVelocityConstraintConfigs()[i]` on every call.
- Wrapper: [`OptimalControlProblem.cpp:687`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L687), term `footName + "_normalVelocity"`.
- Test: no direct test of the OCS2 class; `MpcSolve.PlannedTrotReachesThePolicy`, [`TestMpcSolve.cpp:250`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L250), exercises it in a solve.
- Contract: [`contract:mpc-normal-velocity-kernel`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-normal-velocity-kernel), [`contract:mpc-swing-velocity-adapter`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-swing-velocity-adapter).
- Selection: `contact_constraints: ocs2` (15 profiles of block 17). The node refuses `swing_trajectory_source: locomotion_reference` with this choice ([`MpcNode.cpp:175-178`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L175)), because this class reads only OCS2's spline.
- Difference from building blocks: `BuildingBlockNormalVelocityConstraint::getValue`, [`BuildingBlockTerms.cpp:460`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L460), reads $z^{\mathrm{ref}}$ and $\dot z^{\mathrm{ref}}$ through `getSwingHeightReference` / `getSwingHeightRateReference` ([`ReferenceManager.cpp:1556`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1556), [`:1581`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1581)), which return our swing curve when `swing_trajectory_source: locomotion_reference` and OCS2's spline otherwise.

```cpp
vector_t NormalVelocityConstraintCppAd::getValue(scalar_t time, const vector_t& state, const vector_t& input,
                                                 const PreComputation& preComp) const
{


    // pseudo-code:
    // active only if not c_i( t )
    // config = cast<LeggedRobotPreComputation>( preComp ).getEeNormalVelocityConstraintConfigs()[ i ]   (block 22)
    // eeLinearConstraint.configure( config )
    // return eeLinearConstraint.getValue( t, x, u, preComp )         (A_v = e_z^T, b = -zdot_ref - k_p z_ref)
}
```

The constraint fixes only the vertical foot velocity; the horizontal swing path is left to the cost and the dynamics.


## 21. Evaluate the compiled contact-constraint derivatives
<a id="ocs2-mpc_alt_contact_ocs2-der"></a>

$$
\frac{\partial \mathbf g}{\partial \mathbf x} = \mathbf A_x\frac{\partial \mathbf p_i}{\partial \mathbf x} + \mathbf A_v\frac{\partial \mathbf v_i}{\partial \mathbf x},
\qquad
\frac{\partial \mathbf g}{\partial \mathbf u} = \mathbf A_v\frac{\partial \mathbf v_i}{\partial \mathbf u},
\qquad
\frac{\partial \mathbf g_{\mathrm{zf},i}}{\partial \mathbf u} = \mathbf S_i
$$

- Inputs: $\mathbf x$, $\mathbf u$; the configuration $(\mathbf A_x, \mathbf A_v, \mathbf b)$ of block 19 or 20.
- Outputs: `VectorFunctionLinearApproximation` with `f` ($n_c$,), `dfdx` ($n_c$, 24), `dfdu` ($n_c$, 24), $n_c = 3$ (zero velocity, zero force) or 1 (normal velocity).
- Upstream: `ocs2::legged_robot::EndEffectorLinearConstraint::getLinearApproximation` at [`EndEffectorLinearConstraint.cpp:89`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/EndEffectorLinearConstraint.cpp#L89) with the CppAD Jacobians of block 17; called by `ZeroVelocityConstraintCppAd::getLinearApproximation` ([`ZeroVelocityConstraintCppAd.cpp:73`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroVelocityConstraintCppAd.cpp#L73)) and `NormalVelocityConstraintCppAd::getLinearApproximation` ([`NormalVelocityConstraintCppAd.cpp:77`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/NormalVelocityConstraintCppAd.cpp#L77)); the zero-force selector is exact at [`ZeroForceConstraint.cpp:64-71`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/constraint/ZeroForceConstraint.cpp#L64).
- Wrapper: [`OptimalControlProblem.cpp:680-687`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L680).
- Test: [`TestMpcSolve.cpp:216`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L216) and [`:288`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L288) compare policies across implementations; no unit test compares the Jacobians directly.
- Contract: [`contract:mpc-central-jacobian`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#contract:mpc-central-jacobian) (the alternative).
- Selection: `contact_constraints: ocs2`; the 15 profiles of block 17.
- Difference from building blocks: `computeFiniteDifferenceJacobian` ([`BuildingBlockTerms.cpp:19`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L19)) for the velocity terms, e.g. [`BuildingBlockTerms.cpp:492`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L492); force selection exact in both.

```cpp
VectorFunctionLinearApproximation EndEffectorLinearConstraint::getLinearApproximation(scalar_t time, const vector_t& state,
                                                                                      const vector_t& input,
                                                                                      const PreComputation& preComp) const
{


    // pseudo-code:
    // L.f = b;  L.dfdx = 0;  L.dfdu = 0
    // if A_x set:  P = kinematics.getPositionLinearApproximation( x );  L.f += A_x P.f;  L.dfdx += A_x P.dfdx
    // if A_v set:  V = kinematics.getVelocityLinearApproximation( x, u )
    //              L.f += A_v V.f;  L.dfdx += A_v V.dfdx;  L.dfdu += A_v V.dfdu
}
```

The constraints are declared `ConstraintOrder::Linear`, so only first derivatives enter the SQP subproblem.


## 22. Prepare the pre-computation
<a id="ocs2-mpc_ocp-pre"></a>

$$
\mathbf b_i = -\dot z_i^{\mathrm{ref}}(t) - k_p\,z_i^{\mathrm{ref}}(t),
\qquad
\mathbf A_{v,i} = \mathbf e_z^{\top},
\qquad
\mathbf A_{x,i} = k_p\,\mathbf e_z^{\top}\ (k_p \ne 0)
$$

- Inputs: request set, $t$ (s), $\mathbf x$, $\mathbf u$; `SwingTrajectoryPlanner` (held by reference, updated by block 23); $k_p$ = `positionErrorGain`.
- Outputs: `eeNormalVelConConfigs_`, four `EndEffectorLinearConstraint::Config` (one per foot), valid at $t$.
- Upstream: `ocs2::legged_robot::LeggedRobotPreComputation::request` at [`LeggedRobotPreComputation.cpp:65`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/LeggedRobotPreComputation.cpp#L65) (lines 71–86), reading `getZvelocityConstraint` / `getZpositionConstraint` ([`SwingTrajectoryPlanner.cpp:50`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L50), [`:58`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L58)); the SQP calls it once per node, [`Transcription.cpp:59`](../../../traversability/src/ocs2/ocs2_oc/src/multiple_shooting/Transcription.cpp#L59).
- Wrapper: `setPreComputation`, [`OptimalControlProblem.cpp:709`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L709), with `*referenceManager.getSwingTrajectoryPlanner()`; companion [`OptimalControlProblem.md#setprecomputation-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#setprecomputation-pseudocode).
- Test: none direct; exercised by every solve in [`TestMpcSolve.cpp`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp).
- Contract: [`contract:mpc-precomputation-registration`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-precomputation-registration).
- Selection: always registered (no key); all profiles. Its configs are read only by the OCS2 normal-velocity constraint (block 20), so it has an effect only with `contact_constraints: ocs2`.
- Difference from building blocks: no building-block pre-computation exists; the building-block terms recompute kinematics per call and ignore `PreComputation`.

```cpp
void LeggedRobotPreComputation::request(RequestSet request, scalar_t t, const vector_t& x, const vector_t& u)
{


    // pseudo-code:
    // if request has none of Cost, Constraint, SoftConstraint:  return
    // if request has Constraint:
    //     for i = 1 .. 4:
    //         b  = -swingPlanner.getZvelocityConstraint( i, t );  A_v = ( 0, 0, 1 )
    //         if k_p != 0:  b -= k_p swingPlanner.getZpositionConstraint( i, t );  A_x = ( 0, 0, k_p )
    //         eeNormalVelConConfigs[ i ] = ( b, A_x, A_v )
}
```

Despite the diagram label ("swing references, kinematics caches"), this class caches only the swing configs; it holds no kinematics cache (Reference gap: no kinematics caching found in `LeggedRobotPreComputation`).


## 23. Get the mode schedule for the solve
<a id="ocs2-mpc_swing-ms"></a>

$$
\mathcal M = \mathrm{schedule}\big(t_0 - T_h,\ t_f + T_h\big),
\qquad T_h = t_f - t_0
$$

- Inputs: $t_0, t_f$, s (solve horizon, $T_h = 1.0$ s from `mpc.timeHorizon`); the gait template held by `GaitSchedule`.
- Outputs: `ModeSchedule` $\mathcal M = (\{t_k\}, \{m_k\})$, event times in s and mode numbers (contact-flag encoding, 15 = full stance), mode $m_k$ on $[t_{k-1}, t_k)$.
- Upstream: `ocs2::legged_robot::GaitSchedule::getModeSchedule` at [`GaitSchedule.cpp:78`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/gait/GaitSchedule.cpp#L78) (drops events before the lower bound, sets the first mode to stance, tiles the template to the upper bound); upstream calls it from `SwitchedModelReferenceManager::modifyReferences` ([`SwitchedModelReferenceManager.cpp:65`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/reference_manager/SwitchedModelReferenceManager.cpp#L65)), which our class overrides.
- Wrapper: `TerrainAwareReferenceManager::modifyReferences`, [`ReferenceManager.cpp:1804`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1804), only while no planned schedule was ever set; option C at [`MpcNode.cpp:815`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L815) with window $[t - T_h, t + 2T_h]$ after the one-time `insertModeSequenceTemplate` (`:811`). `modifyReferences` is invoked by `ReferenceManager::preSolverRun` ([`ReferenceManager.cpp:43-47`](../../../traversability/src/ocs2/ocs2_oc/src/synchronized_module/ReferenceManager.cpp#L43), upstream `ocs2_oc`) from `SolverBase::preRun` ([`SolverBase.cpp:93`](../../../traversability/src/ocs2/ocs2_oc/src/oc_solver/SolverBase.cpp#L93)); companion [`ReferenceManager.md#modifyreferences-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#modifyreferences-pseudocode).
- Test: `ModeSchedule.TemplateIsTiledFromTimeZero`, [`TestReferenceManager.cpp:89`](../../terrain_aware_legged_mpc/test/TestReferenceManager.cpp#L89); `MpcSolve.ScheduleWithoutHistorySurvivesTrajectorySpreading`, [`TestMpcSolve.cpp:428`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L428).
- Contract: [`contract:mpc-mode-schedule`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-mode-schedule).
- Selection: `contact_schedule_source: ocs2_gait_schedule` (option C); no profile sets it (all use the default `gait_scheduler`, option A), so in every profile the schedule comes from `buildOcs2ModeSchedule` ([`ReferenceManager.cpp:202`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L202)) and this call is a fallback that runs only before the first planned schedule.
- Difference from building blocks: option A builds $\mathcal M$ from the gait scheduler's planned contact schedule, extended to $t + 2T_h$, and our `modifyReferences` appends a closing stance phase when the schedule ends in a swing (`:1806-1812`), which `GaitSchedule` guarantees by tiling.

```cpp
ModeSchedule GaitSchedule::getModeSchedule(scalar_t lowerBoundTime, scalar_t upperBoundTime)
{


    // pseudo-code:
    // k = first event index with t_k >= lowerBoundTime
    // if k > 0:  erase events and modes before k - 1;  modes[ 0 ] = STANCE
    // erase the last (default stance) phase
    // tile the template from the last event (or upperBoundTime) to upperBoundTime
    // return modeSchedule
}
```

The schedule is read over three horizons so that every swing inside $[t_0, t_f]$ has both a lift-off and a touchdown event, which block 24 requires.


## 24. Find the lift-off and touchdown times
<a id="ocs2-mpc_swing-lt"></a>

$$
s = \max\{k < p : c_i(m_k) = 1\},\quad
f = \min\{k > p : c_i(m_k) = 1\} - 1,\quad
t_{\mathrm{lo}} = t_s,\quad t_{\mathrm{td}} = t_f
$$

- Inputs: $\mathcal M$ of block 23; foot $i$; swing phase index $p$ with $c_i(m_p) = 0$.
- Outputs: $t_{\mathrm{lo}}$ (end of the last stance phase before the swing) and $t_{\mathrm{td}}$ (end of the last swing phase), s, per foot and swing phase.
- Upstream: `ocs2::legged_robot::SwingTrajectoryPlanner::update` at [`SwingTrajectoryPlanner.cpp:78`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L78) (lines 83–101) using `extractContactFlags` ([`:141`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L141)), `updateFootSchedule` ([`:123`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L123)) and `findIndex` ([`:159`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L159)); `checkThatIndicesAreValid` ([`:191`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L191)) throws when a swing has no lift-off or touchdown in $\mathcal M$.
- Wrapper: [`ReferenceManager.cpp:1823`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1823) (flat-ground overload, `update( modeSchedule, 0.0 )` → [`SwingTrajectoryPlanner.cpp:66`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L66)) and [`:1829`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1829) (height-sequence overload).
- Test: `BuildingBlockTerms` fixture constructs the planner, [`TestBuildingBlockTerms.cpp:61`](../../terrain_aware_legged_mpc/test/TestBuildingBlockTerms.cpp#L61); `SwingSegment.LiftOffTimesAndFootholdApexOnATrot`, [`TestReferenceManager.cpp:632`](../../terrain_aware_legged_mpc/test/TestReferenceManager.cpp#L632) (our equivalent).
- Contract: [`contract:mpc-swing-reference-selection`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-reference-selection).
- Selection: `update` runs in every profile on every solve. Its spline feeds the normal-velocity constraint when `swing_trajectory_source: ocs2` (all profiles except sim_cupy_rough and diag_board_strict_swing_ours).
- Difference from building blocks: `buildSwingSegments`, [`ReferenceManager.cpp:1437`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1437), finds the same times for our swing curve.

```cpp
void SwingTrajectoryPlanner::update(const ModeSchedule& modeSchedule, const feet_array_t<scalar_array_t>& liftOffHeightSequence,
                                    const feet_array_t<scalar_array_t>& touchDownHeightSequence)
{


    // pseudo-code:
    // c[ i ][ p ] = modeNumber2StanceLeg( modes[ p ] )[ i ]
    // for each foot i, swing phase p (c[ i ][ p ] = 0):
    //     s = last stance index before p;  f = (first stance index after p) - 1
    //     t_lo = eventTimes[ s ];  t_td = eventTimes[ f ]          (throws if s < 0 or f >= last)
}
```

Because $t_k$ is the end of phase $k$, $t_s$ is the instant the foot leaves the ground and $t_f$ the instant it lands.


## 25. Scale short swings
<a id="ocs2-mpc_swing-ks"></a>

$$
\kappa = \min\Big(1,\ \frac{t_{\mathrm{td}} - t_{\mathrm{lo}}}{T_{\mathrm{scale}}}\Big)
$$

- Inputs: $t_{\mathrm{lo}}, t_{\mathrm{td}}$, s; $T_{\mathrm{scale}} = 0.15$ s (`swing_trajectory_config.swingTimeScale`, [`task.info:23`](../../../traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info#L23)).
- Outputs: $\kappa \in (0, 1]$, dimensionless.
- Upstream: `ocs2::legged_robot::SwingTrajectoryPlanner::swingTrajectoryScaling` at [`SwingTrajectoryPlanner.cpp:217`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L217), called at [`:103`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L103).
- Wrapper: [`ReferenceManager.cpp:1823`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1823), [`:1829`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1829); settings loaded at [`MpcNode.cpp:392-393`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L392).
- Test: none for the OCS2 scaling.
- Contract: [`contract:mpc-swing-heights`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-heights).
- Selection: as block 24.
- Difference from building blocks: our swing curve ([`eq:mpc-swing-height-reference-ours`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-swing-height-reference-ours)) does not scale short swings. With the 0.5 s trot the swing lasts 0.25 s, so $\kappa = 1$ in normal walking.

```cpp
scalar_t SwingTrajectoryPlanner::swingTrajectoryScaling(scalar_t startTime, scalar_t finalTime, scalar_t swingTimeScale)
{


    // pseudo-code:
    // return min( 1, ( t_td - t_lo ) / T_scale )
}
```

The factor shrinks apex height and boundary velocities together for swings shorter than $T_{\mathrm{scale}}$.


## 26. Set the spline nodes
<a id="ocs2-mpc_swing-nd"></a>

$$
\text{lift-off: } \big(t_{\mathrm{lo}},\ z^{\mathrm{lo}},\ \kappa v_{\mathrm{lo}}\big),\quad
\text{apex: } \big(\bar t,\ \min(z^{\mathrm{lo}}, z^{\mathrm{td}}) + \kappa h_{\mathrm{sw}},\ 0\big),\quad
\text{touchdown: } \big(t_{\mathrm{td}},\ z^{\mathrm{td}},\ \kappa v_{\mathrm{td}}\big),
\qquad \bar t = \tfrac12(t_{\mathrm{lo}} + t_{\mathrm{td}})
$$

- Inputs: $t_{\mathrm{lo}}, t_{\mathrm{td}}$, s; $\kappa$; $z^{\mathrm{lo}}, z^{\mathrm{td}}$, m, $W$ (per foot and phase, from our `buildSwingHeightSequences` or 0 on flat ground); $v_{\mathrm{lo}} = 0.05$ m/s, $v_{\mathrm{td}} = -0.1$ m/s, $h_{\mathrm{sw}} = 0.08$ m ([`task.info:20-22`](../../../traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info#L20)).
- Outputs: three nodes $(t, z, \dot z)$ per swing; for a stance phase a constant spline at $z^{\mathrm{lo}}$ on $[0, 1]$.
- Upstream: [`SwingTrajectoryPlanner.cpp:105-108`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L105) (stance at `:111-113`), and `ocs2::legged_robot::SplineCpg::SplineCpg` at [`SplineCpg.cpp:38`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SplineCpg.cpp#L38) (apex node at the mid time with zero velocity).
- Wrapper: [`ReferenceManager.cpp:1829`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1829) with `buildSwingHeightSequences` ([`:1284`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1284), `terrain_swing_heights: true` and terrain received) or [`:1823`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1823) (heights 0).
- Test: `SwingHeights.FirstUpcomingTouchdownTakesTheFootholdLaterOnesHold`, [`TestReferenceManager.cpp:381`](../../terrain_aware_legged_mpc/test/TestReferenceManager.cpp#L381) (the height sequences passed in).
- Contract: [`contract:mpc-swing-heights`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-heights); [`contract:mpc-swing-apex-selection`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-apex-selection) (our apex, for comparison).
- Selection: heights from terrain when `terrain_swing_heights: true` (all profiles except sim_blind, sim_blind_threads8, sim_flat_gt_odom, sim_flat_robust, which use flat ground $z = 0$); spline consumed when `swing_trajectory_source: ocs2` (block 24).
- Difference from building blocks: our swing curve takes the apex from the foothold plan (`Foothold.swing_apex_height`) instead of $\min(z^{\mathrm{lo}}, z^{\mathrm{td}}) + \kappa h_{\mathrm{sw}}$; on a step up the OCS2 apex is only $h_{\mathrm{sw}}$ above the lower end.

```cpp
SplineCpg::SplineCpg(CubicSpline::Node liftOff, scalar_t midHeight, CubicSpline::Node touchDown)
{


    // pseudo-code:
    // t_mid = ( t_lo + t_td ) / 2
    // left  = CubicSpline( liftOff, ( t_mid, midHeight, 0 ) )
    // right = CubicSpline( ( t_mid, midHeight, 0 ), touchDown )
}
```

The apex is placed at the time midpoint with zero vertical velocity, so each swing is two cubic segments that meet with continuous position and velocity.


## 27. Fit the cubic Hermite segments
<a id="ocs2-mpc_swing-cub"></a>

$$
z(r) = c_0 + c_1 r + c_2 r^2 + c_3 r^3,\qquad r = \frac{t - t_0}{\Delta},\ \Delta = t_1 - t_0
$$

$$
c_0 = z_0,\quad c_1 = \Delta v_0,\quad c_2 = 3(z_1 - z_0) - \Delta(2v_0 + v_1),\quad c_3 = 2(z_0 - z_1) + \Delta(v_0 + v_1),
\qquad
\dot z(t) = \frac{3c_3 r^2 + 2c_2 r + c_1}{\Delta}
$$

- Inputs: segment end nodes $(t_0, z_0, v_0)$ and $(t_1, z_1, v_1)$, s, m, m/s.
- Outputs: $z_i^{\mathrm{ref}}(t)$, m, and $\dot z_i^{\mathrm{ref}}(t)$, m/s, $W$; piecewise per foot, indexed by phase through `findIndexInTimeArray` over the event times.
- Upstream: `ocs2::legged_robot::CubicSpline::CubicSpline` at [`CubicSpline.cpp:38`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/CubicSpline.cpp#L38), `position` [`:61`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/CubicSpline.cpp#L61), `velocity` [`:69`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/CubicSpline.cpp#L69); read by `getZpositionConstraint` / `getZvelocityConstraint` ([`SwingTrajectoryPlanner.cpp:50-61`](../../../traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/foot_planner/SwingTrajectoryPlanner.cpp#L50)).
- Wrapper: [`ReferenceManager.cpp:1823`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1823) / [`:1829`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1829) (fit); read by block 22 and, for the building-block constraint, by [`ReferenceManager.cpp:1577`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1577) and [`:1599`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1599).
- Test: none for `CubicSpline`; `SwingSegment.CurveMatchesTheHandWorkedValues`, [`TestReferenceManager.cpp:602`](../../terrain_aware_legged_mpc/test/TestReferenceManager.cpp#L602), covers our curve.
- Contract: [`contract:mpc-swing-reference-selection`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-reference-selection).
- Selection: as blocks 24 and 26.
- Difference from building blocks: `computeSwingSegmentHeightReference`, [`ReferenceManager.cpp:1504`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp#L1504), evaluates our curve ([`eq:mpc-swing-height-rate-reference-ours`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-swing-height-rate-reference-ours)).

```cpp
CubicSpline::CubicSpline(Node start, Node end)
{


    // pseudo-code:
    // Delta = t_1 - t_0;  dp = z_1 - z_0;  dv = v_1 - v_0
    // c_0 = z_0;  c_1 = Delta v_0
    // c_2 = -Delta ( 3 v_0 + dv ) + 3 dp;  c_3 = Delta ( 2 v_0 + dv ) - 2 dp
}
```

The coefficients are the cubic Hermite basis in normalized time, so the segment matches position and velocity at both ends.


## 28. Discretize time
<a id="ocs2-mpc_sqp-mesh"></a>

$$
t_{k+1} = \begin{cases} t_e, & t_k + \Delta t \ge t_e \ \text{(next event)} \\ \min(t_k + \Delta t,\ t_f), & \text{otherwise} \end{cases},
\qquad t_0 = t,\ t_f = t + T_h
$$

- Inputs: $t_0$, $t_f$, s; $\Delta t = 0.015$ s (`sqp.dt`); event times $\{t_e\}$ of $\mathcal M$; $\Delta t_{\min} = 10\,\varepsilon$.
- Outputs: `std::vector<AnnotatedTime>`, $N+1$ nodes, each `None`, `PreEvent` or `PostEvent`; every event inside the horizon appears twice (pre and post).
- Upstream: `ocs2::timeDiscretizationWithEvents` at [`TimeDiscretization.cpp:60`](../../../traversability/src/ocs2/ocs2_oc/src/oc_data/TimeDiscretization.cpp#L60), called at [`SqpSolver.cpp:193`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L193).
- Wrapper: `updateMpc`, [`MpcSolver.cpp:84`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L84), called on the node timer at [`MpcNode.cpp:1004`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L1004).
- Test: [`TestMpcSolve.cpp:250`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L250); `MpcSolve.TouchdownTargetIsReturnedOnlyAtTheMatchingTouchdownEvent`, [`TestMpcSolve.cpp:467`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L467) (event annotation).
- Equation reference: [09.03 Step 1](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#step-1-discretize-multiple-shooting); [00.07](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/07_time_discretization.md).
- Selection: always (no key); all profiles.
- Difference from building blocks: no building-block alternative; our `MotionReference` knot times are a separate grid for the reference only.

```cpp
std::vector<AnnotatedTime> timeDiscretizationWithEvents(scalar_t initTime, scalar_t finalTime, scalar_t dt,
                                                        const scalar_array_t& eventTimes, scalar_t dt_min)
{


    // pseudo-code:
    // nodes = [ ( t_0, None ) ]
    // while last < t_f:
    //     next = last + dt;  if an event t_e <= next:  next = ( t_e, PreEvent )
    //     if next >= t_f:  next = ( t_f, None )
    //     append next, or overwrite last if closer than dt_min
    // duplicate each PreEvent as a PostEvent
}
```

Aligning nodes with events lets the contact mode be constant inside every shooting interval.


## 29. Generate the CppAD derivative libraries
<a id="ocs2-mpc_sqp-cad"></a>

$$
\mathbf F(\mathbf z) \ \mapsto\ \Big(\mathbf F(\mathbf z),\ \frac{\partial\mathbf F}{\partial\mathbf z}(\mathbf z)\Big)\ \text{compiled to C},
\qquad \mathbf z = (\mathbf x, \mathbf u)
$$

- Inputs: the taped function (flow map, foot position, foot velocity); variable dimension; model name; folder `$HOME/ocs2_cpp_ad/terrain_aware_legged_mpc` (`model_folder_cpp_ad`); `recompileLibrariesCppAd false` ([`task.info:14`](../../../traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info#L14)).
- Outputs: shared libraries with value and first-order sparse Jacobian (`ApproximationOrder::First`); loaded if present, generated otherwise (minutes on first start).
- Upstream: `ocs2::CppAdInterface::loadModelsIfAvailable` at [`CppAdInterface.cpp:140`](../../../traversability/src/ocs2/ocs2_core/src/automatic_differentation/CppAdInterface.cpp#L140) → `createModels` [`:71`](../../../traversability/src/ocs2/ocs2_core/src/automatic_differentation/CppAdInterface.cpp#L71) or `loadModels` [`:125`](../../../traversability/src/ocs2/ocs2_core/src/automatic_differentation/CppAdInterface.cpp#L125); invoked by the constructors of `PinocchioCentroidalDynamicsAD` ([`PinocchioCentroidalDynamicsAD.cpp:56-63`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp#L56)) and `PinocchioEndEffectorKinematicsCppAd` ([`PinocchioEndEffectorKinematicsCppAd.cpp:83-109`](../../../traversability/src/ocs2/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioEndEffectorKinematicsCppAd.cpp#L83)).
- Wrapper: [`OptimalControlProblem.cpp:502`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L502) (dynamics, `prediction_model: ocs2`) and [`:576`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp#L576) (feet, always); problem built at [`MpcNode.cpp:439`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L439).
- Test: every test that builds the problem (e.g. [`TestMpcSolve.cpp:189`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L189)) generates or loads the libraries.
- Contract: [`contract:mpc-problem-assembly`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-problem-assembly).
- Selection: foot kinematics libraries in all profiles; the dynamics library only with `prediction_model: ocs2` (all profiles).
- Difference from building blocks: building-block terms need no code generation; their derivatives are central finite differences at run time.

```cpp
void CppAdInterface::loadModelsIfAvailable(ApproximationOrder approximationOrder, bool verbose)
{


    // pseudo-code:
    // if library file exists in modelFolder:  loadModels()
    // else:                                   createModels( First )     (tape, generate C source, compile, load)
}
```

A stale library in the folder is loaded as is; regeneration after a model change requires deleting the folder or `recompileLibrariesCppAd true`.


## 30. Integrate the dynamics
<a id="ocs2-mpc_sqp-int"></a>

$$
\mathbf k_1 = \mathbf f(\mathbf x_k, \mathbf u_k),\quad
\mathbf k_2 = \mathbf f(\mathbf x_k + \Delta t_k\,\mathbf k_1,\ \mathbf u_k),\quad
\mathbf F_k(\mathbf x_k, \mathbf u_k) = \mathbf x_k + \tfrac{\Delta t_k}{2}(\mathbf k_1 + \mathbf k_2)
$$

- Inputs: $\mathbf x_k$, $\mathbf u_k$, (24,) each; $t_k$, $\Delta t_k$, s; the flow map and its linearization (blocks 5, 6).
- Outputs: $\mathbf F_k$, (24,), and its sensitivities $\mathbf A_k = \partial\mathbf F_k/\partial\mathbf x_k$, $\mathbf B_k = \partial\mathbf F_k/\partial\mathbf u_k$, (24, 24) each.
- Upstream: `ocs2::rk2Discretization` at [`SensitivityIntegratorImpl.cpp:68`](../../../traversability/src/ocs2/ocs2_core/src/integration/SensitivityIntegratorImpl.cpp#L68) and `rk2SensitivityDiscretization` at [`:84`](../../../traversability/src/ocs2/ocs2_core/src/integration/SensitivityIntegratorImpl.cpp#L84), selected by `selectDynamicsDiscretization` ([`SensitivityIntegrator.cpp:41`](../../../traversability/src/ocs2/ocs2_core/src/integration/SensitivityIntegrator.cpp#L41)) from `sqp.integratorType RK2`; applied in `setupIntermediateNode` ([`Transcription.cpp:54`](../../../traversability/src/ocs2/ocs2_oc/src/multiple_shooting/Transcription.cpp#L54)).
- Wrapper: `updateMpc`, [`MpcSolver.cpp:84`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L84).
- Test: `PredictionModel.HeunStepAndShootingDefect`, [`TestPredictionModel.cpp:80`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L80) (our `computeRungeKutta2Step`, [`PredictionModel.cpp:333`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L333)).
- Equation reference: [09.03 Step 1](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#step-1-discretize-multiple-shooting).
- Selection: always; all profiles.
- Difference from building blocks: `computeRungeKutta2Step` is a reference implementation only; the running solver always uses OCS2's integrator.

```cpp
vector_t rk2Discretization(SystemDynamicsBase& system, scalar_t t, const vector_t& x, const vector_t& u, scalar_t dt)
{


    // pseudo-code:
    // k1 = f( t, x, u )
    // k2 = f( t + dt, x + dt k1, u )
    // return x + dt/2 ( k1 + k2 )
}
```

Heun's method holds $\mathbf u_k$ constant over the interval (zero-order hold), and its sensitivity version propagates $\mathbf A_k$ and $\mathbf B_k$ through both stages.


## 31. Transcribe by multiple shooting
<a id="ocs2-mpc_sqp-tr"></a>

$$
\mathbf r_k = \mathbf F_k(\mathbf x_k, \mathbf u_k) - \mathbf x_{k+1} = \mathbf 0,
\qquad
J(\mathbf Z) = \sum_{k=0}^{N-1} \ell(\mathbf x_k, \mathbf u_k, t_k)\,\Delta t_k,
\qquad
\mathbf Z = (\mathbf x_0, \mathbf u_0, \ldots, \mathbf x_N)
$$

- Inputs: time mesh (block 28); $\mathbf Z$ (warm start from the previous primal solution, spread to the new mode schedule); the `OptimalControlProblem` (per-thread copies).
- Outputs: per node a `Transcription`: dynamics defect and its linearization, cost quadratic approximation, constraint linearizations; event nodes use `setupEventNode`, the terminal node `setupTerminalNode` (no final cost is registered).
- Upstream: `ocs2::multiple_shooting::setupIntermediateNode` at [`Transcription.cpp:40`](../../../traversability/src/ocs2/ocs2_oc/src/multiple_shooting/Transcription.cpp#L40) (defect at `:54-55`, cost $\times\Delta t$ at `:62-63`), driven by `SqpSolver::setupQuadraticSubproblem` ([`SqpSolver.cpp:337`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L337), call at `:376`); warm start `initializeStateInputTrajectories` ([`SqpSolver.cpp:208`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L208)) after `trajectorySpread` (`:202-204`, workspace-patched in traversability `356a589`).
- Wrapper: `updateMpc`, [`MpcSolver.cpp:84`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L84).
- Test: [`TestMpcSolve.cpp:189`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L189) (`dynamicsViolationSSE` below $10^{-6}$); [`TestMpcSolve.cpp:428`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L428) (spreading).
- Equation reference: [09.03 Step 1](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#step-1-discretize-multiple-shooting).
- Selection: always; all profiles.
- Difference from building blocks: none in the running stack.

```cpp
Transcription setupIntermediateNode(OptimalControlProblem& optimalControlProblem, DynamicsSensitivityDiscretizer& sensitivityDiscretizer,
                                    scalar_t t, scalar_t dt, const vector_t& x, const vector_t& x_next, const vector_t& u)
{


    // pseudo-code:
    // dynamics   = sensitivityDiscretizer( f, t, x, u, dt );  dynamics.f -= x_next        (block 30)
    // preComputation.request( Cost + SoftConstraint + Constraint + Approximation, t, x, u )   (block 22)
    // cost       = approximateCost( problem, t, x, u ) * dt                               (forward Euler)
    // equality and inequality constraints: linear approximations at ( t, x, u )
}
```

Each interval is integrated independently from its own $\mathbf x_k$, and continuity is imposed by the defect equalities.


## 32. Approximate the LQ subproblem
<a id="ocs2-mpc_sqp-lq"></a>

$$
\Delta\mathbf x_{k+1} = \mathbf A_k\Delta\mathbf x_k + \mathbf B_k\Delta\mathbf u_k + \mathbf r_k,
\qquad
\mathbf C_k\Delta\mathbf x_k + \mathbf D_k\Delta\mathbf u_k + \mathbf e_k = \mathbf 0 \ \Rightarrow\ \Delta\mathbf u_k = \mathbf P_{u,k}\tilde{\mathbf u}_k + \mathbf P_{x,k}\Delta\mathbf x_k + \mathbf p_k
$$

$$
\nabla^2_{\mathbf z}\,B_{w,\delta}(h) \approx \nabla h^{\top} B''_{w,\delta}(h)\,\nabla h + B'_{w,\delta}(h)\,\nabla^2 h
$$

- Inputs: the transcription of block 31.
- Outputs: per node $\mathbf A_k$, $\mathbf B_k$, $\mathbf r_k$, cost Hessian and gradient in the projected input $\tilde{\mathbf u}_k$; the dynamics Hessian (second derivative of $\mathbf F_k$) is not included, which is the Gauss-Newton structure the diagram names; soft-constraint curvature as above (the $\nabla^2 h$ term only for `ConstraintOrder::Quadratic`, i.e. the friction cone).
- Upstream: `ocs2::multiple_shooting::projectTranscription` at [`Transcription.cpp:96`](../../../traversability/src/ocs2/ocs2_oc/src/multiple_shooting/Transcription.cpp#L96) (`luConstraintProjection`, `changeOfInputVariables`), active because `projectStateInputEqualityConstraints true`; called at [`SqpSolver.cpp:380`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L380); barrier composition in `MultidimensionalPenalty::getQuadraticApproximation` ([`MultidimensionalPenalty.cpp:140`](../../../traversability/src/ocs2/ocs2_core/src/penalties/MultidimensionalPenalty.cpp#L140), [`:169`](../../../traversability/src/ocs2/ocs2_core/src/penalties/MultidimensionalPenalty.cpp#L169)); the QP is solved by `HpipmInterface::solve` in `SqpSolver::getOCPSolution` ([`SqpSolver.cpp:281`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L281), call at `:293-294` with constraints `nullptr`).
- Wrapper: `updateMpc`, [`MpcSolver.cpp:84`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L84).
- Test: [`TestMpcSolve.cpp:189`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L189), [`:216`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L216).
- Equation reference: [09.03 Step 2](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#step-2-one-sqp-iteration), [Step 3](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#step-3-soft-inequalities), [Step 4](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#step-4-hpipm).
- Selection: always; all profiles.
- Difference from building blocks: none; the building-block terms supply their own first and second derivatives to the same subproblem.

```cpp
void projectTranscription(Transcription& transcription, bool extractProjectionMultiplier)
{


    // pseudo-code:
    // if state-input equalities exist:
    //     ( P_u, P_x, p ) = luConstraintProjection( C, D, e )         (Delta u = P_u u~ + P_x Delta x + p)
    //     substitute into dynamics, cost and state-input inequalities  (changeOfInputVariables)
    //     drop the equalities
}
```

After projection the zero-force and contact-velocity equalities are satisfied exactly by construction, and HPIPM solves an unconstrained-in-equalities structured QP.


## 33. Search the step length
<a id="ocs2-mpc_sqp-ls"></a>

$$
\mathbf Z_{j+1} = \mathbf Z_j + \alpha\,\Delta\mathbf Z_j,
\qquad \alpha \in \{1,\ \tfrac12,\ \tfrac14,\ \ldots\} \ge \alpha_{\min}
$$

Step acceptance (filter), with merit $c$ and total constraint violation $g$:

$$
\text{accept} \iff \begin{cases} g_{j+1} < (1 - \gamma_c)\,g_j, & g_{j+1} > g_{\max} \\ c_{j+1} < c_j + \sigma\,\alpha\,\nabla c^{\top}\Delta\mathbf Z, & g_{j+1}, g_j < g_{\min},\ \nabla c^{\top}\Delta\mathbf Z < 0 \\ c_{j+1} < c_j - \gamma_c\,g_j \ \lor\ g_{j+1} < (1 - \gamma_c)\,g_j, & \text{otherwise} \end{cases}
$$

- Inputs: $\Delta\mathbf Z_j$ from HPIPM; baseline performance; $g_{\max} = 10^{-2}$, $g_{\min} = 10^{-6}$, `deltaTol` $= 10^{-4}$ (`task.info` `sqp`); $\gamma_c = 10^{-6}$, $\sigma = 10^{-4}$, decay $\tfrac12$, $\alpha_{\min} = 10^{-4}$ (`SqpSettings.h` defaults).
- Outputs: accepted $\mathbf Z_{j+1}$ (or no step, `StepType::ZERO`), `StepInfo`.
- Upstream: `ocs2::SqpSolver::takeStep` at [`SqpSolver.cpp:469`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L469) with `FilterLinesearch::acceptStep` ([`FilterLinesearch.cpp:34`](../../../traversability/src/ocs2/ocs2_oc/src/search_strategy/FilterLinesearch.cpp#L34)); termination `checkConvergence` ([`SqpSolver.cpp:564`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L564)) stops after `sqpIteration = 1`.
- Wrapper: `updateMpc`, [`MpcSolver.cpp:84`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L84).
- Test: [`TestMpcSolve.cpp:189`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L189).
- Equation reference: [09.03 Step 2](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#step-2-one-sqp-iteration); [`eq:mpc-predicted-objective-reduction`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/08_optimization_reference_candidates.md#eq:mpc-predicted-objective-reduction) (candidate, not running).
- Selection: always; all profiles.
- Difference from building blocks: none.

```cpp
sqp::StepInfo SqpSolver::takeStep(const PerformanceIndex& baseline, const std::vector<AnnotatedTime>& timeDiscretization,
                                  const vector_t& initState, const OcpSubproblemSolution& subproblemSolution, vector_array_t& x,
                                  vector_array_t& u, std::vector<Metrics>& metrics)
{


    // pseudo-code:
    // alpha = 1
    // repeat:
    //     x_new = x + alpha dx;  u_new = u + alpha du;  perf = computePerformance( x_new, u_new )
    //     if filter.acceptStep( baseline, perf, alpha * armijoDescentMetric ):  x, u = x_new, u_new;  return
    //     alpha *= alpha_decay;  break if alpha |dx| and alpha |du| < deltaTol
    // until alpha < alpha_min
    // no step (stepSize 0)
}
```

With one SQP iteration per MPC tick, the line search is the only safeguard against a poor QP step; a rejected step republishes the warm-start trajectory.


## 34. Generate the policy
<a id="ocs2-mpc_sqp-pg"></a>

$$
\mathbf u^{*}(t) = \mathbf u_k,\ t \in [t_k, t_{k+1}),\qquad
\mathbf x^{*}(t_k) = \mathbf x_k
$$

- Inputs: accepted $(\mathbf x_k, \mathbf u_k)$, $k = 0, \ldots, N$; time mesh; mode schedule.
- Outputs: `PrimalSolution` with `timeTrajectory_` (s), `stateTrajectory_` (24,) ×$(N+1)$, `inputTrajectory_` (24,) ×$(N+1)$ (input at `PreEvent` nodes and the last node copied from the previous node), `postEventIndices_`, `modeSchedule_`, and a `FeedforwardController` (`useFeedbackPolicy false`).
- Upstream: `ocs2::SqpSolver::toPrimalSolution` at [`SqpSolver.cpp:322`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L322) → `multiple_shooting::toPrimalSolution` at [`Helpers.cpp:60`](../../../traversability/src/ocs2/ocs2_oc/src/multiple_shooting/Helpers.cpp#L60); exported by `SqpSolver::getPrimalSolution` ([`SqpSolver.h:68`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/include/ocs2_sqp/SqpSolver.h#L68), the `finalTime` argument is ignored).
- Wrapper: `getMpcPolicy`, [`MpcSolver.cpp:103`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L103), called at [`MpcNode.cpp:1020`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L1020); companion [`MpcSolver.md#getmpcpolicy-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/MpcSolver.md#getmpcpolicy-pseudocode).
- Test: [`TestMpcSolve.cpp:189`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L189) (weight carried, joint rates below 0.05 rad/s).
- Contract: [`contract:mpc-primal-export`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-primal-export).
- Selection: always; all profiles.
- Difference from building blocks: none.

```cpp
PrimalSolution toPrimalSolution(const std::vector<AnnotatedTime>& time, ModeSchedule&& modeSchedule, vector_array_t&& x,
                                vector_array_t&& u)
{


    // pseudo-code:
    // for each PreEvent node k > 0:  u_k = u_( k-1 )
    // append u_N = u_( N-1 )
    // policy = ( t, x, u, postEventIndices, modeSchedule, FeedforwardController( t, u ) )
}
```

The feedforward controller interpolates $\mathbf u$ linearly in time between nodes when evaluated (`FeedforwardController::computeInput`, [`FeedforwardController.cpp:89`](../../../traversability/src/ocs2/ocs2_core/src/control/FeedforwardController.cpp#L89)), so the zero-order hold of the transcription is not reproduced exactly by the consumer.


## 35. Buffer the policy
<a id="ocs2-mpc_mrt-buf"></a>

$$
\Pi_{\mathrm{buf}} \leftarrow \big(\mathbf x^{*}(\cdot),\ \mathbf u^{*}(\cdot),\ \mathcal M,\ \mathbf x_{\mathrm{obs}}(t_0),\ \mathbf x_{\mathrm{ref}}(\cdot)\big),
\qquad \texttt{newPolicyInBuffer} \leftarrow \text{true}
$$

- Inputs: the solver after a successful `run`; the observation of the solve.
- Outputs: buffered `PrimalSolution`, `CommandData` (observation and target trajectories) and `PerformanceIndex`, guarded by a mutex.
- Upstream: `ocs2::MPC_MRT_Interface::copyToBuffer` at [`MPC_MRT_Interface.cpp:118`](../../../traversability/src/ocs2/ocs2_mpc/src/MPC_MRT_Interface.cpp#L118) → `ocs2::MRT_BASE::moveToBuffer` at [`MRT_BASE.cpp:188`](../../../traversability/src/ocs2/ocs2_mpc/src/MRT_BASE.cpp#L188); called from `advanceMpc` ([`MPC_MRT_Interface.cpp:78`](../../../traversability/src/ocs2/ocs2_mpc/src/MPC_MRT_Interface.cpp#L78), line 92).
- Wrapper: our stack does not instantiate `MPC_MRT_Interface` (the threaded option is commented out in [`MpcSolver.hpp:145-224`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcSolver.hpp#L145)). The equivalent buffer is `getMpcPolicy` ([`MpcSolver.cpp:103-107`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L103)), which reads the same three items as `copyToBuffer`, stored in `latestPolicy` and published by [`MpcNode.cpp:1024`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L1024) through `MPC_ROS_Interface::createMpcPolicyMsg` ([`MPC_ROS_Interface.cpp:286`](../../../traversability/src/ocs2/ocs2_ros_interfaces/src/mpc/MPC_ROS_Interface.cpp#L286), called at [`MessageConversions.cpp:314`](../../terrain_aware_legged_mpc/src/MessageConversions.cpp#L314)). The Legubiao quadruped_ros2_control baseline uses the upstream buffer: `MPC_MRT_Interface` built at [`CtrlComponent.cpp:223`](../../../traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/control/CtrlComponent.cpp#L223), `advanceMpc` on its MPC thread at [`:240`](../../../traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/control/CtrlComponent.cpp#L240).
- Test: `WbcSampling.PolicyRoundTripsThroughTheOcs2Message`, [`TestWbcTick.cpp:301`](../../terrain_aware_legged_wbc/test/TestWbcTick.cpp#L301) (our message path); none for `MPC_MRT_Interface`.
- Contract: [`contract:mpc-policy-message`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-policy-message), [`contract:mpc-primal-export`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-primal-export).
- Selection: no `mpc.yaml` key; our controller options always use the node and topic path, and the upstream buffer runs only in the Legubiao quadruped_ros2_control baseline.
- Difference from building blocks: no building-block alternative; our path serializes the policy on `mpc_policy` with a reset epoch and sequence number instead of a pointer swap.

```cpp
void MPC_MRT_Interface::copyToBuffer(const SystemObservation& mpcInitObservation)
{


    // pseudo-code:
    // t_f = solutionTimeWindow < 0 ? solver.getFinalTime() : t_obs + solutionTimeWindow
    // policy  = solver.getPrimalSolution( t_f )
    // command = ( observation, referenceManager.getTargetTrajectories() )
    // perf    = solver.getPerformanceIndeces()
    // moveToBuffer( command, policy, perf )      (mutex; newPolicyInBuffer = true)
}
```

The buffer separates the solver thread from the controller tick; the controller adopts it with `updatePolicy` ([`MRT_BASE.cpp:158`](../../../traversability/src/ocs2/ocs2_mpc/src/MRT_BASE.cpp#L158)).


## 36. Run the SQP solver (high-level view)
<a id="ocs2-hl-sqp"></a>

$$
\min_{\mathbf Z}\ \sum_{k} \ell(\mathbf x_k, \mathbf u_k, t_k)\,\Delta t_k
\quad \text{s.t.}\quad
\mathbf x_0 = \mathbf x_{\mathrm{est}},\ \ \mathbf x_{k+1} = \mathbf F_k(\mathbf x_k, \mathbf u_k),\ \ \mathbf g_{\mathrm{eq}} = \mathbf 0,\ \ \text{soft } h \ge 0
$$

- Inputs: observation $(t, \mathbf x_{\mathrm{est}})$, (24,), from `buildCentroidalState` (`observation_implementation: building_blocks`); references and mode schedule set on the reference manager; the problem of [`contract:mpc-problem-assembly`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md#contract:mpc-problem-assembly).
- Outputs: `bool` (true when a new solution exists); the primal solution of block 34.
- Upstream: `ocs2::MPC_BASE::run` at [`MPC_BASE.cpp:56`](../../../traversability/src/ocs2/ocs2_mpc/src/MPC_BASE.cpp#L56) (resets on time discontinuity, $t_f = t + T_h$) → `SqpMpc::calculateController` ([`SqpMpc.h:61`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/include/ocs2_sqp/SqpMpc.h#L61)) → `SolverBase::run` / `preRun` ([`SolverBase.cpp:49`](../../../traversability/src/ocs2/ocs2_oc/src/oc_solver/SolverBase.cpp#L49), [`:93`](../../../traversability/src/ocs2/ocs2_oc/src/oc_solver/SolverBase.cpp#L93)) → `SqpSolver::runImpl` ([`SqpSolver.cpp:184`](../../../traversability/src/ocs2/ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp#L184)), i.e. blocks 23 and 28–34.
- Wrapper: `buildSqpMpc` ([`MpcSolver.cpp:47`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L47), called at [`MpcNode.cpp:442`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L442)); `initializeMpc` ([`MpcSolver.cpp:66`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L66), [`MpcNode.cpp:995`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L995)); `updateMpc` ([`MpcSolver.cpp:84`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp#L84), [`MpcNode.cpp:1004`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L1004)); companion [`MpcSolver.md#updatempc-pseudocode`](../../terrain_aware_legged_mpc/pseudocode/MpcSolver.md#updatempc-pseudocode).
- Test: [`TestMpcSolve.cpp:189`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L189), [`:216`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L216), [`:250`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L250), [`:288`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L288).
- Contract: [`contract:mpc-solve-request`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-solve-request), [`contract:mpc-node-tick`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-node-tick); settings in [09.03 Settings that run on the Go2](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md#settings-that-run-on-the-go2).
- Selection: always; all profiles. `sqp_threads` overrides `sqp.nThreads` (3) when positive ([`MpcNode.cpp:373-376`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L373)); diag_board_strict_ours sets 4.
- Difference from building blocks: none; only the problem terms differ between controller options.

```cpp
bool MPC_BASE::run(scalar_t currentTime, const vector_t& currentState)
{


    // pseudo-code:
    // if not first run and ( t >= previous t_f or t < last run time ):  reset()
    // t_f = t + T_h
    // calculateController( t, x, t_f ):
    //     solver.run( t, x, t_f ):  preRun (reference swap, modifyReferences),  runImpl (one SQP iteration)
    // return true                 (an exception marks the solver unhealthy)
}
```

`MPC_BASE::run` returns `true` whenever no exception is thrown, so the `isSolved == false` branch after `updateMpc` is unreachable and solver failures surface as exceptions (Reference gap: the pinned `MPC_BASE::run` has no non-exceptional `false` return path, although `MpcSolver.cpp:81` documents one).


## 37. Exchange the policy between MPC and controller (high-level view)
<a id="ocs2-hl-mrt"></a>

$$
\alpha = \frac{t - t_k}{t_{k+1} - t_k},\qquad
\mathbf x^{*}(t) = (1 - \alpha)\,\mathbf x^{*}_k + \alpha\,\mathbf x^{*}_{k+1},\qquad
\mathbf u^{*}(t) = (1 - \alpha)\,\mathbf u^{*}_k + \alpha\,\mathbf u^{*}_{k+1},\qquad
m^{*}(t) = \mathcal M(t)
$$

- Inputs: buffered policy (block 35); controller time $t$, s; current state (unused by the feedforward controller).
- Outputs: $\mathbf x^{*}(t)$, $\mathbf u^{*}(t)$, (24,) each; planned mode $m^{*}(t)$ (piecewise constant).
- Upstream: `ocs2::MRT_BASE::updatePolicy` at [`MRT_BASE.cpp:158`](../../../traversability/src/ocs2/ocs2_mpc/src/MRT_BASE.cpp#L158) (try-lock, swap active and buffered policy) and `ocs2::MRT_BASE::evaluatePolicy` at [`MRT_BASE.cpp:104`](../../../traversability/src/ocs2/ocs2_mpc/src/MRT_BASE.cpp#L104) (`controllerPtr_->computeInput`, `LinearInterpolation::interpolate`, `modeAtTime`); the MPC side is `setCurrentObservation` ([`MPC_MRT_Interface.cpp:56`](../../../traversability/src/ocs2/ocs2_mpc/src/MPC_MRT_Interface.cpp#L56)) and `advanceMpc` ([`:78`](../../../traversability/src/ocs2/ocs2_mpc/src/MPC_MRT_Interface.cpp#L78)).
- Wrapper: our stack does not call these; the WBC decodes the published message with `MRT_ROS_Interface::readPolicyMsg` ([`MRT_ROS_Interface.cpp:218`](../../../traversability/src/ocs2/ocs2_ros_interfaces/src/mrt/MRT_ROS_Interface.cpp#L218)) in `decodeWbcPolicy`, [`WbcSampling.cpp:130`](../../terrain_aware_legged_wbc/src/WbcSampling.cpp#L130), without starting an MRT. The Legubiao quadruped_ros2_control baseline calls `updatePolicy` and `evaluatePolicy` at [`StateOCS2.cpp:158`](../../../traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/FSM/StateOCS2.cpp#L158) and [`:162`](../../../traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/FSM/StateOCS2.cpp#L162).
- Test: [`TestWbcTick.cpp:301`](../../terrain_aware_legged_wbc/test/TestWbcTick.cpp#L301) (decoder round trip).
- Contract: [`contract:mpc-policy-message`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-policy-message); WBC side [`wbc-i1`](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#wbc-i1).
- Selection: no `mpc.yaml` key; the upstream MPC–MRT interface runs only in the Legubiao quadruped_ros2_control baseline; all our controller options use the topic path.
- Difference from building blocks: our WBC evaluates the decoded policy itself and rejects stale policies by reset epoch and sequence; the upstream interface swaps pointers in one process on one clock.

```cpp
void MRT_BASE::evaluatePolicy(scalar_t currentTime, const vector_t& currentState, vector_t& mpcState, vector_t& mpcInput, size_t& mode)
{


    // pseudo-code:
    // require an active policy (updatePolicy called)
    // warn if t > last policy time
    // u* = controller.computeInput( t, x )                 (feedforward: linear interpolation of u_k)
    // x* = LinearInterpolation::interpolate( t, t_k, x_k )
    // mode = modeSchedule.modeAtTime( t )
}
```

The diagram's MPC–MRT box therefore denotes an upstream mechanism that our controller options replace by a ROS topic; the mathematics of evaluation is unchanged.


## Sources

- OCS2, `ros2` branch, commit `88ce706c17fcc4591b6c24c87a4a85ff6ed9e92d`, vendored at [`traversability/src/ocs2`](../../../traversability/src/ocs2); [`README.md`](../../../traversability/src/ocs2/README.md); [`traversability/patches/README.md`](../../../traversability/patches/README.md).
- Our wrapper: [`OptimalControlProblem.cpp`](../../terrain_aware_legged_mpc/src/OptimalControlProblem.cpp), [`MpcSolver.cpp`](../../terrain_aware_legged_mpc/src/MpcSolver.cpp), [`MpcSolver.hpp`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcSolver.hpp), [`MpcNode.cpp`](../../terrain_aware_legged_mpc/src/MpcNode.cpp), [`ReferenceManager.cpp`](../../terrain_aware_legged_mpc/src/ReferenceManager.cpp), [`BuildingBlockTerms.cpp`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp), [`config/mpc.yaml`](../../terrain_aware_legged_mpc/config/mpc.yaml), [`pseudocode/`](../../terrain_aware_legged_mpc/pseudocode).
- Task settings: [`go2_description/config/ocs2/task.info`](../../../traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info).
- Profiles: [`legged_controller_bringup/config/profiles`](../../legged_controller_bringup/config/profiles); summary [`GO2_CONFIG_SOURCES.md`](../../../EECE555x_Project_Diagrams/docs/GO2_CONFIG_SOURCES.md).
- Legubiao quadruped_ros2_control baseline: [`ocs2_quadruped_controller`](../../../traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller).
- Equation reference: [09.02](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md), [09.03](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/03_sqp_and_hpipm.md), [09.04](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md), [09.05](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/05_ocs2_problem_setup.md), [09.01](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md).
- Format: [`companion-doc-format.md`](../coding-standards/companion-doc-format.md), sections "Per-Source-File Companion", "Blocks" and "Separate Formulation from Third-Party Execution".

## Notes

- Profile selection was read from each profile's own `mpc.yaml` (a profile file replaces, not merges with, its base's file; `sim_blind_robust_foot_height` and `sim_terrain_robust_map` have none and inherit their base's). No profile sets `prediction_model`, `tracking_cost` or `friction_cone`, so the package values `ocs2`, `ocs2`, `building_blocks` hold everywhere.
- The diagram labels `mpc_alt_fric_ocs2` "OCS2 (selected)", but the package `mpc.yaml` selects `friction_cone: building_blocks`; `MpcNode`'s declared default `ocs2` applies only when no parameter file is loaded. Blocks 12–16 therefore describe an unselected option in the running profiles.
- Upstream code hard-codes $g = 9.81$ m/s² in the momentum rate and the weight-compensating input; the building blocks take $\mathbf g$ from the configuration.
- Line numbers refer to the pinned tree and to the working tree of this workspace at the time of writing; they shift with edits.
