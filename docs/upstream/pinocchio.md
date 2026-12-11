# pinocchio

Pinocchio 4.1.0, installed as the ROS 2 Jazzy binary `ros-jazzy-pinocchio` 4.1.0-1noble.20260826 (`/opt/ros/jazzy/share/pinocchio/package.xml`, headers under `/opt/ros/jazzy/include/pinocchio/`, Python bindings under `/opt/ros/jazzy/lib/python3.12/site-packages/pinocchio/`). It is a system dependency, not vendored. The colcon build resolves `pinocchio_DIR` to `/opt/ros/jazzy/lib/x86_64-linux-gnu/cmake/pinocchio` for `terrain_aware_legged_mpc`, `terrain_aware_legged_wbc` and `ocs2_pinocchio_interface` (their `CMakeCache.txt`); a second copy, `robotpkg-pinocchio` 4.1.0 under `/opt/openrobots`, is installed but not used by the build.

This companion documents the Pinocchio entry points behind the six library boxes of the Robot Model view (`model`, `robot_model()` in `EECE555x_Project_Diagrams/tools/diagram_gen/d_model.py`) and the project functions that call them in [`state_estimation`](../../state_estimation/), [`terrain_aware_legged_mpc`](../../terrain_aware_legged_mpc/) and [`terrain_aware_legged_wbc`](../../terrain_aware_legged_wbc/). The mathematics of each algorithm is defined in the equation reference ([02.03 Dynamics algorithms](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/03_dynamics_algorithms.md)); each block below restates only the quantity Pinocchio returns and records the integration boundary.

**Model and coordinates.** The MPC and WBC build their model with `ocs2::centroidal_model::createPinocchioInterface( urdfPath, jointNames )` ([`MpcNode.cpp:379`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L379), [`WbcNode.cpp:146`](../../terrain_aware_legged_wbc/src/WbcNode.cpp#L146)), whose root joint is a `JointModelComposite` of `JointModelTranslation` and `JointModelSphericalZYX` (`traversability/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/FactoryFunctions.cpp:75-77`). Hence $n_q = n_v = 18$ and, in the [OCS2 Euler form of 00.01](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/01_notation_and_frames.md#two-coordinate-choices-for-the-floating-base),

- $\mathbf q = (\mathbf p_b,\ \boldsymbol\theta_b,\ \mathbf q_j) \in \mathbb R^{18}$ — base position (m, $W$), ZYX Euler angles $(\psi, \theta, \phi)$ (rad), joint angles (rad, FL, FR, RL, RR × hip, thigh, calf);
- $\dot{\mathbf q} \in \mathbb R^{18}$ — the velocity Pinocchio receives as `v`: base linear velocity (m/s, $W$), Euler-angle rates (rad/s), joint rates (rad/s).

The WBC checks $n_q = n_v = 18$ and that joint $i$ sits at index $6 + i$ ([`WbcNode.cpp:149-167`](../../terrain_aware_legged_wbc/src/WbcNode.cpp#L149)). The estimator instead builds a fixed-base model with `pin.buildModelFromUrdf( urdf_path )` and no root joint ([`urdf_model.py:82`](../../state_estimation/state_estimation/robot_model/urdf_model.py#L82); [contract:se-fixed-base-model](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/01_forward_kinematics.md#contract:se-fixed-base-model)), so its world frame is the base frame $B$ and $\mathbf q = \mathbf q_j \in \mathbb R^{12}$.

## 1. Compute the centroidal momentum matrix
<a id="pinocchio-model-ccm"></a>

$$
\mathbf h_G = \mathbf A_G(\mathbf q)\,\dot{\mathbf q},\qquad \mathbf A_G[:, k] = {}^{k}\mathbf X_{G}^{\top}\,\mathbf I^c_k\,\mathbf S_k
$$

- Inputs: $\mathbf q \in \mathbb R^{18}$ — generalized configuration, OCS2 Euler form.
- Outputs: $\mathbf A_G \in \mathbb R^{6\times18}$ — centroidal momentum matrix, linear rows first (kg, kg·m), momentum about the CoM $G$ with axes of $W$; side effects `data.Ag`, `data.J`, `data.com[0]`.

```cpp
Eigen::MatrixXd computeCentroidalMomentumMatrix( ocs2::PinocchioInterface & pinocchioInterface,
                                                 const Eigen::VectorXd &    generalizedConfiguration )
{


    // pseudo-code:
    // A_G( q ) = pinocchio::computeCentroidalMap( model, data, q )        (6 x 18)
}
```

- Library computes: the composite-rigid-body construction of $\mathbf A_G$ [Orin, Goswami and Lee 2013]; equation reference [00.02 Step 3](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/02_rigid_body_dynamics.md#step-3-the-centroidal-momentum-matrix) and [02.03 Centroidal momentum matrix](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/03_dynamics_algorithms.md#centroidal-momentum-matrix).
- Upstream callable: `pinocchio::computeCentroidalMap( model, data, q )`, `/opt/ros/jazzy/include/pinocchio/algorithm/centroidal.hpp:195`.
- Project callers: MPC `terrain_aware_legged_mpc::computeCentroidalMomentumMatrix` ([`CentroidalObservation.cpp:93-105`](../../terrain_aware_legged_mpc/src/CentroidalObservation.cpp#L93), declared [`CentroidalObservation.hpp:87`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CentroidalObservation.hpp#L87), contract `mpc-centroidal-map`), used by `buildCentroidalState` ([`CentroidalObservation.cpp:220`](../../terrain_aware_legged_mpc/src/CentroidalObservation.cpp#L220)), `buildGeneralizedVelocityFromCentroidalState` ([`PredictionModel.cpp:266`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L266)) and `buildStateDerivative` ([`PredictionModel.cpp:307`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L307)); WBC `runWbc` on the desired configuration $\mathbf q^*$ ([`WbcTick.cpp:185`](../../terrain_aware_legged_wbc/src/WbcTick.cpp#L185)) and `computeCentroidalMomentumMatrixRate`, which differences $\mathbf A_G(\mathbf q \pm h\dot{\mathbf q})$ with $h = 10^{-6}$ and leaves `data.Ag` at $\mathbf q$ ([`WbcCost.cpp:57-78`](../../terrain_aware_legged_wbc/src/WbcCost.cpp#L57), declared [`WbcCost.hpp:82`](../../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcCost.hpp#L82)).
- Tests: [`TestPredictionModel.cpp:43`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L43) (`StateDerivativeMatchesOcs2CentroidalDynamics`), [`:66`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L66) (`ClosedFormBaseInverseMatchesTheNumericalInverse`); [`TestWbcModel.cpp:134`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L134) (`DesiredTermsMatchTheMeasuredKinematicsAndTheMpcMomentumMatrix`), [`:160`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L160) (`MomentumMatrixRateMatchesFiniteDifference`).
- Caller sequence (WBC tick): `computeCentroidalMomentumMatrix( q* )` → reject if the base block $\mathbf A_b$ has rank $< 6$ or low `rcond` → $\dot{\mathbf q}^*_b = \mathbf A_b^{-1}(m\bar{\mathbf h}^* - \mathbf A_j\dot{\mathbf q}^*_j)$ → `computeDesiredModelTerms`, which calls `computeCentroidalMomentumMatrixRate` and then reads `data.Ag` ([`WbcTick.cpp:184-197`](../../terrain_aware_legged_wbc/src/WbcTick.cpp#L184), [`WbcCost.cpp:143-144`](../../terrain_aware_legged_wbc/src/WbcCost.cpp#L143)).
- Profile: model computation, independent of the hardware plugin; exercised in the Gazebo profile with our MPC-WBC controller implementation. No hardware execution is recorded in the reviewed sources.

`dccrba` is not used because, on the translation + ZYX composite root, its $\dot{\mathbf A}_G$ disagreed with the finite-difference derivative (comment at [`WbcCost.cpp:71-72`](../../terrain_aware_legged_wbc/src/WbcCost.cpp#L71)); the Legubiao quadruped_ros2_control baseline still calls `dccrba` (`ocs2_quadruped_controller/src/wbc/WbcBase.cpp:224`).

## 2. Compute the center of mass
<a id="pinocchio-model-com"></a>

$$
\mathbf p_G = \frac{1}{m}\sum_a m_a\,\mathbf p_{G,a}
$$

- Inputs: $\mathbf q \in \mathbb R^{18}$ — generalized configuration; $m_a \in \mathbb R_{>0}$ — link masses, kg, from the URDF; $\mathbf p_{G,a} \in \mathbb R^3$ — link CoM positions, m, $W$ (from forward kinematics inside the call).
- Outputs: $\mathbf p_G \in \mathbb R^3$ — whole-body center of mass, m, $W$; side effects `data.com`, `data.mass` (subtree values, since `computeSubtreeComs` defaults to true).

```cpp
Eigen::Vector3d computeCenterOfMassPosition( ocs2::PinocchioInterface & pinocchioInterface,
                                             const Eigen::VectorXd &    generalizedConfiguration )
{


    // pseudo-code:
    // p_G = pinocchio::centerOfMass( model, data, q )
}
```

- Library computes: the mass-weighted mean of link CoMs after a position-level forward-kinematics pass [Featherstone 2008]; equation reference [00.02 Step 2](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/02_rigid_body_dynamics.md#step-2-a-legged-robot-as-a-spacecraft-with-thrusters).
- Upstream callable: `pinocchio::centerOfMass( model, data, q, computeSubtreeComs = true )`, `/opt/ros/jazzy/include/pinocchio/algorithm/center-of-mass.hpp:100`.
- Project callers: MPC `computeCenterOfMassPosition` ([`PredictionModel.cpp:129-141`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L129), declared [`PredictionModel.hpp:106`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp#L106), contract `mpc-model-centre-of-mass`), called by `buildStateDerivative` ([`PredictionModel.cpp:309`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L309)); WBC `computeCenterOfMass` ([`WbcCost.cpp:82-95`](../../terrain_aware_legged_wbc/src/WbcCost.cpp#L82), declared [`WbcCost.hpp:98`](../../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcCost.hpp#L98), contract `wbc-desired-centre-of-mass`), called by `computeDesiredModelTerms` at $\mathbf q^*$ ([`WbcCost.cpp:145`](../../terrain_aware_legged_wbc/src/WbcCost.cpp#L145)). The total mass $m$ comes from `pinocchio::computeTotalMass( model )` ([`WbcNode.cpp:181`](../../terrain_aware_legged_wbc/src/WbcNode.cpp#L181)).
- Tests: [`TestWbcModel.cpp:152`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L152) compares the desired CoM against a direct `centerOfMass` call (tolerance $10^{-12}$); [`TestPredictionModel.cpp:43`](../../terrain_aware_legged_mpc/test/TestPredictionModel.cpp#L43) covers it through the state derivative.
- Caller sequence: called after `computeCentroidalMomentumMatrixRate` and before the frame-placement pass in `computeDesiredModelTerms`, because `centerOfMass` overwrites the joint placements in `data` ([`WbcCost.cpp:143-151`](../../terrain_aware_legged_wbc/src/WbcCost.cpp#L143)).
- Profile: as block 1.

The estimator's fixed-base model is not used for the CoM.

## 3. Compute the mass matrix (CRBA)
<a id="pinocchio-model-crba"></a>

$$
\mathbf I^c_k = \mathbf I_k + \sum_{c:\ \lambda(c) = k} {}^{c}\mathbf X_{k}^{\top}\,\mathbf I^c_c\,{}^{c}\mathbf X_{k},\qquad \mathbf M_{kk} = \mathbf S_k^\top\mathbf I^c_k\,\mathbf S_k,\qquad \mathbf M_{kj} = \mathbf S_k^\top\,\mathbf I^c_k\,{}^{k}\mathbf X_{j}\,\mathbf S_j\ \ (j \text{ ancestor of } k)
$$

- Inputs: $\mathbf q \in \mathbb R^{18}$ — measured generalized configuration.
- Outputs: $\mathbf M \in \mathbb R^{18\times18}$ — joint-space inertia matrix, symmetric positive definite (kg, kg·m, kg·m² by block), in the coordinates $\dot{\mathbf q}$; Pinocchio fills only the upper triangle of `data.M`.

```cpp
Eigen::Matrix<double, 18, 18> computeMassMatrix( const pinocchio::Model & model,
                                                 pinocchio::Data &        data,
                                                 const Eigen::VectorXd &  q )
{


    // pseudo-code:
    //     M = crba( q ), upper triangle mirrored to the lower
}
```

- Library computes: the Composite Rigid Body Algorithm [Featherstone 2008, Chapter 6]; equation reference [02.03 CRBA: the mass matrix](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/03_dynamics_algorithms.md#crba-the-mass-matrix).
- Upstream callable: `pinocchio::crba( model, data, q, convention = Convention::LOCAL )`, `/opt/ros/jazzy/include/pinocchio/algorithm/crba.hpp:64`.
- Project caller: WBC `terrain_aware_legged_wbc::computeMassMatrix` ([`WbcConstraints.cpp:16-27`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L16), declared [`WbcConstraints.hpp:65`](../../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcConstraints.hpp#L65)), which returns `selfadjointView<Eigen::Upper>()`; called by `computeMeasuredModelTerms` ([`WbcConstraints.cpp:136`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L136)).
- Tests: [`TestWbcModel.cpp:57`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L57) (`MassMatrixIsSymmetricPositiveDefinite`), [`:175`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L175) (`DynamicsRowsMatchPinocchiosInverseDynamics`, against `pinocchio::rnea`).
- Caller sequence: first call of `computeMeasuredModelTerms` at $(\mathbf q, \dot{\mathbf q})$, before `nonLinearEffects` and before the kinematic pass that prepares Jacobians (block 5).
- Profile: as block 1. Neither the estimator nor the MPC calls `crba`.

Mirroring the upper triangle is required: reading `data.M` directly would give a matrix whose strictly lower triangle is stale.

## 4. Compute the foot Jacobian drifts
<a id="pinocchio-model-drift"></a>

$$
\dot{\mathbf J}_i\dot{\mathbf q} = \mathbf a^{\mathrm{lin}}_i\big|_{\ddot{\mathbf q} = \mathbf 0} + \boldsymbol\omega_i \times \dot{\mathbf p}_i,\qquad \begin{bmatrix} \dot{\mathbf p}_i \\ \boldsymbol\omega_i \end{bmatrix} = \mathbf J_i^{\mathrm{LWA}}(\mathbf q)\,\dot{\mathbf q}
$$

- Inputs: $\mathbf q, \dot{\mathbf q} \in \mathbb R^{18}$ — measured configuration and velocity; data prepared by `computeJointJacobians( q )`, `forwardKinematics( q, q̇, 0 )`, `updateFramePlacements`.
- Outputs: $\mathbf d_i = \dot{\mathbf J}_i\dot{\mathbf q} \in \mathbb R^3$ — classical acceleration of foot $i$ at zero generalized acceleration, m/s², axes of $W$; stacked as $\dot{\mathbf J}\dot{\mathbf q} \in \mathbb R^{12}$ (FL, FR, RL, RR).

```cpp
Eigen::Vector3d computeFootJacobianRateTimesVelocity( const pinocchio::Model & model,
                                                      pinocchio::Data &        data,
                                                      pinocchio::FrameIndex    frame,
                                                      const Eigen::VectorXd &  velocity )
{


    // pseudo-code:
    //     a_bias = linear part of the frame's spatial acceleration at a = 0 (LOCAL_WORLD_ALIGNED)
    //     omega_i, pdot_i = frame Jacobian (LOCAL_WORLD_ALIGNED) * v
    //     d_i = a_bias + omega_i x pdot_i                    (classical acceleration of the foot point at a = 0)
}
```

- Library computes: the second-order forward-kinematics recursion with $\ddot{\mathbf q} = \mathbf 0$ [Featherstone 2008, Chapter 5]; the spatial-to-classical correction $\boldsymbol\omega \times \dot{\mathbf p}$ is applied by the caller. Equation reference [02.03, section Frame Jacobians and $\dot{\mathbf J}\dot{\mathbf q}$](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/03_dynamics_algorithms.md) and [02.01 Equations](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/01_forward_kinematics.md#equations) (foot acceleration).
- Upstream callables: `pinocchio::forwardKinematics( model, data, q, v, a )` (`/opt/ros/jazzy/include/pinocchio/algorithm/kinematics.hpp:113`), `pinocchio::getFrameAcceleration( model, data, frame_id, rf )` (`/opt/ros/jazzy/include/pinocchio/algorithm/frames.hpp:185`), `pinocchio::getFrameJacobian( model, data, frame_id, rf, J )` (`frames.hpp:370`), with `rf = LOCAL_WORLD_ALIGNED`.
- Project caller: WBC `computeFootJacobianRateTimesVelocity` ([`WbcConstraints.cpp:89-111`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L89), declared [`WbcConstraints.hpp:145`](../../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcConstraints.hpp#L145)), called per foot by `computeMeasuredModelTerms` ([`WbcConstraints.cpp:154`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L154), contract `wbc-measured-model`).
- Tests: [`TestWbcModel.cpp:117`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L117) (`FootDriftMatchesFiniteDifferenceAlongTheVelocity`).
- Caller sequence: `crba`, `nonLinearEffects` → `computeJointJacobians( q )` → `forwardKinematics( q, q̇, 0 )` → `updateFramePlacements` → per foot `getFrameJacobian`, `getFrameAcceleration` ([`WbcConstraints.cpp:136-155`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L136)).
- Profile: as block 1. The diagram also routes the drift to the MPC; no MPC caller exists in `terrain_aware_legged_mpc`, whose constraint kinematics are taped by CppAD inside OCS2.

`getFrameJacobianTimeVariation` is not used because it disagreed with the finite-difference derivative of $\mathbf J\dot{\mathbf q}$ on the composite root (comment at [`WbcConstraints.cpp:102-103`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L102)); `getFrameClassicalAcceleration` would return the same $\mathbf d_i$ in one call.

## 5. Compute the foot frame Jacobians
<a id="pinocchio-model-jac"></a>

$$
\mathbf J_f^{W}[:, k] = \begin{cases} {}^{0}\mathbf X_{k}\,\mathbf S_k, & k \preceq f \\ \mathbf 0, & \text{otherwise} \end{cases},\qquad \mathbf J_f^{\mathrm{LWA}} = \begin{bmatrix} \mathbf I_3 & -[\mathbf p_f]_\times \\ \mathbf 0 & \mathbf I_3 \end{bmatrix}\mathbf J_f^{W},\qquad \mathbf J_i = \mathbf J_{f_i}^{\mathrm{LWA}}[0{:}3,\ :]
$$

- Inputs: $\mathbf q$ — generalized configuration ($\mathbb R^{18}$ for MPC and WBC; $\mathbf q_j \in \mathbb R^{12}$ for the estimator); foot frame indices of `FL_foot`, `FR_foot`, `RL_foot`, `RR_foot`.
- Outputs: $\mathbf J_i \in \mathbb R^{3\times18}$ — translational foot Jacobian, axes of $W$ (MPC, WBC), with $\dot{\mathbf p}_i = \mathbf J_i\dot{\mathbf q}$ in m/s; $\mathbf J_{j} \in \mathbb R^{12\times12}$ — stacked joint columns 6..17 (MPC `computeFootJointJacobian`); ${}^{B}\mathbf J_{j,i} \in \mathbb R^{3\times3}$ — leg Jacobian in $B$, m/rad (estimator).

```cpp
Eigen::Matrix<double, 3, 18> computeFootJacobian( const pinocchio::Model & model,
                                                  pinocchio::Data &        data,
                                                  pinocchio::FrameIndex    frame )
{


    // pseudo-code:
    //     J_i = linear rows of the LOCAL_WORLD_ALIGNED frame Jacobian (prepared joint Jacobians)
}
```

- Library computes: the spatial Jacobian of the kinematic tree shifted to the frame origin [Featherstone 2008, Chapter 4]; equation reference [02.03, section Frame Jacobians and $\dot{\mathbf J}\dot{\mathbf q}$](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/03_dynamics_algorithms.md), [02.01 Third-party entry points](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/01_forward_kinematics.md#third-party-entry-points) (items 5-6) and [02.02 foot Jacobian](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#eq:leg-foot-jacobian).
- Upstream callables: `pinocchio::computeJointJacobians( model, data, q )` (`/opt/ros/jazzy/include/pinocchio/algorithm/jacobian.hpp:58`), `pinocchio::updateFramePlacements( model, data )` (`frames.hpp:45`), `pinocchio::getFrameJacobian( model, data, frame_id, LOCAL_WORLD_ALIGNED, J )` (`frames.hpp:370`); the estimator uses the Python bindings `pin.computeJointJacobians`, `pin.updateFramePlacements`, `pin.getFrameJacobian` of the same build.
- Project callers: WBC `computeFootJacobian` ([`WbcConstraints.cpp:58-73`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L58), declared [`WbcConstraints.hpp:110`](../../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcConstraints.hpp#L110)), used by `computeMeasuredModelTerms` ([`:150`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L150)) and `computeDesiredModelTerms` ([`WbcCost.cpp:156`](../../terrain_aware_legged_wbc/src/WbcCost.cpp#L156)); MPC `computeFootJointJacobian` ([`PredictionModel.cpp:66-98`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L66), declared [`PredictionModel.hpp:72`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp#L72); used at start-up, [`MpcNode.cpp:408`](../../terrain_aware_legged_mpc/src/MpcNode.cpp#L408)) and `computeFootJacobian` ([`PredictionModel.cpp:101-126`](../../terrain_aware_legged_mpc/src/PredictionModel.cpp#L101), declared [`PredictionModel.hpp:92`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/PredictionModel.hpp#L92); used by the building-block terms, [`BuildingBlockTerms.cpp:400, 476`](../../terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp#L400)); estimator `compute_leg_jacobians_body` ([`forward_kinematics.py:113-159`](../../state_estimation/state_estimation/robot_model/forward_kinematics.py#L113)).
- Tests: [`TestWbcModel.cpp:84`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L84) (`FootJacobianMatchesFiniteDifference`); [`test_robot_model.py:465`](../../state_estimation/test/test_robot_model.py#L465) (`test_leg_jacobians_match_finite_differences`); [`TestMpcSolve.cpp:105`](../../terrain_aware_legged_mpc/test/TestMpcSolve.cpp#L105) exercises `computeFootJointJacobian`.
- Caller sequence: `computeJointJacobians( q )` → `updateFramePlacements` → `getFrameJacobian` per foot; in the WBC the joint Jacobians are prepared once per evaluation point and shared by blocks 4 and 5.
- Profile: as block 1; the estimator runs in the Gazebo profile on the bridged `/joint_states`.

In the estimator's fixed-base model `LOCAL_WORLD_ALIGNED` is aligned with $B$, so its Jacobian is ${}^{B}\mathbf J_{j,i}$, not the world-aligned $\mathbf J_i$ of the MPC and WBC.

## 6. Compute the nonlinear effects (RNEA at zero acceleration)
<a id="pinocchio-model-nle"></a>

$$
\mathbf b(\mathbf q, \dot{\mathbf q}) = \mathrm{ID}(\mathbf q, \dot{\mathbf q}, \mathbf 0) = \mathbf C(\mathbf q, \dot{\mathbf q})\,\dot{\mathbf q} - \boldsymbol\tau_g(\mathbf q)
$$

- Inputs: $\mathbf q, \dot{\mathbf q} \in \mathbb R^{18}$ — measured configuration and velocity; gravity $\mathbf g = (0, 0, -9.81)$ m/s² in $W$ (`model.gravity`).
- Outputs: $\mathbf b \in \mathbb R^{18}$ — Coriolis, centrifugal and gravity generalized forces (N on the translation rows, N·m on the rotation and joint rows), side effect `data.nle`.

```cpp
Eigen::VectorXd computeNonlinearEffects( const pinocchio::Model & model,
                                         pinocchio::Data &        data,
                                         const Eigen::VectorXd &  q,
                                         const Eigen::VectorXd &  v )
{


    // pseudo-code:
    //     b = nonLinearEffects( q, v )        (gravity, Coriolis, centrifugal)
}
```

- Library computes: the Recursive Newton–Euler Algorithm with $\ddot{\mathbf q} = \mathbf 0$ [Featherstone 2008, Chapter 5]; equation reference [02.03 RNEA: inverse dynamics and the bias forces](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/03_dynamics_algorithms.md#rnea-inverse-dynamics-and-the-bias-forces) and [00.02 Step 4](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/02_rigid_body_dynamics.md#step-4-the-full-floating-base-equation).
- Upstream callable: `pinocchio::nonLinearEffects( model, data, q, v )`, `/opt/ros/jazzy/include/pinocchio/algorithm/rnea.hpp:123`.
- Project caller: WBC `terrain_aware_legged_wbc::computeNonlinearEffects` ([`WbcConstraints.cpp:30-42`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L30), declared [`WbcConstraints.hpp:81`](../../terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcConstraints.hpp#L81)), called by `computeMeasuredModelTerms` ([`WbcConstraints.cpp:137`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L137)); $\mathbf M$ and $\mathbf b$ form the floating-base dynamics rows of the WBC QP.
- Tests: [`TestWbcModel.cpp:70`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L70) (`NonlinearEffectsAtRestAreGravity`, against `computeGeneralizedGravity`, tolerance $10^{-10}$), [`:175`](../../terrain_aware_legged_wbc/test/TestWbcModel.cpp#L175) (`DynamicsRowsMatchPinocchiosInverseDynamics`).
- Caller sequence: second call of `computeMeasuredModelTerms`, after `crba` and before the kinematic pass (block 5), which must be rerun because the dynamics routines leave `data` in their own state ([`WbcConstraints.cpp:140-144`](../../terrain_aware_legged_wbc/src/WbcConstraints.cpp#L140)).
- Profile: as block 1. Neither the estimator nor the MPC calls `nonLinearEffects`.

Because $\dot{\mathbf q}$ holds Euler-angle rates, $\mathbf b$ is the bias force of the Euler-chart model, which is singular at pitch $\pm 90^\circ$; the WBC rejects a tick near that chart singularity ([`WbcTick.cpp:173-179`](../../terrain_aware_legged_wbc/src/WbcTick.cpp#L173)).

## Sources

- J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse and N. Mansard, "The Pinocchio C++ library: A fast and flexible implementation of rigid body dynamics algorithms and their analytical derivatives," in *Proc. IEEE/SICE Int. Symp. System Integration (SII)*, 2019, pp. 614–619. Software: Pinocchio 4.1.0, `ros-jazzy-pinocchio` 4.1.0-1noble.20260826.
- R. Featherstone, *Rigid Body Dynamics Algorithms*. Springer, 2008, doi:10.1007/978-1-4899-7560-7 (Chapter 4 kinematics and Jacobians, Chapter 5 RNEA, Chapter 6 CRBA).
- D. E. Orin, A. Goswami and S.-H. Lee, "Centroidal dynamics of a humanoid robot," *Autonomous Robots*, vol. 35, no. 2–3, pp. 161–176, 2013, doi:10.1007/s10514-013-9341-4.
- F. Farshidian et al., OCS2: an open source library for optimal control of switched systems, `ocs2_centroidal_model/src/FactoryFunctions.cpp` (vendored in `traversability/src/ocs2`).
- Equation reference: [00.01 Notation, frames and rotations](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/01_notation_and_frames.md); [00.02 Rigid-body and centroidal dynamics](../../../EECE555x_Project_Diagrams/equations_reference/00_foundations/02_rigid_body_dynamics.md); [02.01 Forward kinematics and model terms](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/01_forward_kinematics.md); [02.02 Leg kinematics](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md); [02.03 Dynamics algorithms](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/03_dynamics_algorithms.md); [02.I2 Pinocchio in the running controller](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/implementation/02_pinocchio_in_the_running_stack.md).
- Diagram box labels: `EECE555x_Project_Diagrams/tools/diagram_gen/d_model.py`, function `robot_model`.

## Notes

- The "Who calls what" list of 02.03 describes the Legubiao quadruped_ros2_control baseline (`WbcBase.cpp`) and an earlier estimator line range; the project callers above are those of our MPC-WBC controller implementation at NMPC commit 34dc8fe.
- No equation-reference anchors were added; the Frame Jacobian section of 02.03 is linked by file because its heading contains inline mathematics and has no explicit anchor.
