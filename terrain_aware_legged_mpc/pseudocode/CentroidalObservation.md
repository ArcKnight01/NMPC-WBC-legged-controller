# CentroidalObservation

[`CentroidalObservation.hpp`](../include/terrain_aware_legged_mpc/CentroidalObservation.hpp)

![MPC: References & Observation](../../docs/diagrams/components/MPC/subcomponents/References_and_Observation/mpc_references_and_observation.svg)

Entry point of the observation walkthrough. Each tick, `MpcNode` decodes `odom` and `joint_states` into the 36-value rigid-body state $\mathbf s$ ([`MessageConversions.md`](MessageConversions.md) blocks 1 to 5), converts $\mathbf s$ to the 24-value centroidal state by one of two interchangeable paths, block 9 (building blocks 1 to 8, the steps of the equation reference) or block 9a (OCS2's single call, then block 7), and assembles the OCS2 observation (block 10). `observationImplementation` in the implementation-choices block of `MpcNode`'s constructor picks the path; building blocks is the default (REVIEW).

## 1. Get the generalized configuration

<a id="getgeneralizedconfigurationfromrigidbodystate-pseudocode"></a>

[contract:mpc-configuration-chart](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-configuration-chart) · [`mpc_obs` / `conv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-getgeneralizedconfigurationfromrigidbodystate) · [`terrain_aware_legged_mpc::getGeneralizedConfigurationFromRigidBodyState()`](../src/CentroidalObservation.cpp#L17) · Exact · default custom observation.


$$
\mathbf q = \begin{bmatrix}\mathbf p_b\\ \boldsymbol\theta_b\\ \mathbf q_j\end{bmatrix} \in \mathbb R^{18}
$$

- Inputs: $\mathbf s = (\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, \boldsymbol\omega_W, \dot{\mathbf p}_b, \dot{\mathbf q}_j) \in \mathbb R^{36}$, the estimated rigid-body state in the OCS2 order.
- Outputs: $\mathbf q$, base position (m), ZYX Euler angles (rad) and joint angles (rad).

```cpp
Eigen::VectorXd getGeneralizedConfigurationFromRigidBodyState( const RigidBodyState & rigidBodyState )
{


    // pseudo-code:
    // q = [ p_b (3), theta_b (3), q_j (12) ]        (position before orientation, as Pinocchio expects)
}
```

The rigid-body state puts orientation before position; the Pinocchio configuration puts position first.

## 2. Compute the Euler-angle rates

<a id="computezyxeulerratesfromworldangularvelocity-pseudocode"></a>

[contract:mpc-euler-rates](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-euler-rates) · [`mpc_obs` / `ear`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computezyxeulerratesfromworldangularvelocity) · [`terrain_aware_legged_mpc::computeZyxEulerRatesFromWorldAngularVelocity()`](../src/CentroidalObservation.cpp#L37) · Exact · default custom observation.


$$
\dot{\boldsymbol\theta}_b = \mathbf T^{-1}(\boldsymbol\theta_b)\,\boldsymbol\omega_W = \begin{bmatrix} c_\psi s_\theta / c_\theta & s_\psi s_\theta / c_\theta & 1 \\ -s_\psi & c_\psi & 0 \\ c_\psi / c_\theta & s_\psi / c_\theta & 0 \end{bmatrix}\boldsymbol\omega_W
$$

- Inputs: $\boldsymbol\theta_b = (\psi, \theta, \phi)$ (rad), the base orientation; $\boldsymbol\omega_W$ (rad/s), the base angular velocity in W.
- Outputs: $\dot{\boldsymbol\theta}_b$ (rad/s), the ZYX Euler-angle rates.

```cpp
Eigen::Vector3d computeZyxEulerRatesFromWorldAngularVelocity( const Eigen::Vector3d & baseOrientation,
                                        const Eigen::Vector3d & angularVelocity )
{


    // pseudo-code:
    // T^-1( theta_b ) = [ c_psi*s_theta/c_theta   s_psi*s_theta/c_theta   1 ]
    //                   [ -s_psi                  c_psi                   0 ]
    //                   [ c_psi/c_theta           s_psi/c_theta           0 ]
    //
    // thetadot_b = T^-1( theta_b ) * omega_W        (singular at c_theta = 0)
}
```

Singular at $c_\theta = 0$ (pitch $\pm 90°$), far outside walking postures.

## 3. Build the generalized velocity

<a id="buildgeneralizedvelocityfromrigidbodystate-pseudocode"></a>

[contract:mpc-model-velocity](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-model-velocity) · [`mpc_obs` / `bgv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildgeneralizedvelocityfromrigidbodystate) · [`terrain_aware_legged_mpc::buildGeneralizedVelocityFromRigidBodyState()`](../src/CentroidalObservation.cpp#L67) · Exact · default custom observation.


$$
\mathbf v = \begin{bmatrix}\dot{\mathbf p}_b\\ \dot{\boldsymbol\theta}_b\\ \dot{\mathbf q}_j\end{bmatrix} \in \mathbb R^{18}
$$

- Inputs: $\mathbf s$, the rigid-body state; $\dot{\boldsymbol\theta}_b$ from block 2.
- Outputs: $\mathbf v$, base linear velocity (m/s), Euler-angle rates (rad/s), joint velocities (rad/s).

```cpp
Eigen::VectorXd buildGeneralizedVelocityFromRigidBodyState( const RigidBodyState & rigidBodyState )
{


    // pseudo-code:
    // thetadot_b = computeZyxEulerRatesFromWorldAngularVelocity( theta_b, omega_W )
    //
    // v = [ pdot_b (3), thetadot_b (3), qdot_j (12) ]
}
```

The base block holds Euler-angle rates, not $\boldsymbol\omega_W$, because the floating base is modelled as a ZYX spherical joint.

## 4. Compute the centroidal momentum matrix

<a id="computecentroidalmomentummatrix-pseudocode"></a>

[contract:mpc-centroidal-map](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-centroidal-map) · [`obs_momentum` / `map`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computecentroidalmomentummatrix) · [`terrain_aware_legged_mpc::computeCentroidalMomentumMatrix()`](../src/CentroidalObservation.cpp#L93) · Exact · custom model path.


$$
\mathbf A_G(\mathbf q) = \begin{bmatrix}\mathbf A_b & \mathbf A_j\end{bmatrix} \in \mathbb R^{6\times 18}
$$

- Inputs: the robot model; $\mathbf q$, the generalized configuration.
- Outputs: $\mathbf A_G$, with base columns $\mathbf A_b \in \mathbb R^{6\times 6}$ and joint columns $\mathbf A_j \in \mathbb R^{6\times 12}$.

```cpp
Eigen::MatrixXd computeCentroidalMomentumMatrix( ocs2::PinocchioInterface & pinocchioInterface,
                                                 const Eigen::VectorXd &    generalizedConfiguration )
{


    // pseudo-code:
    // A_G( q ) = pinocchio::computeCentroidalMap( model, data, q )        (6 x 18)
}
```

$\mathbf A_G$ depends on the joint angles, so leg motion moves the CoM and changes the momentum.

## 5. Compute the centroidal momentum

<a id="computecentroidalmomentum-pseudocode"></a>

[eq:mpc-observed-momentum](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-observed-momentum) · [`mpc_obs` / `mom`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computecentroidalmomentum) · [`terrain_aware_legged_mpc::computeCentroidalMomentum()`](../src/CentroidalObservation.cpp#L108) · Exact · live custom path · matrix-vector product in the custom path.


$$
\mathbf h_G = \mathbf A_G(\mathbf q)\,\mathbf v = \mathbf A_b\,\dot{\mathbf q}_b + \mathbf A_j\,\dot{\mathbf q}_j
$$

- Inputs: $\mathbf A_G$, the centroidal momentum matrix; $\mathbf v$, the generalized velocity.
- Outputs: $\mathbf h_G = (\mathbf l_G, \mathbf k_G) \in \mathbb R^6$, linear (N s) then angular (N m s) momentum about the CoM.

```cpp
Eigen::Matrix<double, 6, 1> computeCentroidalMomentum( const Eigen::MatrixXd & centroidalMomentumMatrix,
                                                       const Eigen::VectorXd & generalizedVelocity )
{


    // pseudo-code:
    // h_G = A_G( q ) * v = A_b * qdot_b + A_j * qdot_j
}
```

Measured velocities enter the MPC state only through this momentum, not as extra state entries.

## 6. Normalize the momentum

<a id="computenormalizedmomentum-pseudocode"></a>

[eq:mpc-observed-state](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-observed-state) · [`mpc_obs` · proposed substep within `norm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computenormalizedmomentum) · [`terrain_aware_legged_mpc::computeNormalizedMomentum()`](../src/CentroidalObservation.cpp#L123) · Exact · live custom path · mass normalization of the six momentum entries.


$$
\frac{\mathbf h_G}{m} = \frac{1}{m}\,\mathbf A_G(\mathbf q)\begin{bmatrix}\dot{\mathbf p}_b \\ \mathbf T^{-1}(\boldsymbol\theta_b)\,\boldsymbol\omega_W \\ \dot{\mathbf q}_j\end{bmatrix}
$$

- Inputs: $\mathbf h_G$, the centroidal momentum; $m$ (kg), the robot mass.
- Outputs: $\mathbf h_G/m \in \mathbb R^6$, the CoM velocity (m/s) then angular momentum per unit mass (m²/s).

```cpp
Eigen::Matrix<double, 6, 1> computeNormalizedMomentum( const Eigen::Matrix<double, 6, 1> & centroidalMomentum,
                                                       double                              robotMass )
{


    // pseudo-code:
    // h_G / m
}
```

The linear part is the CoM velocity, which keeps the state entries on similar scales.

## 7. Unwrap the yaw

<a id="computeunwrappedyaw-pseudocode"></a>

[contract:mpc-unwrap-yaw](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-unwrap-yaw) · [`mpc_obs` / `yaw`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeunwrappedyaw) · [`terrain_aware_legged_mpc::computeUnwrappedYaw()`](../src/CentroidalObservation.cpp#L138) · Exact · custom observation and OCS2 conversion caller.


$$
\psi_k = \psi_{k-1} + \operatorname{wrap}_{(-\pi, \pi]}\big(\tilde\psi_k - \psi_{k-1}\big)
$$

- Inputs: $\tilde\psi_k \in (-\pi, \pi]$ (rad), the measured yaw; $\psi_{k-1}$ (rad), the yaw of the previous observation.
- Outputs: $\psi_k$ (rad), the yaw continuous with the previous observation.

```cpp
double computeUnwrappedYaw( double measuredYaw, double previousYaw )
{


    // pseudo-code:
    // psi_k = psi_(k-1) + wrap_(-pi, pi]( psi_measured - psi_(k-1) )
}
```

The tracking cost subtracts yaws directly, so a $2\pi$ jump would read as a full turn of error.

## 7a. Unwrap any angle against a reference

$$
\alpha^{\star} = \alpha_{\mathrm{ref}} + \operatorname{wrap}_{(-\pi, \pi]}\big(\alpha - \alpha_{\mathrm{ref}}\big), \qquad \operatorname{wrap}_{(-\pi, \pi]}(a) = a - 2\pi\left\lceil \frac{a - \pi}{2\pi} \right\rceil
$$

- Inputs: $\alpha$ (rad), any angle; $\alpha_{\mathrm{ref}}$ (rad), the reference angle.
- Outputs: $\alpha^{\star} \in (\alpha_{\mathrm{ref}} - \pi, \alpha_{\mathrm{ref}} + \pi]$ (rad), the angle equivalent to $\alpha$ closest to $\alpha_{\mathrm{ref}}$.

```cpp
double computeUnwrappedAngle( double angle, double referenceAngle )
{


    // pseudo-code:
    // alpha_unwrapped = alpha_ref + wrap_(-pi, pi]( alpha - alpha_ref )
    //
    // wrap_(-pi, pi]( a ) = a - 2*pi * ceil( ( a - pi ) / ( 2*pi ) )
}
```

The general form of block 7, kept beside it in this package until its shared placement across packages is decided.

## 8. Stack the estimated centroidal state

<a id="getcentroidalstate-pseudocode"></a>

[eq:mpc-observed-state](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-observed-state) · [`mpc_obs` · proposed substep within `norm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-getcentroidalstate) · [`terrain_aware_legged_mpc::getCentroidalState()`](../src/CentroidalObservation.cpp#L174) · Exact · live custom path · 24-entry state stack.


$$
\mathbf x_{\mathrm{est}} = \begin{bmatrix}\mathbf h_G/m\\ \hat{\mathbf p}_b\\ \hat{\boldsymbol\theta}_b\\ \tilde{\mathbf q}_j\end{bmatrix} \in \mathbb R^{24}
$$

- Inputs: $\mathbf h_G/m \in \mathbb R^6$; $\hat{\mathbf p}_b$ (m); $\hat{\boldsymbol\theta}_b$ (rad, yaw unwrapped); $\tilde{\mathbf q}_j$ (rad), the measured joint angles.
- Outputs: $\mathbf x_{\mathrm{est}}$, in the same order as the state reference.

```cpp
Eigen::VectorXd getCentroidalState( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                    const Eigen::Vector3d &              basePosition,
                                    const Eigen::Vector3d &              baseOrientation,
                                    const Eigen::Matrix<double, 12, 1> & jointPositions )
{


    // pseudo-code:
    // x_est = [ h_G/m (6), p_b (3), theta_b (3), q_j (12) ]
}
```

The order matches $\mathbf x_{\mathrm{ref}}$ in `ReferenceManager.hpp`, so the tracking error is a plain difference.

## 9. Build the estimated centroidal state

<a id="buildcentroidalstate-pseudocode"></a>

[eq:mpc-observed-state](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-observed-state) · [`mpc_obs` / `norm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildcentroidalstate) · [`terrain_aware_legged_mpc::buildCentroidalState()`](../src/CentroidalObservation.cpp#L198) · Exact · live custom path · default custom state conversion, with yaw unwrapped.


$$
\mathbf x_{\mathrm{est}} = \Big(\tfrac{1}{m}\mathbf A_G(\mathbf q)\,\mathbf v,\ \hat{\mathbf p}_b,\ (\psi_k, \hat\theta, \hat\phi),\ \tilde{\mathbf q}_j\Big), \qquad \mathbf q, \mathbf v\ \text{from blocks 1 and 3}
$$

- Inputs: $\mathbf s$, the rigid-body state; $\psi_{k-1}$, the previous yaw; the robot model; $m$.
- Outputs: $\mathbf x_{\mathrm{est}} \in \mathbb R^{24}$.

**Building blocks** (`Implementation::BuildingBlocks`, default):

```cpp
Eigen::VectorXd buildCentroidalState( const RigidBodyState &     rigidBodyState,
                                               double                     previousYaw,
                                               ocs2::PinocchioInterface & pinocchioInterface,
                                               double                     robotMass )
{


    // pseudo-code:
    // q       = getGeneralizedConfigurationFromRigidBodyState( s )
    // v       = buildGeneralizedVelocityFromRigidBodyState( s )
    // A_G     = computeCentroidalMomentumMatrix( model, q )
    // h_G     = computeCentroidalMomentum( A_G, v )
    // h_G / m = computeNormalizedMomentum( h_G, m )
    // psi     = computeUnwrappedYaw( psi_measured, psi_previous )
    //
    // x_est   = getCentroidalState( h_G/m, p_b, ( psi, theta, phi ), q_j )
}
```

**OCS2** (`Implementation::Ocs2`), as `MpcNode` composes it:

```cpp
// pseudo-code:
// x_est      = convertRigidBodyStateToCentroidalState( s, rbdConversions )        (block 9a)
// x_est[ 9 ] = computeUnwrappedYaw( x_est[ 9 ], psi_previous )                   (block 7, kept separate)
```

Both paths give the same $\mathbf x_{\mathrm{est}}$ to 1e-9 for the full centroidal model (type 0); the building-block path exposes $\mathbf q$, $\mathbf v$, $\mathbf A_G$ and $\mathbf h_G$ for inspection, the OCS2 path is one call.

## 9a. Convert with OCS2 (library path)

$$
\mathbf x = \Big(\tfrac{1}{m}\mathbf A_G(\mathbf q)\,\mathbf v,\ \hat{\mathbf p}_b,\ \hat{\boldsymbol\theta}_b,\ \tilde{\mathbf q}_j\Big) \quad \text{via } \texttt{CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel}
$$

- Inputs: $\mathbf s$, the rigid-body state; `ocs2::CentroidalModelRbdConversions`, built from the same robot model and centroidal model info.
- Outputs: $\mathbf x \in \mathbb R^{24}$, yaw as measured (not unwrapped).

```cpp
Eigen::VectorXd convertRigidBodyStateToCentroidalState( const RigidBodyState &                rigidBodyState,
                                                        ocs2::CentroidalModelRbdConversions & rbdConversions )
{


    // pseudo-code:
    // x = rbdConversions.computeCentroidalStateFromRbdModel( s )
    //     q = [ p_b, theta_b, q_j ],  v = [ pdot_b, T^-1( theta_b ) * omega_W, qdot_j ]
    //     x = [ A_G( q ) * v / m, q ]
}
```

Pure conversion, kept separate from yaw continuity and observation assembly; the OCS2 path of block 9 runs it in the control loop when `observationImplementation = Implementation::Ocs2`, and `test/TestCentroidalObservation.cpp` shows it equals block 9 when the previous yaw equals the measured yaw.

## 10. Assemble the observation

<a id="buildocs2systemobservation-pseudocode"></a>

[contract:mpc-observation-packet](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-observation-packet) · [`mpc_obs` / `oasm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildocs2systemobservation) · [`terrain_aware_legged_mpc::buildOcs2SystemObservation()`](../src/CentroidalObservation.cpp#L246) · Exact · live observation.


$$
\mathcal O = \big(t,\ \mathbf x_{\mathrm{est}},\ \mathbf u_{\mathrm{last}},\ \mathrm{mode}_{\mathrm{plan}}\big), \qquad \mathrm{mode}_{\mathrm{plan}} = 8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}
$$

- Inputs: $t$ (s), the stamp of the estimate; $\mathbf x_{\mathrm{est}}$; $c_i$, the measured contact flags; $\mathbf u_{\mathrm{last}} \in \mathbb R^{24}$, the last evaluated policy input.
- Outputs: $\mathcal O$, `ocs2::SystemObservation`.

```cpp
ocs2::SystemObservation buildOcs2SystemObservation( double                  time,
                                                const Eigen::VectorXd & estimatedState,
                                                const ContactFlags &    measuredContactFlags,
                                                const Eigen::VectorXd & lastInput )
{


    // pseudo-code:
    // mode = computeContactModeFromFlags( measuredContactFlags )        (the caller supplies planned flags)
    //
    // observation.time  = t
    // observation.state = x_est
    // observation.input = u_last        (last evaluated policy input; nominal input before the first policy)
    // observation.mode  = mode
}
```

The parameter name `measuredContactFlags` is retained from the implementation. The current MPC caller supplies planned flags.

`MpcNode::mpcUpdate()` takes $t$ from the odometry stamp. The default `buildCentroidalState` unwraps yaw inside the conversion and divides only the six centroidal momentum entries by mass. The OCS2 alternative `convertRigidBodyStateToCentroidalState` builds the equivalent representation, with `computeUnwrappedYaw` applied to state index 9 afterwards by the node.

The observation joins $t$, the estimated state, planned flags at $t$ and `lastInput`. With a prior policy, `lastInput = latestPolicy->primalSolution.controllerPtr_->computeInput(time, estimatedState)`; this is an evaluation of the prior controller at the current estimated state. The first-tick branch calls `buildInputReference(plannedContactFlags, referenceParameters)` for weight-compensating stance forces and zero joint rates. Both yield 24 entries, four odom forces on the robot in N followed by twelve joint rates in rad/s. `computeContactFlagsFromMode(modeSchedule.modeAtTime(time))` gives the current planned flags. The future event/mode schedule is a separate reference. Measured-contact input is future work.

## Sources

- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- D. E. Orin, A. Goswami, S.-H. Lee, "Centroidal dynamics of a humanoid robot," Autonomous Robots, 35(2-3), 161-176, 2013. doi:10.1007/s10514-013-9341-4
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse, N. Mansard, "The Pinocchio C++ Library: A Fast and Flexible Implementation of Rigid Body Dynamics Algorithms and Their Analytical Derivatives," Proc. IEEE/SICE SII, 614-619, 2019.
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/01_references_and_observation.md` and `09_mpc/proposed/02_ocs2_centroidal_model.md`.

## Notes

- The input is the 36-value rigid-body state of `traversability_aware_legged_interfaces/msg/RigidBodyState`; `MpcNode` still subscribes to `odom` and `joint_states` separately and builds it with `buildRigidBodyState`.
