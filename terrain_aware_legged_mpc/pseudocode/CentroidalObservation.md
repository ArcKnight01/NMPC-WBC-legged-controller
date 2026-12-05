# CentroidalObservation

[`CentroidalObservation.hpp`](../include/terrain_aware_legged_mpc/CentroidalObservation.hpp)

![MPC: References & Observation](../../docs/diagrams/components/MPC/subcomponents/References_and_Observation/mpc_references_and_observation.svg)

## 1. Get the generalized configuration

$$
\mathbf q = \begin{bmatrix}\mathbf p_b\\ \boldsymbol\theta_b\\ \mathbf q_j\end{bmatrix} \in \mathbb R^{18}
$$

- Inputs: $\mathbf s = (\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, \boldsymbol\omega_W, \dot{\mathbf p}_b, \dot{\mathbf q}_j) \in \mathbb R^{36}$, the estimated rigid-body state in the OCS2 order.
- Outputs: $\mathbf q$, base position (m), ZYX Euler angles (rad) and joint angles (rad).

```cpp
Eigen::VectorXd getGeneralizedConfiguration( const RigidBodyState & rigidBodyState )
{


    // pseudo-code:
    // q = [ p_b (3), theta_b (3), q_j (12) ]        (position before orientation, as Pinocchio expects)
}
```

The rigid-body state puts orientation before position; the Pinocchio configuration puts position first.

## 2. Compute the Euler-angle rates

$$
\dot{\boldsymbol\theta}_b = \mathbf T^{-1}(\boldsymbol\theta_b)\,\boldsymbol\omega_W = \begin{bmatrix} c_\psi s_\theta / c_\theta & s_\psi s_\theta / c_\theta & 1 \\ -s_\psi & c_\psi & 0 \\ c_\psi / c_\theta & s_\psi / c_\theta & 0 \end{bmatrix}\boldsymbol\omega_W
$$

- Inputs: $\boldsymbol\theta_b = (\psi, \theta, \phi)$ (rad), the base orientation; $\boldsymbol\omega_W$ (rad/s), the base angular velocity in odom.
- Outputs: $\dot{\boldsymbol\theta}_b$ (rad/s), the ZYX Euler-angle rates.

```cpp
Eigen::Vector3d computeEulerAngleRates( const Eigen::Vector3d & baseOrientation,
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

$$
\mathbf v = \begin{bmatrix}\dot{\mathbf p}_b\\ \dot{\boldsymbol\theta}_b\\ \dot{\mathbf q}_j\end{bmatrix} \in \mathbb R^{18}
$$

- Inputs: $\mathbf s$, the rigid-body state; $\dot{\boldsymbol\theta}_b$ from block 2.
- Outputs: $\mathbf v$, base linear velocity (m/s), Euler-angle rates (rad/s), joint velocities (rad/s).

```cpp
Eigen::VectorXd buildGeneralizedVelocity( const RigidBodyState & rigidBodyState )
{


    // pseudo-code:
    // thetadot_b = computeEulerAngleRates( theta_b, omega_W )
    //
    // v = [ pdot_b (3), thetadot_b (3), qdot_j (12) ]
}
```

The base block holds Euler-angle rates, not $\boldsymbol\omega_W$, because the floating base is modelled as a ZYX spherical joint.

## 4. Compute the centroidal momentum matrix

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

## 8. Stack the estimated centroidal state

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

$$
\mathbf x_{\mathrm{est}} = \Big(\tfrac{1}{m}\mathbf A_G(\mathbf q)\,\mathbf v,\ \hat{\mathbf p}_b,\ (\psi_k, \hat\theta, \hat\phi),\ \tilde{\mathbf q}_j\Big), \qquad \mathbf q, \mathbf v\ \text{from blocks 1 and 3}
$$

- Inputs: $\mathbf s$, the rigid-body state; $\psi_{k-1}$, the previous yaw; the robot model; $m$.
- Outputs: $\mathbf x_{\mathrm{est}} \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd buildEstimatedCentroidalState( const RigidBodyState &     rigidBodyState,
                                               double                     previousYaw,
                                               ocs2::PinocchioInterface & pinocchioInterface,
                                               double                     robotMass )
{


    // pseudo-code:
    // q       = getGeneralizedConfiguration( s )
    // v       = buildGeneralizedVelocity( s )
    // A_G     = computeCentroidalMomentumMatrix( model, q )
    // h_G     = computeCentroidalMomentum( A_G, v )
    // h_G / m = computeNormalizedMomentum( h_G, m )
    // psi     = computeUnwrappedYaw( psi_measured, psi_previous )
    //
    // x_est   = getCentroidalState( h_G/m, p_b, ( psi, theta, phi ), q_j )
    //
    // equivalent library call: ocs2::CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel( s ),
    // followed by the yaw unwrapping
}
```

The same result as `computeCentroidalStateFromRbdModel` followed by the yaw unwrapping the running controllers add.

## 10. Assemble the observation

$$
\mathcal O = \big(t,\ \mathbf x_{\mathrm{est}},\ \mathbf u_{\mathrm{last}},\ \mathrm{mode}_{\mathrm{meas}}\big), \qquad \mathrm{mode}_{\mathrm{meas}} = 8\tilde c_{FL} + 4\tilde c_{FR} + 2\tilde c_{RL} + \tilde c_{RR}
$$

- Inputs: $t$ (s), the stamp of the estimate; $\mathbf x_{\mathrm{est}}$; $\tilde c_i$, the measured contact flags; $\mathbf u_{\mathrm{last}} \in \mathbb R^{24}$, the last evaluated policy input.
- Outputs: $\mathcal O$, `ocs2::SystemObservation`.

```cpp
ocs2::SystemObservation buildSystemObservation( double                  time,
                                                const Eigen::VectorXd & estimatedState,
                                                const ContactFlags &    measuredContactFlags,
                                                const Eigen::VectorXd & lastInput )
{


    // pseudo-code:
    // mode = computeContactMode( measured contact flags )        (measured, not planned)
    //
    // observation.time  = t
    // observation.state = x_est
    // observation.input = u_last        (last evaluated policy input; nominal input before the first policy)
    // observation.mode  = mode
}
```

The measured mode is kept separate from the planned mode schedule, so an early touchdown cannot rewrite the plan.

## Sources

- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- D. E. Orin, A. Goswami, S.-H. Lee, "Centroidal dynamics of a humanoid robot," Autonomous Robots, 35(2-3), 161-176, 2013. doi:10.1007/s10514-013-9341-4
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse, N. Mansard, "The Pinocchio C++ Library: A Fast and Flexible Implementation of Rigid Body Dynamics Algorithms and Their Analytical Derivatives," Proc. IEEE/SICE SII, 614-619, 2019.
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/01_references_and_observation.md` and `09_mpc/proposed/02_ocs2_centroidal_model.md`.

## Notes

- The input is the 36-value rigid-body state of `traversability_aware_legged_interfaces/msg/RigidBodyState`; `MpcNode` still subscribes to `odom` and `joint_states` separately.
