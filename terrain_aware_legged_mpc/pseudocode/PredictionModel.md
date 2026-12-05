# PredictionModel

[`PredictionModel.hpp`](../include/terrain_aware_legged_mpc/PredictionModel.hpp)

![MPC: Optimal Control Problem](../../docs/diagrams/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.svg)

## 1. Get the configuration from the state

$$
\mathbf q = (\mathbf p_b,\ \boldsymbol\theta_b,\ \mathbf q_j) = \mathbf x_{6:24} \in \mathbb R^{18}
$$

- Inputs: $\mathbf x = (\mathbf h_G/m, \mathbf p_b, \boldsymbol\theta_b, \mathbf q_j) \in \mathbb R^{24}$, the candidate state.
- Outputs: $\mathbf q$, base position (m), ZYX Euler angles (rad), joint angles (rad).

```cpp
Eigen::VectorXd getConfigurationFromCentroidalState( const Eigen::VectorXd & state )
{


    // pseudo-code:
    // q = [ p_b (3), theta_b (3), q_j (12) ] = x[ 6 : 24 ]
}
```

The configuration is the last 18 entries of the state, already in the Pinocchio order.

## 2. Compute the foot positions

$$
\mathbf p_i = FK_i(\mathbf q), \qquad i = FL, FR, RL, RR
$$

- Inputs: the robot model; $\mathbf q$.
- Outputs: $\mathbf p_i \in \mathbb R^3$ (m), the foot positions in odom.

```cpp
std::array<Eigen::Vector3d, 4> computeFootPositions( ocs2::PinocchioInterface & pinocchioInterface,
                                                     const Eigen::VectorXd &    generalizedConfiguration )
{


    // pseudo-code:
    // pinocchio::forwardKinematics( model, data, q )
    // p_i = data.oMf[ foot frame i ].translation        (i = FL, FR, RL, RR)
}
```

These are the moment arms of the contact forces in block 4.

## 3. Compute the centre of mass

$$
\mathbf p_G = \frac{1}{m}\sum_{\text{links } \ell} m_\ell\,\mathbf p_{\ell}(\mathbf q)
$$

- Inputs: the robot model; $\mathbf q$.
- Outputs: $\mathbf p_G \in \mathbb R^3$ (m), odom.

```cpp
Eigen::Vector3d computeCenterOfMassPosition( ocs2::PinocchioInterface & pinocchioInterface,
                                             const Eigen::VectorXd &    generalizedConfiguration )
{


    // pseudo-code:
    // p_G = pinocchio::centerOfMass( model, data, q )
}
```

With the full centroidal model the CoM moves with the legs; the single-rigid-body model fixes it in the base frame.

## 4. Momentum rate from the contact forces (centroidal dynamics)

$$
\frac{d}{dt}\Big(\frac{\mathbf h_G}{m}\Big) = \frac{1}{m}\begin{bmatrix} m\,\mathbf g + \sum_{i=1}^{4}\mathbf f_i \\ \sum_{i=1}^{4}(\mathbf p_i - \mathbf p_G)\times\mathbf f_i \end{bmatrix}
$$

- Inputs: $\mathbf f_i$ (N), the contact forces from the input; $\mathbf p_i$, $\mathbf p_G$ (m); $m = 15.10$ kg; $\mathbf g = (0, 0, -9.81)$ m/s².
- Outputs: $\tfrac{d}{dt}(\mathbf h_G/m) \in \mathbb R^6$, linear (m/s²) then angular (m²/s²).

```cpp
Eigen::Matrix<double, 6, 1> computeMomentumRate( const std::array<Eigen::Vector3d, 4> & contactForces,
                                                 const std::array<Eigen::Vector3d, 4> & footPositions,
                                                 const Eigen::Vector3d &                centerOfMass,
                                                 double                                 robotMass,
                                                 const Eigen::Vector3d &                gravity )
{


    // pseudo-code:
    // d/dt( l_G/m ) = 1/m * ( m*g + sum_i f_i )
    // d/dt( k_G/m ) = 1/m * sum_i ( p_i - p_G ) x f_i
}
```

The only dynamics in the model: whole-body Newton-Euler, with no joint torques; swing forces are zero through the zero-force constraint.

## 5. Invert the base block of the momentum matrix

$$
\mathbf A_b = \begin{bmatrix} m\,\mathbf I_3 & \mathbf A_{b,12} \\ \mathbf 0 & \mathbf A_{b,22} \end{bmatrix}
\quad\Longrightarrow\quad
\mathbf A_b^{-1} = \begin{bmatrix} \tfrac{1}{m}\mathbf I_3 & -\tfrac{1}{m}\mathbf A_{b,12}\mathbf A_{b,22}^{-1} \\ \mathbf 0 & \mathbf A_{b,22}^{-1} \end{bmatrix}
$$

- Inputs: $\mathbf A_b \in \mathbb R^{6\times 6}$, the base columns of $\mathbf A_G(\mathbf q)$ (`computeCentroidalMomentumMatrix` in `CentroidalObservation.hpp`); $m$.
- Outputs: $\mathbf A_b^{-1} \in \mathbb R^{6\times 6}$.

```cpp
Eigen::Matrix<double, 6, 6> computeBaseMomentumMatrixInverse( const Eigen::Matrix<double, 6, 6> & baseMomentumMatrix,
                                                              double                              robotMass )
{


    // pseudo-code:
    // A_b = [ m*I_3   A_b12 ]
    //       [ 0       A_b22 ]
    //
    // A_b^-1 = [ 1/m*I_3   -1/m * A_b12 * A_b22^-1 ]
    //          [ 0          A_b22^-1               ]
    //
    // robust alternative: A_b.partialPivLu().solve( ... )
}
```

Only the $3\times 3$ block $\mathbf A_{b,22}$ is inverted; it is singular at pitch $\pm 90°$.

## 6. Base pose rate from the momentum (kinematics)

$$
\begin{bmatrix}\dot{\mathbf p}_b \\ \dot{\boldsymbol\theta}_b\end{bmatrix} = \mathbf A_b^{-1}\Big(m\,\frac{\mathbf h_G}{m} - \mathbf A_j\,\mathbf u_j\Big)
$$

- Inputs: $\mathbf A_b^{-1}$; $\mathbf A_j \in \mathbb R^{6\times 12}$, the joint columns of $\mathbf A_G$; $\mathbf h_G/m$ from the state; $\mathbf u_j$ (rad/s), the joint velocities; $m$.
- Outputs: $\dot{\mathbf p}_b$ (m/s), $\dot{\boldsymbol\theta}_b$ (rad/s).

```cpp
Eigen::Matrix<double, 6, 1> computeBasePoseRate( const Eigen::Matrix<double, 6, 6> &  baseMomentumMatrixInverse,
                                                 const Eigen::Matrix<double, 6, 12> & jointMomentumMatrix,
                                                 const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                                 const Eigen::Matrix<double, 12, 1> & jointVelocity,
                                                 double                               robotMass )
{


    // pseudo-code:
    // [ pdot_b; thetadot_b ] = A_b^-1 * ( m * h_G/m - A_j * u_j )
}
```

The momentum the legs carry is removed first, and the rest moves the base: a kinematic map, not a force balance.

## 7. Joint rate (kinematics)

$$
\dot{\mathbf q}_j = \mathbf u_j
$$

- Inputs: $\mathbf u = (\mathbf f_1, \dots, \mathbf f_4, \mathbf u_j) \in \mathbb R^{24}$.
- Outputs: $\dot{\mathbf q}_j \in \mathbb R^{12}$ (rad/s).

```cpp
Eigen::Matrix<double, 12, 1> getJointRate( const Eigen::VectorXd & input )
{


    // pseudo-code:
    // qdot_j = u_j = u[ 12 : 24 ]
}
```

The legs are planned kinematically: there is no joint acceleration or torque here; the WBC computes the torques.

## 8. Build the state derivative

$$
\dot{\mathbf x} = \mathbf f(\mathbf x, \mathbf u) = \Big(\frac{d}{dt}\frac{\mathbf h_G}{m},\ \dot{\mathbf q}_b,\ \dot{\mathbf q}_j\Big), \qquad \text{from blocks 4, 6 and 7}
$$

- Inputs: $\mathbf x$, $\mathbf u$; the robot model; $m$, $\mathbf g$.
- Outputs: $\dot{\mathbf x} \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd buildStateDerivative( const Eigen::VectorXd &    state,
                                      const Eigen::VectorXd &    input,
                                      ocs2::PinocchioInterface & pinocchioInterface,
                                      double                     robotMass,
                                      const Eigen::Vector3d &    gravity )
{


    // pseudo-code:
    // q         = getConfigurationFromCentroidalState( x )
    // A_G       = computeCentroidalMomentumMatrix( model, q )        (A_b, A_j its base and joint columns)
    // p_i       = computeFootPositions( model, q )
    // p_G       = computeCenterOfMassPosition( model, q )
    //
    // hdot / m  = computeMomentumRate( f_i, p_i, p_G, m, g )
    // A_b^-1    = computeBaseMomentumMatrixInverse( A_b, m )
    // qdot_b    = computeBasePoseRate( A_b^-1, A_j, h_G/m, u_j, m )
    // qdot_j    = getJointRate( u )
    //
    // xdot = f( x, u ) = [ hdot/m, qdot_b, qdot_j ]
}
```

Centroidal dynamics for the momentum, kinematics for the pose and joints; OCS2's `PinocchioCentroidalDynamicsAD` computes the same map and its derivatives.

## 9. Integrate one interval

**Analytical (continuous).**

$$
\mathbf x(t_k + \Delta t_k) = \mathbf x_k + \int_{t_k}^{t_k + \Delta t_k}\mathbf f\big(\mathbf x(\tau), \mathbf u_k\big)\,d\tau
$$

**Discrete (as computed, second-order Runge-Kutta, Heun).**

$$
\mathbf k_1 = \mathbf f(t_k, \mathbf x_k, \mathbf u_k), \qquad \mathbf k_2 = \mathbf f(t_k + \Delta t_k, \mathbf x_k + \Delta t_k\,\mathbf k_1, \mathbf u_k), \qquad \mathbf F_k(\mathbf x_k, \mathbf u_k) = \mathbf x_k + \tfrac{\Delta t_k}{2}(\mathbf k_1 + \mathbf k_2)
$$

- Inputs: $\mathbf x_k$; $\mathbf k_1$, $\mathbf k_2$, the state derivatives at the two stages (block 8); $\Delta t_k$ (s), about 0.015 s.
- Outputs: $\mathbf F_k(\mathbf x_k, \mathbf u_k) \in \mathbb R^{24}$, the simulated state at the end of the interval.

```cpp
Eigen::VectorXd computeRungeKutta2Step( const Eigen::VectorXd & state,
                                        const Eigen::VectorXd & firstStageDerivative,
                                        const Eigen::VectorXd & secondStageDerivative,
                                        double                  timeStep )
{


    // pseudo-code:
    // k_1 = f( t, x, u )
    // k_2 = f( t + dt, x + dt * k_1, u )        (input held constant over the interval)
    //
    // F_k( x, u ) = x + dt/2 * ( k_1 + k_2 )
}
```

The input is held constant over the interval; the local error of Heun's method shrinks with $\Delta t_k^3$.

## 10. Compute the shooting defect

$$
\mathbf r_k = \mathbf x_{k+1} - \mathbf F_k(\mathbf x_k, \mathbf u_k) = \mathbf 0
$$

- Inputs: $\mathbf x_{k+1}$, the next node; $\mathbf F_k(\mathbf x_k, \mathbf u_k)$ from block 9.
- Outputs: $\mathbf r_k \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd computeShootingDefect( const Eigen::VectorXd & nextState,
                                       const Eigen::VectorXd & simulatedState )
{


    // pseudo-code:
    // r_k = x_(k+1) - F_k( x_k, u_k )
}
```

Multiple shooting optimizes the node states too, and the defects tie them to the model; they are zero at a solution.

## Sources

- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- D. E. Orin, A. Goswami, S.-H. Lee, "Centroidal dynamics of a humanoid robot," Autonomous Robots, 35(2-3), 161-176, 2013. doi:10.1007/s10514-013-9341-4
- J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse, N. Mansard, "The Pinocchio C++ Library: A Fast and Flexible Implementation of Rigid Body Dynamics Algorithms and Their Analytical Derivatives," Proc. IEEE/SICE SII, 614-619, 2019.
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/02_optimal_control_problem.md`, `09_mpc/03_sqp_and_hpipm.md`, `09_mpc/proposed/02_ocs2_centroidal_model.md` and `09_mpc/proposed/04_ocs2_sqp_internals.md`.

## Notes

- Full rigid-body dynamics ($\mathbf M(\mathbf q)\ddot{\mathbf q} + \mathbf h = \mathbf S^\top\boldsymbol\tau + \mathbf J^\top\mathbf f$) is the WBC's model, not this one.
