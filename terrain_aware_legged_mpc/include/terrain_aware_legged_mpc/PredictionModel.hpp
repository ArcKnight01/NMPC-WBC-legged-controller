/**
 * @file PredictionModel.hpp
 * @brief Declarations of the MPC prediction model: centroidal dynamics for the momentum and
 *        kinematics for the base pose and joints, and its discretization over one interval.
 */

#pragma once

#include <array>

#include <Eigen/Dense>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>


namespace terrain_aware_legged_mpc{


    // 1. Model quantities at a candidate state

    /**
     * Get the generalized configuration from the centroidal state.
     *
     * pseudo-code:
     *     q = [ p_b (3), theta_b (3), q_j (12) ] = x[ 6 : 24 ]
     *
     * @param state  x, shape (24,).
     * @return       q, shape (18,).
     */
    Eigen::VectorXd getConfigurationFromCentroidalState( const Eigen::VectorXd & state );

    /**
     * Compute the foot positions at a configuration.
     *
     * pseudo-code:
     *     pinocchio::forwardKinematics( model, data, q )
     *     p_i = data.oMf[ foot frame i ].translation        (i = FL, FR, RL, RR)
     *
     * @param pinocchioInterface        The robot model.
     * @param generalizedConfiguration  q, shape (18,).
     * @return                          m, p_i of the four feet, odom.
     */
    std::array<Eigen::Vector3d, 4> computeFootPositions( ocs2::PinocchioInterface & pinocchioInterface,
                                                         const Eigen::VectorXd &    generalizedConfiguration );

    /**
     * Compute the centre-of-mass position at a configuration.
     *
     * pseudo-code:
     *     p_G = pinocchio::centerOfMass( model, data, q )
     *
     * @param pinocchioInterface        The robot model.
     * @param generalizedConfiguration  q, shape (18,).
     * @return                          m, p_G, odom.
     */
    Eigen::Vector3d computeCenterOfMassPosition( ocs2::PinocchioInterface & pinocchioInterface,
                                                 const Eigen::VectorXd &    generalizedConfiguration );


    // 2. Centroidal dynamics (the momentum)

    /**
     * Compute the normalized momentum rate from gravity and the contact forces.
     *
     * pseudo-code:
     *     d/dt( l_G/m ) = 1/m * ( m*g + sum_i f_i )
     *     d/dt( k_G/m ) = 1/m * sum_i ( p_i - p_G ) x f_i
     *
     * @param contactForces  N, f_i of the four feet, odom (zero in swing by the zero-force constraint).
     * @param footPositions  m, p_i of the four feet, odom.
     * @param centerOfMass   m, p_G, odom.
     * @param robotMass      kg, m.
     * @param gravity        m/s^2, g, odom.
     * @return               d/dt( h_G/m ), shape (6,), linear then angular.
     */
    Eigen::Matrix<double, 6, 1> computeMomentumRate( const std::array<Eigen::Vector3d, 4> & contactForces,
                                                     const std::array<Eigen::Vector3d, 4> & footPositions,
                                                     const Eigen::Vector3d &                centerOfMass,
                                                     double                                 robotMass,
                                                     const Eigen::Vector3d &                gravity );


    // 3. Kinematics (the base pose and joints)

    /**
     * Compute the inverse of the base block of the centroidal momentum matrix in closed form.
     *
     * pseudo-code:
     *     A_b = [ m*I_3   A_b12 ]
     *           [ 0       A_b22 ]
     *
     *     A_b^-1 = [ 1/m*I_3   -1/m * A_b12 * A_b22^-1 ]
     *              [ 0          A_b22^-1               ]
     *
     *     robust alternative: A_b.partialPivLu().solve( ... )
     *
     * @param baseMomentumMatrix  A_b, shape (6, 6), the base columns of A_G( q ).
     * @param robotMass           kg, m.
     * @return                    A_b^-1, shape (6, 6).
     */
    Eigen::Matrix<double, 6, 6> computeBaseMomentumMatrixInverse( const Eigen::Matrix<double, 6, 6> & baseMomentumMatrix,
                                                                  double                              robotMass );

    /**
     * Compute the base pose rate recovered from the momentum.
     *
     * pseudo-code:
     *     [ pdot_b; thetadot_b ] = A_b^-1 * ( m * h_G/m - A_j * u_j )
     *
     * @param baseMomentumMatrixInverse  A_b^-1, shape (6, 6).
     * @param jointMomentumMatrix        A_j, shape (6, 12), the joint columns of A_G( q ).
     * @param normalizedMomentum         h_G/m, shape (6,).
     * @param jointVelocity              rad/s, u_j, shape (12,).
     * @param robotMass                  kg, m.
     * @return                           ( pdot_b (m/s), thetadot_b (rad/s) ), shape (6,).
     */
    Eigen::Matrix<double, 6, 1> computeBasePoseRate( const Eigen::Matrix<double, 6, 6> &  baseMomentumMatrixInverse,
                                                     const Eigen::Matrix<double, 6, 12> & jointMomentumMatrix,
                                                     const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                                     const Eigen::Matrix<double, 12, 1> & jointVelocity,
                                                     double                               robotMass );

    /**
     * Get the joint rate, which is the joint-velocity input.
     *
     * pseudo-code:
     *     qdot_j = u_j = u[ 12 : 24 ]
     *
     * @param input  u, shape (24,).
     * @return       rad/s, qdot_j, shape (12,).
     */
    Eigen::Matrix<double, 12, 1> getJointRate( const Eigen::VectorXd & input );


    // 4. Flow map and discretization

    /**
     * Build the state derivative of the prediction model.
     *
     * pseudo-code:
     *     q         = getConfigurationFromCentroidalState( x )
     *     A_G       = computeCentroidalMomentumMatrix( model, q )        (A_b, A_j its base and joint columns)
     *     p_i       = computeFootPositions( model, q )
     *     p_G       = computeCenterOfMassPosition( model, q )
     *
     *     hdot / m  = computeMomentumRate( f_i, p_i, p_G, m, g )
     *     A_b^-1    = computeBaseMomentumMatrixInverse( A_b, m )
     *     qdot_b    = computeBasePoseRate( A_b^-1, A_j, h_G/m, u_j, m )
     *     qdot_j    = getJointRate( u )
     *
     *     xdot = f( x, u ) = [ hdot/m, qdot_b, qdot_j ]
     *
     * @param state               x, shape (24,).
     * @param input               u, shape (24,): four contact forces, then joint velocities.
     * @param pinocchioInterface  The robot model.
     * @param robotMass           kg, m.
     * @param gravity             m/s^2, g, odom.
     * @return                    xdot, shape (24,).
     */
    Eigen::VectorXd buildStateDerivative( const Eigen::VectorXd &    state,
                                          const Eigen::VectorXd &    input,
                                          ocs2::PinocchioInterface & pinocchioInterface,
                                          double                     robotMass,
                                          const Eigen::Vector3d &    gravity );

    /**
     * Compute the state at the end of one interval with second-order Runge-Kutta (Heun).
     *
     * pseudo-code:
     *     k_1 = f( t, x, u )
     *     k_2 = f( t + dt, x + dt * k_1, u )        (input held constant over the interval)
     *
     *     F_k( x, u ) = x + dt/2 * ( k_1 + k_2 )
     *
     * @param state                  x_k, shape (24,).
     * @param firstStageDerivative   k_1, shape (24,).
     * @param secondStageDerivative  k_2, shape (24,).
     * @param timeStep               s, dt_k.
     * @return                       F_k( x_k, u_k ), shape (24,).
     */
    Eigen::VectorXd computeRungeKutta2Step( const Eigen::VectorXd & state,
                                            const Eigen::VectorXd & firstStageDerivative,
                                            const Eigen::VectorXd & secondStageDerivative,
                                            double                  timeStep );

    /**
     * Compute the multiple-shooting defect of one interval (zero at a solution).
     *
     * pseudo-code:
     *     r_k = x_(k+1) - F_k( x_k, u_k )
     *
     * @param nextState       x_(k+1), the next node, shape (24,).
     * @param simulatedState  F_k( x_k, u_k ), shape (24,).
     * @return                r_k, shape (24,).
     */
    Eigen::VectorXd computeShootingDefect( const Eigen::VectorXd & nextState,
                                           const Eigen::VectorXd & simulatedState );


}  // namespace terrain_aware_legged_mpc
