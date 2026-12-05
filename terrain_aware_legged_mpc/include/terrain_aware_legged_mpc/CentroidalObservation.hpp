/**
 * @file CentroidalObservation.hpp
 * @brief Declarations of the MPC observation: the estimated rigid-body state converted to the
 *        centroidal state, assembled with the time, measured contact mode and last input.
 */

#pragma once

#include <Eigen/Dense>

#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{


    /**
     * Estimated rigid-body state from state estimation, in the OCS2 order:
     * ( theta_b (3), p_b (3), q_j (12), omega_W (3), pdot_b (3), qdot_j (12) ).
     */
    using RigidBodyState = Eigen::Matrix<double, 36, 1>;


    // 1. Convert coordinates

    /**
     * Get the generalized configuration from the rigid-body state.
     *
     * pseudo-code:
     *     q = [ p_b (3), theta_b (3), q_j (12) ]        (position before orientation, as Pinocchio expects)
     *
     * @param rigidBodyState  Estimated rigid-body state, OCS2 order.
     * @return                q, shape (18,).
     */
    Eigen::VectorXd getGeneralizedConfiguration( const RigidBodyState & rigidBodyState );

    /**
     * Compute the ZYX Euler-angle rates from the angular velocity in odom.
     *
     * pseudo-code:
     *     T^-1( theta_b ) = [ c_psi*s_theta/c_theta   s_psi*s_theta/c_theta   1 ]
     *                       [ -s_psi                  c_psi                   0 ]
     *                       [ c_psi/c_theta           s_psi/c_theta           0 ]
     *
     *     thetadot_b = T^-1( theta_b ) * omega_W        (singular at c_theta = 0)
     *
     * @param baseOrientation  rad, theta_b = ( yaw, pitch, roll ).
     * @param angularVelocity  rad/s, omega_W, odom.
     * @return                 rad/s, thetadot_b.
     */
    Eigen::Vector3d computeEulerAngleRates( const Eigen::Vector3d & baseOrientation,
                                            const Eigen::Vector3d & angularVelocity );

    /**
     * Build the generalized velocity from the rigid-body state.
     *
     * pseudo-code:
     *     thetadot_b = computeEulerAngleRates( theta_b, omega_W )
     *
     *     v = [ pdot_b (3), thetadot_b (3), qdot_j (12) ]
     *
     * @param rigidBodyState  Estimated rigid-body state, OCS2 order.
     * @return                v, shape (18,), Euler-angle rates in the base block.
     */
    Eigen::VectorXd buildGeneralizedVelocity( const RigidBodyState & rigidBodyState );


    // 2. Compute centroidal momentum

    /**
     * Compute the centroidal momentum matrix at a configuration.
     *
     * pseudo-code:
     *     A_G( q ) = pinocchio::computeCentroidalMap( model, data, q )        (6 x 18)
     *
     * @param pinocchioInterface        The robot model.
     * @param generalizedConfiguration  q, shape (18,).
     * @return                          A_G, shape (6, 18).
     */
    Eigen::MatrixXd computeCentroidalMomentumMatrix( ocs2::PinocchioInterface & pinocchioInterface,
                                                     const Eigen::VectorXd &    generalizedConfiguration );

    /**
     * Compute the centroidal momentum.
     *
     * pseudo-code:
     *     h_G = A_G( q ) * v = A_b * qdot_b + A_j * qdot_j
     *
     * @param centroidalMomentumMatrix  A_G, shape (6, 18).
     * @param generalizedVelocity       v, shape (18,).
     * @return                          h_G = ( l_G, k_G ), shape (6,): linear (N s), angular (N m s).
     */
    Eigen::Matrix<double, 6, 1> computeCentroidalMomentum( const Eigen::MatrixXd & centroidalMomentumMatrix,
                                                           const Eigen::VectorXd & generalizedVelocity );


    // 3. Normalize state

    /**
     * Compute the normalized centroidal momentum.
     *
     * pseudo-code:
     *     h_G / m
     *
     * @param centroidalMomentum  h_G, shape (6,).
     * @param robotMass           kg, m.
     * @return                    h_G / m, shape (6,): linear (m/s), angular (m^2/s).
     */
    Eigen::Matrix<double, 6, 1> computeNormalizedMomentum( const Eigen::Matrix<double, 6, 1> & centroidalMomentum,
                                                           double                              robotMass );

    /**
     * Compute the unwrapped yaw, continuous with the previous observation.
     *
     * pseudo-code:
     *     psi_k = psi_(k-1) + wrap_(-pi, pi]( psi_measured - psi_(k-1) )
     *
     * @param measuredYaw  rad, psi_measured, in ( -pi, pi ].
     * @param previousYaw  rad, psi_(k-1), the yaw of the previous observation.
     * @return             rad, psi_k.
     */
    double computeUnwrappedYaw( double measuredYaw, double previousYaw );

    /**
     * Get the estimated centroidal state as one stacked vector.
     *
     * pseudo-code:
     *     x_est = [ h_G/m (6), p_b (3), theta_b (3), q_j (12) ]
     *
     * @param normalizedMomentum  h_G/m, shape (6,), linear then angular.
     * @param basePosition        m, p_b, odom.
     * @param baseOrientation     rad, theta_b = ( yaw, pitch, roll ), yaw unwrapped.
     * @param jointPositions      rad, q_j, order FL, FR, RL, RR.
     * @return                    x_est, shape (24,).
     */
    Eigen::VectorXd getCentroidalState( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                        const Eigen::Vector3d &              basePosition,
                                        const Eigen::Vector3d &              baseOrientation,
                                        const Eigen::Matrix<double, 12, 1> & jointPositions );

    /**
     * Build the estimated centroidal state from the rigid-body state.
     *
     * pseudo-code:
     *     q       = getGeneralizedConfiguration( s )
     *     v       = buildGeneralizedVelocity( s )
     *     A_G     = computeCentroidalMomentumMatrix( model, q )
     *     h_G     = computeCentroidalMomentum( A_G, v )
     *     h_G / m = computeNormalizedMomentum( h_G, m )
     *     psi     = computeUnwrappedYaw( psi_measured, psi_previous )
     *
     *     x_est   = getCentroidalState( h_G/m, p_b, ( psi, theta, phi ), q_j )
     *
     * equivalent library call: ocs2::CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel( s ),
     * followed by the yaw unwrapping
     *
     * @param rigidBodyState      Estimated rigid-body state, OCS2 order.
     * @param previousYaw         rad, yaw of the previous observation.
     * @param pinocchioInterface  The robot model.
     * @param robotMass           kg, m.
     * @return                    x_est, shape (24,).
     */
    Eigen::VectorXd buildEstimatedCentroidalState( const RigidBodyState &     rigidBodyState,
                                                   double                     previousYaw,
                                                   ocs2::PinocchioInterface & pinocchioInterface,
                                                   double                     robotMass );


    // 4. Assemble observation

    /**
     * Build the MPC observation for one solve.
     *
     * pseudo-code:
     *     mode = computeContactMode( measured contact flags )        (measured, not planned)
     *
     *     observation.time  = t
     *     observation.state = x_est
     *     observation.input = u_last        (last evaluated policy input; nominal input before the first policy)
     *     observation.mode  = mode
     *
     * @param time                  s, t, the stamp of the estimate.
     * @param estimatedState        x_est, shape (24,).
     * @param measuredContactFlags  Measured contact flags, order FL, FR, RL, RR.
     * @param lastInput             u_last, shape (24,).
     * @return                      ocs2::SystemObservation.
     */
    ocs2::SystemObservation buildSystemObservation( double                  time,
                                                    const Eigen::VectorXd & estimatedState,
                                                    const ContactFlags &    measuredContactFlags,
                                                    const Eigen::VectorXd & lastInput );


}  // namespace terrain_aware_legged_mpc
