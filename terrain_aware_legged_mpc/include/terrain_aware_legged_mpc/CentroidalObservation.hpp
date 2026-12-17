/**
 * @file CentroidalObservation.hpp
 * @brief Declarations of the MPC observation: the estimated rigid-body state converted to the
 *        centroidal state, assembled with the time, measured contact mode and last input.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <Eigen/Dense>

#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{


    /**
     * Estimated rigid-body state from state estimation, in the OCS2 order:
     * ( theta_b (3, rad, ZYX yaw-pitch-roll), p_b (3, m, W), q_j (12, rad), omega_W (3, rad/s, W), pdot_b (3, m/s, W),
     * qdot_j (12, rad/s) ). Joints in the order FL, FR, RL, RR (hip, thigh, calf).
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
    Eigen::VectorXd getGeneralizedConfigurationFromRigidBodyState( const RigidBodyState & rigidBodyState );

    /**
     * Compute the ZYX Euler-angle rates from the angular velocity in W.
     *
     * pseudo-code:
     *     T^-1( theta_b ) = [ c_psi*s_theta/c_theta   s_psi*s_theta/c_theta   1 ]
     *                       [ -s_psi                  c_psi                   0 ]
     *                       [ c_psi/c_theta           s_psi/c_theta           0 ]
     *
     *     thetadot_b = T^-1( theta_b ) * omega_W        (singular at c_theta = 0)
     *
     * @param baseOrientation  rad, theta_b = ( yaw, pitch, roll ).
     * @param angularVelocity  rad/s, omega_W, W.
     * @return                 rad/s, thetadot_b.
     */
    Eigen::Vector3d computeZyxEulerRatesFromWorldAngularVelocity( const Eigen::Vector3d & baseOrientation,
                                            const Eigen::Vector3d & angularVelocity );

    /**
     * Build the generalized velocity from the rigid-body state.
     *
     * pseudo-code:
     *     thetadot_b = computeZyxEulerRatesFromWorldAngularVelocity( theta_b, omega_W )
     *
     *     v = [ pdot_b (3), thetadot_b (3), qdot_j (12) ]
     *
     * @param rigidBodyState  Estimated rigid-body state, OCS2 order.
     * @return                v, shape (18,), Euler-angle rates in the base block.
     */
    Eigen::VectorXd buildGeneralizedVelocityFromRigidBodyState( const RigidBodyState & rigidBodyState );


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
     * Compute the angle equivalent to a given angle (modulo 2*pi) that is closest to a reference angle.
     *
     * pseudo-code:
     *     alpha_unwrapped = alpha_ref + wrap_(-pi, pi]( alpha - alpha_ref )
     *
     *     wrap_(-pi, pi]( a ) = a - 2*pi * ceil( ( a - pi ) / ( 2*pi ) )
     *
     * General form of computeUnwrappedYaw, for any angle and reference. Kept in this package until its
     * shared placement across packages is decided.
     *
     * @param angle           rad, alpha, any value.
     * @param referenceAngle  rad, alpha_ref, the angle the result must be closest to.
     * @return                rad, alpha + 2*pi*n for the integer n that puts it in ( alpha_ref - pi, alpha_ref + pi ].
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; live code calls computeUnwrappedYaw. See CODE_REVIEW.md" )]]
    double computeUnwrappedAngle( double angle, double referenceAngle ); //MARK: move to a utilities file

    /**
     * Get the estimated centroidal state as one stacked vector.
     *
     * pseudo-code:
     *     x_est = [ h_G/m (6), p_b (3), theta_b (3), q_j (12) ]
     *
     * @param normalizedMomentum  h_G/m, shape (6,), linear then angular.
     * @param basePosition        m, p_b, W.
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
     *     q       = getGeneralizedConfigurationFromRigidBodyState( s )
     *     v       = buildGeneralizedVelocityFromRigidBodyState( s )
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
    Eigen::VectorXd buildCentroidalState( const RigidBodyState &     rigidBodyState,
                                                   double                     previousYaw,
                                                   ocs2::PinocchioInterface & pinocchioInterface,
                                                   double                     robotMass );

    /**
     * Convert the rigid-body state to the centroidal state with OCS2 (the library path beside the explicit
     * math of buildCentroidalState). Pure conversion: no yaw unwrapping and no observation assembly.
     *
     * pseudo-code:
     *     x = rbdConversions.computeCentroidalStateFromRbdModel( s )
     *         q = [ p_b, theta_b, q_j ],  v = [ pdot_b, T^-1( theta_b ) * omega_W, qdot_j ]
     *         x = [ A_G( q ) * v / m, q ]
     *
     * Compare it with buildCentroidalState on identical inputs (test/TestCentroidalObservation.cpp); do not
     * run both in the control loop. With centroidalModelType 1 (single rigid body) OCS2 replaces A_G( q ) by
     * its nominal-inertia approximation, so the two paths agree only for the full centroidal model (type 0).
     *
     * @param rigidBodyState  Estimated rigid-body state, OCS2 order.
     * @param rbdConversions  OCS2 converter built from the same robot model and centroidal model info.
     * @return                x, shape (24,), yaw as measured (not unwrapped).
     */
    Eigen::VectorXd convertRigidBodyStateToCentroidalState( const RigidBodyState &                rigidBodyState,
                                                            ocs2::CentroidalModelRbdConversions & rbdConversions );


    // 4. Assemble observation

    /**
     * Build the MPC observation for one solve.
     *
     * pseudo-code:
     *     mode = computeContactModeFromFlags( measured contact flags )        (measured, not planned)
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
    ocs2::SystemObservation buildOcs2SystemObservation( double                  time,
                                                    const Eigen::VectorXd & estimatedState,
                                                    const ContactFlags &    measuredContactFlags,
                                                    const Eigen::VectorXd & lastInput );


}  // namespace terrain_aware_legged_mpc
