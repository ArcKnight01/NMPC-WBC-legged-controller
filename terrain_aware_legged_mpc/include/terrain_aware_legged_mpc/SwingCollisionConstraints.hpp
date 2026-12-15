/**
 * @file SwingCollisionConstraints.hpp
 * @brief Declarations of the swing-leg collision avoidance of the MPC against a signed distance field
 *        (swing_collision_avoidance, Grandia et al. 2023, Sec. IV-D): trilinear distance, sphere values, swing phase.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <cstddef>
#include <optional>

#include <Eigen/Dense>

#include <ocs2_core/reference/ModeSchedule.h>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{


    // 1. Signed distance field collision avoidance (swing_collision_avoidance, Grandia et al. Sec. IV-D)

    /**
     * Interpolate the signed distance at a point, trilinearly.
     *
     * pseudo-code:
     *     xi = ( c - g_0 ) / Delta;   none unless 0 <= xi_k <= size_k - 1 for k = x, y, z
     *     ( a, b, c ) = min( floor( xi ), size - 2 ),   ( alpha, beta, gamma ) = xi - ( a, b, c )
     *     d = sum over ( i, k, v ) in { 0, 1 }^3 of w_i( alpha ) w_k( beta ) w_v( gamma ) d_{a+i, b+k, c+v},
     *         w_0( s ) = 1 - s,  w_1( s ) = s        (eq:perceptive-sdf-trilinear)
     *
     * @param field  The SDF; valid when Delta is finite and positive, every axis has at least two samples and
     *               values holds size_x * size_y * size_z samples.
     * @param point  m, c, W.
     * @return       m, d( c ); none for an invalid field or a point outside the grid (unknown is not clear).
     */
    std::optional<double> computeSignedDistance( const SignedDistanceField & field,
                                                 const Eigen::Vector3d &     point );

    /**
     * Compute the gradient of the trilinearly interpolated signed distance at a point.
     *
     * pseudo-code:
     *     xi, ( a, b, c ), ( alpha, beta, gamma ) as in computeSignedDistance;  none outside the grid
     *     grad d = ( 1 / Delta ) sum over ( i, k, v ) of d_{a+i, b+k, c+v}
     *              ( w'_i w_k w_v,  w_i w'_k w_v,  w_i w_k w'_v ),   w'_0 = -1,  w'_1 = 1        (eq:perceptive-sdf-trilinear-gradient)
     *
     * @param field  The SDF, validated as in computeSignedDistance.
     * @param point  m, c, W.
     * @return       grad d( c ), dimensionless, W; none for an invalid field or a point outside the grid.
     */
    std::optional<Eigen::Vector3d> computeSignedDistanceGradient( const SignedDistanceField & field,
                                                                  const Eigen::Vector3d &     point );

    /**
     * Compute the collision constraint value of one sphere (feasible when >= 0).
     *
     * pseudo-code:
     *     h_l = d( c_l ) - r_l - m_clr        (eq:perceptive-link-sdf-clearance)
     *
     * @param signedDistance  m, d( c_l ).
     * @param sphereRadius    m, r_l.
     * @param clearance       m, m_clr.
     * @return                m, h_l.
     */
    double computeSphereCollisionValue( double signedDistance,
                                        double sphereRadius,
                                        double clearance );

    /**
     * Compute the state Jacobian of the collision constraint of one sphere (Gauss-Newton).
     *
     * pseudo-code:
     *     dh_l/dx = grad d( c_l )^T J_l( x )        (eq:perceptive-sdf-clearance-jacobian)
     *
     * @param distanceGradient        grad d( c_l ), dimensionless, W.
     * @param spherePositionJacobian  J_l = dc_l/dx, W, shape (3, n_x).
     * @return                        dh_l/dx, shape (1, n_x).
     */
    Eigen::RowVectorXd computeSphereCollisionJacobian( const Eigen::Vector3d & distanceGradient,
                                                       const Eigen::MatrixXd & spherePositionJacobian );

    /**
     * Compute the swing phase of a leg at a time, which activates the swing collision constraint.
     *
     * pseudo-code:
     *     none if leg is planned in stance at t
     *     t_lo, t_td = the mode-schedule switches around t where leg changes to swing and back to stance
     *     none if either switch is outside the schedule
     *     s = ( t - t_lo ) / ( t_td - t_lo )        (contract:mpc-swing-clearance, interior of the swing)
     *
     * @param modeSchedule  Planned mode schedule.
     * @param leg           Leg index, FL, FR, RL, RR.
     * @param time          s, t.
     * @return              Swing phase s in [ 0, 1 ], dimensionless; none when the leg is in stance at t or its
     *                      lift-off or touchdown lies outside the schedule.
     */
    std::optional<double> computeSwingPhase( const ocs2::ModeSchedule & modeSchedule,
                                             std::size_t                leg,
                                             double                     time );


}  // namespace terrain_aware_legged_mpc
