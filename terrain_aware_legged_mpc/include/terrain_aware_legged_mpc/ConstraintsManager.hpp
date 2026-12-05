/**
 * @file ConstraintsManager.hpp
 * @brief Declarations of the MPC contact constraints: terrain contact frame, friction cone value,
 *        stance and swing equalities, and the terrain-aware foothold and clearance terms.
 */

#pragma once

#include <array>
#include <cstddef>

#include <Eigen/Dense>

#include <ocs2_core/reference/ModeSchedule.h>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


// get surface normal 
// get friction coefficient
// 
// calculate friction cone constraints



namespace terrain_aware_legged_mpc{


    /** Fixed parameters of the contact constraints. */
    struct ConstraintParameters{
        double frictionCoefficient;    // mu, configured, not measured (0.3 on the Go2)
        double coneRegularization;     // N^2, epsilon^2, keeps the cone differentiable at zero force (25)
    };


    // 1. Contact selection

    /**
     * Determine whether a foot is planned in stance at a time, which selects its active constraints.
     *
     * pseudo-code:
     *     c = computeContactFlags( modeSchedule.modeAtTime( t ) )
     *
     *     return c[ footIndex ] == 1
     *
     * @param modeSchedule  Planned mode schedule, from the reference manager.
     * @param footIndex     Foot index, order FL, FR, RL, RR.
     * @param time          s, t.
     * @return              True in stance (friction cone, zero velocity), false in swing (zero force, normal velocity).
     */
    bool isFootInStance( const ocs2::ModeSchedule & modeSchedule, std::size_t footIndex, double time );


    // 2. Terrain contact geometry

    /**
     * Get the planned surface normal under a foot.
     *
     * pseudo-code:
     *     n_i = foothold_i.normal        (unit, odom; from terrain processing via the foothold planner)
     *
     * @param foothold  Planned foothold of the foot.
     * @return          Unit surface normal n_i, odom.
     */
    Eigen::Vector3d getSurfaceNormal( const Foothold & foothold );

    /**
     * Get the friction coefficient used by the friction cone.
     *
     * pseudo-code:
     *     mu = configured friction coefficient
     *
     * @param parameters  Constraint parameters.
     * @return            mu, dimensionless.
     */
    double getFrictionCoefficient( const ConstraintParameters & parameters );

    /**
     * Compute the first tangent of the contact frame by projecting a reference axis onto the surface.
     *
     * pseudo-code:
     *     a_t = a - ( a^T n ) n
     *     t_1 = a_t / || a_t ||
     *
     * @param referenceAxis  Reference axis a, odom (for example the robot heading).
     * @param normal         Unit surface normal n, odom.
     * @return               Unit first tangent t_1, odom.
     */
    Eigen::Vector3d computeFirstTangent( const Eigen::Vector3d & referenceAxis,
                                         const Eigen::Vector3d & normal );

    /**
     * Compute the second tangent of the contact frame.
     *
     * pseudo-code:
     *     t_2 = n x t_1
     *
     * @param normal        Unit surface normal n, odom.
     * @param firstTangent  Unit first tangent t_1, odom.
     * @return              Unit second tangent t_2, odom.
     */
    Eigen::Vector3d computeSecondTangent( const Eigen::Vector3d & normal,
                                          const Eigen::Vector3d & firstTangent );

    /**
     * Build the contact frame of one foot from its surface normal.
     *
     * pseudo-code:
     *     t_1 = computeFirstTangent( a, n )
     *     t_2 = computeSecondTangent( n, t_1 )
     *
     *     R_WC = [ t_1  t_2  n ]
     *
     * @param referenceAxis  Reference axis a, odom.
     * @param normal         Unit surface normal n, odom.
     * @return               R_WC, shape (3, 3), columns t_1, t_2, n.
     */
    Eigen::Matrix3d buildContactFrame( const Eigen::Vector3d & referenceAxis,
                                       const Eigen::Vector3d & normal );


    // 3. Friction cone (stance)

    /**
     * Compute a contact force expressed in the contact frame.
     *
     * pseudo-code:
     *     f_C = R_WC^T * f_W
     *
     * @param contactFrame  R_WC, shape (3, 3).
     * @param force         N, contact force f_W in odom.
     * @return              N, contact force f_C = ( f_t1, f_t2, f_n ) in the contact frame.
     */
    Eigen::Vector3d computeContactFrameForce( const Eigen::Matrix3d & contactFrame,
                                              const Eigen::Vector3d & force );

    /**
     * Compute the smoothed friction cone value of one stance foot (feasible when h >= 0).
     *
     * pseudo-code:
     *     h_i = mu * f_C,z - sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )
     *
     * @param contactFrameForce    N, f_C in the contact frame.
     * @param frictionCoefficient  mu.
     * @param coneRegularization   N^2, epsilon^2.
     * @return                     N, h_i.
     */
    double computeFrictionConeValue( const Eigen::Vector3d & contactFrameForce,
                                     double                  frictionCoefficient,
                                     double                  coneRegularization );


    // 4. Contact equalities

    /**
     * Compute the zero-force residual of one swing foot.
     *
     * pseudo-code:
     *     r_i = f_i        (required: r_i = 0 when c_i = 0)
     *
     * @param force  N, contact force f_i in odom.
     * @return       N, residual, shape (3,).
     */
    Eigen::Vector3d computeZeroForceResidual( const Eigen::Vector3d & force );

    /**
     * Compute the zero-velocity residual of one stance foot.
     *
     * pseudo-code:
     *     r_i = J_i( q ) * qdot        (required: r_i = 0 when c_i = 1)
     *
     * @param footJacobian         Translational Jacobian J_i, shape (3, 18), odom.
     * @param generalizedVelocity  qdot, shape (18,): base then joints.
     * @return                     m/s, foot velocity residual, shape (3,).
     */
    Eigen::Vector3d computeZeroVelocityResidual( const Eigen::MatrixXd & footJacobian,
                                                 const Eigen::VectorXd & generalizedVelocity );

    /**
     * Compute the normal-velocity tracking residual of one swing foot.
     *
     * pseudo-code:
     *     r_i = n^T v_i - n^T v_i_ref( t )        (required: r_i = 0 when c_i = 0; running code: n = z)
     *
     * @param footVelocity           m/s, foot velocity v_i, odom.
     * @param referenceFootVelocity  m/s, swing-curve velocity v_i_ref( t ), odom.
     * @param normal                 Unit surface normal n, odom.
     * @return                       m/s, residual.
     */
    double computeNormalVelocityResidual( const Eigen::Vector3d & footVelocity,
                                          const Eigen::Vector3d & referenceFootVelocity,
                                          const Eigen::Vector3d & normal );


    // 5. Terrain-aware additions (tentative)

    /**
     * Compute the touchdown residual of one foot at its planned foothold.
     *
     * pseudo-code:
     *     r_i = FK_i( q( t_td,i ) ) - p_td,i        (required: r_i = 0 at touchdown)
     *
     * @param footPosition      m, foot position FK_i( q ) at the touchdown time, odom.
     * @param footholdPosition  m, planned foothold p_td,i, odom.
     * @return                  m, residual, shape (3,).
     */
    Eigen::Vector3d computeTouchdownResidual( const Eigen::Vector3d & footPosition,
                                              const Eigen::Vector3d & footholdPosition );

    /**
     * Compute the swing clearance value of one foot above the terrain (feasible when >= 0).
     *
     * pseudo-code:
     *     h_i = p_i,z - h_terrain( p_i,xy ) - d_i( t )
     *
     * @param footPosition    m, foot position p_i, odom.
     * @param terrainHeight   m, terrain height h_terrain( p_i,xy ) under the foot, odom.
     * @param clearance       m, required clearance d_i( t ).
     * @return                m, clearance margin.
     */
    double computeSwingClearanceValue( const Eigen::Vector3d & footPosition,
                                       double                  terrainHeight,
                                       double                  clearance );


}  // namespace terrain_aware_legged_mpc
