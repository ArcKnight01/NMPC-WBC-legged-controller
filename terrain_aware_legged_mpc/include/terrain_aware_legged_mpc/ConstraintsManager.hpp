/**
 * @file ConstraintsManager.hpp
 * @brief Declarations of the MPC contact constraints: terrain contact frame, friction cone value,
 *        stance and swing equalities, and the terrain-aware touchdown and clearance terms. The convex foothold
 *        region is in FootholdRegionConstraints.hpp and the swing collision in SwingCollisionConstraints.hpp.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Dense>

#include <ocs2_core/reference/ModeSchedule.h>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{

    // TODO: Possibly move friction cone constraint functions to their own file FrictionConeConstraints.cpp/hpp, for organization purposes

    /** Fixed parameters of the contact constraints. */
    struct ConstraintParameters{

        /// Friction coefficient mu, 1; configured, not measured (0.3 on the Go2).
        double frictionCoefficient;

        /// Cone regularization epsilon^2, N^2; keeps the cone differentiable at zero force (25).
        double coneRegularization;
    };


    // 1. Contact selection

    /**
     * Determine whether a foot is planned in stance at a time, which selects its active constraints.
     *
     * pseudo-code:
     *     c = computeContactFlagsFromMode( modeSchedule.modeAtTime( t ) )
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
     *     n_i = foothold_i.normal        (unit, W; from terrain processing via the foothold planner)
     *
     * @param foothold  Planned foothold of the foot.
     * @return          Unit surface normal n_i, W.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): no caller; read foothold.normal. See CODE_REVIEW.md" )]]
    Eigen::Vector3d getSurfaceNormal( const Foothold & foothold ); // MARK: Review this.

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
     * Undefined when a is parallel to n (a_t = 0); the live friction cone passes a = x axis of W, so only a
     * surface normal along x of W would trigger it.
     *
     * @param referenceAxis  Reference axis a, W (the friction cone passes the x axis of W).
     * @param normal         Unit surface normal n, W.
     * @return               Unit first tangent t_1, W.
     */
    Eigen::Vector3d computeFirstContactFrameTangent( const Eigen::Vector3d & referenceAxis,
                                         const Eigen::Vector3d & normal );

    /**
     * Compute the second tangent of the contact frame.
     *
     * pseudo-code:
     *     t_2 = n x t_1
     *
     * @param normal        Unit surface normal n, W.
     * @param firstTangent  Unit first tangent t_1, W.
     * @return              Unit second tangent t_2, W.
     */
    Eigen::Vector3d computeSecondContactFrameTangent( const Eigen::Vector3d & normal,
                                          const Eigen::Vector3d & firstTangent );

    /**
     * Build the contact frame of one foot from its surface normal.
     *
     * pseudo-code:
     *     t_1 = computeFirstContactFrameTangent( a, n )
     *     t_2 = computeSecondContactFrameTangent( n, t_1 )
     *
     *     R_WC = [ t_1  t_2  n ]
     *
     * @param referenceAxis  Reference axis a, W.
     * @param normal         Unit surface normal n, W.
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
     * @param force         N, contact force f_W in W.
     * @return              N, contact force f_C = ( f_t1, f_t2, f_n ) in the contact frame.
     */
    Eigen::Vector3d expressContactForceInContactFrame( const Eigen::Matrix3d & contactFrame,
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

    /**
     * Compute the gradient of the smoothed friction cone value with respect to the contact-frame force.
     *
     * pseudo-code:
     *     s       = sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )
     *     dh/df_C = [ -f_C,x / s,  -f_C,y / s,  mu ]
     *
     * @param contactFrameForce    N, f_C in the contact frame.
     * @param frictionCoefficient  mu.
     * @param coneRegularization   N^2, epsilon^2.
     * @return                     dh/df_C, dimensionless, shape (3,).
     */
    Eigen::Vector3d computeFrictionConeGradient( const Eigen::Vector3d & contactFrameForce,
                                                 double                  frictionCoefficient,
                                                 double                  coneRegularization );

    /**
     * Compute the Hessian of the smoothed friction cone value with respect to the contact-frame force (the curvature
     * OCS2's FrictionConeConstraint gives its relaxed-barrier penalty; it damps tangential "internal" forces).
     *
     * pseudo-code:
     *     s          = sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )
     *     d2h/df_C2  = -( 1 / s ) [ I_2 - f_t f_t^T / s^2   0 ]        f_t = ( f_C,x, f_C,y )
     *                             [ 0                       0 ]
     *
     * @param contactFrameForce   N, f_C in the contact frame.
     * @param coneRegularization  N^2, epsilon^2.
     * @return                    d2h/df_C2, 1/N, shape (3, 3).
     */
    Eigen::Matrix3d computeFrictionConeHessian( const Eigen::Vector3d & contactFrameForce,
                                                double                  coneRegularization );


    // 4. Contact equalities

    /**
     * Compute the zero-force residual of one swing foot.
     *
     * pseudo-code:
     *     r_i = f_i        (required: r_i = 0 when c_i = 0)
     *
     * @param force  N, contact force f_i in W.
     * @return       N, residual, shape (3,).
     */
    Eigen::Vector3d computeZeroForceResidual( const Eigen::Vector3d & force );

    /**
     * Compute the zero-velocity residual of one stance foot.
     *
     * pseudo-code:
     *     r_i = J_i( q ) * qdot        (required: r_i = 0 when c_i = 1)
     *
     * @param footJacobian         Translational Jacobian J_i, shape (3, 18), W.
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
     * @param footVelocity           m/s, foot velocity v_i, W.
     * @param referenceFootVelocity  m/s, swing-curve velocity v_i_ref( t ), W.
     * @param normal                 Unit surface normal n, W.
     * @return                       m/s, residual.
     */
    double computeNormalVelocityResidual( const Eigen::Vector3d & footVelocity,
                                          const Eigen::Vector3d & referenceFootVelocity,
                                          const Eigen::Vector3d & normal );


    // 5. Terrain-aware additions (touchdown residual unwired; clearance value used by TerrainClearanceConstraint)

    /**
     * Compute the touchdown residual of one foot at its planned foothold.
     *
     * pseudo-code:
     *     r_i = FK_i( q( t_td,i ) ) - p_td,i        (required: r_i = 0 at touchdown)
     *
     * The foot position comes from the candidate base pose and joint angles of the state evaluated at the
     * touchdown time, through computeFootPositions (PredictionModel.hpp) or, inside OCS2, the foot kinematics of
     * buildFootKinematics (OptimalControlProblem.hpp). This residual consumes that position; it does not do FK again.
     *
     * @param footPosition      m, foot position FK_i( q ) at the touchdown time, W.
     * @param footholdPosition  m, planned foothold p_td,i, W.
     * @return                  m, residual, shape (3,).
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; the live problem uses TouchdownPositionCost. See CODE_REVIEW.md" )]]
    Eigen::Vector3d computeTouchdownResidual( const Eigen::Vector3d & footPosition,
                                              const Eigen::Vector3d & footholdPosition );

    /**
     * Compute the swing clearance value of one foot above the terrain (feasible when >= 0).
     *
     * pseudo-code:
     *     h_i = p_i,z - h_terrain( p_i,xy ) - d_i( t )
     *
     * TerrainClearanceConstraint (OptimalControlProblem.cpp) passes the foot-sphere centre as p_i, the terrain
     * plane height under it, and a constant d (the foot sphere radius), so h_i >= 0 keeps the sphere above the plane.
     *
     * @param footPosition    m, foot position p_i (foot-sphere centre), W.
     * @param terrainHeight   m, terrain height h_terrain( p_i,xy ) under the foot, W.
     * @param clearance       m, required clearance d_i( t ) (constant in the live constraint).
     * @return                m, clearance margin.
     */
    double computeSwingClearanceValue( const Eigen::Vector3d & footPosition,
                                       double                  terrainHeight,
                                       double                  clearance );


}  // namespace terrain_aware_legged_mpc
