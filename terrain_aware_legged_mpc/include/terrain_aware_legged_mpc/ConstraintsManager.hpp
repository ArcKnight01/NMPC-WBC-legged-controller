/**
 * @file ConstraintsManager.hpp
 * @brief Declarations of the MPC contact constraints: terrain contact frame, friction cone value,
 *        stance and swing equalities, and the terrain-aware foothold and clearance terms.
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
     * @param referenceAxis  Reference axis a, W (for example the robot heading).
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


    // 5. Terrain-aware additions (tentative)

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
    Eigen::Vector3d computeTouchdownResidual( const Eigen::Vector3d & footPosition,
                                              const Eigen::Vector3d & footholdPosition );

    /**
     * Compute the swing clearance value of one foot above the terrain (feasible when >= 0).
     *
     * pseudo-code:
     *     h_i = p_i,z - h_terrain( p_i,xy ) - d_i( t )
     *
     * @param footPosition    m, foot position p_i, W.
     * @param terrainHeight   m, terrain height h_terrain( p_i,xy ) under the foot, W.
     * @param clearance       m, required clearance d_i( t ).
     * @return                m, clearance margin.
     */
    double computeSwingClearanceValue( const Eigen::Vector3d & footPosition,
                                       double                  terrainHeight,
                                       double                  clearance );


    // 6. Convex foothold regions (foothold_mode convex_region, Grandia et al. Sec. IV-C)

    /**
     * Express a world point in the plane chart of a foothold region.
     *
     * pseudo-code:
     *     u = U^T ( p - o )        (eq:perceptive-plane-chart with r_n = 0)
     *
     * @param point         m, p, W.
     * @param origin        m, o, W, the plane origin.
     * @param tangentBasis  U = [ t_1  t_2 ], W.
     * @return              m, u, chart coordinates.
     */
    Eigen::Vector2d computePlaneChartCoordinates( const Eigen::Vector3d &             point,
                                                  const Eigen::Vector3d &             origin,
                                                  const Eigen::Matrix<double, 3, 2> & tangentBasis );

    /**
     * Compute the outward unit normal of one edge of a counter-clockwise polygon in the chart.
     *
     * pseudo-code:
     *     delta = u_{j+1} - u_j
     *     a_j   = ( delta_2, -delta_1 ) / || delta ||        (eq:perceptive-polygon-edge-normal)
     *
     * @param vertex      m, u_j, chart.
     * @param nextVertex  m, u_{j+1}, chart.
     * @return            a_j, unit, chart.
     */
    Eigen::Vector2d computePolygonEdgeNormal( const Eigen::Vector2d & vertex,
                                              const Eigen::Vector2d & nextVertex );

    /**
     * Build the convex support region of one foothold from the planner's world-frame polygon.
     *
     * pseudo-code:
     *     none if N < 3
     *     t_1 = computeFirstContactFrameTangent( e_x, n ),  t_2 = computeSecondContactFrameTangent( n, t_1 ),  U = [ t_1  t_2 ]
     *     for j = 1, ..., N:  u_j = computePlaneChartCoordinates( v_j, o, U )
     *     for j = 1, ..., N:  none if u_{j+1} = u_j;  a_j = computePolygonEdgeNormal( u_j, u_{j+1} )        (j + 1 modulo N)
     *     return { o, U, u, a }
     *
     * The planner must send the vertices counter-clockwise about n and convex (the region is its own set, not
     * checked here; a robust pass would reject a polygon whose consecutive edge cross products are not all positive).
     *
     * @param polygonVertices  m, v_j, W, counter-clockwise about n.
     * @param origin           m, o, W, the planned foothold.
     * @param normal           Unit upward normal n, W, not parallel to e_x.
     * @return                 The region, or none (fewer than three vertices, or a zero-length edge).
     */
    std::optional<FootholdRegion> buildFootholdRegion( const std::vector<Eigen::Vector3d> & polygonVertices,
                                                       const Eigen::Vector3d &              origin,
                                                       const Eigen::Vector3d &              normal );

    /**
     * Compute the foot-placement constraint values of one foot in its region (feasible when every entry >= 0).
     *
     * pseudo-code:
     *     h_j = -( a_j^T ( u - u_j ) + r_patch + m_edge ),   j = 1, ..., N        (eq:perceptive-region-constraint-value)
     *
     * @param chartPosition    m, u = U^T ( FK_i( x ) - o ), chart.
     * @param region           The convex region.
     * @param footprintRadius  m, r_patch.
     * @param edgeMargin       m, m_edge.
     * @return                 m, h, shape (N,).
     */
    Eigen::VectorXd computeRegionConstraintValues( const Eigen::Vector2d & chartPosition,
                                                   const FootholdRegion &  region,
                                                   double                  footprintRadius,
                                                   double                  edgeMargin );

    /**
     * Compute the state Jacobian of the foot-placement constraint values.
     *
     * pseudo-code:
     *     A = [ a_1 ... a_N ]^T
     *     dh/dx = -A U^T J_i( x )        (eq:perceptive-region-constraint-jacobian)
     *
     * @param region                The convex region.
     * @param footPositionJacobian  J_i = dFK_i/dx, shape (3, n_x).
     * @return                      dh/dx, shape (N, n_x).
     */
    Eigen::MatrixXd computeRegionConstraintJacobian( const FootholdRegion &  region,
                                                     const Eigen::MatrixXd & footPositionJacobian );


    // 7. Signed distance field collision avoidance (swing_collision_avoidance, Grandia et al. Sec. IV-D)

    /**
     * Interpolate the signed distance at a point, trilinearly.
     *
     * pseudo-code:
     *     xi = ( c - g_0 ) / Delta;   none unless 0 <= xi_k <= size_k - 1 for k = x, y, z
     *     ( a, b, c ) = min( floor( xi ), size - 2 ),   ( alpha, beta, gamma ) = xi - ( a, b, c )
     *     d = sum over ( i, k, v ) in { 0, 1 }^3 of w_i( alpha ) w_k( beta ) w_v( gamma ) d_{a+i, b+k, c+v},
     *         w_0( s ) = 1 - s,  w_1( s ) = s        (eq:perceptive-sdf-trilinear)
     *
     * @param field  The SDF, at least two samples along each axis.
     * @param point  m, c, W.
     * @return       m, d( c ); none outside the grid (unknown is not clear).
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
     * @param field  The SDF.
     * @param point  m, c, W.
     * @return       grad d( c ), dimensionless, W; none outside the grid.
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
     * @param distanceGradient      grad d( c_l ), W.
     * @param spherePositionJacobian  J_l = dc_l/dx, shape (3, n_x).
     * @return                      dh_l/dx, shape (1, n_x).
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
     * @return              s in [ 0, 1 ], or none.
     */
    std::optional<double> computeSwingPhase( const ocs2::ModeSchedule & modeSchedule,
                                             std::size_t                leg,
                                             double                     time );


}  // namespace terrain_aware_legged_mpc
