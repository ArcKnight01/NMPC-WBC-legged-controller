/**
 * @file FootholdRegionConstraints.hpp
 * @brief Declarations of the convex foothold region constraint of the MPC (foothold_mode convex_region,
 *        Grandia et al. 2023, Sec. IV-C): plane chart, polygon edge normals, region and placement values.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{
    // TODO: Review this.

    // 1. Convex foothold regions (foothold_mode convex_region, Grandia et al. Sec. IV-C)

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


}  // namespace terrain_aware_legged_mpc
