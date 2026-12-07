/**
MPC convex foothold region constraint (Grandia et al. 2023, Sec. IV-C): the touchdown foot stays inside the
planner's convex region, expressed in the plane chart of the landing surface
*/

#include "terrain_aware_legged_mpc/FootholdRegionConstraints.hpp"

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"


namespace terrain_aware_legged_mpc
{

    // 1. Convex foothold regions

    Eigen::Vector2d computePlaneChartCoordinates( const Eigen::Vector3d &             point,
                                                  const Eigen::Vector3d &             origin,
                                                  const Eigen::Matrix<double, 3, 2> & tangentBasis )
    {


        // Reference: eq:perceptive-plane-chart
        // Companion: ../pseudocode/FootholdRegionConstraints.md#computeplanechartcoordinates-pseudocode
        // pseudo-code:
        // u = U^T ( p - o )


        return tangentBasis.transpose() * ( point - origin );
    }


    Eigen::Vector2d computePolygonEdgeNormal( const Eigen::Vector2d & vertex,
                                              const Eigen::Vector2d & nextVertex )
    {


        // Reference: eq:perceptive-polygon-edge-normal
        // Companion: ../pseudocode/FootholdRegionConstraints.md#computepolygonedgenormal-pseudocode
        // pseudo-code:
        // delta = u_{j+1} - u_j
        // a_j   = ( delta_2, -delta_1 ) / || delta ||


        const Eigen::Vector2d delta = nextVertex - vertex;


        return Eigen::Vector2d( delta( 1 ), -delta( 0 ) ) / delta.norm();
    }


    std::optional<FootholdRegion> buildFootholdRegion( const std::vector<Eigen::Vector3d> & polygonVertices,
                                                       const Eigen::Vector3d &              origin,
                                                       const Eigen::Vector3d &              normal )
    {


        // Reference: eq:perceptive-polygon-edge-normal
        // Companion: ../pseudocode/FootholdRegionConstraints.md#buildfootholdregion-pseudocode
        // pseudo-code:
        // none if N < 3
        // t_1 = computeFirstContactFrameTangent( e_x, n ),  t_2 = computeSecondContactFrameTangent( n, t_1 ),  U = [ t_1  t_2 ]
        // for j = 1, ..., N:  u_j = computePlaneChartCoordinates( v_j, o, U )
        // for j = 1, ..., N:  none if u_{j+1} = u_j;  a_j = computePolygonEdgeNormal( u_j, u_{j+1} )        (j + 1 modulo N)
        // return { o, U, u, a }


        const std::size_t N = polygonVertices.size();
        if ( N < 3 )
        {
            return std::nullopt;
        }


        const Eigen::Vector3d firstTangent  = computeFirstContactFrameTangent( Eigen::Vector3d::UnitX(), normal );
        const Eigen::Vector3d secondTangent = computeSecondContactFrameTangent( normal, firstTangent );

        FootholdRegion region;
        region.origin = origin;
        region.tangentBasis << firstTangent, secondTangent;

        for ( std::size_t j = 0; j < N; j++ )
        {
            region.vertices.push_back( computePlaneChartCoordinates( polygonVertices[ j ], origin, region.tangentBasis ) );
        }
        for ( std::size_t j = 0; j < N; j++ )
        {
            const Eigen::Vector2d & vertex     = region.vertices[ j ];
            const Eigen::Vector2d & nextVertex = region.vertices[ ( j + 1 ) % N ];
            if ( nextVertex == vertex )
            {
                return std::nullopt;
            }
            region.edgeNormals.push_back( computePolygonEdgeNormal( vertex, nextVertex ) );
        }


        return region;
    }


    Eigen::VectorXd computeRegionConstraintValues( const Eigen::Vector2d & chartPosition,
                                                   const FootholdRegion &  region,
                                                   double                  footprintRadius,
                                                   double                  edgeMargin )
    {


        // Reference: eq:perceptive-region-constraint-value
        // Companion: ../pseudocode/FootholdRegionConstraints.md#computeregionconstraintvalues-pseudocode
        // pseudo-code:
        // h_j = -( a_j^T ( u - u_j ) + r_patch + m_edge ),   j = 1, ..., N


        const std::size_t N = region.vertices.size();
        Eigen::VectorXd   h( N );
        for ( std::size_t j = 0; j < N; j++ )
        {
            h( j ) = -( region.edgeNormals[ j ].dot( chartPosition - region.vertices[ j ] ) + footprintRadius + edgeMargin );
        }


        return h;
    }


    Eigen::MatrixXd computeRegionConstraintJacobian( const FootholdRegion &  region,
                                                     const Eigen::MatrixXd & footPositionJacobian )
    {


        // Reference: eq:perceptive-region-constraint-jacobian
        // Companion: ../pseudocode/FootholdRegionConstraints.md#computeregionconstraintjacobian-pseudocode
        // pseudo-code:
        // A = [ a_1 ... a_N ]^T
        // dh/dx = -A U^T J_i( x )


        const std::size_t N = region.edgeNormals.size();
        Eigen::MatrixXd   A( N, 2 );
        for ( std::size_t j = 0; j < N; j++ )
        {
            A.row( j ) = region.edgeNormals[ j ].transpose();
        }


        return -A * region.tangentBasis.transpose() * footPositionJacobian;
    }

}  // namespace terrain_aware_legged_mpc
