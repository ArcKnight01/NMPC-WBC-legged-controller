/**
MPC contact constraints: terrain contact frame, friction cone value, stance and swing equalities, and the
terrain-aware foothold and clearance terms
*/

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"

#include <algorithm>
#include <cmath>


namespace terrain_aware_legged_mpc
{

    // 1. Contact selection

    bool isFootInStance( const ocs2::ModeSchedule & modeSchedule, std::size_t footIndex, double time )
    {


        // Reference: contract:mpc-stance-gate
        // Companion: ../pseudocode/ConstraintsManager.md#isfootinstance-pseudocode
        // pseudo-code:
        // c = computeContactFlagsFromMode( modeSchedule.modeAtTime( t ) )
        //
        // return c[ footIndex ] == 1


        const ContactFlags contactFlags = computeContactFlagsFromMode( modeSchedule.modeAtTime( time ) );


        return contactFlags[ footIndex ];
    }


    // 2. Terrain contact geometry

    Eigen::Vector3d getSurfaceNormal( const Foothold & foothold )
    {


        // pseudo-code:
        // n_i = foothold_i.normal        (unit, W; from terrain processing via the foothold planner)


        return foothold.normal;
    }


    double getFrictionCoefficient( const ConstraintParameters & parameters )
    {


        // pseudo-code:
        // mu = configured friction coefficient


        return parameters.frictionCoefficient;
    }


    Eigen::Vector3d computeFirstContactFrameTangent( const Eigen::Vector3d & referenceAxis,
                                                     const Eigen::Vector3d & normal )
    {


        // Reference: contract:mpc-contact-tangent-one
        // Companion: ../pseudocode/ConstraintsManager.md#computefirstcontactframetangent-pseudocode
        // pseudo-code:
        // a_t = a - ( a^T n ) n
        // t_1 = a_t / || a_t ||


        const Eigen::Vector3d projectedAxis = referenceAxis - referenceAxis.dot( normal ) * normal;


        return projectedAxis / projectedAxis.norm();
    }


    Eigen::Vector3d computeSecondContactFrameTangent( const Eigen::Vector3d & normal,
                                                      const Eigen::Vector3d & firstTangent )
    {


        // Reference: contract:mpc-contact-tangent-two
        // Companion: ../pseudocode/ConstraintsManager.md#computesecondcontactframetangent-pseudocode
        // pseudo-code:
        // t_2 = n x t_1


        return normal.cross( firstTangent );
    }


    Eigen::Matrix3d buildContactFrame( const Eigen::Vector3d & referenceAxis,
                                       const Eigen::Vector3d & normal )
    {


        // Reference: contract:mpc-contact-frame
        // Companion: ../pseudocode/ConstraintsManager.md#buildcontactframe-pseudocode
        // pseudo-code:
        // t_1 = computeFirstContactFrameTangent( a, n )
        // t_2 = computeSecondContactFrameTangent( n, t_1 )
        //
        // R_WC = [ t_1  t_2  n ]


        const Eigen::Vector3d firstTangent  = computeFirstContactFrameTangent( referenceAxis, normal );
        const Eigen::Vector3d secondTangent = computeSecondContactFrameTangent( normal, firstTangent );


        Eigen::Matrix3d R_WC;
        R_WC << firstTangent, secondTangent, normal;


        return R_WC;
    }


    // 3. Friction cone (stance)

    Eigen::Vector3d expressContactForceInContactFrame( const Eigen::Matrix3d & contactFrame,
                                                       const Eigen::Vector3d & force )
    {


        // Reference: contract:mpc-contact-force-coordinates
        // Companion: ../pseudocode/ConstraintsManager.md#expresscontactforceincontactframe-pseudocode
        // pseudo-code:
        // f_C = R_WC^T * f_W


        return contactFrame.transpose() * force;
    }


    double computeFrictionConeValue( const Eigen::Vector3d & contactFrameForce,
                                     double                  frictionCoefficient,
                                     double                  coneRegularization )
    {


        // Reference: eq:mpc-friction-cone
        // Companion: ../pseudocode/ConstraintsManager.md#computefrictionconevalue-pseudocode
        // pseudo-code:
        // h_i = mu * f_C,z - sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )


        return frictionCoefficient * contactFrameForce( 2 )
             - std::sqrt( contactFrameForce( 0 ) * contactFrameForce( 0 ) + contactFrameForce( 1 ) * contactFrameForce( 1 ) + coneRegularization );
    }


    Eigen::Vector3d computeFrictionConeGradient( const Eigen::Vector3d & contactFrameForce,
                                                 double                  frictionCoefficient,
                                                 double                  coneRegularization )
    {


        // pseudo-code:
        // s = sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 ),  dh/df_C = [ -f_C,x / s, -f_C,y / s, mu ]


        const double tangentNorm = std::sqrt( contactFrameForce.head<2>().squaredNorm() + coneRegularization );


        return Eigen::Vector3d( -contactFrameForce( 0 ) / tangentNorm, -contactFrameForce( 1 ) / tangentNorm, frictionCoefficient );
    }


    Eigen::Matrix3d computeFrictionConeHessian( const Eigen::Vector3d & contactFrameForce,
                                                double                  coneRegularization )
    {


        // pseudo-code:
        // s = sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )
        // d2h/df_C2 = -( 1 / s ) ( I_2 - f_t f_t^T / s^2 ) in the tangential block, 0 elsewhere


        const double          tangentNorm = std::sqrt( contactFrameForce.head<2>().squaredNorm() + coneRegularization );
        const Eigen::Vector2d tangent     = contactFrameForce.head<2>();


        Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
        hessian.topLeftCorner<2, 2>() = -( Eigen::Matrix2d::Identity() - tangent * tangent.transpose() / ( tangentNorm * tangentNorm ) ) / tangentNorm;


        return hessian;
    }


    // 4. Contact equalities

    Eigen::Vector3d computeZeroForceResidual( const Eigen::Vector3d & force )
    {


        // Reference: eq:mpc-zero-force-residual
        // Companion: ../pseudocode/ConstraintsManager.md#computezeroforceresidual-pseudocode
        // pseudo-code:
        // r_i = f_i        (required: r_i = 0 when c_i = 0)


        return force;
    }


    Eigen::Vector3d computeZeroVelocityResidual( const Eigen::MatrixXd & footJacobian,
                                                 const Eigen::VectorXd & generalizedVelocity )
    {


        // Reference: contract:mpc-stance-velocity-kernel
        // Companion: ../pseudocode/ConstraintsManager.md#computezerovelocityresidual-pseudocode
        // pseudo-code:
        // r_i = J_i( q ) * qdot        (required: r_i = 0 when c_i = 1)


        return footJacobian * generalizedVelocity;
    }


    double computeNormalVelocityResidual( const Eigen::Vector3d & footVelocity,
                                          const Eigen::Vector3d & referenceFootVelocity,
                                          const Eigen::Vector3d & normal )
    {


        // Reference: contract:mpc-normal-velocity-kernel
        // Companion: ../pseudocode/ConstraintsManager.md#computenormalvelocityresidual-pseudocode
        // pseudo-code:
        // r_i = n^T v_i - n^T v_i_ref( t )        (required: r_i = 0 when c_i = 0; running code: n = z)


        return normal.dot( footVelocity ) - normal.dot( referenceFootVelocity );
    }


    // 5. Terrain-aware additions (tentative)

    Eigen::Vector3d computeTouchdownResidual( const Eigen::Vector3d & footPosition,
                                              const Eigen::Vector3d & footholdPosition )
    {


        // Reference: contract:mpc-touchdown-residual
        // Companion: ../pseudocode/ConstraintsManager.md#computetouchdownresidual-pseudocode
        // pseudo-code:
        // r_i = FK_i( q( t_td,i ) ) - p_td,i        (required: r_i = 0 at touchdown)


        return footPosition - footholdPosition;
    }


    double computeSwingClearanceValue( const Eigen::Vector3d & footPosition,
                                       double                  terrainHeight,
                                       double                  clearance )
    {


        // Reference: contract:mpc-swing-clearance
        // Companion: ../pseudocode/ConstraintsManager.md#computeswingclearancevalue-pseudocode
        // pseudo-code:
        // h_i = p_i,z - h_terrain( p_i,xy ) - d_i( t )


        return footPosition( 2 ) - terrainHeight - clearance;
    }


    // 6. Convex foothold regions

    Eigen::Vector2d computePlaneChartCoordinates( const Eigen::Vector3d &             point,
                                                  const Eigen::Vector3d &             origin,
                                                  const Eigen::Matrix<double, 3, 2> & tangentBasis )
    {


        // Reference: eq:perceptive-plane-chart
        // Companion: ../pseudocode/ConstraintsManager.md#computeplanechartcoordinates-pseudocode
        // pseudo-code:
        // u = U^T ( p - o )


        return tangentBasis.transpose() * ( point - origin );
    }


    Eigen::Vector2d computePolygonEdgeNormal( const Eigen::Vector2d & vertex,
                                              const Eigen::Vector2d & nextVertex )
    {


        // Reference: eq:perceptive-polygon-edge-normal
        // Companion: ../pseudocode/ConstraintsManager.md#computepolygonedgenormal-pseudocode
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
        // Companion: ../pseudocode/ConstraintsManager.md#buildfootholdregion-pseudocode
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
        // Companion: ../pseudocode/ConstraintsManager.md#computeregionconstraintvalues-pseudocode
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
        // Companion: ../pseudocode/ConstraintsManager.md#computeregionconstraintjacobian-pseudocode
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


    // 7. Signed distance field collision avoidance

    std::optional<double> computeSignedDistance( const SignedDistanceField & field,
                                                 const Eigen::Vector3d &     point )
    {


        // Reference: eq:perceptive-sdf-trilinear
        // Companion: ../pseudocode/ConstraintsManager.md#computesigneddistance-pseudocode
        // pseudo-code:
        // xi = ( c - g_0 ) / Delta;   none unless 0 <= xi_k <= size_k - 1 for k = x, y, z
        // ( a, b, c ) = min( floor( xi ), size - 2 ),   ( alpha, beta, gamma ) = xi - ( a, b, c )
        // d = sum over ( i, k, v ) in { 0, 1 }^3 of w_i( alpha ) w_k( beta ) w_v( gamma ) d_{a+i, b+k, c+v},
        //     w_0( s ) = 1 - s,  w_1( s ) = s


        const Eigen::Vector3d xi = ( point - field.origin ) / field.spacing;
        for ( int k = 0; k < 3; k++ )
        {
            if ( !( xi( k ) >= 0.0 && xi( k ) <= field.size( k ) - 1 ) )
            {
                return std::nullopt;
            }
        }
        Eigen::Vector3i corner;
        for ( int k = 0; k < 3; k++ )
        {
            corner( k ) = std::min( static_cast<int>( std::floor( xi( k ) ) ), field.size( k ) - 2 );
        }
        const Eigen::Vector3d fraction = xi - corner.cast<double>();
        const auto            w        = []( int index, double s ){ return index == 0 ? 1.0 - s : s; };

        double d = 0.0;
        for ( int i = 0; i < 2; i++ )
        {
            for ( int k = 0; k < 2; k++ )
            {
                for ( int v = 0; v < 2; v++ )
                {
                    const int sample = ( corner( 0 ) + i ) + field.size( 0 ) * ( ( corner( 1 ) + k ) + field.size( 1 ) * ( corner( 2 ) + v ) );
                    d += w( i, fraction( 0 ) ) * w( k, fraction( 1 ) ) * w( v, fraction( 2 ) ) * field.values[ sample ];
                }
            }
        }


        return d;
    }


    std::optional<Eigen::Vector3d> computeSignedDistanceGradient( const SignedDistanceField & field,
                                                                  const Eigen::Vector3d &     point )
    {


        // Reference: eq:perceptive-sdf-trilinear-gradient
        // Companion: ../pseudocode/ConstraintsManager.md#computesigneddistancegradient-pseudocode
        // pseudo-code:
        // xi, ( a, b, c ), ( alpha, beta, gamma ) as in computeSignedDistance;  none outside the grid
        // grad d = ( 1 / Delta ) sum over ( i, k, v ) of d_{a+i, b+k, c+v}
        //          ( w'_i w_k w_v,  w_i w'_k w_v,  w_i w_k w'_v ),   w'_0 = -1,  w'_1 = 1


        const Eigen::Vector3d xi = ( point - field.origin ) / field.spacing;
        for ( int k = 0; k < 3; k++ )
        {
            if ( !( xi( k ) >= 0.0 && xi( k ) <= field.size( k ) - 1 ) )
            {
                return std::nullopt;
            }
        }
        Eigen::Vector3i corner;
        for ( int k = 0; k < 3; k++ )
        {
            corner( k ) = std::min( static_cast<int>( std::floor( xi( k ) ) ), field.size( k ) - 2 );
        }
        const Eigen::Vector3d fraction   = xi - corner.cast<double>();
        const auto            w          = []( int index, double s ){ return index == 0 ? 1.0 - s : s; };
        const auto            derivative = []( int index ){ return index == 0 ? -1.0 : 1.0; };

        Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
        for ( int i = 0; i < 2; i++ )
        {
            for ( int k = 0; k < 2; k++ )
            {
                for ( int v = 0; v < 2; v++ )
                {
                    const int    sample = ( corner( 0 ) + i ) + field.size( 0 ) * ( ( corner( 1 ) + k ) + field.size( 1 ) * ( corner( 2 ) + v ) );
                    const double value  = field.values[ sample ];
                    gradient( 0 ) += value * derivative( i ) * w( k, fraction( 1 ) ) * w( v, fraction( 2 ) );
                    gradient( 1 ) += value * w( i, fraction( 0 ) ) * derivative( k ) * w( v, fraction( 2 ) );
                    gradient( 2 ) += value * w( i, fraction( 0 ) ) * w( k, fraction( 1 ) ) * derivative( v );
                }
            }
        }


        return gradient / field.spacing;
    }


    double computeSphereCollisionValue( double signedDistance,
                                        double sphereRadius,
                                        double clearance )
    {


        // Reference: eq:perceptive-link-sdf-clearance
        // Companion: ../pseudocode/ConstraintsManager.md#computespherecollisionvalue-pseudocode
        // pseudo-code:
        // h_l = d( c_l ) - r_l - m_clr


        return signedDistance - sphereRadius - clearance;
    }


    Eigen::RowVectorXd computeSphereCollisionJacobian( const Eigen::Vector3d & distanceGradient,
                                                       const Eigen::MatrixXd & spherePositionJacobian )
    {


        // Reference: eq:perceptive-sdf-clearance-jacobian
        // Companion: ../pseudocode/ConstraintsManager.md#computespherecollisionjacobian-pseudocode
        // pseudo-code:
        // dh_l/dx = grad d( c_l )^T J_l( x )


        return distanceGradient.transpose() * spherePositionJacobian;
    }


    std::optional<double> computeSwingPhase( const ocs2::ModeSchedule & modeSchedule,
                                             std::size_t                leg,
                                             double                     time )
    {


        // Reference: contract:mpc-swing-clearance
        // Companion: ../pseudocode/ConstraintsManager.md#computeswingphase-pseudocode
        // pseudo-code:
        // none if leg is planned in stance at t
        // t_lo, t_td = the mode-schedule switches around t where leg changes to swing and back to stance
        // none if either switch is outside the schedule
        // s = ( t - t_lo ) / ( t_td - t_lo )


        if ( isFootInStance( modeSchedule, leg, time ) )
        {
            return std::nullopt;
        }
        const std::vector<double> & events  = modeSchedule.eventTimes;
        const auto isSwing = [ & ]( std::size_t phase ){ return !computeContactFlagsFromMode( modeSchedule.modeSequence[ phase ] )[ leg ]; };
        const std::size_t phase = static_cast<std::size_t>( std::upper_bound( events.begin(), events.end(), time ) - events.begin() );
        std::size_t first = phase, last = phase;
        while ( first > 0 && isSwing( first - 1 ) )
        {
            --first;
        }
        while ( last + 1 < modeSchedule.modeSequence.size() && isSwing( last + 1 ) )
        {
            ++last;
        }
        if ( first == 0 || last + 1 >= modeSchedule.modeSequence.size() )
        {
            return std::nullopt;
        }
        const double liftOff   = events[ first - 1 ];
        const double touchdown = events[ last ];


        return ( time - liftOff ) / ( touchdown - liftOff );
    }

}  // namespace terrain_aware_legged_mpc
