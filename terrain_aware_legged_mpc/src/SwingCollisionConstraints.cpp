/**
MPC swing-leg collision avoidance (Grandia et al. 2023, Sec. IV-D): foot and knee spheres kept out of a signed
distance field during the interior of each swing
*/

#include "terrain_aware_legged_mpc/SwingCollisionConstraints.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"


namespace terrain_aware_legged_mpc
{

    // 1. Signed distance field collision avoidance

    std::optional<double> computeSignedDistance( const SignedDistanceField & field,
                                                 const Eigen::Vector3d &     point )
    {


        // Reference: eq:perceptive-sdf-trilinear
        // Companion: ../pseudocode/SwingCollisionConstraints.md#computesigneddistance-pseudocode
        // pseudo-code:
        // none unless Delta is finite and positive, every size_k >= 2, and there are size_x * size_y * size_z samples
        // xi = ( c - g_0 ) / Delta;   none unless 0 <= xi_k <= size_k - 1 for k = x, y, z
        // ( a, b, c ) = min( floor( xi ), size - 2 ),   ( alpha, beta, gamma ) = xi - ( a, b, c )
        // d = sum over ( i, k, v ) in { 0, 1 }^3 of w_i( alpha ) w_k( beta ) w_v( gamma ) d_{a+i, b+k, c+v},
        //     w_0( s ) = 1 - s,  w_1( s ) = s


        if ( !std::isfinite( field.spacing ) || field.spacing <= 0.0 )
        {
            return std::nullopt;
        }
        const Eigen::Vector3d xi = ( point - field.origin ) / field.spacing;
        std::size_t remainingSamples = field.values.size();
        for ( int k = 0; k < 3; k++ )
        {
            if ( field.size( k ) < 2 || remainingSamples % field.size( k ) != 0
              || !( xi( k ) >= 0.0 && xi( k ) <= field.size( k ) - 1 ) )
            {
                return std::nullopt;
            }
            remainingSamples /= field.size( k );
        }
        if ( remainingSamples != 1 )
        {
            return std::nullopt;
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
                    const std::size_t sample = ( corner( 0 ) + i ) + static_cast<std::size_t>( field.size( 0 ) )
                                             * ( ( corner( 1 ) + k ) + static_cast<std::size_t>( field.size( 1 ) ) * ( corner( 2 ) + v ) );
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
        // Companion: ../pseudocode/SwingCollisionConstraints.md#computesigneddistancegradient-pseudocode
        // pseudo-code:
        // reject invalid spacing, axis sizes and sample count as in computeSignedDistance
        // xi, ( a, b, c ), ( alpha, beta, gamma ) as in computeSignedDistance;  none outside the grid
        // grad d = ( 1 / Delta ) sum over ( i, k, v ) of d_{a+i, b+k, c+v}
        //          ( w'_i w_k w_v,  w_i w'_k w_v,  w_i w_k w'_v ),   w'_0 = -1,  w'_1 = 1


        if ( !std::isfinite( field.spacing ) || field.spacing <= 0.0 )
        {
            return std::nullopt;
        }
        const Eigen::Vector3d xi = ( point - field.origin ) / field.spacing;
        std::size_t remainingSamples = field.values.size();
        for ( int k = 0; k < 3; k++ )
        {
            if ( field.size( k ) < 2 || remainingSamples % field.size( k ) != 0
              || !( xi( k ) >= 0.0 && xi( k ) <= field.size( k ) - 1 ) )
            {
                return std::nullopt;
            }
            remainingSamples /= field.size( k );
        }
        if ( remainingSamples != 1 )
        {
            return std::nullopt;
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
                    const std::size_t sample = ( corner( 0 ) + i ) + static_cast<std::size_t>( field.size( 0 ) )
                                             * ( ( corner( 1 ) + k ) + static_cast<std::size_t>( field.size( 1 ) ) * ( corner( 2 ) + v ) );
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
        // Companion: ../pseudocode/SwingCollisionConstraints.md#computespherecollisionvalue-pseudocode
        // pseudo-code:
        // h_l = d( c_l ) - r_l - m_clr


        return signedDistance - sphereRadius - clearance;
    }


    Eigen::RowVectorXd computeSphereCollisionJacobian( const Eigen::Vector3d & distanceGradient,
                                                       const Eigen::MatrixXd & spherePositionJacobian )
    {


        // Reference: eq:perceptive-sdf-clearance-jacobian
        // Companion: ../pseudocode/SwingCollisionConstraints.md#computespherecollisionjacobian-pseudocode
        // pseudo-code:
        // dh_l/dx = grad d( c_l )^T J_l( x )


        return distanceGradient.transpose() * spherePositionJacobian;
    }


    std::optional<double> computeSwingPhase( const ocs2::ModeSchedule & modeSchedule,
                                             std::size_t                leg,
                                             double                     time )
    {


        // Reference: contract:mpc-swing-clearance
        // Companion: ../pseudocode/SwingCollisionConstraints.md#computeswingphase-pseudocode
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
