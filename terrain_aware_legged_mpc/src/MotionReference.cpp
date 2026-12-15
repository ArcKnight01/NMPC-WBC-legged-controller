/**
Knot-based motion reference of the MpcReferenceNode path: knot times, yaw and planar motion extrapolation, posture
blending, gravity-compensating forces and the mode schedule from sampled contact flags
*/

#include "terrain_aware_legged_mpc/MotionReference.hpp"

#include <algorithm>
#include <cmath>


namespace terrain_aware_legged_mpc
{

    std::vector<double> computeKnotTimes( double startTime,
                                          double horizon,
                                          double timeStep )
    {


        // pseudo-code:
        // N   = ceil( T / dt )            (the 1e-9 keeps T / dt = 66.0000001 from becoming 67)
        // t_k = t_0 + k T / N,  k = 0 ... N


        const int numberOfIntervals = std::max( 1, static_cast<int>( std::ceil( horizon / timeStep - 1e-9 ) ) );
        std::vector<double> knotTimes( numberOfIntervals + 1 );


        for ( int k = 0; k <= numberOfIntervals; k++ )
        {
            knotTimes[ k ] = startTime + k * horizon / numberOfIntervals;
        }


        return knotTimes;
    }


    Eigen::Vector3d computeEulerZyxFromQuaternion( const Eigen::Quaterniond & orientation )
    {


        // pseudo-code:
        // yaw   = atan2( 2 ( w z + x y ), 1 - 2 ( y^2 + z^2 ) )
        // pitch = asin( 2 ( w y - z x ) )          (argument clamped to [-1, 1] against rounding)
        // roll  = atan2( 2 ( w x + y z ), 1 - 2 ( x^2 + y^2 ) )


        const double w = orientation.w();
        const double x = orientation.x();
        const double y = orientation.y();
        const double z = orientation.z();


        const double yaw   = std::atan2( 2.0 * ( w * z + x * y ), 1.0 - 2.0 * ( y * y + z * z ) );
        const double pitch = std::asin( std::clamp( 2.0 * ( w * y - z * x ), -1.0, 1.0 ) );
        const double roll  = std::atan2( 2.0 * ( w * x + y * z ), 1.0 - 2.0 * ( x * x + y * y ) );


        return Eigen::Vector3d( yaw, pitch, roll );
    }


    Eigen::Quaterniond computeQuaternionFromEulerZyx( const Eigen::Vector3d & eulerZyx )
    {


        // pseudo-code:
        // R = R_z( yaw ) R_y( pitch ) R_x( roll )


        return Eigen::AngleAxisd( eulerZyx( 0 ), Eigen::Vector3d::UnitZ() )
             * Eigen::AngleAxisd( eulerZyx( 1 ), Eigen::Vector3d::UnitY() )
             * Eigen::AngleAxisd( eulerZyx( 2 ), Eigen::Vector3d::UnitX() );
    }


    double computeUnwrappedYaw( double previousYaw,
                                double yaw )
    {


        // pseudo-code:
        // delta = wrap( yaw - previousYaw ) into [-pi, pi)
        // return previousYaw + delta


        const double delta = std::remainder( yaw - previousYaw, 2.0 * M_PI );


        return previousYaw + delta;
    }


    double computeExtrapolatedYaw( double initialYaw,
                                   double yawRate,
                                   double elapsedTime )
    {


        // pseudo-code:
        // psi( s ) = psi_0 + omega s


        return initialYaw + yawRate * elapsedTime;
    }


    Eigen::Vector2d computeWorldPlanarVelocity( double                  yaw,
                                                const Eigen::Vector2d & planarVelocity )
    {


        // pseudo-code:
        // v_W = R( psi ) v_H,   R( psi ) = [ cos psi  -sin psi ; sin psi  cos psi ]


        return Eigen::Rotation2Dd( yaw ) * planarVelocity;
    }


    Eigen::Vector2d computePlanarDisplacement( double                  initialYaw,
                                               const Eigen::Vector2d & planarVelocity,
                                               double                  yawRate,
                                               double                  elapsedTime )
    {


        // pseudo-code:
        // dp = integral_0^s R( psi_0 + omega tau ) v_H dtau
        //    = s sinc( omega s / 2 ) R( psi_0 + omega s / 2 ) v_H,   sinc( a ) = sin( a ) / a,  sinc( 0 ) = 1
        //
        // (the chord of the arc points along the mid-arc heading, and its length is the arc length times sinc)


        const double halfAngle = 0.5 * yawRate * elapsedTime;
        const double sinc      = std::abs( halfAngle ) < 1e-9 ? 1.0 : std::sin( halfAngle ) / halfAngle;


        return elapsedTime * sinc * ( Eigen::Rotation2Dd( initialYaw + halfAngle ) * planarVelocity );
    }


    Eigen::Vector3d computePostureReference( const Eigen::Vector3d & estimatedPosture,
                                             const Eigen::Vector3d & nominalPosture,
                                             double                  elapsedTime,
                                             double                  convergenceTime )
    {


        // pseudo-code:
        // alpha = min( 1, s / tau )   (alpha = 1 when tau <= 0)
        // return ( 1 - alpha ) posture_est + alpha posture_nom


        const double alpha = convergenceTime <= 0.0 ? 1.0 : std::min( 1.0, elapsedTime / convergenceTime );


        return ( 1.0 - alpha ) * estimatedPosture + alpha * nominalPosture;
    }


    Eigen::Matrix<double, 3 * NUM_LEGS, 1> computeGravityCompensatingForces( const ContactFlags & contactFlags,
                                                                             double               robotMass,
                                                                             double               gravity )
    {


        // pseudo-code:
        // N_st = number of stance feet
        // f_i  = ( 0, 0, m g / N_st )  if leg i is in stance,  0 otherwise   (all zero if N_st = 0)


        const int numberOfStanceFeet = static_cast<int>( std::count( contactFlags.begin(), contactFlags.end(), true ) );
        Eigen::Matrix<double, 3 * NUM_LEGS, 1> forces = Eigen::Matrix<double, 3 * NUM_LEGS, 1>::Zero();


        for ( int i = 0; i < NUM_LEGS; i++ )
        {
            if ( contactFlags[ i ] )
            {
                forces( 3 * i + 2 ) = robotMass * gravity / numberOfStanceFeet;
            }
        }


        return forces;
    }


    int computeContactMode( const ContactFlags & contactFlags )
    {


        // pseudo-code:
        // mode = 8 c_FL + 4 c_FR + 2 c_RL + c_RR


        return 8 * contactFlags[ 0 ] + 4 * contactFlags[ 1 ] + 2 * contactFlags[ 2 ] + contactFlags[ 3 ];
    }


    double solveModeSwitchTime( const ContactScheduleFunction & contactSchedule,
                                double                          timeBefore,
                                double                          timeAfter )
    {


        // pseudo-code:
        // mode_before = mode( t_a )
        // while t_b - t_a > 1e-6:
        //     t_m = ( t_a + t_b ) / 2
        //     if mode( t_m ) = mode_before:  t_a = t_m   else:  t_b = t_m
        // return t_b   (the first time with the new mode)


        const int modeBefore = computeContactMode( contactSchedule( timeBefore ) );


        while ( timeAfter - timeBefore > 1e-6 )
        {
            const double timeMiddle = 0.5 * ( timeBefore + timeAfter );

            if ( computeContactMode( contactSchedule( timeMiddle ) ) == modeBefore )
            {
                timeBefore = timeMiddle;
            }
            else
            {
                timeAfter = timeMiddle;
            }
        }


        return timeAfter;
    }


    ModeSchedule buildModeSchedule( const std::vector<double> &     knotTimes,
                                    const std::vector<int> &        knotModes,
                                    const ContactScheduleFunction & contactSchedule )
    {


        // pseudo-code:
        // modes = [ mode_0 ],  events = []
        // for k = 1 ... N:
        //     if mode_k != mode_{k-1}:
        //         events.append( switch time in ( t_{k-1}, t_k ] )
        //         modes.append( mode_k )
        //
        // a switch shorter than one knot interval can be missed; the knot spacing is the MPC time step


        ModeSchedule modeSchedule;
        modeSchedule.modeSequence.push_back( knotModes.front() );


        for ( std::size_t k = 1; k < knotTimes.size(); k++ )
        {
            if ( knotModes[ k ] != knotModes[ k - 1 ] )
            {
                modeSchedule.eventTimes.push_back( solveModeSwitchTime( contactSchedule, knotTimes[ k - 1 ], knotTimes[ k ] ) );
                modeSchedule.modeSequence.push_back( knotModes[ k ] );
            }
        }


        return modeSchedule;
    }

}
