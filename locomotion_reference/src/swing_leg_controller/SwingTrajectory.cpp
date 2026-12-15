/**
The swing foot curve and its timing

It takes the lift-off and touchdown foot positions, the time since lift-off and the swing duration, and returns the
desired foot position, velocity and acceleration; computeSwingDuration and computeSwingTime give the timing
*/

#include "locomotion_reference/swing_leg_controller/SwingTrajectory.hpp"

#include <algorithm>


namespace locomotion_reference
{

    SwingTrajectory::SwingTrajectory( double swingHeight )
    {


        // pseudo-code:
        // h = swingHeight


        this->swingHeight = swingHeight;
    }


    FootReference SwingTrajectory::computeFootReference( const Eigen::Vector3d & startPosition,
                                                         const Eigen::Vector3d & endPosition,
                                                         double                  swingTime,
                                                         double                  swingDuration ) const
    {


        // Reference: contract:locomotion-swing-stored-height
        // Companion: ../../pseudocode/SwingTrajectory.md#locomotion-swing-stored-height-pseudocode
        // pseudo-code:
        // reference = computeFootReference( p0, p1, t, T, stored swing height )


        return computeFootReference( startPosition, endPosition, swingTime, swingDuration, swingHeight );
    }


    FootReference SwingTrajectory::computeFootReference( const Eigen::Vector3d & startPosition,
                                                         const Eigen::Vector3d & endPosition,
                                                         double                  swingTime,
                                                         double                  swingDuration,
                                                         double                  swingHeight ) const
    {


        // Reference: contract:locomotion-swing-explicit-height
        // Companion: ../../pseudocode/SwingTrajectory.md#locomotion-swing-explicit-height-pseudocode
        // pseudo-code:
        // s        = swingTime / swingDuration                      progress through the swing, 0 to 1
        //
        // b        = 3 s^2 - 2 s^3                                  smooth blend from start to end, zero slope at both ends
        // b'       = 6 s ( 1 - s )
        // b''      = 6 - 12 s
        //
        // bump     = 16 s^2 ( 1 - s )^2                             0 at both ends, 1 at mid-swing
        // bump'    = 32 s ( 1 - s )( 1 - 2 s )
        // bump''   = 32 ( ( 1 - 2 s )^2 - 2 s ( 1 - s ) )
        //
        // position     = p0 + ( p1 - p0 ) b  + h bump  z
        // velocity     = ( ( p1 - p0 ) b' + h bump' z ) / swingDuration      chain rule: d/dt = d/ds * ds/dt, ds/dt = 1 / swingDuration
        // acceleration = ( ( p1 - p0 ) b'' + h bump'' z ) / swingDuration^2


        const double s = swingTime / swingDuration;


        const double blend                 = 3.0 * s * s - 2.0 * s * s * s;
        const double blendDerivative       = 6.0 * s * ( 1.0 - s );
        const double blendSecondDerivative = 6.0 - 12.0 * s;


        const double bump                 = 16.0 * s * s * ( 1.0 - s ) * ( 1.0 - s );
        const double bumpDerivative       = 32.0 * s * ( 1.0 - s ) * ( 1.0 - 2.0 * s );
        const double bumpSecondDerivative = 32.0 * ( ( 1.0 - 2.0 * s ) * ( 1.0 - 2.0 * s ) - 2.0 * s * ( 1.0 - s ) );


        FootReference footReference;
        footReference.position = startPosition + ( endPosition - startPosition ) * blend
                               + swingHeight * bump * Eigen::Vector3d::UnitZ();
        footReference.velocity = ( ( endPosition - startPosition ) * blendDerivative
                               + swingHeight * bumpDerivative * Eigen::Vector3d::UnitZ() ) / swingDuration;
        footReference.acceleration = ( ( endPosition - startPosition ) * blendSecondDerivative
                                   + swingHeight * bumpSecondDerivative * Eigen::Vector3d::UnitZ() ) / ( swingDuration * swingDuration );


        return footReference;
    }


    double computeSwingDuration( double liftOffTime,
                                 double touchdownTime,
                                 double swingTimeFraction,
                                 double minimumDuration )
    {


        // Reference: alg:locomotion-compute-swing-duration
        // Companion: ../../pseudocode/SwingTrajectory.md#computeswingduration-pseudocode
        // pseudo-code:
        // T_swing = max( ( t_touchdown - t_liftoff ) * swingTimeFraction, minimumDuration )


        return std::max( ( touchdownTime - liftOffTime ) * swingTimeFraction, minimumDuration );
    }


    double computeSwingTime( double t,
                             double liftOffTime,
                             double swingDuration )
    {


        // Reference: alg:locomotion-compute-swing-time
        // Companion: ../../pseudocode/SwingTrajectory.md#computeswingtime-pseudocode
        // pseudo-code:
        // t_swing = min( t - t_liftoff, T_swing )


        return std::min( t - liftOffTime, swingDuration );
    }

}
