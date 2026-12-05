/**
This class is responsible for planning the trajectory of a leg

It takes in the final foot position, starting foot position, and gait and plans the path
*/

#include "locomotion_reference/swing_leg_controller/SwingTrajectory.h"


namespace locomotion_reference{

    SwingTrajectory::SwingTrajectory( double swingHeight )
    {
        this->swingHeight = swingHeight;
    }


    FootReference SwingTrajectory::computeFootReference( const Eigen::Vector3d & startPosition,
                                                         const Eigen::Vector3d & endPosition,
                                                         double                  swingTime,
                                                         double                  swingDuration ) const
    {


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

}
