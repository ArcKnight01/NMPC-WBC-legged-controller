/**
This class is responsible for deetermining the optimal position of each foot

It takes in the current state of the robot & returns where the leg should contact the ground
*/

#include "swing_leg_controller/RaibertHeuristics.h"

#include <cmath>

namespace swing_leg_controller{

    RaibertHeuristics::RaibertHeuristics( const RaibertParameters &parameters ) : parameters( parameters ) {}

    std::array<Eigen::Vector3d, NUM_LEGS> RaibertHeuristics::getOptimalFootPlacement( const Twist &targetTwist, const BaseState &state, double stanceDuration ) const{
        // Generate an empty array to store all of the vectors
        std::array<Eigen::Vector3d, NUM_LEGS> footholds;

        // Calculate the gain (k) of how tall the pendulum is (s)
        // Uses the nominal height instead of the measured height so the gain stays steady
        const double gain = std::sqrt( parameters.nominalHeight / GRAVITY );

        // Convert robot velocity into body frame (state.v is in world frame)
        const Eigen::Vector3d v = state.q.inverse() * state.v;

        // Get the command velocity (already in body frame)
        const Eigen::Vector3d v_cmd = targetTwist.v;

        // Get the stance duration
        const double T = stanceDuration;

        // Go through each foothold and figure out where it should be
        for( int i = 0; i < NUM_LEGS; ++i ){
            // Only x and y come from the Raibert formula
            const Eigen::Vector2d xy = parameters.hipOffsets[i] + (T / 2) * v.head<2>() + gain * ( v - v_cmd ).head<2>();

            // In body frame, flat ground is nominalHeight below the body center
            footholds[i] = Eigen::Vector3d( xy.x(), xy.y(), -parameters.nominalHeight );
        }

        return footholds;
    }

}
