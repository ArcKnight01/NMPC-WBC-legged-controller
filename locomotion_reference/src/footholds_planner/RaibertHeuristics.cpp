/**
This class is responsible for deetermining the optimal position of each foot

It takes in the current state of the robot & returns where the leg should contact the ground
*/

#include "locomotion_reference/footholds_planner/RaibertHeuristics.h"

#include <cmath>

namespace locomotion_reference{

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
            // The (T / 2) term uses the commanded velocity, not the measured one: in a static walk the body sways sideways
            // at up to about 0.25 m/s to stay over the feet on the ground, and with a long stance (0.9 s) the measured
            // velocity moved the footholds 6 to 16 cm towards the centre line, so the support shrank and the robot fell.
            // The measured velocity stays in the feedback term, gain * ( v - v_cmd ), which corrects velocity errors.
            const Eigen::Vector2d xy = parameters.hipOffsets[i] + (T / 2) * v_cmd.head<2>() + gain * ( v - v_cmd ).head<2>();    // was (T / 2) * v.head<2>()

            // In body frame, flat ground is nominalHeight below the body center
            footholds[i] = Eigen::Vector3d( xy.x(), xy.y(), -parameters.nominalHeight );
        }

        return footholds;
    }

}
