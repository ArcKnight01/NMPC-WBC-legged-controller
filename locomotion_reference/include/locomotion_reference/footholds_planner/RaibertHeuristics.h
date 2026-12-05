#pragma once

#include "locomotion_reference/Types.h"
#include "locomotion_reference/Constants.h"
#include <array>

namespace locomotion_reference{
    struct RaibertParameters{
        // Where the hips are relative to the center of the robot (m)
        std::array<Eigen::Vector2d, NUM_LEGS> hipOffsets;

        // How high the robot wants to be off the ground (m)
        double nominalHeight = 0;  
    };  

    
    class RaibertHeuristics{
        public:
            RaibertHeuristics( const RaibertParameters &parameters );
            
            // Output is body-frame footholds, indexed by Leg enum
            std::array<Eigen::Vector3d, NUM_LEGS> getOptimalFootPlacement( const Twist &targetTwist, const BaseState &state, double stanceDuration ) const;

        private:
            RaibertParameters parameters;
    };
}