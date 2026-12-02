#pragma once
#include <array>
#include "Constants.h"
#include "Types.h"

namespace swing_leg_controller{

    struct GaitParameters{
        double period;      // The amount of time to do a full walk cycle, s
        double dutyFactor;  // The fraction of time a leg stays on the ground
        std::array<double, NUM_LEGS> phaseOffsets;         // When each leg starts moving
    };


    struct LegPhase{
        bool isInStance;      // True if the foot should be on the ground
        double phase;       // Progress through current stance or swing in [0, 1)
    };

    class GaitScheduler{
        public:
            GaitScheduler( const GaitParameters &parameters );

            std::array<LegPhase, NUM_LEGS> buildLegPhases( double time ) const;
            double computeStanceDuration() const;
            double computeSwingDuration() const;
            
        private:
            GaitParameters parameters;
            

    };
}
