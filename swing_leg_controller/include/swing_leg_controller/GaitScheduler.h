#pragma once
#include <array>
namespace swing_leg_controller{
    constexpr int NUM_LEGS = 4;
    
    enum class Leg{
        FrontLeft, FrontRight, RearLeft, RearRight
    };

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
