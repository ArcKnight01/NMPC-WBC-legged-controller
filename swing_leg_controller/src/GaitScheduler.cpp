/**
This class is responsible for managing when each foot makes contact with the ground
*/
#include "swing_leg_controller/GaitScheduler.h"
#include <cmath>

namespace swing_leg_controller{

    GaitScheduler::GaitScheduler( const GaitParameters &parameters ){
        this->parameters = parameters;
    }

    std::array<LegPhase, NUM_LEGS> GaitScheduler::buildLegPhases( double time ) const{
        // Make an array of all the leg phases
        std::array<LegPhase, NUM_LEGS> legPhases{};

        // Calculate the phase for each leg
        for ( int i = 0; i < NUM_LEGS; i++ ){
            // f_i = ((t − φ_i·T + T) mod T) / T
            double cycleFraction = std::fmod(time - parameters.phaseOffsets[i] * parameters.period + parameters.period, 
                parameters.period) / parameters.period;

            // Check if we are in a swing or on the ground
            if( cycleFraction < parameters.dutyFactor ){
                legPhases[i].isInStance = true;
                legPhases[i].phase = cycleFraction / parameters.dutyFactor;
            }else{
                legPhases[i].isInStance = false;
                legPhases[i].phase = (cycleFraction-parameters.dutyFactor) / (1-parameters.dutyFactor);
            }
        }

        // Return the phases of the leg
        return legPhases;
    }

    double GaitScheduler::computeStanceDuration() const{
        return parameters.period * parameters.dutyFactor;
    }

    double GaitScheduler::computeSwingDuration() const{
        return parameters.period * (1-parameters.dutyFactor);
    }

}
