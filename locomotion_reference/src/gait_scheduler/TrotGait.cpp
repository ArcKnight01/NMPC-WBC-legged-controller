/**
The trot: diagonal leg pairs alternating every half period

It checks that a configured gait is the trot and builds the trot's contact schedule over a window of one period
*/

#include "locomotion_reference/gait_scheduler/TrotGait.hpp"

#include <cmath>
#include <cstddef>

#include "locomotion_reference/Constants.hpp"


namespace locomotion_reference
{

    bool isTrotGait( double dutyFactor, const std::vector<double> & phaseOffsets )
    {


        // Reference: alg:locomotion-is-trot-gait
        // Companion: ../../pseudocode/TrotGait.md#istrotgait-pseudocode
        // pseudo-code:
        // trot = | dutyFactor - 0.5 | < tolerance  and  | phi_i - phi_trot_i | < tolerance for every leg i,
        //        with phi_trot = [ 0, 0.5, 0.5, 0 ] (FL FR RL RR)


        const std::vector<double> trotOffsets = { 0.0, 0.5, 0.5, 0.0 };
        bool                      isTrot      = std::abs( dutyFactor - 0.5 ) < TROT_PARAMETER_TOLERANCE && phaseOffsets.size() == trotOffsets.size();

        for ( std::size_t leg = 0; isTrot && leg < phaseOffsets.size(); ++leg )
        {
            isTrot = std::abs( phaseOffsets[ leg ] - trotOffsets[ leg ] ) < TROT_PARAMETER_TOLERANCE;
        }


        return isTrot;
    }


    long long computeTrotPhaseIndex( double t, double halfPeriod )
    {


        // Reference: contract:locomotion-trot-schedule
        // Companion: ../../pseudocode/TrotGait.md#computetrotphaseindex-pseudocode
        // pseudo-code:
        // k = floor( t / ( T / 2 ) + epsilon )


        return static_cast<long long>( std::floor( t / halfPeriod + PHASE_BOUNDARY_EPSILON ) );
    }


    ContactSchedule buildTrotSchedule( double t, double period )
    {


        // Reference: contract:locomotion-trot-schedule
        // Companion: ../../pseudocode/TrotGait.md#buildtrotschedule-pseudocode
        // pseudo-code:
        // k         = computeTrotPhaseIndex( t, T / 2 )
        // t_0       = t,                c_0 = FL + RR if k is even, else FR + RL
        // t_end     = t + T
        // for n = k + 1, k + 2, ... while n T / 2 < t_end:
        //     add event time n T / 2 with mask FL + RR if n is even, else FR + RL


        const double    halfPeriod = period / 2.0;
        const long long k          = computeTrotPhaseIndex( t, halfPeriod );


        ContactSchedule schedule;
        schedule.horizon = period;
        schedule.eventTimes.push_back( t );
        schedule.contacts.push_back( ( k % 2 == 0 ) ? TROT_FL_RR_CONTACTS : TROT_FR_RL_CONTACTS );


        const double tEnd = t + schedule.horizon;

        for ( long long index = k + 1; index * halfPeriod < tEnd; ++index )
        {
            schedule.eventTimes.push_back( index * halfPeriod );
            schedule.contacts.push_back( ( index % 2 == 0 ) ? TROT_FL_RR_CONTACTS : TROT_FR_RL_CONTACTS );
        }


        return schedule;
    }
}
