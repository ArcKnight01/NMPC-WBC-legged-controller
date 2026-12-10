/**
Queries of the contact schedule that every locomotion reference node shares

They answer which legs are in stance now, when a leg next touches down and how long a stance lasts
*/

#include "locomotion_reference/GaitScheduleLookup.hpp"

#include <cstddef>

#include "locomotion_reference/Constants.hpp"


namespace locomotion_reference
{

    bool isLegInStance( uint8_t contacts, int leg )
    {


        // Reference: eq:locomotion-contact-mode
        // Companion: ../pseudocode/GaitScheduleLookup.md#isleginstance-pseudocode
        // pseudo-code:
        // c_i = ( contacts >> ( 3 - i ) ) & 1                bit 3 is FL, so leg i sits at bit 3 - i


        return ( contacts >> ( 3 - leg ) ) & 1u;
    }


    uint8_t computeContactsAt( const ContactSchedule & schedule, double t )
    {


        // Reference: alg:locomotion-compute-contacts-at
        // Companion: ../pseudocode/GaitScheduleLookup.md#computecontactsat-pseudocode
        // pseudo-code:
        // k = largest index with eventTimes[ k ] <= t, or 0 when t is before eventTimes[ 1 ]
        // return contacts[ k ]


        std::size_t k = 0;
        while ( k + 1 < schedule.eventTimes.size() && k + 1 < schedule.contacts.size() && schedule.eventTimes[ k + 1 ] <= t )
        {
            ++k;
        }


        return schedule.contacts[ k ];
    }


    std::optional<double> computeNextTouchdownTime( const ContactSchedule & schedule, int leg, double t )
    {


        // Reference: alg:locomotion-compute-next-touchdown-time
        // Companion: ../pseudocode/GaitScheduleLookup.md#computenexttouchdowntime-pseudocode
        // pseudo-code:
        // return the first eventTimes[ k ] > t with leg i in stance in contacts[ k ], or nothing


        for ( std::size_t k = 0; k < schedule.eventTimes.size() && k < schedule.contacts.size(); ++k )
        {
            if ( schedule.eventTimes[ k ] > t && isLegInStance( schedule.contacts[ k ], leg ) )
            {
                return schedule.eventTimes[ k ];
            }
        }


        return std::nullopt;
    }


    double computeStanceDuration( const ContactSchedule & schedule )
    {


        // Reference: alg:locomotion-compute-stance-duration
        // Companion: ../pseudocode/GaitScheduleLookup.md#computestanceduration-pseudocode
        // pseudo-code:
        // T_stance = eventTimes[ 2 ] - eventTimes[ 1 ]      when there are at least three events
        //          = horizon / 2                            otherwise


        if ( schedule.eventTimes.size() >= 3 )
        {
            return schedule.eventTimes[ 2 ] - schedule.eventTimes[ 1 ];
        }


        return schedule.horizon / 2.0;
    }


    double computeStanceDurationFromSchedule( const ContactSchedule & schedule )
    {


        // Reference: eq:locomotion-stance-duration-from-schedule
        // Companion: ../pseudocode/GaitScheduleLookup.md#computestancedurationfromschedule-pseudocode
        // pseudo-code:
        // t_N  = t_0 + horizon
        // T_st = 1/4 sum over legs i, sum over intervals k of ( t_{k+1} - t_k ) c_{i,k}


        const std::size_t N         = schedule.eventTimes.size();
        double            stanceSum = 0.0;

        for ( std::size_t k = 0; k < N && k < schedule.contacts.size(); ++k )
        {
            const double tNext = ( k + 1 < N ) ? schedule.eventTimes[ k + 1 ] : schedule.eventTimes[ 0 ] + schedule.horizon;

            for ( int leg = 0; leg < NUM_LEGS; ++leg )
            {
                if ( isLegInStance( schedule.contacts[ k ], leg ) )
                {
                    stanceSum += tNext - schedule.eventTimes[ k ];
                }
            }
        }


        return stanceSum / static_cast<double>( NUM_LEGS );
    }
}
