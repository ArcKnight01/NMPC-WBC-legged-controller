#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>


namespace locomotion_reference{

    /**
     * Queries of a GaitSchedule message, shared by every node that reads the schedule so they agree on which legs are
     * in stance. contacts[ k ] holds from event_times[ k ] until event_times[ k + 1 ] (the last one until the end of
     * the horizon); a contact mask has bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance.
     */

    /**
     * @return True when the leg ( 0 FL, 1 FR, 2 RL, 3 RR ) is in stance in the contact mask.
     */
    inline bool isLegInStance( uint8_t contacts, int leg ){
        return ( contacts >> ( 3 - leg ) ) & 1u;
    }


    /**
     * @return The contact mask at time t, s (ROS time). Before event_times[ 0 ] this is contacts[ 0 ].
     */
    inline uint8_t computeContactsAt( const traversability_aware_legged_interfaces::msg::GaitSchedule & schedule, double t ){
        std::size_t k = 0;
        while( k + 1 < schedule.event_times.size() && k + 1 < schedule.contacts.size() && schedule.event_times[ k + 1 ] <= t ){
            ++k;
        }
        return schedule.contacts[ k ];
    }


    /**
     * @return The first time after t at which the leg is in stance, or nothing within the schedule's horizon.
     */
    inline std::optional<double> computeNextTouchdownTime( const traversability_aware_legged_interfaces::msg::GaitSchedule & schedule,
                                                           int leg, double t ){
        for( std::size_t k = 0; k < schedule.event_times.size() && k < schedule.contacts.size(); ++k ){
            if( schedule.event_times[ k ] > t && isLegInStance( schedule.contacts[ k ], leg ) ){
                return schedule.event_times[ k ];
            }
        }
        return std::nullopt;
    }
}
