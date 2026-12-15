#pragma once
#include <cstdint>
#include <optional>
#include "locomotion_reference/Types.hpp"


namespace locomotion_reference
{

    // Queries of a contact schedule, shared by every node that reads the gait schedule so they agree on which legs are
    // in stance. contacts[ k ] holds from eventTimes[ k ] until eventTimes[ k + 1 ] (the last one until the end of
    // the horizon); a contact mask has bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance.


    /**
     * Determine whether a leg is in stance in a contact mask.
     *
     * @param contacts  Contact mask, bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance.
     * @param leg       Leg index, 0 FL, 1 FR, 2 RL, 3 RR.
     * @return          True when the leg is in stance.
     */
    bool isLegInStance( uint8_t contacts, int leg );

    /**
     * Compute the contact mask that holds at a time. Before eventTimes[ 0 ] this is contacts[ 0 ].
     *
     * @param schedule  Contact schedule, with at least one contact mask.
     * @param t         Query time, s (ROS time).
     * @return          The contact mask at time t.
     */
    uint8_t computeContactsAt( const ContactSchedule & schedule, double t );

    /**
     * Compute the next time after t at which a leg is in stance.
     *
     * @param schedule  Contact schedule.
     * @param leg       Leg index, 0 FL, 1 FR, 2 RL, 3 RR.
     * @param t         Query time, s (ROS time).
     * @return          The first event time after t whose mask has the leg in stance, s, or std::nullopt when there is
     *                  none within the schedule's horizon.
     */
    std::optional<double> computeNextTouchdownTime( const ContactSchedule & schedule, int leg, double t );

    /**
     * Compute the stance duration from the schedule. In a trot (duty factor 0.5) every phase is one stance, so it is
     * the time between two consecutive switches: eventTimes[ 1 ] and [ 2 ] (eventTimes[ 0 ] is the stamp, inside a
     * phase). With fewer events the horizon (one period) holds two phases.
     *
     * @param schedule  Contact schedule of a trot.
     * @return          Stance duration, s.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; live code uses computeStanceDurationFromSchedule. See CODE_REVIEW.md" )]]
    double computeStanceDuration( const ContactSchedule & schedule );

    /**
     * Compute the stance duration of any gait from its schedule (eq:locomotion-stance-duration-from-schedule): the
     * mean over the four legs of the summed stance time in the window. With a window of one period it equals
     * beta T for the stand, the walk and the trot.
     *
     * @param schedule  Contact schedule over one period.
     * @return          Stance duration, s.
     */
    double computeStanceDurationFromSchedule( const ContactSchedule & schedule );
}
