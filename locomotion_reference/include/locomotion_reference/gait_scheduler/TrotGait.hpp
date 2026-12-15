#pragma once
#include <vector>
#include "locomotion_reference/Types.hpp"


namespace locomotion_reference
{

    /// Tolerance on the duty factor and the phase offsets when checking that a gait is the trot.
    constexpr double TROT_PARAMETER_TOLERANCE = 1e-9;

    /// Added to t / ( T / 2 ) before rounding down, so a time exactly on a phase boundary (sim time lands on one every
    /// T / 2) counts as the new phase instead of the end of the old one, which floating-point rounding would otherwise give.
    constexpr double PHASE_BOUNDARY_EPSILON = 1e-9;


    /**
     * Determine whether a gait is the trot: duty factor 0.5 and phase offsets [ 0, 0.5, 0.5, 0 ] (FL FR RL RR), the
     * diagonal pairs alternating every half period with FL + RR first.
     *
     * @param dutyFactor    Fraction of the period each foot is on the ground.
     * @param phaseOffsets  Phase offset of each leg, FL FR RL RR, as a fraction of the period.
     * @return              True when the gait is the trot.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): TrotGait is used only by unit tests; the live scheduler uses buildGaitSchedule. See CODE_REVIEW.md" )]]
    bool isTrotGait( double dutyFactor, const std::vector<double> & phaseOffsets );

    /**
     * Compute the index of the trot phase (half period) that contains a time: even k is FL + RR, odd k is FR + RL.
     *
     * @param t           Time, s (ROS time).
     * @param halfPeriod  Half the gait period, s.
     * @return            Phase index k = floor( t / halfPeriod + PHASE_BOUNDARY_EPSILON ).
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): TrotGait is used only by unit tests; the live scheduler uses buildGaitSchedule. See CODE_REVIEW.md" )]]
    long long computeTrotPhaseIndex( double t, double halfPeriod );

    /**
     * Build the trot's contact schedule over one period from t: the current phase at t, then every later phase
     * boundary inside the window. Each boundary time comes straight from its index, so the current phase and the
     * boundaries always agree and nothing drifts.
     *
     * @param t       Start of the window, s (ROS time); the first event time.
     * @param period  Gait period, s; also the length of the window.
     * @return        The contact schedule: horizon = period, eventTimes = [ t, k + 1, k + 2, ... ] * T / 2 and the
     *                alternating trot contact masks.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): TrotGait is used only by unit tests; the live scheduler uses buildGaitSchedule. See CODE_REVIEW.md" )]]
    ContactSchedule buildTrotSchedule( double t, double period );
}
