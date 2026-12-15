#pragma once
#include <string>
#include <vector>
#include "locomotion_reference/Types.hpp"


namespace locomotion_reference
{

    /// Added to a phase before comparing or rounding down, so a time exactly on a phase boundary counts as the new phase
    /// (the same tolerance as the trot's PHASE_BOUNDARY_EPSILON).
    constexpr double GAIT_PHASE_EPSILON = 1e-9;


    /**
     * Represents a periodic gait by the duty factor beta, common to all legs, and the per-leg phase offsets delta_i
     * (FL FR RL RR).
     *
     * Valid when isGaitValid accepts it together with the period; the period itself is held by the caller.
     *
     * @see design.md
     * @see ../../../pseudocode/GaitSchedule.md
     */
    struct GaitParameters
    {

        /// Duty factor beta: fraction of the period each foot is in stance, in ( 0, 1 ].
        double              dutyFactor = 0.5;

        /// Phase offset delta_i of each leg, FL FR RL RR, as a fraction of the period, in [ 0, 1 ).
        std::vector<double> phaseOffsets;
    };


    /**
     * Determine whether gait parameters describe a gait the general schedule can build: T > 0, 0 < beta <= 1 and four
     * offsets in [ 0, 1 ).
     *
     * @param period      Gait period T, s.
     * @param parameters  Duty factor and phase offsets.
     * @return            True when the gait is valid.
     */
    bool isGaitValid( double period, const GaitParameters & parameters );

    /**
     * Get the parameters of a named gait preset (08.01 "Stand, walk and trot").
     *
     * @param name  stand, walk, trot, pace or bound.
     * @return      ( beta, delta ): stand ( 1, [ 0, 0, 0, 0 ] ), walk ( 0.75, [ 0.25, 0.75, 0, 0.5 ] ),
     *              trot ( 0.5, [ 0, 0.5, 0.5, 0 ] ), pace ( 0.5, [ 0, 0.5, 0, 0.5 ] ), bound ( 0.5, [ 0, 0, 0.5, 0.5 ] ).
     * @throws std::invalid_argument for any other name.
     */
    GaitParameters getGaitPreset( const std::string & name );

    /**
     * Compute the planned contact of one leg at a time (08.01 planned contact): c_i = 1[ frac( t / T - delta_i ) < beta ].
     *
     * @param t            Time, s (ROS time; t_start = 0).
     * @param period       Gait period T, s.
     * @param dutyFactor   beta.
     * @param phaseOffset  delta_i.
     * @return             True when the leg is in stance.
     */
    bool computeLegContact( double t, double period, double dutyFactor, double phaseOffset );

    /**
     * Compute the contact mask at a time (eq:locomotion-contact-mode): sum_i c_i 2^( 3 - i ), FL the highest bit.
     *
     * @param t           Time, s.
     * @param period      Gait period T, s.
     * @param parameters  Duty factor and phase offsets.
     * @return            The 4-bit contact mask.
     */
    uint8_t computeContactMask( double t, double period, const GaitParameters & parameters );

    /**
     * Compute the sorted, distinct phases within one period at which some leg touches down or lifts off:
     * frac( delta_i ) and frac( delta_i + beta ); none when beta = 1.
     *
     * @param parameters  Duty factor and phase offsets.
     * @return            The event phases in [ 0, 1 ), ascending.
     */
    std::vector<double> computeEventPhases( const GaitParameters & parameters );

    /**
     * Compute the absolute index of the gait interval that contains a time: M floor( t / T ) + ( number of event phases
     * <= frac( t / T ) ) - 1, M the number of event phases; floor( t / T ) when there is no event.
     *
     * @param t            Time, s.
     * @param period       Gait period T, s.
     * @param eventPhases  computeEventPhases( parameters ).
     * @return             The interval index; for the trot it equals floor( t / ( T / 2 ) ).
     */
    long long computeGaitPhaseIndex( double t, double period, const std::vector<double> & eventPhases );

    /**
     * Build the contact schedule of any gait over one period from t (alg:locomotion-build-gait-schedule).
     *
     * @param t           Start of the window, s; the first event time.
     * @param period      Gait period T, s; also the window length.
     * @param parameters  Duty factor and phase offsets.
     * @return            horizon T, eventTimes [ t, events in ( t, t + T ) ], contacts the mask of each interval.
     */
    ContactSchedule buildGaitSchedule( double t, double period, const GaitParameters & parameters );
}
