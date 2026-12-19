/**
The general gait schedule: any gait with one duty factor and per-leg phase offsets (stand, walk, trot)

Each leg is in stance during the first beta of its own cycle, shifted by its phase offset; the schedule lists the
contact mask at every touchdown and lift-off over a window of one period
*/

#include "locomotion_reference/gait_scheduler/GaitSchedule.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "locomotion_reference/Constants.hpp"


namespace locomotion_reference
{

    bool isGaitValid( double period, const GaitParameters & parameters )
    {


        // Reference: eq:locomotion-contact-mode (08.01 algorithmic pseudocode, invalid gait)
        // Companion: ../../pseudocode/GaitSchedule.md#isgaitvalid-pseudocode
        // pseudo-code:
        // valid = T > 0  and  0 < beta <= 1  and  four offsets, each 0 <= delta_i < 1


        bool isValid = period > 0.0 && parameters.dutyFactor > 0.0 && parameters.dutyFactor <= 1.0 &&
                       parameters.phaseOffsets.size() == static_cast<std::size_t>( NUM_LEGS );

        for ( std::size_t leg = 0; isValid && leg < parameters.phaseOffsets.size(); ++leg )
        {
            isValid = parameters.phaseOffsets[ leg ] >= 0.0 && parameters.phaseOffsets[ leg ] < 1.0;
        }


        return isValid;
    }


    GaitParameters getGaitPreset( const std::string & name )
    {


        // Reference: alg:locomotion-build-gait-schedule (08.01 "Stand, walk and trot", preset table)
        // Companion: ../../pseudocode/GaitSchedule.md#getgaitpreset-pseudocode
        // pseudo-code:
        // stand: beta = 1,    delta = [ 0, 0, 0, 0 ]
        // walk:  beta = 0.75, delta = [ 0.25, 0.75, 0, 0.5 ]     lateral sequence RL, FL, RR, FR
        // trot:  beta = 0.5,  delta = [ 0, 0.5, 0.5, 0 ]
        // pace:  beta = 0.5,  delta = [ 0, 0.5, 0, 0.5 ]        left pair, then right pair
        // bound: beta = 0.5,  delta = [ 0, 0, 0.5, 0.5 ]        front pair, then rear pair


        if ( name == "stand" )
        {
            return GaitParameters{ 1.0, { 0.0, 0.0, 0.0, 0.0 } };
        }
        if ( name == "walk" )
        {
            return GaitParameters{ 0.75, { 0.25, 0.75, 0.0, 0.5 } };
        }
        if ( name == "trot" )
        {
            return GaitParameters{ 0.5, { 0.0, 0.5, 0.5, 0.0 } };
        }
        if ( name == "pace" )
        {
            return GaitParameters{ 0.5, { 0.0, 0.5, 0.0, 0.5 } };
        }
        if ( name == "bound" )
        {
            return GaitParameters{ 0.5, { 0.0, 0.0, 0.5, 0.5 } };
        }


        throw std::invalid_argument( "Unknown gait preset '" + name + "': use stand, walk, trot, pace or bound" );
    }


    bool computeLegContact( double t, double period, double dutyFactor, double phaseOffset )
    {


        // Reference: eq:locomotion-gait-leg-phase, eq:locomotion-planned-contact
        // Companion: ../../pseudocode/GaitSchedule.md#computelegcontact-pseudocode
        // pseudo-code:
        // x     = t / T - delta_i
        // phi_i = x - floor( x + epsilon )          frac, a boundary counting as the new phase
        // c_i   = phi_i < beta


        const double x        = t / period - phaseOffset;
        const double legPhase = x - std::floor( x + GAIT_PHASE_EPSILON );


        return legPhase < dutyFactor;
    }


    uint8_t computeContactMask( double t, double period, const GaitParameters & parameters )
    {


        // Reference: eq:locomotion-contact-mode
        // Companion: ../../pseudocode/GaitSchedule.md#computecontactmask-pseudocode
        // pseudo-code:
        // mode = sum over legs i = 0 .. 3 ( FL FR RL RR ) of c_i( t ) 2^( 3 - i )


        uint8_t mask = 0;

        for ( int leg = 0; leg < NUM_LEGS; ++leg )
        {
            if ( computeLegContact( t, period, parameters.dutyFactor, parameters.phaseOffsets[ leg ] ) )
            {
                mask |= static_cast<uint8_t>( 1u << ( NUM_LEGS - 1 - leg ) );
            }
        }


        return mask;
    }


    std::vector<double> computeEventPhases( const GaitParameters & parameters )
    {


        // Reference: eq:locomotion-touchdown-times, eq:locomotion-lift-off-times (as phases of one period)
        // Companion: ../../pseudocode/GaitSchedule.md#computeeventphases-pseudocode
        // pseudo-code:
        // if beta = 1: no event
        // phases = { frac( delta_i ), frac( delta_i + beta ) for every leg i }      touchdown, lift-off
        //          frac( x ) = max( 0, x - floor( x + epsilon ) )
        // sort phases; merge phases closer than epsilon


        std::vector<double> phases;

        if ( parameters.dutyFactor >= 1.0 )
        {
            return phases;
        }


        for ( const double phaseOffset : parameters.phaseOffsets )
        {
            for ( const double x : { phaseOffset, phaseOffset + parameters.dutyFactor } )
            {
                phases.push_back( std::max( 0.0, x - std::floor( x + GAIT_PHASE_EPSILON ) ) );
            }
        }


        std::sort( phases.begin(), phases.end() );
        phases.erase( std::unique( phases.begin(), phases.end(), []( double a, double b ) { return b - a < GAIT_PHASE_EPSILON; } ),
                      phases.end() );


        return phases;
    }


    long long computeGaitPhaseIndex( double t, double period, const std::vector<double> & eventPhases )
    {


        // Reference: alg:locomotion-build-gait-schedule (absolute interval index, as the trot's phase ids)
        // Companion: ../../pseudocode/GaitSchedule.md#computegaitphaseindex-pseudocode
        // pseudo-code:
        // n     = floor( t / T + epsilon )                 the cycle
        // phi   = t / T - n                                the gait phase
        // if no event: return n
        // m     = number of event phases p with p <= phi + epsilon
        // index = M n + m - 1,                             M the number of event phases


        const long long cycle     = static_cast<long long>( std::floor( t / period + GAIT_PHASE_EPSILON ) );
        const double    gaitPhase = t / period - static_cast<double>( cycle );

        if ( eventPhases.empty() )
        {
            return cycle;
        }


        const long long eventsReached = std::count_if( eventPhases.begin(), eventPhases.end(),
                                                       [ gaitPhase ]( double phase ) { return phase <= gaitPhase + GAIT_PHASE_EPSILON; } );


        return static_cast<long long>( eventPhases.size() ) * cycle + eventsReached - 1;
    }


    ContactSchedule buildGaitSchedule( double t, double period, const GaitParameters & parameters )
    {


        // Reference: alg:locomotion-build-gait-schedule
        // Companion: ../../pseudocode/GaitSchedule.md#buildgaitschedule-pseudocode
        // pseudo-code:
        // p       = computeEventPhases( beta, delta ),  M = | p |
        // k       = computeGaitPhaseIndex( t, T, p )
        // t_0     = t,  c_0 = computeContactMask( t )
        // t_end   = t + T
        // for j = k + 1, k + 2, ... while t_j < t_end:          ( none when M = 0, the stand )
        //     t_j = ( floor( j / M ) + p[ j mod M ] ) T
        //     add event time t_j with mask computeContactMask( t_j )


        const std::vector<double> eventPhases = computeEventPhases( parameters );
        const long long           k           = computeGaitPhaseIndex( t, period, eventPhases );


        ContactSchedule schedule;
        schedule.horizon = period;
        schedule.eventTimes.push_back( t );
        schedule.contacts.push_back( computeContactMask( t, period, parameters ) );

        if ( eventPhases.empty() )
        {
            return schedule;
        }


        const long long M    = static_cast<long long>( eventPhases.size() );
        const double    tEnd = t + schedule.horizon;

        for ( long long j = k + 1;; ++j )
        {
            const long long cycle      = static_cast<long long>( std::floor( static_cast<double>( j ) / static_cast<double>( M ) ) );
            const double    eventTime  = ( static_cast<double>( cycle ) + eventPhases[ j - M * cycle ] ) * period;

            if ( eventTime >= tEnd )
            {
                break;
            }

            schedule.eventTimes.push_back( eventTime );
            schedule.contacts.push_back( computeContactMask( eventTime, period, parameters ) );
        }


        return schedule;
    }
}
