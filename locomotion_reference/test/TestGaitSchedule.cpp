/**
Unit tests of the trot schedule (TrotGait) and the contact schedule queries (GaitScheduleLookup), against schedules
worked out by hand
*/

#include <gtest/gtest.h>
#include <stdexcept>

#include "locomotion_reference/Constants.hpp"
#include "locomotion_reference/GaitScheduleLookup.hpp"
#include "locomotion_reference/gait_scheduler/GaitSchedule.hpp"
#include "locomotion_reference/gait_scheduler/TrotGait.hpp"


namespace
{

    /**
     * Build the example trot schedule. t = 1.0 s, T = 0.6 s: T / 2 = 0.3 s, k = floor( 1.0 / 0.3 ) = 3 (odd, FR + RL), boundaries 1.2 and 1.5 inside ( 1.0, 1.6 )
     */
    locomotion_reference::ContactSchedule buildExampleSchedule()
    {
        return locomotion_reference::buildTrotSchedule( 1.0, 0.6 );
    }

}


TEST( TrotGait, AcceptsOnlyTheTrot )
{
    EXPECT_TRUE( locomotion_reference::isTrotGait( 0.5, { 0.0, 0.5, 0.5, 0.0 } ) );
    EXPECT_FALSE( locomotion_reference::isTrotGait( 0.6, { 0.0, 0.5, 0.5, 0.0 } ) );
    EXPECT_FALSE( locomotion_reference::isTrotGait( 0.5, { 0.0, 0.25, 0.5, 0.75 } ) );
    EXPECT_FALSE( locomotion_reference::isTrotGait( 0.5, { 0.0, 0.5, 0.5 } ) );
}


TEST( TrotGait, PhaseIndexCountsABoundaryAsTheNewPhase )
{
    // 0.6 / 0.3 is 2 in exact arithmetic but 1.9999999999999998 in floating point; the epsilon gives 2
    EXPECT_EQ( locomotion_reference::computeTrotPhaseIndex( 0.6, 0.3 ), 2 );
    EXPECT_EQ( locomotion_reference::computeTrotPhaseIndex( 0.59, 0.3 ), 1 );
    EXPECT_EQ( locomotion_reference::computeTrotPhaseIndex( 0.0, 0.3 ), 0 );
}


TEST( TrotGait, ScheduleMatchesTheHandWorkedExample )
{
    const locomotion_reference::ContactSchedule schedule = buildExampleSchedule();

    EXPECT_DOUBLE_EQ( schedule.horizon, 0.6 );
    ASSERT_EQ( schedule.eventTimes.size(), 3u );
    ASSERT_EQ( schedule.contacts.size(), 3u );

    EXPECT_NEAR( schedule.eventTimes[ 0 ], 1.0, 1e-12 );
    EXPECT_NEAR( schedule.eventTimes[ 1 ], 1.2, 1e-12 );
    EXPECT_NEAR( schedule.eventTimes[ 2 ], 1.5, 1e-12 );

    EXPECT_EQ( schedule.contacts[ 0 ], locomotion_reference::TROT_FR_RL_CONTACTS );
    EXPECT_EQ( schedule.contacts[ 1 ], locomotion_reference::TROT_FL_RR_CONTACTS );
    EXPECT_EQ( schedule.contacts[ 2 ], locomotion_reference::TROT_FR_RL_CONTACTS );
}


TEST( GaitScheduleLookup, ReadsEachLegFromTheContactMask )
{
    // 0b1001: FL and RR in stance
    EXPECT_TRUE( locomotion_reference::isLegInStance( 0b1001, 0 ) );
    EXPECT_FALSE( locomotion_reference::isLegInStance( 0b1001, 1 ) );
    EXPECT_FALSE( locomotion_reference::isLegInStance( 0b1001, 2 ) );
    EXPECT_TRUE( locomotion_reference::isLegInStance( 0b1001, 3 ) );
}


TEST( GaitScheduleLookup, ContactsAtATime )
{
    const locomotion_reference::ContactSchedule schedule = buildExampleSchedule();

    EXPECT_EQ( locomotion_reference::computeContactsAt( schedule, 0.5 ), locomotion_reference::TROT_FR_RL_CONTACTS );     // before the first event
    EXPECT_EQ( locomotion_reference::computeContactsAt( schedule, 1.1 ), locomotion_reference::TROT_FR_RL_CONTACTS );
    EXPECT_EQ( locomotion_reference::computeContactsAt( schedule, 1.2 ), locomotion_reference::TROT_FL_RR_CONTACTS );     // on a boundary: the new mask
    EXPECT_EQ( locomotion_reference::computeContactsAt( schedule, 1.55 ), locomotion_reference::TROT_FR_RL_CONTACTS );
}


TEST( GaitScheduleLookup, NextTouchdownTime )
{
    const locomotion_reference::ContactSchedule schedule = buildExampleSchedule();

    // FL swings now and lands at 1.2; FR is in stance now, lifts off at 1.2 and lands at 1.5
    EXPECT_NEAR( locomotion_reference::computeNextTouchdownTime( schedule, 0, 1.1 ).value(), 1.2, 1e-12 );
    EXPECT_NEAR( locomotion_reference::computeNextTouchdownTime( schedule, 1, 1.1 ).value(), 1.5, 1e-12 );

    // after 1.2 FL's next touchdown lies beyond the horizon
    EXPECT_FALSE( locomotion_reference::computeNextTouchdownTime( schedule, 0, 1.3 ).has_value() );
}


TEST( GaitScheduleLookup, StanceDuration )
{
    locomotion_reference::ContactSchedule schedule = buildExampleSchedule();

    EXPECT_NEAR( locomotion_reference::computeStanceDuration( schedule ), 0.3, 1e-12 );     // 1.5 - 1.2


    // with fewer than three events: half the horizon
    schedule.eventTimes.resize( 2 );
    schedule.contacts.resize( 2 );
    EXPECT_NEAR( locomotion_reference::computeStanceDuration( schedule ), 0.3, 1e-12 );     // 0.6 / 2
}


TEST( GaitSchedule, ValidityAndPresets )
{
    using locomotion_reference::getGaitPreset;
    using locomotion_reference::isGaitValid;

    EXPECT_TRUE( isGaitValid( 0.5, getGaitPreset( "stand" ) ) );
    EXPECT_TRUE( isGaitValid( 0.5, getGaitPreset( "walk" ) ) );
    EXPECT_TRUE( isGaitValid( 0.5, getGaitPreset( "trot" ) ) );
    EXPECT_FALSE( isGaitValid( 0.0, getGaitPreset( "trot" ) ) );
    EXPECT_FALSE( isGaitValid( 0.5, { 0.0, { 0.0, 0.5, 0.5, 0.0 } } ) );
    EXPECT_FALSE( isGaitValid( 0.5, { 0.5, { 0.0, 0.5, 1.0, 0.0 } } ) );
    EXPECT_FALSE( isGaitValid( 0.5, { 0.5, { 0.0, 0.5, 0.5 } } ) );
    EXPECT_THROW( getGaitPreset( "gallop" ), std::invalid_argument );
}


TEST( GaitSchedule, TrotEqualsTheTrotSchedule )
{
    // The general builder with the trot preset must reproduce buildTrotSchedule and the trot's phase index
    const auto   trot = locomotion_reference::getGaitPreset( "trot" );
    const auto   phases = locomotion_reference::computeEventPhases( trot );
    const double period = 0.6;

    for ( const double t : { 0.0, 0.3, 0.59, 0.6, 1.0, 1.2, 7.77, 123.456 } )
    {
        const auto general  = locomotion_reference::buildGaitSchedule( t, period, trot );
        const auto expected = locomotion_reference::buildTrotSchedule( t, period );

        ASSERT_EQ( general.eventTimes.size(), expected.eventTimes.size() ) << "t = " << t;
        for ( size_t k = 0; k < expected.eventTimes.size(); ++k )
        {
            EXPECT_NEAR( general.eventTimes[ k ], expected.eventTimes[ k ], 1e-9 ) << "t = " << t;
            EXPECT_EQ( general.contacts[ k ], expected.contacts[ k ] ) << "t = " << t;
        }
        EXPECT_EQ( locomotion_reference::computeGaitPhaseIndex( t, period, phases ),
                   locomotion_reference::computeTrotPhaseIndex( t, period / 2 ) ) << "t = " << t;
    }
}


TEST( GaitSchedule, WalkMatchesTheHandWorkedExample )
{
    // Walk, T = 1.0 s: events every 0.25 s; leg phases at t = 0.1: FL frac( 0.1 - 0.25 ) = 0.85 (swing),
    // FR 0.35, RL 0.1, RR 0.6 (stance) -> mask 0111 = 7. Swing order FL [ 0, 0.25 ), RR, FR, RL [ 0.75, 1 ): the
    // lateral sequence RL -> FL -> RR -> FR
    const auto walk     = locomotion_reference::getGaitPreset( "walk" );
    const auto schedule = locomotion_reference::buildGaitSchedule( 0.1, 1.0, walk );

    ASSERT_EQ( schedule.eventTimes.size(), 5u );    // window [ 0.1, 1.1 ): events 0.25, 0.5, 0.75, 1.0
    EXPECT_NEAR( schedule.eventTimes[ 1 ], 0.25, 1e-12 );
    EXPECT_NEAR( schedule.eventTimes[ 2 ], 0.5, 1e-12 );
    EXPECT_NEAR( schedule.eventTimes[ 3 ], 0.75, 1e-12 );
    EXPECT_EQ( schedule.contacts[ 0 ], 0b0111 );    // FL swing
    EXPECT_EQ( schedule.contacts[ 1 ], 0b1110 );    // RR swing
    EXPECT_EQ( schedule.contacts[ 2 ], 0b1011 );    // FR swing
    EXPECT_EQ( schedule.contacts[ 3 ], 0b1101 );    // RL swing
    EXPECT_NEAR( schedule.eventTimes[ 4 ], 1.0, 1e-12 );
    EXPECT_EQ( schedule.contacts[ 4 ], 0b0111 );    // FL swing again
    EXPECT_NEAR( locomotion_reference::computeStanceDurationFromSchedule( schedule ), 0.75, 1e-12 );
    EXPECT_EQ( locomotion_reference::computeGaitPhaseIndex( 0.1, 1.0, locomotion_reference::computeEventPhases( walk ) ), 0 );
    EXPECT_EQ( locomotion_reference::computeGaitPhaseIndex( 1.3, 1.0, locomotion_reference::computeEventPhases( walk ) ), 5 );
}


TEST( GaitSchedule, PaceAndBoundAlternateTheirPairs )
{
    // T = 0.6 s from t = 0.1: pace FL + RL ( 1010 = 10 ) until 0.3, then FR + RR ( 0101 = 5 ); bound FL + FR ( 12 ), then RL + RR ( 3 )
    const auto pace  = locomotion_reference::buildGaitSchedule( 0.1, 0.6, locomotion_reference::getGaitPreset( "pace" ) );
    const auto bound = locomotion_reference::buildGaitSchedule( 0.1, 0.6, locomotion_reference::getGaitPreset( "bound" ) );

    ASSERT_EQ( pace.eventTimes.size(), 3u );
    EXPECT_NEAR( pace.eventTimes[ 1 ], 0.3, 1e-12 );
    EXPECT_NEAR( pace.eventTimes[ 2 ], 0.6, 1e-12 );
    EXPECT_EQ( pace.contacts, ( std::vector<uint8_t>{ 0b1010, 0b0101, 0b1010 } ) );
    EXPECT_EQ( bound.contacts, ( std::vector<uint8_t>{ 0b1100, 0b0011, 0b1100 } ) );
    EXPECT_NEAR( locomotion_reference::computeStanceDurationFromSchedule( pace ), 0.3, 1e-12 );
    EXPECT_NEAR( locomotion_reference::computeStanceDurationFromSchedule( bound ), 0.3, 1e-12 );
}


TEST( GaitSchedule, StandIsOneFullStanceInterval )
{
    const auto schedule = locomotion_reference::buildGaitSchedule( 3.7, 0.5, locomotion_reference::getGaitPreset( "stand" ) );

    ASSERT_EQ( schedule.eventTimes.size(), 1u );
    EXPECT_EQ( schedule.contacts[ 0 ], 0b1111 );
    EXPECT_NEAR( locomotion_reference::computeStanceDurationFromSchedule( schedule ), 0.5, 1e-12 );
}


TEST( GaitScheduleLookup, StanceDurationFromScheduleEqualsTheTrotHalfPeriod )
{
    EXPECT_NEAR( locomotion_reference::computeStanceDurationFromSchedule( buildExampleSchedule() ), 0.3, 1e-12 );
}
