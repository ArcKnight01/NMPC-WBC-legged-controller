/**
Unit tests of the trot schedule (TrotGait) and the contact schedule queries (GaitScheduleLookup), against schedules
worked out by hand
*/

#include <gtest/gtest.h>

#include "locomotion_reference/Constants.hpp"
#include "locomotion_reference/GaitScheduleLookup.hpp"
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
