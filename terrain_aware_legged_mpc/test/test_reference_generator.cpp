// Unit tests of the reference generator, with no ROS running.

#include <algorithm>
#include <array>
#include <cmath>

#include <gtest/gtest.h>
#include <swing_leg_controller/GaitScheduler.h>

#include "terrain_aware_legged_mpc/MotionReference.hpp"
#include "terrain_aware_legged_mpc/ReferenceGenerator.hpp"


namespace tlm = terrain_aware_legged_mpc;


namespace
{

    tlm::ReferenceParameters getGo2Parameters()
    {
        tlm::ReferenceParameters parameters;
        parameters.standingJointPositions << 0.0, 0.72, -1.44, 0.0, 0.72, -1.44, 0.0, 0.72, -1.44, 0.0, 0.72, -1.44;


        return parameters;
    }


    tlm::BaseEstimate getEstimate( double time, double x, double y, double z, double yaw, double pitch, double roll )
    {
        tlm::BaseEstimate estimate;
        estimate.time     = time;
        estimate.position = Eigen::Vector3d( x, y, z );
        estimate.eulerZyx = Eigen::Vector3d( yaw, pitch, roll );


        return estimate;
    }


    tlm::CommandedTwist getCommand( double forward, double lateral, double yawRate )
    {
        tlm::CommandedTwist command;
        command.planarVelocity = Eigen::Vector2d( forward, lateral );
        command.yawRate        = yawRate;


        return command;
    }

}


TEST( ReferenceGenerator, HorizonLengthAndTiming )
{
    const tlm::ReferenceGenerator  generator( getGo2Parameters() );
    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( getEstimate( 42.0, 0, 0, 0.35, 0, 0, 0 ),
                                                                                   getCommand( 0, 0, 0 ), tlm::TerrainReference(),
                                                                                   tlm::ContactScheduleFunction() );


    ASSERT_EQ( reference.times.size(), 68u );
    EXPECT_EQ( reference.states.size(), reference.times.size() );
    EXPECT_EQ( reference.inputs.size(), reference.times.size() );
    EXPECT_EQ( reference.modes.size(), reference.times.size() );
    EXPECT_DOUBLE_EQ( reference.times.front(), 42.0 );
    EXPECT_NEAR( reference.times.back(), 43.0, 1e-12 );

    for ( std::size_t k = 1; k < reference.times.size(); k++ )
    {
        EXPECT_GT( reference.times[ k ], reference.times[ k - 1 ] );
        EXPECT_LE( reference.times[ k ] - reference.times[ k - 1 ], 0.015 + 1e-12 );
    }
}


TEST( ReferenceGenerator, ZeroCommandHoldsCurrentPose )
{
    const tlm::ReferenceGenerator  generator( getGo2Parameters() );
    const tlm::BaseEstimate        estimate  = getEstimate( 3.0, 1.2, -0.7, 0.35, 2.5, 0.0, 0.0 );
    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( estimate, getCommand( 0, 0, 0 ),
                                                                                   tlm::TerrainReference(),
                                                                                   tlm::ContactScheduleFunction() );


    for ( const tlm::StateVector & state : reference.states )
    {
        EXPECT_TRUE( state.head<6>().isZero() );
        EXPECT_TRUE( state.segment<3>( 6 ).isApprox( estimate.position ) );
        EXPECT_TRUE( state.segment<3>( 9 ).isApprox( estimate.eulerZyx ) );
        EXPECT_TRUE( state.tail<12>().isApprox( getGo2Parameters().standingJointPositions ) );
    }
}


TEST( ReferenceGenerator, ConstantForwardVelocityGivesStraightLine )
{
    const tlm::ReferenceGenerator  generator( getGo2Parameters() );
    const double                   yaw       = 0.7;
    const tlm::BaseEstimate        estimate  = getEstimate( 0.0, 1.0, 2.0, 0.35, yaw, 0, 0 );
    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( estimate, getCommand( 0.5, 0, 0 ),
                                                                                   tlm::TerrainReference(),
                                                                                   tlm::ContactScheduleFunction() );
    const Eigen::Vector2d          heading( std::cos( yaw ), std::sin( yaw ) );


    for ( std::size_t k = 0; k < reference.times.size(); k++ )
    {
        const double          elapsed  = reference.times[ k ] - estimate.time;
        const Eigen::Vector2d expected = estimate.position.head<2>() + 0.5 * elapsed * heading;

        EXPECT_TRUE( reference.states[ k ].segment<2>( 6 ).isApprox( expected, 1e-12 ) );
        EXPECT_NEAR( reference.states[ k ]( 9 ), yaw, 1e-12 );
        EXPECT_TRUE( reference.states[ k ].head<2>().isApprox( 0.5 * heading, 1e-12 ) );    // l_G / m = commanded world velocity
        EXPECT_DOUBLE_EQ( reference.states[ k ]( 2 ), 0.0 );
    }
    EXPECT_NEAR( ( reference.states.back().segment<2>( 6 ) - estimate.position.head<2>() ).norm(), 0.5, 1e-12 );
}


TEST( ReferenceGenerator, ConstantYawRateGivesArc )
{
    const tlm::ReferenceGenerator  generator( getGo2Parameters() );
    const double                   yaw       = -0.4;
    const double                   speed     = 0.5;
    const double                   yawRate   = 0.8;
    const tlm::BaseEstimate        estimate  = getEstimate( 0.0, 0.3, -0.2, 0.35, yaw, 0, 0 );
    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( estimate, getCommand( speed, 0, yawRate ),
                                                                                   tlm::TerrainReference(),
                                                                                   tlm::ContactScheduleFunction() );
    const double                   radius    = speed / yawRate;
    const Eigen::Vector2d          center    = estimate.position.head<2>() + radius * Eigen::Vector2d( -std::sin( yaw ), std::cos( yaw ) );


    for ( std::size_t k = 0; k < reference.times.size(); k++ )
    {
        const double elapsed = reference.times[ k ] - estimate.time;

        EXPECT_NEAR( ( reference.states[ k ].segment<2>( 6 ) - center ).norm(), radius, 1e-12 );
        EXPECT_NEAR( reference.states[ k ]( 9 ), yaw + yawRate * elapsed, 1e-12 );
    }

    // the arc length is speed x horizon, so the end point is at angle yawRate x horizon around the center
    const Eigen::Vector2d endPoint = center + radius * Eigen::Vector2d( std::sin( yaw + yawRate ), -std::cos( yaw + yawRate ) );
    EXPECT_TRUE( reference.states.back().segment<2>( 6 ).isApprox( endPoint, 1e-12 ) );
}


TEST( ReferenceGenerator, StartsAtEstimateAndReanchorsWhenEstimateJumps )
{
    const tlm::ReferenceGenerator generator( getGo2Parameters() );
    const tlm::CommandedTwist     command = getCommand( 0.4, 0.1, 0.3 );
    const tlm::BaseEstimate       before  = getEstimate( 10.00, 0.0, 0.0, 0.33, 0.1, 0.02, -0.01 );
    const tlm::BaseEstimate       after   = getEstimate( 10.01, 1.5, -0.8, 0.31, 1.4, -0.03, 0.04 );    // relocalization jump


    const tlm::ReferenceTrajectory first  = generator.buildReferenceTrajectory( before, command, tlm::TerrainReference(), tlm::ContactScheduleFunction() );
    const tlm::ReferenceTrajectory second = generator.buildReferenceTrajectory( after, command, tlm::TerrainReference(), tlm::ContactScheduleFunction() );


    EXPECT_TRUE( first.states.front().segment<3>( 6 ).isApprox( before.position ) );
    EXPECT_TRUE( first.states.front().segment<3>( 9 ).isApprox( before.eulerZyx ) );
    EXPECT_TRUE( second.states.front().segment<3>( 6 ).isApprox( after.position ) );
    EXPECT_TRUE( second.states.front().segment<3>( 9 ).isApprox( after.eulerZyx ) );
    EXPECT_DOUBLE_EQ( second.times.front(), after.time );

    // the whole second reference is the first one moved rigidly to the new anchor (in the plane)
    const Eigen::Rotation2Dd rotation( after.eulerZyx( 0 ) - before.eulerZyx( 0 ) );
    for ( std::size_t k = 0; k < first.times.size(); k++ )
    {
        const Eigen::Vector2d offsetFirst  = first.states[ k ].segment<2>( 6 ) - before.position.head<2>();
        const Eigen::Vector2d offsetSecond = second.states[ k ].segment<2>( 6 ) - after.position.head<2>();

        EXPECT_TRUE( offsetSecond.isApprox( rotation * offsetFirst, 1e-12 ) || offsetFirst.norm() < 1e-12 );
    }
}


TEST( ReferenceGenerator, HeadingComesFromEstimate )
{
    const tlm::ReferenceGenerator generator( getGo2Parameters() );
    const tlm::CommandedTwist     command = getCommand( 1.0, 0, 0 );


    const tlm::ReferenceTrajectory facingLeft = generator.buildReferenceTrajectory( getEstimate( 0, 0, 0, 0.35, M_PI / 2.0, 0, 0 ), command,
                                                                                    tlm::TerrainReference(), tlm::ContactScheduleFunction() );
    const tlm::ReferenceTrajectory facingBack = generator.buildReferenceTrajectory( getEstimate( 0, 0, 0, 0.35, M_PI, 0, 0 ), command,
                                                                                    tlm::TerrainReference(), tlm::ContactScheduleFunction() );
    const tlm::ReferenceTrajectory wrapped    = generator.buildReferenceTrajectory( getEstimate( 0, 0, 0, 0.35, 3.0 * M_PI, 0, 0 ), command,
                                                                                    tlm::TerrainReference(), tlm::ContactScheduleFunction() );


    EXPECT_TRUE( facingLeft.states.back().segment<2>( 6 ).isApprox( Eigen::Vector2d( 0.0, 1.0 ), 1e-12 ) );
    EXPECT_TRUE( facingBack.states.back().segment<2>( 6 ).isApprox( Eigen::Vector2d( -1.0, 0.0 ), 1e-12 ) );
    EXPECT_TRUE( wrapped.states.back().segment<2>( 6 ).isApprox( Eigen::Vector2d( -1.0, 0.0 ), 1e-12 ) );
    EXPECT_NEAR( wrapped.states.back()( 9 ), 3.0 * M_PI, 1e-12 );    // the unwrapped yaw is kept, not wrapped
}


TEST( ReferenceGenerator, PitchAndRollDoNotTiltTheCommand )
{
    const tlm::ReferenceGenerator  generator( getGo2Parameters() );
    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( getEstimate( 0, 0, 0, 0.35, 0.0, 0.3, 0.2 ),
                                                                                   getCommand( 1.0, 0, 0 ), tlm::TerrainReference(),
                                                                                   tlm::ContactScheduleFunction() );


    EXPECT_TRUE( reference.states.back().segment<2>( 6 ).isApprox( Eigen::Vector2d( 1.0, 0.0 ), 1e-12 ) );
    EXPECT_DOUBLE_EQ( reference.states.back()( 2 ), 0.0 );
}


TEST( ReferenceGenerator, HeightPitchRollConvergeToTerrainNominal )
{
    const tlm::ReferenceGenerator generator( getGo2Parameters() );
    tlm::TerrainReference         terrain;
    terrain.supportHeight = 0.10;
    terrain.pitch         = -0.05;


    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( getEstimate( 0, 0, 0, 0.30, 0, 0.1, 0.1 ),
                                                                                   getCommand( 0, 0, 0 ), terrain,
                                                                                   tlm::ContactScheduleFunction() );


    EXPECT_NEAR( reference.states.front()( 8 ), 0.30, 1e-12 );
    EXPECT_NEAR( reference.states.back()( 8 ), 0.45, 1e-12 );
    EXPECT_NEAR( reference.states.back()( 10 ), -0.05, 1e-12 );
    EXPECT_NEAR( reference.states.back()( 11 ), 0.0, 1e-12 );
}


TEST( ReferenceGenerator, StanceInputCompensatesGravity )
{
    const tlm::ReferenceGenerator  generator( getGo2Parameters() );
    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( getEstimate( 0, 0, 0, 0.35, 0, 0, 0 ),
                                                                                   getCommand( 0.3, 0, 0.2 ), tlm::TerrainReference(),
                                                                                   tlm::ContactScheduleFunction() );


    for ( std::size_t k = 0; k < reference.times.size(); k++ )
    {
        EXPECT_NEAR( reference.inputs[ k ].head<12>().sum(), 15.098 * 9.81, 1e-9 );
        EXPECT_TRUE( reference.inputs[ k ].tail<12>().isZero() );
        EXPECT_EQ( reference.modes[ k ], 15 );
    }
    EXPECT_TRUE( reference.modeSchedule.eventTimes.empty() );
    ASSERT_EQ( reference.modeSchedule.modeSequence.size(), 1u );
    EXPECT_EQ( reference.modeSchedule.modeSequence[ 0 ], 15 );
}


TEST( ReferenceGenerator, PassesThroughGaitSchedulerContactSchedule )
{
    swing_leg_controller::GaitParameters gaitParameters;
    gaitParameters.period       = 1.2;
    gaitParameters.dutyFactor   = 0.75;
    gaitParameters.phaseOffsets = { 0.25, 0.75, 0.0, 0.5 };    // FL, FR, RL, RR, as swing_leg_controller config/gait.yaml
    const swing_leg_controller::GaitScheduler gaitScheduler( gaitParameters );
    const double                              gaitStartTime = 5.0;


    const tlm::ContactScheduleFunction schedule = [ &gaitScheduler, gaitStartTime ]( double time ) -> tlm::ContactFlags
    {
        const std::array<swing_leg_controller::LegPhase, 4> phases = gaitScheduler.buildLegPhases( time - gaitStartTime );
        return tlm::ContactFlags{ phases[ 0 ].isInStance, phases[ 1 ].isInStance, phases[ 2 ].isInStance, phases[ 3 ].isInStance };
    };


    const tlm::ReferenceGenerator  generator( getGo2Parameters() );
    const tlm::ReferenceTrajectory reference = generator.buildReferenceTrajectory( getEstimate( 5.1, 0, 0, 0.35, 0, 0, 0 ),
                                                                                   getCommand( 0.3, 0, 0 ), tlm::TerrainReference(), schedule );


    for ( std::size_t k = 0; k < reference.times.size(); k++ )
    {
        const tlm::ContactFlags flags = schedule( reference.times[ k ] );
        const int               swing = static_cast<int>( std::count( flags.begin(), flags.end(), false ) );

        EXPECT_EQ( reference.modes[ k ], tlm::computeContactMode( flags ) );
        EXPECT_EQ( swing, 1 );    // duty factor 0.75 with offsets a quarter apart: exactly one foot in the air
        EXPECT_NEAR( reference.inputs[ k ].head<12>().sum(), 15.098 * 9.81, 1e-9 );
        for ( int i = 0; i < 4; i++ )
        {
            EXPECT_NEAR( reference.inputs[ k ]( 3 * i + 2 ), flags[ i ] ? 15.098 * 9.81 / 3.0 : 0.0, 1e-9 );
        }
    }

    // swing windows in gait time (mod 1.2 s): FL [0, 0.3), RR [0.3, 0.6), FR [0.6, 0.9), RL [0.9, 1.2);
    // the horizon covers gait time 0.1 to 1.1 s, so the switches inside it are at 0.3, 0.6 and 0.9 s
    ASSERT_EQ( reference.modeSchedule.eventTimes.size(), 3u );
    EXPECT_EQ( reference.modeSchedule.modeSequence.size(), 4u );
    EXPECT_NEAR( reference.modeSchedule.eventTimes[ 0 ], 5.3, 1e-6 );
    EXPECT_NEAR( reference.modeSchedule.eventTimes[ 1 ], 5.6, 1e-6 );
    EXPECT_NEAR( reference.modeSchedule.eventTimes[ 2 ], 5.9, 1e-6 );
}
