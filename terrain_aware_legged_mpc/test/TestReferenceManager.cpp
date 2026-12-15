/**
Unit tests of the MPC reference generation (ReferenceManager), against values worked out by hand
*/

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include "locomotion_reference/foothold_planner/TerrainMap.hpp"
#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace
{

    terrain_aware_legged_mpc::ReferenceParameters buildExampleParameters()
    {
        terrain_aware_legged_mpc::ReferenceParameters parameters;
        parameters.timeStep               = 0.1;
        parameters.numberOfSteps          = 10;
        parameters.nominalBaseClearance      = 0.35;
        parameters.robotMass              = 15.0;
        parameters.gravity                = Eigen::Vector3d( 0.0, 0.0, -9.81 );
        parameters.standingJointPositions = Eigen::Matrix<double, 12, 1>::Constant( 0.5 );
        return parameters;
    }

}


TEST( ContactMode, EncodesAndDecodesEveryMode )
{
    // trot pairs: FL + RR = 0b1001 = 9, FR + RL = 0b0110 = 6
    EXPECT_EQ( terrain_aware_legged_mpc::computeContactModeFromFlags( { true, false, false, true } ), 9u );
    EXPECT_EQ( terrain_aware_legged_mpc::computeContactModeFromFlags( { false, true, true, false } ), 6u );

    for ( std::size_t mode = 0; mode < 16; mode++ )
    {
        EXPECT_EQ( terrain_aware_legged_mpc::computeContactModeFromFlags( terrain_aware_legged_mpc::computeContactFlagsFromMode( mode ) ), mode );
    }
}


TEST( ModeSchedule, PlannedScheduleKeepsSwitchTimesAndModes )
{
    const terrain_aware_legged_mpc::PlannedContactSchedule plannedContactSchedule{ 1.0, { 1.2, 1.5 }, { { false, true, true, false }, { true, false, false, true }, { false, true, true, false } } };

    const ocs2::ModeSchedule modeSchedule = terrain_aware_legged_mpc::buildOcs2ModeSchedule( plannedContactSchedule );

    // a stance phase before the window start, then the planned phases
    EXPECT_EQ( modeSchedule.eventTimes, ( std::vector<double>{ 1.0, 1.2, 1.5 } ) );
    EXPECT_EQ( modeSchedule.modeSequence, ( std::vector<std::size_t>{ 15, 6, 9, 6 } ) );
    EXPECT_EQ( modeSchedule.modeAtTime( 1.1 ), 6u );
}


TEST( ModeSchedule, UpdateKeepsTheLiftOffOfTheSwingInProgress )
{
    // trot, T/2 = 0.3 s. First message at 1.0 (inside the phase 0.9..1.2, mode 6); second at 1.25 (inside 1.2..1.5, mode 9)
    const terrain_aware_legged_mpc::ContactFlags frRl = { false, true, true, false };
    const terrain_aware_legged_mpc::ContactFlags flRr = { true, false, false, true };
    const terrain_aware_legged_mpc::PlannedContactSchedule first{ 1.0, { 1.2, 1.5 }, { frRl, flRr, frRl } };
    const terrain_aware_legged_mpc::PlannedContactSchedule second{ 1.25, { 1.5, 1.8 }, { flRr, frRl, flRr } };

    const terrain_aware_legged_mpc::PlannedContactSchedule merged = terrain_aware_legged_mpc::updatePlannedContactSchedule( first, second, 1.0 );

    // the switch at 1.2, where the swing in progress lifted off, is kept; no extra switch at 1.25
    EXPECT_DOUBLE_EQ( merged.windowStartTime, 1.0 );
    EXPECT_EQ( merged.switchTimes, ( std::vector<double>{ 1.2, 1.5, 1.8 } ) );
    ASSERT_EQ( merged.phaseContactFlags.size(), 4u );
    EXPECT_EQ( merged.phaseContactFlags[ 0 ], frRl );
    EXPECT_EQ( merged.phaseContactFlags[ 1 ], flRr );
    EXPECT_EQ( merged.phaseContactFlags[ 3 ], flRr );

    // a second message inside the same first phase keeps the earlier window start
    const terrain_aware_legged_mpc::PlannedContactSchedule soon{ 1.02, { 1.2, 1.5 }, { frRl, flRr, frRl } };
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::updatePlannedContactSchedule( first, soon, 1.0 ).windowStartTime, 1.0 );

    // history older than T_hist is dropped
    const terrain_aware_legged_mpc::PlannedContactSchedule late{ 3.0, { 3.3 }, { frRl, flRr } };
    const terrain_aware_legged_mpc::PlannedContactSchedule trimmed = terrain_aware_legged_mpc::updatePlannedContactSchedule( merged, late, 1.0 );
    EXPECT_DOUBLE_EQ( trimmed.windowStartTime, 3.0 );
    EXPECT_EQ( trimmed.switchTimes, ( std::vector<double>{ 3.3 } ) );
}


TEST( ModeSchedule, UpdateReplansASwitchAtTheWindowStart )
{
    // CTL-BUG-MPC-0099 (bag go2_terrain_course_custom_20261215_184145): at 136.788 the gait scheduler planned phase 456,
    // from 456 * 0.3 = 136.79999999999998, as all-stance; at 136.8 it planned the same phase as FL + RR. Keeping the
    // switch at 136.79999999999998 and adding t_w = 136.8 gave an all-stance phase of 2.8e-14 s
    const terrain_aware_legged_mpc::ContactFlags frRl      = { false, true, true, false };
    const terrain_aware_legged_mpc::ContactFlags flRr      = { true, false, false, true };
    const terrain_aware_legged_mpc::ContactFlags allStance = { true, true, true, true };
    const terrain_aware_legged_mpc::PlannedContactSchedule previous{ 136.2, { 136.5, 136.79999999999998, 137.1 }, { flRr, frRl, allStance, frRl } };
    const terrain_aware_legged_mpc::PlannedContactSchedule latest{ 136.8, { 137.1 }, { flRr, frRl } };

    const terrain_aware_legged_mpc::PlannedContactSchedule merged = terrain_aware_legged_mpc::updatePlannedContactSchedule( previous, latest, 1.0 );

    // the switch at 136.79999999999998 is re-planned at t_w: one switch there, with the latest first phase
    EXPECT_EQ( merged.switchTimes, ( std::vector<double>{ 136.5, 136.8, 137.1 } ) );
    ASSERT_EQ( merged.phaseContactFlags.size(), 4u );
    EXPECT_EQ( merged.phaseContactFlags[ 1 ], frRl );
    EXPECT_EQ( merged.phaseContactFlags[ 2 ], flRr );
    for ( std::size_t k = 1; k < merged.switchTimes.size(); ++k )
    {
        EXPECT_GT( merged.switchTimes[ k ] - merged.switchTimes[ k - 1 ], terrain_aware_legged_mpc::SWITCH_TIME_TOLERANCE );
    }
}


TEST( ModeSchedule, TemplateIsTiledFromTimeZero )
{
    // T = 0.6 s, modes 6 on [ 0, 0.3 ), 9 on [ 0.3, 0.6 ). At t_0 = 1.0 the cycle starting at 0.6 is in its second
    // half (mode 9, since 0.9); the phases starting at 1.2 (6), 1.5 (9) and 1.8 (6) lie in ( 1.0, 2.0 )
    const ocs2::legged_robot::ModeSequenceTemplate trotTemplate( { 0.0, 0.3, 0.6 }, { 6, 9 } );

    const ocs2::ModeSchedule modeSchedule = terrain_aware_legged_mpc::buildModeScheduleFromOcs2GaitTemplate( trotTemplate, 1.0, 2.0 );

    ASSERT_EQ( modeSchedule.eventTimes.size(), 3u );
    EXPECT_NEAR( modeSchedule.eventTimes[ 0 ], 1.2, 1e-12 );
    EXPECT_NEAR( modeSchedule.eventTimes[ 1 ], 1.5, 1e-12 );
    EXPECT_NEAR( modeSchedule.eventTimes[ 2 ], 1.8, 1e-12 );
    EXPECT_EQ( modeSchedule.modeSequence, ( std::vector<std::size_t>{ 9, 6, 9, 6 } ) );
}


TEST( BaseReference, StraightCommandAdvancesLinearly )
{
    const terrain_aware_legged_mpc::ReferenceParameters parameters = buildExampleParameters();
    const terrain_aware_legged_mpc::BaseEstimate        estimate{ 5.0, Eigen::Vector3d( 1.0, 2.0, 0.3 ), Eigen::Vector3d( M_PI / 2.0, 0.0, 0.0 ) };
    const terrain_aware_legged_mpc::VelocityCommand     command{ Eigen::Vector2d( 0.5, 0.0 ), 0.0 };

    const std::vector<terrain_aware_legged_mpc::BaseReferenceSample> trajectory = terrain_aware_legged_mpc::buildBaseReferenceTrajectory( estimate, command, { 0.0, 0.0, 0.0 }, parameters );

    // heading pi/2: forward is +y in W, 0.5 m/s for 1 s
    ASSERT_EQ( trajectory.size(), 11u );
    EXPECT_NEAR( trajectory.back().time, 6.0, 1e-12 );
    EXPECT_NEAR( trajectory.back().position( 0 ), 1.0, 1e-12 );
    EXPECT_NEAR( trajectory.back().position( 1 ), 2.5, 1e-12 );
    EXPECT_NEAR( trajectory.back().position( 2 ), 0.35, 1e-12 );
    EXPECT_NEAR( trajectory.back().planarVelocity( 1 ), 0.5, 1e-12 );
}

// eq:mpc-terrain-preview-footprint, eq:mpc-terrain-preview-correction
TEST( BaseReference, TerrainPreviewUsesFootprintHeightAndHeadingGrade )
{
    using namespace terrain_aware_legged_mpc;
    const ReferenceParameters parameters = buildExampleParameters();
    const TerrainPlane supportPlane{ 0.0, 0.0, 0.0 };
    const BaseEstimate estimate{ 5.0, Eigen::Vector3d( 0.0, 0.0, 0.35 ), Eigen::Vector3d::Zero() };
    const SpatialVelocityCommand command{ Eigen::Vector3d( 0.3, 0.0, 0.0 ), Eigen::Vector3d::Zero() };
    const Eigen::Vector2d mapOrigin( -1.0, -1.0 );
    constexpr double RESOLUTION = 0.05;
    Eigen::MatrixXf elevation( 41, 41 );
    for ( int row = 0; row < elevation.rows(); ++row )
    {
        elevation.row( row ).setConstant( 0.2 * ( mapOrigin.x() + row * RESOLUTION ) );
    }
    const locomotion_reference::TerrainMap map( mapOrigin, RESOLUTION, elevation, {}, {} );
    const TerrainPreview preview{ &map, Eigen::Vector2d( 0.2, 0.1 ), 0.02 };
    constexpr std::size_t STANCE = 15;
    const ocs2::ModeSchedule schedule( {}, { STANCE } );
    const auto references = buildMpcReferences( estimate, command, schedule, {}, supportPlane, parameters, preview );
    ASSERT_EQ( references.targetTrajectories.stateTrajectory.size(), 11u );
    const auto & states = references.targetTrajectories.stateTrajectory;
    EXPECT_NEAR( states.front()( 8 ), 0.35, 1e-12 );
    EXPECT_NEAR( states.front()( 10 ), 0.0, 1e-12 );
    EXPECT_NEAR( states.back()( 8 ), 0.39, 1e-7 );
    EXPECT_NEAR( states.back()( 10 ), -0.5 * std::atan( 0.2 ), 1e-7 );
    EXPECT_NEAR( states.back()( 11 ), 0.0, 1e-7 );
    for ( std::size_t k = 1; k < states.size(); ++k )
    {
        EXPECT_NEAR( states[ k ]( 2 ), ( states[ k ]( 8 ) - states[ k - 1 ]( 8 ) ) / parameters.timeStep, 1e-12 );
        EXPECT_LE( std::abs( states[ k ]( 2 ) ), 0.15 + 1e-12 );
    }

    const BaseEstimate acrossSlope{ 5.0, Eigen::Vector3d( 0.0, 0.0, 0.35 ), Eigen::Vector3d( M_PI / 2.0, 0.0, 0.0 ) };
    const VelocityCommand lateralCommand{ Eigen::Vector2d( 0.0, -0.3 ), 0.0 };
    const auto lateral = buildBaseReferenceTrajectory( acrossSlope, lateralCommand, supportPlane, parameters, preview );
    EXPECT_NEAR( lateral.back().position.z(), 0.39, 1e-7 );
    EXPECT_NEAR( lateral.back().pitch, 0.0, 1e-7 );
    EXPECT_NEAR( lateral.back().roll, -0.5 * std::atan( 0.2 ), 1e-7 );
}


TEST( BaseReference, TerrainPreviewFallsBackForAnUnobservedFootprintOrStandstill )
{
    using namespace terrain_aware_legged_mpc;
    const ReferenceParameters parameters = buildExampleParameters();
    const TerrainPlane supportPlane{ 0.04, 0.1, -0.12 };
    const BaseEstimate estimate{ 5.0, Eigen::Vector3d( 0.0, 0.0, 0.35 ), Eigen::Vector3d::Zero() };
    const Eigen::Vector2d mapOrigin( -1.0, -1.0 );
    const VelocityCommand command{ Eigen::Vector2d( 0.3, 0.0 ), 0.0 };
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( 41, 41, 0.4f );
    elevation.rightCols( 20 ).setConstant( std::numeric_limits<float>::quiet_NaN() );
    const locomotion_reference::TerrainMap unknownMap( mapOrigin, 0.05, elevation, {}, {} );
    const locomotion_reference::TerrainMap knownMap( mapOrigin, 0.05, Eigen::MatrixXf::Constant( 41, 41, 0.4f ), {}, {} );
    const TerrainPreview unknownPreview{ &unknownMap, Eigen::Vector2d( 0.2, 0.1 ), 0.0 };
    const TerrainPreview knownPreview{ &knownMap, Eigen::Vector2d( 0.2, 0.1 ), 0.0 };
    const auto baseline = buildBaseReferenceTrajectory( estimate, command, supportPlane, parameters );
    const auto unknown  = buildBaseReferenceTrajectory( estimate, command, supportPlane, parameters, unknownPreview );
    ASSERT_EQ( unknown.size(), baseline.size() );
    for ( std::size_t k = 0; k < baseline.size(); ++k )
    {
        EXPECT_EQ( unknown[ k ].position, baseline[ k ].position );
        EXPECT_DOUBLE_EQ( unknown[ k ].pitch, baseline[ k ].pitch );
        EXPECT_DOUBLE_EQ( unknown[ k ].roll, baseline[ k ].roll );
        EXPECT_DOUBLE_EQ( unknown[ k ].verticalVelocity, baseline[ k ].verticalVelocity );
    }

    const VelocityCommand stationaryCommand{ Eigen::Vector2d::Zero(), 0.0 };
    const auto stationary = buildBaseReferenceTrajectory( estimate, stationaryCommand, supportPlane, parameters, knownPreview );
    EXPECT_DOUBLE_EQ( stationary.back().position.z(), stationary.front().position.z() );
    EXPECT_DOUBLE_EQ( stationary.back().pitch, stationary.front().pitch );
}


TEST( BaseReference, PoseStepComposesThePrimitivesAtTheStartOfStepYaw )
{
    // yaw 0, v_cmd = ( 1, 0 ), yaw rate 1 rad/s, dt 0.1: the velocity uses the start yaw 0, so p = ( 0.1, 0 ), yaw = 0.1
    const terrain_aware_legged_mpc::PlanarReferencePose pose{ Eigen::Vector2d::Zero(), 0.0 };
    const terrain_aware_legged_mpc::VelocityCommand     command{ Eigen::Vector2d( 1.0, 0.0 ), 1.0 };

    const terrain_aware_legged_mpc::PlanarReferencePose nextPose = terrain_aware_legged_mpc::advancePlanarReferencePose( pose, command, 0.1 );

    EXPECT_NEAR( nextPose.position( 0 ), 0.1, 1e-12 );
    EXPECT_NEAR( nextPose.position( 1 ), 0.0, 1e-12 );
    EXPECT_NEAR( nextPose.yaw, 0.1, 1e-12 );
}


TEST( BaseReference, PoseStepMatchesTheTrajectorySamples )
{
    const terrain_aware_legged_mpc::ReferenceParameters parameters = buildExampleParameters();
    const terrain_aware_legged_mpc::BaseEstimate        estimate{ 0.0, Eigen::Vector3d( 0.2, -0.1, 0.3 ), Eigen::Vector3d( 0.4, 0.0, 0.0 ) };
    const terrain_aware_legged_mpc::VelocityCommand     command{ Eigen::Vector2d( 0.6, 0.2 ), 0.8 };

    const std::vector<terrain_aware_legged_mpc::BaseReferenceSample> trajectory = terrain_aware_legged_mpc::buildBaseReferenceTrajectory( estimate, command, { 0.0, 0.0, 0.0 }, parameters );

    terrain_aware_legged_mpc::PlanarReferencePose pose{ estimate.position.head<2>(), estimate.orientation( 0 ) };
    for ( int k = 0; k < parameters.numberOfSteps; k++ )
    {
        pose = terrain_aware_legged_mpc::advancePlanarReferencePose( pose, command, parameters.timeStep );

        EXPECT_NEAR( ( pose.position - trajectory[ k + 1 ].position.head<2>() ).norm(), 0.0, 1e-12 );
        EXPECT_NEAR( pose.yaw, trajectory[ k + 1 ].yaw, 1e-12 );
    }
}


TEST( BaseReference, SpatialCommandProjectsToPlanar )
{
    const terrain_aware_legged_mpc::SpatialVelocityCommand spatialCommand{ Eigen::Vector3d( 0.4, -0.2, 0.1 ), Eigen::Vector3d( 0.05, -0.03, 0.7 ) };

    const terrain_aware_legged_mpc::VelocityCommand command = terrain_aware_legged_mpc::getPlanarVelocityCommand( spatialCommand );

    EXPECT_DOUBLE_EQ( command.planarVelocity( 0 ), 0.4 );
    EXPECT_DOUBLE_EQ( command.planarVelocity( 1 ), -0.2 );
    EXPECT_DOUBLE_EQ( command.yawRate, 0.7 );
}


TEST( StateAndInputReference, ShareTheWeightAcrossStanceFeet )
{
    const terrain_aware_legged_mpc::ReferenceParameters parameters = buildExampleParameters();

    // trot: two stance feet carry m*g/2 = 73.575 N each, the swing feet nothing
    const Eigen::VectorXd inputReference = terrain_aware_legged_mpc::buildInputReference( { true, false, false, true }, parameters );

    EXPECT_NEAR( inputReference( 2 ), 73.575, 1e-9 );
    EXPECT_NEAR( inputReference.segment<3>( 3 ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( inputReference.segment<3>( 6 ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( inputReference( 11 ), 73.575, 1e-9 );
    EXPECT_NEAR( inputReference.tail<12>().norm(), 0.0, 1e-12 );

    // flight: no stance foot, no force
    EXPECT_NEAR( terrain_aware_legged_mpc::buildInputReference( { false, false, false, false }, parameters ).norm(), 0.0, 1e-12 );
}


TEST( StateAndInputReference, StateReferenceOrder )
{
    const terrain_aware_legged_mpc::ReferenceParameters  parameters = buildExampleParameters();
    const terrain_aware_legged_mpc::BaseReferenceSample sample{ 0.0, Eigen::Vector3d( 1.0, 2.0, 0.35 ), 0.3, 0.0, 0.0, Eigen::Vector2d( 0.5, -0.1 ), 0.0 };

    const Eigen::VectorXd stateReference = terrain_aware_legged_mpc::buildStateReferenceForSample( sample, parameters );

    ASSERT_EQ( stateReference.size(), 24 );
    EXPECT_DOUBLE_EQ( stateReference( 0 ), 0.5 );
    EXPECT_DOUBLE_EQ( stateReference( 1 ), -0.1 );
    EXPECT_DOUBLE_EQ( stateReference( 8 ), 0.35 );
    EXPECT_DOUBLE_EQ( stateReference( 9 ), 0.3 );
    EXPECT_DOUBLE_EQ( stateReference( 10 ), 0.0 );
    EXPECT_DOUBLE_EQ( stateReference( 23 ), 0.5 );
}


TEST( AngleUnwrapping, SelectsTheEquivalentAngleClosestToTheReference )
{
    EXPECT_NEAR( terrain_aware_legged_mpc::computeUnwrappedAngle( -3.1, 3.1 ), 2.0 * M_PI - 3.1, 1e-12 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeUnwrappedAngle( 0.1, 4.0 * M_PI ), 4.0 * M_PI + 0.1, 1e-12 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeUnwrappedAngle( 1.0, 0.0 ), 1.0, 1e-12 );

    // the yaw form gives the same answer
    EXPECT_NEAR( terrain_aware_legged_mpc::computeUnwrappedYaw( -3.1, 3.1 ), terrain_aware_legged_mpc::computeUnwrappedAngle( -3.1, 3.1 ), 1e-12 );
}


TEST( AngleUnwrapping, MatchesOcs2ModuloAngleWithReference )
{
    // OCS2's equivalent, a candidate for the shared placement; the two differ only exactly on the boundary
    // reference + pi / reference - pi, which this sweep avoids
    for ( double reference = -10.0; reference <= 10.0; reference += 0.37 )
    {
        for ( double angle = -20.0; angle <= 20.0; angle += 0.53 )
        {
            EXPECT_NEAR( terrain_aware_legged_mpc::computeUnwrappedAngle( angle, reference ), ocs2::moduloAngleWithReference( angle, reference ), 1e-9 );
        }
    }
}


TEST( TerrainPlane, FitsThePlaneThroughTheSupportPoints )
{
    // feet on the plane z = 0.1 + 0.2 x - 0.1 y, foot frames 0.02 m above it (the foot sphere)
    const auto surface = []( double x, double y ) { return 0.1 + 0.2 * x - 0.1 * y; };
    const std::array<Eigen::Vector3d, 4> supportPoints = { Eigen::Vector3d( 0.2, 0.15, surface( 0.2, 0.15 ) + 0.02 ),
                                                           Eigen::Vector3d( 0.2, -0.15, surface( 0.2, -0.15 ) + 0.02 ),
                                                           Eigen::Vector3d( -0.2, 0.15, surface( -0.2, 0.15 ) + 0.02 ),
                                                           Eigen::Vector3d( -0.2, -0.15, surface( -0.2, -0.15 ) + 0.02 ) };

    const terrain_aware_legged_mpc::TerrainPlane plane = terrain_aware_legged_mpc::computeTerrainPlaneFromFootPositions( supportPoints, 0.02 );

    EXPECT_NEAR( plane.height, 0.1, 1e-12 );
    EXPECT_NEAR( plane.slopeX, 0.2, 1e-12 );
    EXPECT_NEAR( plane.slopeY, -0.1, 1e-12 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeTerrainHeightAtPosition( plane, Eigen::Vector2d( 1.0, 2.0 ) ), surface( 1.0, 2.0 ), 1e-12 );
}


TEST( TerrainPlane, PitchAndRollAlignTheBaseZAxisWithTheNormal )
{
    const terrain_aware_legged_mpc::TerrainPlane plane{ 0.0, 0.2, -0.1 };
    const Eigen::Vector3d                        normal = terrain_aware_legged_mpc::computeTerrainNormal( plane );

    for ( double yaw : { 0.0, 0.7, 2.5, -1.9 } )
    {
        const Eigen::Vector2d pitchRoll = terrain_aware_legged_mpc::computeTerrainAlignedPitchRoll( plane, yaw );
        const Eigen::Matrix3d rotation  = ( Eigen::AngleAxisd( yaw, Eigen::Vector3d::UnitZ() ) * Eigen::AngleAxisd( pitchRoll( 0 ), Eigen::Vector3d::UnitY() )
                                          * Eigen::AngleAxisd( pitchRoll( 1 ), Eigen::Vector3d::UnitX() ) ).toRotationMatrix();

        EXPECT_NEAR( ( rotation.col( 2 ) - normal ).norm(), 0.0, 1e-12 );
    }

    // uphill along the heading: nose up (negative pitch); flat: no tilt
    EXPECT_LT( terrain_aware_legged_mpc::computeTerrainAlignedPitchRoll( { 0.0, 0.3, 0.0 }, 0.0 )( 0 ), 0.0 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeTerrainAlignedPitchRoll( { 0.0, 0.0, 0.0 }, 1.0 ).norm(), 0.0, 1e-12 );
}


TEST( TerrainPlane, BaseTrajectoryFollowsThePlane )
{
    const terrain_aware_legged_mpc::ReferenceParameters parameters = buildExampleParameters();
    const terrain_aware_legged_mpc::BaseEstimate        estimate{ 0.0, Eigen::Vector3d( 0.0, 0.0, 0.3 ), Eigen::Vector3d::Zero() };
    const terrain_aware_legged_mpc::VelocityCommand     command{ Eigen::Vector2d( 0.5, 0.0 ), 0.0 };
    const terrain_aware_legged_mpc::TerrainPlane        plane{ 0.05, 0.2, 0.0 };

    const std::vector<terrain_aware_legged_mpc::BaseReferenceSample> trajectory = terrain_aware_legged_mpc::buildBaseReferenceTrajectory( estimate, command, plane, parameters );

    // after 1 s at 0.5 m/s: x = 0.5, terrain 0.05 + 0.1 = 0.15, z_ref = 0.15 + 0.35; climbing at vz = 0.2 * 0.5
    EXPECT_NEAR( trajectory.back().position( 2 ), 0.5, 1e-12 );
    EXPECT_NEAR( trajectory.back().verticalVelocity, 0.1, 1e-12 );
    EXPECT_NEAR( trajectory.back().pitch, std::atan( -0.2 ), 1e-12 );
    EXPECT_NEAR( trajectory.back().roll, 0.0, 1e-12 );

    // the state reference carries the vertical velocity and the tilt
    const Eigen::VectorXd stateReference = terrain_aware_legged_mpc::buildStateReferenceForSample( trajectory.back(), parameters );
    EXPECT_NEAR( stateReference( 2 ), 0.1, 1e-12 );
    EXPECT_NEAR( stateReference( 10 ), std::atan( -0.2 ), 1e-12 );
}


TEST( TerrainPlane, SupportPositionsKeepWhereEachFootLastStood )
{
    const std::array<Eigen::Vector3d, 4> previous = { Eigen::Vector3d( 1, 0, 0 ), Eigen::Vector3d( 2, 0, 0 ), Eigen::Vector3d( 3, 0, 0 ), Eigen::Vector3d( 4, 0, 0 ) };
    const std::array<Eigen::Vector3d, 4> current  = { Eigen::Vector3d( 1, 1, 0 ), Eigen::Vector3d( 2, 1, 0.1 ), Eigen::Vector3d( 3, 1, 0.1 ), Eigen::Vector3d( 4, 1, 0 ) };

    const std::array<Eigen::Vector3d, 4> support = terrain_aware_legged_mpc::updateFootSupportPositions( previous, current, { true, false, false, true } );

    EXPECT_EQ( support[ 0 ], current[ 0 ] );
    EXPECT_EQ( support[ 1 ], previous[ 1 ] );
    EXPECT_EQ( support[ 2 ], previous[ 2 ] );
    EXPECT_EQ( support[ 3 ], current[ 3 ] );

    // option T2: a swing foot with a valid foothold is replaced by it; an invalid one keeps its support position
    const std::vector<terrain_aware_legged_mpc::Foothold> footholds = { { Eigen::Vector3d( 9, 9, 9 ), Eigen::Vector3d::UnitZ(), true },
                                                                        { Eigen::Vector3d( 5, 5, 0.2 ), Eigen::Vector3d::UnitZ(), true },
                                                                        { Eigen::Vector3d( 6, 6, 0.2 ), Eigen::Vector3d::UnitZ(), false },
                                                                        { Eigen::Vector3d( 9, 9, 9 ), Eigen::Vector3d::UnitZ(), true } };
    const std::array<Eigen::Vector3d, 4> points = terrain_aware_legged_mpc::buildTerrainSupportPoints( support, footholds, { true, false, false, true } );

    EXPECT_EQ( points[ 0 ], support[ 0 ] );
    EXPECT_EQ( points[ 1 ], footholds[ 1 ].position );
    EXPECT_EQ( points[ 2 ], support[ 2 ] );
    EXPECT_EQ( points[ 3 ], support[ 3 ] );

    // option T1 is the support positions themselves: no footholds changes nothing
    EXPECT_EQ( terrain_aware_legged_mpc::buildTerrainSupportPoints( support, {}, { false, false, false, false } ), support );
}


TEST( FootholdHeightBias, MeasuredOnLandedTouchdownsAndAppliedToValidFootholds )
{
    namespace mpc = terrain_aware_legged_mpc;

    // FL swings with a touchdown at 1.3 (map z 0.10); FR stands and has no usable foothold; RL swings without one
    std::vector<mpc::Foothold> footholds = { { Eigen::Vector3d( 0.4, 0.15, 0.10 ), Eigen::Vector3d::UnitZ(), true, 1.3 },
                                             { Eigen::Vector3d( 0.4, -0.15, 0.20 ), Eigen::Vector3d::UnitZ(), false },
                                             { Eigen::Vector3d( 0.0, 0.15, 0.30 ), Eigen::Vector3d::UnitZ(), false },
                                             { Eigen::Vector3d( 0.0, -0.15, 0.07 ), Eigen::Vector3d::UnitZ(), true, 1.6 } };
    mpc::TouchdownHeightRecord record = mpc::updateTouchdownHeightRecord( {}, footholds, { false, true, false, true }, 1.1 );
    ASSERT_TRUE( record.pending[ 0 ].has_value() );
    EXPECT_DOUBLE_EQ( record.pending[ 0 ]->height, 0.10 );
    EXPECT_FALSE( record.pending[ 1 ].has_value() );
    EXPECT_FALSE( record.landed[ 0 ].has_value() );

    // before the touchdown nothing has landed: no residual
    std::array<Eigen::Vector3d, 4> support = { Eigen::Vector3d( 0.4, 0.15, 0.16 ), Eigen::Vector3d( 0.2, -0.15, 0.08 ),
                                               Eigen::Vector3d( -0.2, 0.15, 0.08 ), Eigen::Vector3d( -0.2, -0.15, 0.08 ) };
    EXPECT_FALSE( mpc::computeFootholdHeightResidual( support, record, { false, true, false, true } ).has_value() );

    // after 1.3 FL stands on its planned touchdown: residual = 0.16 - 0.10 (estimator 6 cm above the map)
    record = mpc::updateTouchdownHeightRecord( record, {}, { true, false, false, true }, 1.35 );
    ASSERT_TRUE( record.landed[ 0 ].has_value() );
    EXPECT_FALSE( record.pending[ 0 ].has_value() );
    const std::optional<double> residual = mpc::computeFootholdHeightResidual( support, record, { true, false, false, true } );
    ASSERT_TRUE( residual.has_value() );
    EXPECT_NEAR( *residual, 0.06, 1e-12 );

    // lifting off forgets the landed touchdown
    EXPECT_FALSE( mpc::updateTouchdownHeightRecord( record, {}, { false, true, true, false }, 1.65 ).landed[ 0 ].has_value() );

    // first-order low-pass: one time constant covers 1 - 1/e of the gap; no residual or no time step holds; the limit clamps
    EXPECT_NEAR( mpc::updateFootholdHeightBias( 0.0, 0.06, 0.5, 0.5, 0.15 ), 0.06 * ( 1.0 - std::exp( -1.0 ) ), 1e-12 );
    EXPECT_DOUBLE_EQ( mpc::updateFootholdHeightBias( 0.03, std::nullopt, 0.01, 0.5, 0.15 ), 0.03 );
    EXPECT_DOUBLE_EQ( mpc::updateFootholdHeightBias( 0.03, 0.06, 0.0, 0.5, 0.15 ), 0.03 );
    EXPECT_DOUBLE_EQ( mpc::updateFootholdHeightBias( 0.0, 1.0, 100.0, 0.5, 0.15 ), 0.15 );

    // only valid footholds are shifted, on a copy
    const std::vector<mpc::Foothold> shifted = mpc::applyFootholdHeightBias( footholds, 0.05 );
    EXPECT_NEAR( shifted[ 0 ].position.z(), 0.15, 1e-12 );
    EXPECT_DOUBLE_EQ( shifted[ 1 ].position.z(), 0.20 );
    EXPECT_DOUBLE_EQ( footholds[ 0 ].position.z(), 0.10 );
}


TEST( FootholdHeightSource, StanceFeetPutsValidFootholdsOnThePlane )
{
    namespace mpc = terrain_aware_legged_mpc;

    // plane z = 0.1 + 0.2 x - 0.1 y; foothold heights become h( x, y ) + r_foot, xy, normal and touchdown time kept
    const mpc::TerrainPlane          plane     = { 0.1, 0.2, -0.1 };
    const Eigen::Vector3d            tilted    = Eigen::Vector3d( 0.1, 0.0, 1.0 ).normalized();
    const std::vector<mpc::Foothold> footholds = { { Eigen::Vector3d( 0.5, 0.2, 0.9 ), tilted, true, 1.3 },
                                                   { Eigen::Vector3d( 0.5, -0.2, 0.9 ), Eigen::Vector3d::UnitZ(), false } };
    const std::vector<mpc::Foothold> projected = mpc::projectFootholdsOntoTerrainPlane( footholds, plane, 0.02 );

    EXPECT_NEAR( projected[ 0 ].position.z(), 0.1 + 0.2 * 0.5 - 0.1 * 0.2 + 0.02, 1e-12 );
    EXPECT_EQ( projected[ 0 ].position.head<2>(), footholds[ 0 ].position.head<2>() );
    EXPECT_EQ( projected[ 0 ].normal, tilted );
    EXPECT_EQ( projected[ 0 ].touchdownTime, footholds[ 0 ].touchdownTime );
    EXPECT_DOUBLE_EQ( projected[ 1 ].position.z(), 0.9 );
}


TEST( SwingHeights, FirstUpcomingTouchdownTakesTheFootholdLaterOnesHold )
{
    // stance until 1.0, then trot phases 9, 6, 9, 6 switching at 1.3, 1.6, 1.9
    const ocs2::ModeSchedule modeSchedule( { 1.0, 1.3, 1.6, 1.9 }, { 15, 9, 6, 9, 6 } );
    const std::array<Eigen::Vector3d, 4> support = { Eigen::Vector3d( 0.2, 0.15, 0.02 ), Eigen::Vector3d( 0.2, -0.15, 0.02 ),
                                                     Eigen::Vector3d( -0.2, 0.15, 0.02 ), Eigen::Vector3d( -0.2, -0.15, 0.02 ) };
    const std::vector<terrain_aware_legged_mpc::Foothold> footholds = { { Eigen::Vector3d( 0.4, 0.15, 0.12 ), Eigen::Vector3d::UnitZ(), true },
                                                                        { Eigen::Vector3d( 0.4, -0.15, 0.07 ), Eigen::Vector3d::UnitZ(), true },
                                                                        { Eigen::Vector3d( 0.0, 0.15, 0.30 ), Eigen::Vector3d::UnitZ(), false },
                                                                        { Eigen::Vector3d( 0.0, -0.15, 0.07 ), Eigen::Vector3d::UnitZ(), true } };

    const terrain_aware_legged_mpc::SwingHeightSequences heights = terrain_aware_legged_mpc::buildSwingHeightSequences( modeSchedule, support, footholds, 1.1, 0.02 );

    // FR swings in phases 1 (touchdown 1.3, after t_0: the foothold) and 3 (touchdown 1.9: holds 0.05)
    EXPECT_NEAR( heights.liftOffHeights[ 1 ][ 1 ], 0.0, 1e-12 );
    EXPECT_NEAR( heights.touchDownHeights[ 1 ][ 1 ], 0.05, 1e-12 );
    EXPECT_NEAR( heights.liftOffHeights[ 1 ][ 2 ], 0.05, 1e-12 );
    EXPECT_NEAR( heights.liftOffHeights[ 1 ][ 3 ], 0.05, 1e-12 );
    EXPECT_NEAR( heights.touchDownHeights[ 1 ][ 3 ], 0.05, 1e-12 );

    // FL swings in phase 2 (the foothold) and in the last phase (no touchdown in the schedule: holds)
    EXPECT_NEAR( heights.touchDownHeights[ 0 ][ 1 ], 0.0, 1e-12 );
    EXPECT_NEAR( heights.touchDownHeights[ 0 ][ 2 ], 0.10, 1e-12 );
    EXPECT_NEAR( heights.liftOffHeights[ 0 ][ 4 ], 0.10, 1e-12 );
    EXPECT_NEAR( heights.touchDownHeights[ 0 ][ 4 ], 0.10, 1e-12 );

    // RL's foothold is invalid (flat-ground fallback): its swing stays at the lift-off height
    EXPECT_NEAR( heights.touchDownHeights[ 2 ][ 1 ], 0.0, 1e-12 );

    // a swing that touched down before t_0 does not take the foothold: FR's next one does
    const terrain_aware_legged_mpc::SwingHeightSequences later = terrain_aware_legged_mpc::buildSwingHeightSequences( modeSchedule, support, footholds, 1.4, 0.02 );
    EXPECT_NEAR( later.touchDownHeights[ 1 ][ 1 ], 0.0, 1e-12 );
    EXPECT_NEAR( later.touchDownHeights[ 1 ][ 3 ], 0.05, 1e-12 );

    // no footholds (terrain source T1): every height is the support height
    const terrain_aware_legged_mpc::SwingHeightSequences flat = terrain_aware_legged_mpc::buildSwingHeightSequences( modeSchedule, support, {}, 1.1, 0.02 );
    for ( std::size_t i = 0; i < 4; i++ )
    {
        for ( std::size_t k = 0; k < 5; k++ )
        {
            EXPECT_NEAR( flat.touchDownHeights[ i ][ k ], 0.0, 1e-12 );
        }
    }
}


TEST( ReferenceManager, FillUnknownFootholdsFromTheStanceFeetPlane )
{
    // stance feet on a plane z = 0.1 + 0.2 x (surface), foot frames r = 0.02 above it
    const double                         footRadius = 0.02;
    const std::array<Eigen::Vector3d, 4> support    = { Eigen::Vector3d( 0.2, 0.1, 0.14 + footRadius ), Eigen::Vector3d( 0.2, -0.1, 0.14 + footRadius ),
                                                        Eigen::Vector3d( -0.2, 0.1, 0.06 + footRadius ), Eigen::Vector3d( -0.2, -0.1, 0.06 + footRadius ) };
    const terrain_aware_legged_mpc::TerrainPlane plane = terrain_aware_legged_mpc::computeTerrainPlaneFromFootPositions( support, footRadius );

    // the building block: the plane height at the touchdown point, plus the foot radius
    const Eigen::Vector3d fallback = terrain_aware_legged_mpc::computeFallbackFootholdPosition( plane, Eigen::Vector2d( 0.5, 0.0 ), footRadius );
    EXPECT_NEAR( fallback.x(), 0.5, 1e-12 );
    EXPECT_NEAR( fallback.y(), 0.0, 1e-12 );
    EXPECT_NEAR( fallback.z(), 0.1 + 0.2 * 0.5 + footRadius, 1e-12 );

    // only the unknown foothold is filled; a rejected (invalid, known) one is left unchanged
    std::vector<terrain_aware_legged_mpc::Foothold> footholds = { { Eigen::Vector3d( 0.5, 0.0, -9.0 ), Eigen::Vector3d( 0.6, 0.0, 0.8 ), false },
                                                                  { Eigen::Vector3d( 0.4, 0.0, 0.3 ), Eigen::Vector3d::UnitZ(), true },
                                                                  { Eigen::Vector3d( 0.1, 0.0, 0.3 ), Eigen::Vector3d::UnitZ(), false },
                                                                  { Eigen::Vector3d( 0.0, 0.0, 0.3 ), Eigen::Vector3d::UnitZ(), true } };
    footholds[ 0 ].isUnknown = true;
    const std::vector<terrain_aware_legged_mpc::Foothold> filled = terrain_aware_legged_mpc::fillUnknownFootholds( footholds, support, footRadius );

    EXPECT_TRUE( filled[ 0 ].isValid );
    EXPECT_TRUE( filled[ 0 ].isFallback );
    EXPECT_NEAR( filled[ 0 ].position.z(), fallback.z(), 1e-12 );
    EXPECT_EQ( filled[ 0 ].normal, Eigen::Vector3d::UnitZ() );
    EXPECT_FALSE( filled[ 2 ].isValid );
    EXPECT_FALSE( filled[ 2 ].isFallback );
    EXPECT_EQ( filled[ 2 ].position, footholds[ 2 ].position );
    EXPECT_EQ( filled[ 1 ].position, footholds[ 1 ].position );
}


TEST( ContactNormal, FirstTouchdownTimeIsTheFirstSwingToStanceEventAfterTheStart )
{
    // stance until 1.0, then trot phases 9 (FL, RR stance), 6 (FR, RL stance), 9, 6 switching at 1.3, 1.6, 1.9
    const ocs2::ModeSchedule modeSchedule( { 1.0, 1.3, 1.6, 1.9 }, { 15, 9, 6, 9, 6 } );

    // FR swings in 9 ( 1.0 .. 1.3 ): touchdown 1.3; FL swings in 6 ( 1.3 .. 1.6 ): touchdown 1.6
    EXPECT_NEAR( *terrain_aware_legged_mpc::computeFirstTouchdownTime( modeSchedule, 1, 1.1 ), 1.3, 1e-12 );
    EXPECT_NEAR( *terrain_aware_legged_mpc::computeFirstTouchdownTime( modeSchedule, 0, 1.1 ), 1.6, 1e-12 );

    // after FR's first touchdown the next one counts (strictly after t_0)
    EXPECT_NEAR( *terrain_aware_legged_mpc::computeFirstTouchdownTime( modeSchedule, 1, 1.3 ), 1.9, 1e-12 );

    // FL's swing in the last phase has no touchdown in the schedule
    EXPECT_FALSE( terrain_aware_legged_mpc::computeFirstTouchdownTime( modeSchedule, 0, 1.7 ).has_value() );

    // all stance: no touchdown
    EXPECT_FALSE( terrain_aware_legged_mpc::computeFirstTouchdownTime( ocs2::ModeSchedule( {}, { 15 } ), 2, 0.0 ).has_value() );
}


TEST( ContactNormal, FootholdNormalUsableOnlyWhenMeasuredAndUpward )
{
    const Eigen::Vector3d tilted = Eigen::Vector3d( -0.3, 0.0, 1.0 ).normalized();

    terrain_aware_legged_mpc::Foothold foothold{ Eigen::Vector3d( 0.4, 0.15, 0.1 ), tilted, true };
    EXPECT_TRUE( terrain_aware_legged_mpc::isFootholdNormalUsable( foothold ) );

    foothold.isValid = false;
    EXPECT_FALSE( terrain_aware_legged_mpc::isFootholdNormalUsable( foothold ) );

    foothold.isValid   = true;
    foothold.isUnknown = true;
    EXPECT_FALSE( terrain_aware_legged_mpc::isFootholdNormalUsable( foothold ) );

    foothold.isUnknown  = false;
    foothold.isFallback = true;
    EXPECT_FALSE( terrain_aware_legged_mpc::isFootholdNormalUsable( foothold ) );

    foothold.isFallback = false;
    foothold.normal     = -tilted;      // downward
    EXPECT_FALSE( terrain_aware_legged_mpc::isFootholdNormalUsable( foothold ) );
}


TEST( ContactNormal, FootholdNormalFromTheFirstTouchdownOnPlaneNormalBefore )
{
    const Eigen::Vector3d footholdNormal = Eigen::Vector3d( -0.3, 0.0, 1.0 ).normalized();
    const Eigen::Vector3d planeNormal    = Eigen::Vector3d::UnitZ();

    EXPECT_NEAR( ( terrain_aware_legged_mpc::selectContactNormal( footholdNormal, true, 1.3, planeNormal, 1.2 ) - planeNormal ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( terrain_aware_legged_mpc::selectContactNormal( footholdNormal, true, 1.3, planeNormal, 1.3 ) - footholdNormal ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( terrain_aware_legged_mpc::selectContactNormal( footholdNormal, true, 1.3, planeNormal, 2.0 ) - footholdNormal ).norm(), 0.0, 1e-12 );

    // not usable, or no touchdown: the plane normal
    EXPECT_NEAR( ( terrain_aware_legged_mpc::selectContactNormal( footholdNormal, false, 1.3, planeNormal, 2.0 ) - planeNormal ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( terrain_aware_legged_mpc::selectContactNormal( footholdNormal, true, std::nullopt, planeNormal, 2.0 ) - planeNormal ).norm(), 0.0, 1e-12 );
}


TEST( StandUp, ProgressBlendAndRampsMatchTheHandWorkedValues )
{
    namespace mpc = terrain_aware_legged_mpc;

    // t_a = 10 s, T_up = 2 s: u( 9 ) = 0, u( 11 ) = 0.5, u( 13 ) = 1
    EXPECT_DOUBLE_EQ( mpc::computeStandUpProgress( 9.0, 10.0, 2.0 ), 0.0 );
    EXPECT_DOUBLE_EQ( mpc::computeStandUpProgress( 11.0, 10.0, 2.0 ), 0.5 );
    EXPECT_DOUBLE_EQ( mpc::computeStandUpProgress( 13.0, 10.0, 2.0 ), 1.0 );

    // sigma( 0.5 ) = 0.75 - 0.25 = 0.5,  sigma'( 0.5 ) = 1.5;  ends at rest
    EXPECT_DOUBLE_EQ( mpc::computeStandUpBlend( 0.0 ), 0.0 );
    EXPECT_DOUBLE_EQ( mpc::computeStandUpBlend( 0.5 ), 0.5 );
    EXPECT_DOUBLE_EQ( mpc::computeStandUpBlend( 1.0 ), 1.0 );
    EXPECT_DOUBLE_EQ( mpc::computeStandUpBlendRate( 0.0 ), 0.0 );
    EXPECT_DOUBLE_EQ( mpc::computeStandUpBlendRate( 0.5 ), 1.5 );
    EXPECT_DOUBLE_EQ( mpc::computeStandUpBlendRate( 1.0 ), 0.0 );

    // z_a = 0.10, z_nom = 0.35: z_up( sigma = 0.5 ) = 0.225;  dz_up = 0.25 * 1.5 / 2 = 0.1875 m/s
    EXPECT_NEAR( mpc::computeStandUpClearance( 0.10, 0.35, 0.5 ), 0.225, 1e-12 );
    EXPECT_NEAR( mpc::computeStandUpVerticalVelocity( 0.10, 0.35, 2.0, 1.5 ), 0.1875, 1e-12 );

    const Eigen::Matrix<double, 12, 1> jointReference = mpc::computeStandUpJointReference( Eigen::Matrix<double, 12, 1>::Constant( 1.0 ),
                                                                                           Eigen::Matrix<double, 12, 1>::Constant( 0.5 ), 0.5 );
    EXPECT_TRUE( jointReference.isApprox( Eigen::Matrix<double, 12, 1>::Constant( 0.75 ) ) );
}


TEST( StandUp, StanceIsHeldUntilTheEnd )
{
    // planned trot: 9 before 1.0, 6 until 1.25, 9 until 1.5, 6 after; t_end = 1.3
    const ocs2::ModeSchedule planned( { 1.0, 1.25, 1.5 }, { 9, 6, 9, 6 } );
    const ocs2::ModeSchedule held = terrain_aware_legged_mpc::holdStanceModeUntil( planned, 1.3 );

    ASSERT_EQ( held.eventTimes.size(), 2u );
    EXPECT_DOUBLE_EQ( held.eventTimes[ 0 ], 1.3 );
    EXPECT_DOUBLE_EQ( held.eventTimes[ 1 ], 1.5 );
    EXPECT_EQ( held.modeSequence, ( std::vector<size_t>{ 15, 9, 6 } ) );
    EXPECT_EQ( held.modeAtTime( 1.1 ), 15u );
    EXPECT_EQ( held.modeAtTime( 1.4 ), planned.modeAtTime( 1.4 ) );
}


TEST( StandUp, TargetTrajectoriesRampFromTheAnchor )
{
    namespace mpc = terrain_aware_legged_mpc;
    const mpc::ReferenceParameters parameters = buildExampleParameters();

    // flat plane at h = 0.05: z_ref = 0.40 at every knot before the stand-up
    const mpc::BaseEstimate     baseEstimate{ 10.0, Eigen::Vector3d( 0.0, 0.0, 0.15 ), Eigen::Vector3d::Zero() };
    const mpc::VelocityCommand  velocityCommand{ Eigen::Vector2d::Zero(), 0.0 };
    const mpc::TerrainPlane     terrainPlane{ 0.05, 0.0, 0.0 };
    const auto                  baseTrajectory = mpc::buildBaseReferenceTrajectory( baseEstimate, velocityCommand, terrainPlane, parameters );
    const ocs2::ModeSchedule    modeSchedule( {}, { 15 } );
    const ocs2::TargetTrajectories targets = mpc::buildOcs2TargetTrajectories( baseTrajectory, modeSchedule, parameters );

    // t_a = 10, T_up = 0.5, z_a = 0.10, q_a = 1.0: knots at 10.0 ... 11.0 every 0.1
    const mpc::StandUpReference standUp{ 10.0, 0.5, 0.10, Eigen::Matrix<double, 12, 1>::Constant( 1.0 ) };
    const ocs2::TargetTrajectories ramped = mpc::applyStandUpToTargetTrajectories( targets, standUp, parameters );

    // knot 0 ( u = 0 ): z = h + z_a = 0.15, vz = 0, q = q_a
    EXPECT_NEAR( ramped.stateTrajectory[ 0 ]( 8 ), 0.15, 1e-12 );
    EXPECT_NEAR( ramped.stateTrajectory[ 0 ]( 2 ), 0.0, 1e-12 );
    EXPECT_TRUE( ramped.stateTrajectory[ 0 ].segment<12>( 12 ).isApprox( Eigen::Matrix<double, 12, 1>::Constant( 1.0 ) ) );

    // knot 2 ( t = 10.2, u = 0.4 ): sigma = 0.352, z = 0.05 + 0.10 + 0.25 * 0.352 = 0.238, vz = 0.25 * 1.44 / 0.5 = 0.72
    EXPECT_NEAR( ramped.stateTrajectory[ 2 ]( 8 ), 0.238, 1e-9 );
    EXPECT_NEAR( ramped.stateTrajectory[ 2 ]( 2 ), 0.72, 1e-9 );
    EXPECT_NEAR( ramped.stateTrajectory[ 2 ]( 12 ), 1.0 - 0.5 * 0.352, 1e-9 );

    // knots from t_a + T_up on are unchanged; inputs are unchanged everywhere
    for ( size_t k = 5; k < ramped.timeTrajectory.size(); ++k )
    {
        EXPECT_TRUE( ramped.stateTrajectory[ k ].isApprox( targets.stateTrajectory[ k ] ) ) << "k = " << k;
    }
    for ( size_t k = 0; k < ramped.timeTrajectory.size(); ++k )
    {
        EXPECT_TRUE( ramped.inputTrajectory[ k ].isApprox( targets.inputTrajectory[ k ] ) ) << "k = " << k;
    }
}


// ---------------------------------------------------------------- our swing curve ( eq:mpc-swing-height-reference-ours )

TEST( SwingSegment, CurveMatchesTheHandWorkedValues )
{
    // 10 cm step up, h = 0.08: apex ( 0 + 0.10 ) / 2 + 0.08 = 0.13 m, 3 cm above the upper tread (OCS2: min + 0.08 = 0.08)
    const terrain_aware_legged_mpc::SwingSegment segment{ 1.0, 1.25, 0.0, 0.10, 0.08 };

    const auto [ zMid, rateMid ] = terrain_aware_legged_mpc::computeSwingSegmentHeightReference( segment, 1.125 );
    EXPECT_NEAR( zMid, 0.13, 1e-12 );
    EXPECT_NEAR( rateMid, 6.0 * 0.5 * 0.5 * 0.10 / 0.25, 1e-12 );      // alpha'( 1/2 ) dz / T; g'( 1/2 ) = 0

    const auto [ zStart, rateStart ] = terrain_aware_legged_mpc::computeSwingSegmentHeightReference( segment, 1.0 );
    const auto [ zEnd, rateEnd ]     = terrain_aware_legged_mpc::computeSwingSegmentHeightReference( segment, 1.25 );
    EXPECT_NEAR( zStart, 0.0, 1e-12 );
    EXPECT_NEAR( zEnd, 0.10, 1e-12 );
    EXPECT_NEAR( rateStart, 0.0, 1e-12 );
    EXPECT_NEAR( rateEnd, 0.0, 1e-12 );

    // outside the swing the time is clamped to its ends
    EXPECT_NEAR( terrain_aware_legged_mpc::computeSwingSegmentHeightReference( segment, 0.9 ).first, 0.0, 1e-12 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeSwingSegmentHeightReference( segment, 1.4 ).first, 0.10, 1e-12 );
}


TEST( SwingSegment, ApexSelection )
{
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::selectSwingSegmentApexHeight( true, 0.15, 0.08 ), 0.15 );
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::selectSwingSegmentApexHeight( true, 0.0, 0.08 ), 0.08 );     // not given
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::selectSwingSegmentApexHeight( false, 0.15, 0.08 ), 0.08 );
}


TEST( SwingSegment, LiftOffTimesAndFootholdApexOnATrot )
{
    // FL swings in phases 0 ( mode 6, until 0.25 ) and 2 ( 0.5 to 0.75 ); stance after 1.0
    const ocs2::ModeSchedule modeSchedule( { 0.25, 0.5, 0.75, 1.0 }, { 6, 9, 6, 9, 15 } );

    // running swing ( k = 0 ): t_lo = t_td - duration of the next swing = 0.25 - 0.25 = 0; later swing: the event before it
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::computeSwingLiftOffTime( modeSchedule, 0, 0, 0.25, 0.1 ), 0.0 );
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::computeSwingLiftOffTime( modeSchedule, 0, 2, 0.75, 0.1 ), 0.5 );

    // with no later swing of the leg: t_0
    const ocs2::ModeSchedule singleSwing( { 0.25 }, { 6, 15 } );
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::computeSwingLiftOffTime( singleSwing, 0, 0, 0.25, 0.1 ), 0.1 );

    // the foothold of FL lands at 0.75 with apex 0.15: only that swing gets it
    std::array<Eigen::Vector3d, 4> supportPositions;
    supportPositions.fill( Eigen::Vector3d( 0.0, 0.0, 0.02 ) );
    std::vector<terrain_aware_legged_mpc::Foothold> footholds( 4, terrain_aware_legged_mpc::Foothold{ Eigen::Vector3d( 0.3, 0.0, 0.12 ), Eigen::Vector3d::UnitZ(), false } );
    footholds[ 0 ].isValid         = true;
    footholds[ 0 ].touchdownTime   = 0.75;
    footholds[ 0 ].swingApexHeight = 0.15;

    const auto heights  = terrain_aware_legged_mpc::buildSwingHeightSequences( modeSchedule, supportPositions, footholds, 0.1, 0.02 );
    const auto segments = terrain_aware_legged_mpc::buildSwingSegments( modeSchedule, heights, footholds, 0.1, 0.08 );

    ASSERT_EQ( segments[ 0 ].size(), 2u );
    EXPECT_DOUBLE_EQ( segments[ 0 ][ 0 ].liftOffTime, 0.0 );
    EXPECT_DOUBLE_EQ( segments[ 0 ][ 0 ].apexHeight, 0.08 );
    EXPECT_DOUBLE_EQ( segments[ 0 ][ 1 ].liftOffTime, 0.5 );
    EXPECT_DOUBLE_EQ( segments[ 0 ][ 1 ].touchdownTime, 0.75 );
    EXPECT_DOUBLE_EQ( segments[ 0 ][ 1 ].apexHeight, 0.15 );
    EXPECT_NEAR( segments[ 0 ][ 1 ].touchdownHeight, 0.10, 1e-12 );      // foothold z - foot radius
    EXPECT_NEAR( segments[ 0 ][ 1 ].liftOffHeight, 0.0, 1e-12 );

    // FR ( mode 9 swings FR and RL ): two swings, nominal apex
    ASSERT_EQ( segments[ 1 ].size(), 2u );
    EXPECT_DOUBLE_EQ( segments[ 1 ][ 0 ].liftOffTime, 0.25 );
    EXPECT_DOUBLE_EQ( segments[ 1 ][ 1 ].apexHeight, 0.08 );
}


TEST( ReferenceManager, WeightedTerrainAttitudeScalesEachAxis )
{
    // eq:mpc-terrain-attitude-weighting: pitch_ref = alpha_theta * pitch, roll_ref = alpha_phi * roll
    const Eigen::Vector2d pitchRoll( -0.2, 0.1 );
    const Eigen::Vector2d aligned = terrain_aware_legged_mpc::computeWeightedTerrainAttitude( pitchRoll, 1.0, 1.0 );
    const Eigen::Vector2d level   = terrain_aware_legged_mpc::computeWeightedTerrainAttitude( pitchRoll, 0.0, 0.0 );
    const Eigen::Vector2d partial = terrain_aware_legged_mpc::computeWeightedTerrainAttitude( pitchRoll, 0.8, 0.25 );
    EXPECT_NEAR( ( aligned - pitchRoll ).norm(), 0.0, 1e-15 );
    EXPECT_NEAR( level.norm(), 0.0, 1e-15 );
    EXPECT_NEAR( partial( 0 ), -0.16, 1e-15 );
    EXPECT_NEAR( partial( 1 ), 0.025, 1e-15 );
}


TEST( ReferenceManager, BaseTrajectoryAppliesAttitudeWeights )
{
    // a plane rising along +x and +y: the weighted trajectory's pitch and roll are the aligned ones times the weights
    terrain_aware_legged_mpc::ReferenceParameters parameters = buildExampleParameters();
    terrain_aware_legged_mpc::BaseEstimate estimate{};
    estimate.time = 0.0;
    estimate.position = Eigen::Vector3d::Zero();
    estimate.orientation = Eigen::Vector3d::Zero();
    const terrain_aware_legged_mpc::VelocityCommand command{ Eigen::Vector2d( 0.5, 0.0 ), 0.0 };
    const terrain_aware_legged_mpc::TerrainPlane plane{ 0.0, 0.2, 0.1 };
    const auto aligned = terrain_aware_legged_mpc::buildBaseReferenceTrajectory( estimate, command, plane, parameters, {} );
    parameters.pitchAlignmentWeight = 0.5;
    parameters.rollAlignmentWeight  = 0.0;
    const auto weighted = terrain_aware_legged_mpc::buildBaseReferenceTrajectory( estimate, command, plane, parameters, {} );
    ASSERT_EQ( aligned.size(), weighted.size() );
    for ( std::size_t k = 0; k < aligned.size(); ++k )
    {
        EXPECT_NEAR( weighted[ k ].pitch, 0.5 * aligned[ k ].pitch, 1e-12 );
        EXPECT_NEAR( weighted[ k ].roll, 0.0, 1e-12 );
        EXPECT_NEAR( weighted[ k ].position.z(), aligned[ k ].position.z(), 1e-12 );
    }
}
