/**
Unit tests of the ROS message conversions of the MPC node (MessageConversions): joint states and the foothold plan
*/

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

#include <gtest/gtest.h>

#include "terrain_aware_legged_mpc/MessageConversions.hpp"


// eq:mpc-twist-planar-projection
TEST( MessageConversions, FullTwistReachesReferenceAssemblyWithPlanarBehavior )
{
    using namespace terrain_aware_legged_mpc;

    geometry_msgs::msg::Twist message;
    message.linear.x  = 0.4;
    message.linear.y  = -0.2;
    message.linear.z  = 0.8;
    message.angular.x = 0.5;
    message.angular.y = -0.3;
    message.angular.z = 0.7;

    const SpatialVelocityCommand velocityCommand = convertTwistMessageToSpatialVelocityCommand( message );
    EXPECT_EQ( velocityCommand.linearVelocity, Eigen::Vector3d( 0.4, -0.2, 0.8 ) );
    EXPECT_EQ( velocityCommand.angularVelocity, Eigen::Vector3d( 0.5, -0.3, 0.7 ) );

    const BaseEstimate        baseEstimate{ 1.0, Eigen::Vector3d( 0.2, -0.1, 0.4 ), Eigen::Vector3d( 0.3, 0.0, 0.0 ) };
    const TerrainPlane        terrainPlane{ 0.1, 0.2, -0.15 };
    const ReferenceParameters parameters{ 0.1, 3, 0.35, 15.0, Eigen::Vector3d( 0.0, 0.0, -9.81 ),
                                          Eigen::Matrix<double, 12, 1>::Zero() };
    const ocs2::ModeSchedule  modeSchedule( {}, { 15 } );
    const VelocityCommand     planarCommand = convertTwistMessageToVelocityCommand( message );
    const auto planarTrajectory = buildBaseReferenceTrajectory( baseEstimate, planarCommand, terrainPlane, parameters );
    const auto expected         = buildOcs2TargetTrajectories( planarTrajectory, modeSchedule, parameters );

    const auto references = buildMpcReferences( baseEstimate, velocityCommand, modeSchedule, {}, terrainPlane, parameters );

    // Ignored channels did not participate in admission or reference generation on the planar path.
    message.linear.z = message.angular.x = message.angular.y = std::numeric_limits<double>::quiet_NaN();
    const auto referencesWithUnknownAxes = buildMpcReferences( baseEstimate, convertTwistMessageToSpatialVelocityCommand( message ),
                                                                modeSchedule, {}, terrainPlane, parameters );
    EXPECT_EQ( references.targetTrajectories.timeTrajectory, expected.timeTrajectory );
    EXPECT_EQ( referencesWithUnknownAxes.targetTrajectories.timeTrajectory, expected.timeTrajectory );
    ASSERT_EQ( references.targetTrajectories.stateTrajectory.size(), expected.stateTrajectory.size() );
    ASSERT_EQ( referencesWithUnknownAxes.targetTrajectories.stateTrajectory.size(), expected.stateTrajectory.size() );
    for ( std::size_t k = 0; k < expected.stateTrajectory.size(); ++k )
    {
        EXPECT_EQ( references.targetTrajectories.stateTrajectory[ k ], expected.stateTrajectory[ k ] );
        EXPECT_EQ( referencesWithUnknownAxes.targetTrajectories.stateTrajectory[ k ], expected.stateTrajectory[ k ] );
    }
}


TEST( MessageConversions, JointStateReordersAndRejectsMissingData )
{
    const std::vector<std::string> modelNames = { "a", "b", "c", "d", "e", "f", "g", "h", "i", "j", "k", "l" };

    sensor_msgs::msg::JointState message;
    message.name = { "l", "k", "j", "i", "h", "g", "f", "e", "d", "c", "b", "a" };
    for ( int n = 0; n < 12; n++ )
    {
        message.position.push_back( n );
        message.velocity.push_back( 10.0 * n );
    }

    const terrain_aware_legged_mpc::JointVectors joints = terrain_aware_legged_mpc::convertJointStateMessageToJointVectors( message, modelNames );
    EXPECT_DOUBLE_EQ( joints.positions( 0 ), 11.0 );     // "a" is last in the message
    EXPECT_DOUBLE_EQ( joints.velocities( 11 ), 0.0 );    // "l" is first

    sensor_msgs::msg::JointState missingJoint = message;
    missingJoint.name[ 0 ] = "z";
    EXPECT_THROW( terrain_aware_legged_mpc::convertJointStateMessageToJointVectors( missingJoint, modelNames ), std::runtime_error );

    sensor_msgs::msg::JointState noVelocities = message;
    noVelocities.velocity.clear();
    EXPECT_THROW( terrain_aware_legged_mpc::convertJointStateMessageToJointVectors( noVelocities, modelNames ), std::runtime_error );
}


TEST( MessageConversions, FootholdPlanKeepsPositionNormalAndValidity )
{
    traversability_aware_legged_interfaces::msg::FootholdPlan message;
    message.header.frame_id = "odom";
    for ( std::size_t i = 0; i < 4; i++ )
    {
        message.footholds[ i ].position.x = 1.0 * i;
        message.footholds[ i ].position.z = 0.1;
        message.footholds[ i ].normal.x   = 0.0;
        message.footholds[ i ].normal.z   = 2.0;        // not unit: normalized on conversion
        message.footholds[ i ].is_valid   = ( i != 2 );
    }

    const std::vector<terrain_aware_legged_mpc::Foothold> footholds = terrain_aware_legged_mpc::convertFootholdPlanMessageToFootholds( message );

    ASSERT_EQ( footholds.size(), 4u );
    EXPECT_DOUBLE_EQ( footholds[ 3 ].position.x(), 3.0 );
    EXPECT_NEAR( ( footholds[ 1 ].normal - Eigen::Vector3d::UnitZ() ).norm(), 0.0, 1e-12 );
    EXPECT_FALSE( footholds[ 2 ].isValid );
    EXPECT_TRUE( footholds[ 0 ].isValid );
    EXPECT_FALSE( footholds[ 0 ].region.has_value() );    // no support_region: no region
}


TEST( MessageConversions, FootholdPlanBuildsTheSupportRegion )
{
    traversability_aware_legged_interfaces::msg::FootholdPlan message;
    message.header.frame_id = "odom";
    for ( std::size_t i = 0; i < 4; i++ )
    {
        message.footholds[ i ].normal.z = 1.0;
    }
    const double corners[ 4 ][ 2 ] = { { -0.1, -0.1 }, { 0.1, -0.1 }, { 0.1, 0.1 }, { -0.1, 0.1 } };    // counter-clockwise
    for ( const auto & corner : corners )
    {
        geometry_msgs::msg::Point vertex;
        vertex.x = corner[ 0 ];
        vertex.y = corner[ 1 ];
        message.footholds[ 0 ].support_region.push_back( vertex );
    }

    const std::vector<terrain_aware_legged_mpc::Foothold> footholds = terrain_aware_legged_mpc::convertFootholdPlanMessageToFootholds( message );

    ASSERT_TRUE( footholds[ 0 ].region.has_value() );
    EXPECT_EQ( footholds[ 0 ].region->vertices.size(), 4u );
    EXPECT_NEAR( ( footholds[ 0 ].region->edgeNormals[ 0 ] - Eigen::Vector2d( 0.0, -1.0 ) ).norm(), 0.0, 1e-12 );
    EXPECT_FALSE( footholds[ 1 ].region.has_value() );
}


TEST( MessageConversions, SelectsTheJointStateAtOrBeforeTheOdometryStamp )
{
    // joint states stamped 1.000, 1.002, 1.004 s; odometry at 1.003 s pairs with 1.002, at 1.004 with 1.004, at 0.999 with none
    std::deque<sensor_msgs::msg::JointState::ConstSharedPtr> history;
    for ( int k = 0; k < 3; ++k )
    {
        auto message = std::make_shared<sensor_msgs::msg::JointState>();
        message->header.stamp.sec     = 1;
        message->header.stamp.nanosec = 2000000u * k;
        history.push_back( message );
    }
    EXPECT_EQ( terrain_aware_legged_mpc::selectJointStateAtOrBefore( history, 1.003 ), std::optional<std::size_t>( 1 ) );
    EXPECT_EQ( terrain_aware_legged_mpc::selectJointStateAtOrBefore( history, 1.004 ), std::optional<std::size_t>( 2 ) );
    EXPECT_FALSE( terrain_aware_legged_mpc::selectJointStateAtOrBefore( history, 0.999 ).has_value() );
    EXPECT_FALSE( terrain_aware_legged_mpc::selectJointStateAtOrBefore( {}, 1.0 ).has_value() );
}
