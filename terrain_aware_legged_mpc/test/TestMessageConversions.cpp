/**
Unit tests of the ROS message conversions of the MPC node (MessageConversions): rotations, Euler angles, joint states
and the foothold plan
*/

#include <cmath>
#include <memory>
#include <stdexcept>

#include <gtest/gtest.h>

#include "terrain_aware_legged_mpc/MessageConversions.hpp"


TEST( MessageConversions, EulerAnglesQuaternionAndMatrixRoundTrip )
{
    const Eigen::Vector3d angles( 0.7, -0.3, 0.2 );    // yaw, pitch, roll

    const Eigen::Quaterniond quaternion = terrain_aware_legged_mpc::convertZyxEulerAnglesToQuaternion( angles );
    const Eigen::Matrix3d    rotation   = terrain_aware_legged_mpc::computeRotationMatrixFromZyxEulerAngles( angles );

    EXPECT_NEAR( ( terrain_aware_legged_mpc::convertQuaternionToZyxEulerAngles( quaternion ) - angles ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( terrain_aware_legged_mpc::convertRotationMatrixToZyxEulerAngles( rotation ) - angles ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( quaternion.toRotationMatrix() - rotation ).norm(), 0.0, 1e-12 );

    // R_WB = R_z( yaw ) R_y( pitch ) R_x( roll )
    const Eigen::Matrix3d expected = ( Eigen::AngleAxisd( 0.7, Eigen::Vector3d::UnitZ() ) * Eigen::AngleAxisd( -0.3, Eigen::Vector3d::UnitY() )
                                     * Eigen::AngleAxisd( 0.2, Eigen::Vector3d::UnitX() ) ).toRotationMatrix();
    EXPECT_NEAR( ( rotation - expected ).norm(), 0.0, 1e-12 );
}


TEST( MessageConversions, BaseAndWorldRotationsAreInverse )
{
    const Eigen::Quaterniond orientation = terrain_aware_legged_mpc::convertZyxEulerAnglesToQuaternion( Eigen::Vector3d( 1.1, 0.2, -0.4 ) );
    const Eigen::Vector3d    baseVector( 0.3, -1.0, 2.0 );

    const Eigen::Vector3d worldVector = terrain_aware_legged_mpc::rotateBaseVectorToWorld( orientation, baseVector );

    EXPECT_NEAR( ( terrain_aware_legged_mpc::rotateBaseVectorToWorld( orientation.toRotationMatrix(), baseVector ) - worldVector ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( terrain_aware_legged_mpc::rotateWorldVectorToBase( orientation, worldVector ) - baseVector ).norm(), 0.0, 1e-12 );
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
