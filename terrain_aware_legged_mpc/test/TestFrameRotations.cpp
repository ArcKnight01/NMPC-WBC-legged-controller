/**
Unit tests of the base orientation building blocks (FrameRotations), with no ROS message types
*/

#include <cmath>

#include <gtest/gtest.h>

#include "terrain_aware_legged_mpc/FrameRotations.hpp"


TEST( FrameRotations, EulerAnglesQuaternionAndMatrixRoundTrip )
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


TEST( FrameRotations, BaseAndWorldRotationsAreInverse )
{
    const Eigen::Quaterniond orientation = terrain_aware_legged_mpc::convertZyxEulerAnglesToQuaternion( Eigen::Vector3d( 1.1, 0.2, -0.4 ) );
    const Eigen::Vector3d    baseVector( 0.3, -1.0, 2.0 );

    const Eigen::Vector3d worldVector = terrain_aware_legged_mpc::rotateBaseVectorToWorld( orientation, baseVector );

    EXPECT_NEAR( ( terrain_aware_legged_mpc::rotateBaseVectorToWorld( orientation.toRotationMatrix(), baseVector ) - worldVector ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( terrain_aware_legged_mpc::rotateWorldVectorToBase( orientation, worldVector ) - baseVector ).norm(), 0.0, 1e-12 );
}
