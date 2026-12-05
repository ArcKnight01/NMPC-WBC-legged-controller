/**
Unit tests of RobotKinematics (Pinocchio, from go2_description's URDF): forward kinematics against the analytic
LegKinematics, and the inverse kinematics round trip
*/

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "locomotion_reference/swing_leg_controller/LegKinematics.hpp"
#include "locomotion_reference/swing_leg_controller/RobotKinematics.hpp"


namespace
{

    using locomotion_reference::JointVector;
    using locomotion_reference::RobotKinematics;


    /**
     * Build the Go2's kinematics from go2_description's URDF, joints and feet in the FL FR RL RR order.
     *
     * @return  The robot kinematics, default inverse kinematics settings.
     */
    RobotKinematics buildGo2Kinematics()
    {
        const std::string urdfPath = ament_index_cpp::get_package_share_directory( "go2_description" ) + "/urdf/robot.urdf";


        return RobotKinematics( urdfPath,
                                { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" },
                                { "FL_foot", "FR_foot", "RL_foot", "RR_foot" },
                                locomotion_reference::InverseKinematicsSettings() );
    }


    /**
     * Get a standing pose: hip +-0.1 rad (left legs +), thigh 0.8 rad, calf -1.5 rad.
     *
     * @return  The 12 joint angles, rad, FL FR RL RR; hip thigh calf.
     */
    JointVector standingPose()
    {
        JointVector q;
        for ( int leg = 0; leg < 4; ++leg )
        {
            q.segment<3>( 3 * leg ) = Eigen::Vector3d( 0.1 * ( leg % 2 == 0 ? 1.0 : -1.0 ), 0.8, -1.5 );
        }


        return q;
    }

}


// Pinocchio's feet agree with the analytic leg model of the same geometry (go2_description const.xacro)
TEST( RobotKinematics, ForwardKinematicsMatchesTheAnalyticLegModel )
{
    const RobotKinematics kinematics = buildGo2Kinematics();
    const JointVector     q          = standingPose();

    const std::array<Eigen::Vector2d, 4> sides = { Eigen::Vector2d( 1, 1 ), Eigen::Vector2d( 1, -1 ), Eigen::Vector2d( -1, 1 ), Eigen::Vector2d( -1, -1 ) };
    for ( int leg = 0; leg < 4; ++leg )
    {
        locomotion_reference::LegGeometry geometry;
        geometry.hipPosition = Eigen::Vector3d( 0.1934 * sides[ leg ].x(), 0.0465 * sides[ leg ].y(), 0.0 );
        geometry.thighOffset = Eigen::Vector3d( 0.0, 0.0955 * sides[ leg ].y(), 0.0 );
        geometry.thighLength = 0.213;
        geometry.calfLength  = 0.213;
        const locomotion_reference::LegKinematics analytic( geometry );

        const Eigen::Vector3d pinocchioFoot = kinematics.computeFootPosition( leg, q );
        const Eigen::Vector3d analyticFoot  = analytic.computeFootPosition( q.segment<3>( 3 * leg ) );
        EXPECT_LT( ( pinocchioFoot - analyticFoot ).norm(), 1e-6 ) << "leg " << leg;
    }
}


// IK puts each foot on a reachable target near the standing pose, from the standing pose as the seed
TEST( RobotKinematics, InverseKinematicsReachesNearbyTargets )
{
    const RobotKinematics kinematics = buildGo2Kinematics();
    const JointVector     seed       = standingPose();

    for ( int leg = 0; leg < 4; ++leg )
    {
        const Eigen::Vector3d target = kinematics.computeFootPosition( leg, seed ) + Eigen::Vector3d( 0.04, -0.02, 0.05 );

        JointVector solution = seed;
        solution.segment<3>( 3 * leg ) = kinematics.solveInverseKinematics( leg, target, seed );

        EXPECT_LT( ( kinematics.computeFootPosition( leg, solution ) - target ).norm(), 1e-4 ) << "leg " << leg;
        // only the leg's own joints change
        for ( int other = 0; other < 4; ++other )
        {
            if ( other != leg )
            {
                EXPECT_EQ( solution.segment<3>( 3 * other ), seed.segment<3>( 3 * other ) );
            }
        }
    }
}
