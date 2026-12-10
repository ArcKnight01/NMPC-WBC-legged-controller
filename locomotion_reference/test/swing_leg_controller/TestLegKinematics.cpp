/**
Unit tests of the analytic leg kinematics (LegKinematics, buildJointReference) and the swing leg control laws, against
hand-worked poses and finite differences
*/

#include <gtest/gtest.h>

#include <cmath>

#include "locomotion_reference/swing_leg_controller/LegKinematics.hpp"
#include "locomotion_reference/swing_leg_controller/SwingLegController.hpp"


namespace
{

    /**
     * Build the Go2's front left leg (go2_description const.xacro)
     *
     * @return  The leg's kinematics.
     */
    locomotion_reference::LegKinematics buildFrontLeftLeg()
    {
        locomotion_reference::LegGeometry geometry;
        geometry.hipPosition = Eigen::Vector3d( 0.1934, 0.0465, 0.0 );
        geometry.thighOffset = Eigen::Vector3d( 0.0, 0.0955, 0.0 );
        geometry.thighLength = 0.213;
        geometry.calfLength  = 0.213;


        return locomotion_reference::LegKinematics( geometry );
    }

    const Eigen::Vector3d STANDING_ANGLES( 0.1, 0.8, -1.5 );

}


// q = 0: the leg hangs straight down, p = hip + thigh offset + ( 0, 0, -0.426 ).
// q_thigh = pi / 2: both links point along -x, p = ( 0.1934 - 0.426, 0.142, 0 )
TEST( LegKinematics, ForwardKinematicsMatchesHandWorkedPoses )
{
    const locomotion_reference::LegKinematics leg = buildFrontLeftLeg();

    EXPECT_LT( ( leg.computeFootPosition( Eigen::Vector3d::Zero() ) - Eigen::Vector3d( 0.1934, 0.142, -0.426 ) ).norm(), 1e-12 );
    EXPECT_LT( ( leg.computeFootPosition( Eigen::Vector3d( 0.0, M_PI / 2.0, 0.0 ) ) - Eigen::Vector3d( -0.2326, 0.142, 0.0 ) ).norm(), 1e-12 );
}


TEST( LegKinematics, JacobianMatchesFiniteDifferences )
{
    const locomotion_reference::LegKinematics leg      = buildFrontLeftLeg();
    const Eigen::Matrix3d                     jacobian = leg.computeFootJacobian( STANDING_ANGLES );
    const double                              h        = 1e-6;

    for ( int joint = 0; joint < 3; ++joint )
    {
        const Eigen::Vector3d step   = h * Eigen::Vector3d::Unit( joint );
        const Eigen::Vector3d column = ( leg.computeFootPosition( STANDING_ANGLES + step ) - leg.computeFootPosition( STANDING_ANGLES - step ) ) / ( 2.0 * h );
        EXPECT_LT( ( jacobian.col( joint ) - column ).norm(), 1e-6 ) << "joint " << joint;
    }
}


// Jdot qdot = d/dt( J( q( t ) ) ) qdot along q( t ) = q + qdot t, by a central difference of the Jacobian
TEST( LegKinematics, BiasAccelerationMatchesTheJacobianRate )
{
    const locomotion_reference::LegKinematics leg = buildFrontLeftLeg();
    const Eigen::Vector3d                     qdot( 1.0, -2.0, 3.0 );
    const double                              h = 1e-6;

    const Eigen::Matrix3d jacobianRate = ( leg.computeFootJacobian( STANDING_ANGLES + qdot * h ) - leg.computeFootJacobian( STANDING_ANGLES - qdot * h ) ) / ( 2.0 * h );

    EXPECT_LT( ( leg.computeFootBiasAcceleration( STANDING_ANGLES, qdot ) - jacobianRate * qdot ).norm(), 1e-3 );
}


TEST( LegKinematics, InverseKinematicsRoundTrip )
{
    const locomotion_reference::LegKinematics leg    = buildFrontLeftLeg();
    const Eigen::Vector3d                     target = leg.computeFootPosition( STANDING_ANGLES );

    const Eigen::Vector3d solution = leg.solveInverseKinematics( target, STANDING_ANGLES + Eigen::Vector3d( 0.05, -0.1, 0.1 ) );

    EXPECT_LT( ( leg.computeFootPosition( solution ) - target ).norm(), 1e-6 );
}


// A base at the origin with no rotation and a foot reference made from known joint motion gives that joint motion back
TEST( LegKinematics, JointReferenceRecoversTheJointMotion )
{
    const locomotion_reference::LegKinematics leg = buildFrontLeftLeg();
    const Eigen::Vector3d                     qdot( 0.5, -0.3, 0.8 );

    locomotion_reference::FootReference footReference;
    footReference.position     = leg.computeFootPosition( STANDING_ANGLES );
    footReference.velocity     = leg.computeFootJacobian( STANDING_ANGLES ) * qdot;
    footReference.acceleration = leg.computeFootBiasAcceleration( STANDING_ANGLES, qdot );     // so that qddot = 0

    const locomotion_reference::JointReference jointReference = locomotion_reference::buildJointReference(
        leg, footReference, locomotion_reference::BaseState(), STANDING_ANGLES + Eigen::Vector3d( 0.02, 0.02, -0.02 ) );

    EXPECT_LT( ( jointReference.positions - STANDING_ANGLES ).norm(), 1e-6 );
    EXPECT_LT( ( jointReference.velocities - qdot ).norm(), 1e-5 );
    EXPECT_LT( jointReference.accelerations.norm(), 1e-3 );
}


// qddot = ( 1, 1, 1 ) + 100 ( 0.1, 0.2, 0.3 ) + 10 ( -0.1, 0, 0 ) = ( 10, 21, 31 ) rad/s^2
TEST( SwingLegController, ProportionalDerivativeLawMatchesTheHandWorkedExample )
{
    locomotion_reference::JointReference desired;
    desired.positions     = Eigen::Vector3d( 0.1, 0.2, 0.3 );
    desired.velocities    = Eigen::Vector3d::Zero();
    desired.accelerations = Eigen::Vector3d( 1.0, 1.0, 1.0 );

    locomotion_reference::JointState measured;
    measured.positions  = Eigen::Vector3d::Zero();
    measured.velocities = Eigen::Vector3d( 0.1, 0.0, 0.0 );

    const locomotion_reference::PdSwingLegController controller( locomotion_reference::SwingLegGains{ 100.0, 10.0 } );

    EXPECT_TRUE( controller.computeJointAcceleration( desired, measured ).isApprox( Eigen::Vector3d( 10.0, 21.0, 31.0 ) ) );
}


TEST( SwingLegController, BuildSelectsTheNamedLaw )
{
    const locomotion_reference::SwingLegGains gains{ 100.0, 10.0 };

    EXPECT_NE( dynamic_cast<locomotion_reference::CustomSwingLegController *>( locomotion_reference::buildSwingLegController( "custom", gains ).get() ), nullptr );
    EXPECT_NE( dynamic_cast<locomotion_reference::PdSwingLegController *>( locomotion_reference::buildSwingLegController( "pd", gains ).get() ), nullptr );
}
