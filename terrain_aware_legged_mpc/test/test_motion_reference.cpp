// Unit tests of the reference building blocks, with no ROS running.

#include <cmath>

#include <gtest/gtest.h>

#include "terrain_aware_legged_mpc/MotionReference.hpp"


namespace tlm = terrain_aware_legged_mpc;


TEST( KnotTimes, UniformSpacingNoLargerThanTimeStepEndingAtHorizon )
{
    const std::vector<double> knotTimes = tlm::computeKnotTimes( 12.5, 1.0, 0.015 );


    ASSERT_EQ( knotTimes.size(), 68u );    // ceil( 1.0 / 0.015 ) = 67 intervals
    EXPECT_DOUBLE_EQ( knotTimes.front(), 12.5 );
    EXPECT_NEAR( knotTimes.back(), 13.5, 1e-12 );

    for ( std::size_t k = 1; k < knotTimes.size(); k++ )
    {
        EXPECT_NEAR( knotTimes[ k ] - knotTimes[ k - 1 ], 1.0 / 67.0, 1e-12 );
        EXPECT_LE( knotTimes[ k ] - knotTimes[ k - 1 ], 0.015 + 1e-12 );
    }
}


TEST( KnotTimes, ExactDivisionDoesNotAddAnInterval )
{
    EXPECT_EQ( tlm::computeKnotTimes( 0.0, 1.0, 0.01 ).size(), 101u );
    EXPECT_EQ( tlm::computeKnotTimes( 0.0, 0.3, 0.1 ).size(), 4u );    // 0.3 / 0.1 = 2.9999999999999996 in floating point
}


TEST( EulerAngles, QuaternionRoundTrip )
{
    const Eigen::Vector3d    eulerZyx( 2.9, -0.3, 0.2 );
    const Eigen::Quaterniond orientation = tlm::computeQuaternionFromEulerZyx( eulerZyx );


    EXPECT_TRUE( tlm::computeEulerZyxFromQuaternion( orientation ).isApprox( eulerZyx, 1e-12 ) );
}


TEST( EulerAngles, YawOfPureRotationAboutZ )
{
    const Eigen::Quaterniond orientation( Eigen::AngleAxisd( -2.0, Eigen::Vector3d::UnitZ() ) );


    EXPECT_NEAR( tlm::computeEulerZyxFromQuaternion( orientation )( 0 ), -2.0, 1e-12 );
}


TEST( UnwrappedYaw, StaysContinuousAcrossPi )
{
    EXPECT_NEAR( tlm::computeUnwrappedYaw( 3.1, -3.1 ), 2.0 * M_PI - 3.1, 1e-12 );
    EXPECT_NEAR( tlm::computeUnwrappedYaw( 4.0 * M_PI + 0.1, 0.2 ), 4.0 * M_PI + 0.2, 1e-12 );
    EXPECT_NEAR( tlm::computeUnwrappedYaw( -3.1, 3.1 ), -2.0 * M_PI + 3.1, 1e-12 );
}


TEST( PlanarDisplacement, MatchesNumericalIntegration )
{
    const double          initialYaw = 0.4;
    const Eigen::Vector2d velocity( 0.6, -0.2 );
    const double          yawRate    = 1.3;
    const double          duration   = 0.9;
    const int             steps      = 100000;


    Eigen::Vector2d integral = Eigen::Vector2d::Zero();

    for ( int i = 0; i < steps; i++ )
    {
        const double time = ( i + 0.5 ) * duration / steps;
        integral += tlm::computeWorldPlanarVelocity( initialYaw + yawRate * time, velocity ) * duration / steps;
    }


    EXPECT_TRUE( tlm::computePlanarDisplacement( initialYaw, velocity, yawRate, duration ).isApprox( integral, 1e-8 ) );
}


TEST( PlanarDisplacement, ContinuousAtZeroYawRate )
{
    const Eigen::Vector2d velocity( 0.5, 0.1 );
    const Eigen::Vector2d straight = tlm::computePlanarDisplacement( 0.3, velocity, 0.0, 1.0 );
    const Eigen::Vector2d nearly   = tlm::computePlanarDisplacement( 0.3, velocity, 1e-7, 1.0 );


    EXPECT_TRUE( straight.isApprox( 1.0 * ( Eigen::Rotation2Dd( 0.3 ) * velocity ), 1e-12 ) );
    EXPECT_LT( ( straight - nearly ).norm(), 1e-7 );
}


TEST( PostureReference, BlendsFromEstimateToNominal )
{
    const Eigen::Vector3d estimated( 0.30, 0.1, -0.05 );
    const Eigen::Vector3d nominal( 0.35, 0.0, 0.0 );


    EXPECT_TRUE( tlm::computePostureReference( estimated, nominal, 0.0, 0.2 ).isApprox( estimated ) );
    EXPECT_TRUE( tlm::computePostureReference( estimated, nominal, 0.1, 0.2 ).isApprox( 0.5 * ( estimated + nominal ) ) );
    EXPECT_TRUE( tlm::computePostureReference( estimated, nominal, 0.5, 0.2 ).isApprox( nominal ) );
    EXPECT_TRUE( tlm::computePostureReference( estimated, nominal, 0.0, 0.0 ).isApprox( nominal ) );
}


TEST( GravityCompensatingForces, WeightSharedByStanceFeet )
{
    const Eigen::Matrix<double, 12, 1> allStance = tlm::computeGravityCompensatingForces( { true, true, true, true }, 15.0, 9.81 );
    const Eigen::Matrix<double, 12, 1> threeFeet = tlm::computeGravityCompensatingForces( { true, false, true, true }, 15.0, 9.81 );
    const Eigen::Matrix<double, 12, 1> airborne  = tlm::computeGravityCompensatingForces( { false, false, false, false }, 15.0, 9.81 );


    for ( int i = 0; i < 4; i++ )
    {
        EXPECT_DOUBLE_EQ( allStance( 3 * i + 2 ), 15.0 * 9.81 / 4.0 );
        EXPECT_DOUBLE_EQ( allStance( 3 * i ), 0.0 );
        EXPECT_DOUBLE_EQ( allStance( 3 * i + 1 ), 0.0 );
    }
    EXPECT_DOUBLE_EQ( threeFeet( 5 ), 0.0 );
    EXPECT_DOUBLE_EQ( threeFeet( 2 ), 15.0 * 9.81 / 3.0 );
    EXPECT_NEAR( threeFeet.sum(), 15.0 * 9.81, 1e-9 );
    EXPECT_TRUE( airborne.isZero() );
}


TEST( ContactMode, MatchesOcs2Encoding )
{
    EXPECT_EQ( tlm::computeContactMode( { true, true, true, true } ), 15 );      // STANCE
    EXPECT_EQ( tlm::computeContactMode( { true, false, false, true } ), 9 );     // LF_RH (trot pair)
    EXPECT_EQ( tlm::computeContactMode( { false, true, true, false } ), 6 );     // RF_LH (trot pair)
    EXPECT_EQ( tlm::computeContactMode( { false, true, true, true } ), 7 );      // FL in swing
}


TEST( ModeSchedule, SwitchTimesRefinedBetweenKnots )
{
    const tlm::ContactScheduleFunction schedule = []( double time ) -> tlm::ContactFlags
    {
        return time < 0.3137 ? tlm::ContactFlags{ true, true, true, true } : tlm::ContactFlags{ false, true, true, true };
    };
    const std::vector<double> knotTimes = tlm::computeKnotTimes( 0.0, 1.0, 0.015 );
    std::vector<int>          knotModes;

    for ( const double time : knotTimes )
    {
        knotModes.push_back( tlm::computeContactMode( schedule( time ) ) );
    }


    const tlm::ModeSchedule modeSchedule = tlm::buildModeSchedule( knotTimes, knotModes, schedule );


    ASSERT_EQ( modeSchedule.eventTimes.size(), 1u );
    ASSERT_EQ( modeSchedule.modeSequence.size(), 2u );
    EXPECT_NEAR( modeSchedule.eventTimes[ 0 ], 0.3137, 1e-6 );
    EXPECT_EQ( modeSchedule.modeSequence[ 0 ], 15 );
    EXPECT_EQ( modeSchedule.modeSequence[ 1 ], 7 );
}
