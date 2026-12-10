/**
Unit tests of SwingTrajectory, in particular the overload that takes the apex height as an argument
*/

#include <gtest/gtest.h>

#include "locomotion_reference/swing_leg_controller/SwingTrajectory.hpp"


TEST( SwingTrajectory, StoredHeightMatchesExplicitHeight )
{
    const locomotion_reference::SwingTrajectory trajectory( 0.08 );
    const Eigen::Vector3d                       start( 0.1, -0.2, 0.0 );
    const Eigen::Vector3d                       end( 0.4, -0.1, 0.05 );

    for ( int k = 0; k <= 10; ++k )
    {
        const double                              swingTime      = 0.035 * k;
        const locomotion_reference::FootReference stored         = trajectory.computeFootReference( start, end, swingTime, 0.35 );
        const locomotion_reference::FootReference explicitHeight = trajectory.computeFootReference( start, end, swingTime, 0.35, 0.08 );

        EXPECT_TRUE( stored.position.isApprox( explicitHeight.position ) );
        EXPECT_TRUE( stored.velocity.isApprox( explicitHeight.velocity ) || ( stored.velocity - explicitHeight.velocity ).norm() < 1e-12 );
        EXPECT_TRUE( stored.acceleration.isApprox( explicitHeight.acceleration ) || ( stored.acceleration - explicitHeight.acceleration ).norm() < 1e-12 );
    }
}


TEST( SwingTrajectory, ExplicitHeightSetsTheApex )
{
    const locomotion_reference::SwingTrajectory trajectory( 0.08 );
    const Eigen::Vector3d                       start( 0.0, 0.0, 0.0 );
    const Eigen::Vector3d                       end( 0.3, 0.0, 0.1 );


    // at mid-swing the blend is 1/2 and the bump is 1
    const locomotion_reference::FootReference middle = trajectory.computeFootReference( start, end, 0.5, 1.0, 0.15 );
    EXPECT_NEAR( middle.position.x(), 0.15, 1e-12 );
    EXPECT_NEAR( middle.position.z(), 0.05 + 0.15, 1e-12 );


    // the ends are the start and end positions whatever the height
    EXPECT_TRUE( trajectory.computeFootReference( start, end, 0.0, 1.0, 0.15 ).position.isApprox( start ) );
    EXPECT_TRUE( trajectory.computeFootReference( start, end, 1.0, 1.0, 0.15 ).position.isApprox( end ) );
}


// Lift-off at 1.0 s, touchdown at 1.3 s, fraction 0.85: the trajectory takes 0.255 s; with no touchdown in the schedule
// ( touchdown = now = lift-off ) it takes the minimum, one control period
TEST( SwingTrajectory, SwingDuration )
{
    EXPECT_NEAR( locomotion_reference::computeSwingDuration( 1.0, 1.3, 0.85, 0.005 ), 0.255, 1e-12 );
    EXPECT_NEAR( locomotion_reference::computeSwingDuration( 1.0, 1.0, 0.85, 0.005 ), 0.005, 1e-12 );
}


TEST( SwingTrajectory, SwingTimeHoldsAtTheDuration )
{
    EXPECT_NEAR( locomotion_reference::computeSwingTime( 1.1, 1.0, 0.255 ), 0.1, 1e-12 );
    EXPECT_NEAR( locomotion_reference::computeSwingTime( 1.4, 1.0, 0.255 ), 0.255, 1e-12 );
}
