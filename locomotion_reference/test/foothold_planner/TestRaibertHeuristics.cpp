/**
Unit tests of the nominal (Raibert) footholds, the base velocity filter and the heading frame changes, against values
worked out by hand
*/

#include <gtest/gtest.h>

#include <cmath>

#include "locomotion_reference/FrameTransforms.hpp"
#include "locomotion_reference/foothold_planner/RaibertHeuristics.hpp"


namespace
{

    /**
     * Build the Raibert heuristics of the hand-worked examples: hips at ( +-0.2, +-0.15 ) m, nominal height 0.35 m.
     *
     * @return  The Raibert heuristics.
     */
    locomotion_reference::RaibertHeuristics buildRaibertHeuristics()
    {
        locomotion_reference::RaibertParameters parameters;
        parameters.hipOffsets    = { Eigen::Vector2d( 0.2, 0.15 ), Eigen::Vector2d( 0.2, -0.15 ), Eigen::Vector2d( -0.2, 0.15 ), Eigen::Vector2d( -0.2, -0.15 ) };
        parameters.nominalHeight = 0.35;


        return locomotion_reference::RaibertHeuristics( parameters );
    }

}


// v_cmd = ( 0.4, 0 ) m/s, v = ( 0.5, 0 ) m/s, T = 0.3 s, h = 0.35 m:
// x_FL = 0.2 + 0.15 * 0.4 + sqrt( 0.35 / 9.81 ) * 0.1 = 0.26 + 0.0188886 = 0.2788886 m, y_FL = 0.15 m, z = -0.35 m
TEST( RaibertHeuristics, NominalFootholdMatchesTheHandWorkedExample )
{
    const locomotion_reference::RaibertHeuristics raibertHeuristics = buildRaibertHeuristics();

    locomotion_reference::Twist targetTwist;
    targetTwist.v = Eigen::Vector3d( 0.4, 0.0, 0.0 );

    locomotion_reference::BaseState state;
    state.v = Eigen::Vector3d( 0.5, 0.0, 0.0 );

    const std::array<Eigen::Vector3d, 4> footholds = raibertHeuristics.computeNominalFootholds( targetTwist, state, 0.3 );

    EXPECT_NEAR( footholds[ 0 ].x(), 0.2788886, 1e-6 );
    EXPECT_NEAR( footholds[ 0 ].y(), 0.15, 1e-12 );
    EXPECT_NEAR( footholds[ 0 ].z(), -0.35, 1e-12 );
    EXPECT_NEAR( footholds[ 3 ].x(), -0.2 + 0.0788886, 1e-6 );
    EXPECT_NEAR( footholds[ 3 ].y(), -0.15, 1e-12 );
}


// The measured velocity is rotated into the body frame: yawed 90 degrees, a world velocity along +y is body +x
TEST( RaibertHeuristics, MeasuredVelocityIsReadInTheBodyFrame )
{
    const locomotion_reference::RaibertHeuristics raibertHeuristics = buildRaibertHeuristics();

    locomotion_reference::Twist targetTwist;
    targetTwist.v = Eigen::Vector3d( 0.4, 0.0, 0.0 );

    locomotion_reference::BaseState state;
    state.q = Eigen::Quaterniond( Eigen::AngleAxisd( M_PI / 2.0, Eigen::Vector3d::UnitZ() ) );
    state.v = Eigen::Vector3d( 0.0, 0.5, 0.0 );

    const std::array<Eigen::Vector3d, 4> footholds = raibertHeuristics.computeNominalFootholds( targetTwist, state, 0.3 );

    EXPECT_NEAR( footholds[ 0 ].x(), 0.2788886, 1e-6 );
    EXPECT_NEAR( footholds[ 0 ].y(), 0.15, 1e-12 );
}


// dt / tau = 0.01 / 0.5 = 0.02: from rest, v_f = 0.02 ( 1, 2, 0 ); dt > tau: the gain stops at 1
TEST( RaibertHeuristics, FilteredBaseVelocity )
{
    const Eigen::Vector3d measured( 1.0, 2.0, 3.0 );

    const Eigen::Vector3d slow = locomotion_reference::computeFilteredBaseVelocity( Eigen::Vector3d::Zero(), measured, 0.01, 0.5 );
    EXPECT_TRUE( slow.isApprox( Eigen::Vector3d( 0.02, 0.04, 0.0 ) ) );

    const Eigen::Vector3d saturated = locomotion_reference::computeFilteredBaseVelocity( Eigen::Vector3d::Zero(), measured, 1.0, 0.5 );
    EXPECT_TRUE( saturated.isApprox( Eigen::Vector3d( 1.0, 2.0, 0.0 ) ) );
}


TEST( FrameTransforms, HeadingOrientationKeepsOnlyTheYaw )
{
    const Eigen::Quaterniond orientation = Eigen::AngleAxisd( 0.7, Eigen::Vector3d::UnitZ() )
                                         * Eigen::AngleAxisd( -0.2, Eigen::Vector3d::UnitY() )
                                         * Eigen::AngleAxisd( 0.3, Eigen::Vector3d::UnitX() );
    const Eigen::Quaterniond expected( Eigen::AngleAxisd( 0.7, Eigen::Vector3d::UnitZ() ) );

    EXPECT_NEAR( locomotion_reference::computeHeadingOrientation( orientation ).angularDistance( expected ), 0.0, 1e-12 );
}


// Frame at ( 1, 2, 0 ) yawed 90 degrees: its x axis is world +y, so ( 1, 0, 0 ) in the frame is ( 1, 3, 0 ) in the world
TEST( FrameTransforms, WorldAndFramePositionsAreInverse )
{
    const Eigen::Vector3d    framePosition( 1.0, 2.0, 0.0 );
    const Eigen::Quaterniond frameOrientation( Eigen::AngleAxisd( M_PI / 2.0, Eigen::Vector3d::UnitZ() ) );

    const Eigen::Vector3d world = locomotion_reference::computeWorldPosition( framePosition, frameOrientation, Eigen::Vector3d( 1.0, 0.0, 0.0 ) );
    EXPECT_TRUE( world.isApprox( Eigen::Vector3d( 1.0, 3.0, 0.0 ) ) );

    const Eigen::Vector3d inFrame = locomotion_reference::computeFramePosition( framePosition, frameOrientation, world );
    EXPECT_LT( ( inFrame - Eigen::Vector3d( 1.0, 0.0, 0.0 ) ).norm(), 1e-12 );
}
