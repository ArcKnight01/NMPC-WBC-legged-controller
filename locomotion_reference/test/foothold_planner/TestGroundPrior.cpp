/**
Unit tests of the stance-foot ground prior blocks (alg:lr-foot-ground-prior), no ROS running
*/

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "locomotion_reference/foothold_planner/GroundPrior.hpp"


namespace
{

    constexpr double TOLERANCE       = 1e-9;
    constexpr double FLOAT_TOLERANCE = 1e-5;

    const float UNKNOWN = std::numeric_limits<float>::quiet_NaN();

}


// eq:lr-foot-ground-prior-contact
TEST( GroundPrior, ContactPointIsOneFootRadiusDown )
{
    const Eigen::Vector3d p = locomotion_reference::computeContactPoint( Eigen::Vector3d( 1.0, 2.0, 0.3 ), 0.022 );
    EXPECT_NEAR( ( p - Eigen::Vector3d( 1.0, 2.0, 0.278 ) ).norm(), 0.0, TOLERANCE );
}


// eq:lr-foot-ground-prior-plane-fit
TEST( GroundPrior, PlaneFitIsExactOnFourCoplanarPoints )
{
    const Eigen::Vector3d theta( 0.1, -0.2, 0.3 );
    std::vector<Eigen::Vector3d> points;
    for ( const Eigen::Vector2d & xy : { Eigen::Vector2d( 0.2, 0.15 ), Eigen::Vector2d( 0.2, -0.15 ), Eigen::Vector2d( -0.2, 0.15 ), Eigen::Vector2d( -0.2, -0.15 ) } )
    {
        points.emplace_back( xy.x(), xy.y(), theta.x() * xy.x() + theta.y() * xy.y() + theta.z() );
    }
    const std::optional<Eigen::Vector3d> fit = locomotion_reference::fitGroundPlane( points );
    ASSERT_TRUE( fit );
    EXPECT_NEAR( ( *fit - theta ).norm(), 0.0, TOLERANCE );
    EXPECT_NEAR( locomotion_reference::computePlaneFitResidual( points, *fit ), 0.0, TOLERANCE );
}


// eq:lr-foot-ground-prior-plane-fit: fewer than 3 points, or collinear points, give no plane
TEST( GroundPrior, PlaneFitNeedsThreeNonCollinearPoints )
{
    EXPECT_FALSE( locomotion_reference::fitGroundPlane( { Eigen::Vector3d( 0, 0, 0 ), Eigen::Vector3d( 1, 0, 0 ) } ) );
    EXPECT_FALSE( locomotion_reference::fitGroundPlane( { Eigen::Vector3d( 0, 0, 0 ), Eigen::Vector3d( 1, 0, 0 ), Eigen::Vector3d( 2, 0, 0 ) } ) );
}


// eq:lr-foot-ground-prior-coplanarity: front feet on a 5 cm step, rear feet below it
TEST( GroundPrior, GateRejectsStraddledStep )
{
    const std::vector<Eigen::Vector3d> points = { Eigen::Vector3d( 0.2, 0.15, 0.05 ), Eigen::Vector3d( 0.2, -0.15, 0.0 ),
                                                  Eigen::Vector3d( -0.2, 0.15, 0.0 ), Eigen::Vector3d( -0.2, -0.15, 0.0 ) };
    const std::optional<Eigen::Vector3d> fit = locomotion_reference::fitGroundPlane( points );
    ASSERT_TRUE( fit );
    const double rho = locomotion_reference::computePlaneFitResidual( points, *fit );
    EXPECT_NEAR( rho, 0.0125, 1e-9 );     // residuals +-0.0125 on all four feet
    EXPECT_FALSE( locomotion_reference::isGroundPlaneCoplanar( rho, 0.01 ) );
    EXPECT_TRUE( locomotion_reference::isGroundPlaneCoplanar( 0.01, 0.01 ) );
}


// eq:lr-foot-ground-prior-cell-prior
TEST( GroundPrior, PriorHeightAndVarianceGrowWithDistance )
{
    EXPECT_NEAR( locomotion_reference::computePriorHeight( Eigen::Vector2d( 1.0, 2.0 ), Eigen::Vector3d( 0.1, -0.2, 0.3 ) ), 0.0, TOLERANCE );
    const std::vector<Eigen::Vector3d> points = { Eigen::Vector3d( 0, 0, 0 ), Eigen::Vector3d( 1, 0, 5 ) };
    EXPECT_NEAR( locomotion_reference::computeDistanceToNearestContact( Eigen::Vector2d( 0.8, 0.0 ), points ), 0.2, TOLERANCE );
    EXPECT_NEAR( locomotion_reference::computePriorVariance( 0.01, 0.01, 0.0 ), 1e-4, TOLERANCE );
    EXPECT_NEAR( locomotion_reference::computePriorVariance( 0.01, 0.01, 0.3 ), 1e-4 + 9e-4, TOLERANCE );
    EXPECT_LT( locomotion_reference::computePriorVariance( 0.01, 0.01, 0.1 ), locomotion_reference::computePriorVariance( 0.01, 0.01, 0.2 ) );
}


// eq:lr-foot-ground-prior-fusion
TEST( GroundPrior, FusionFormula )
{
    // h = 0.1, P = 3e-4; h_p = 0.0, sigma_p^2 = 1e-4: h+ = ( 1e-4 * 0.1 ) / 4e-4 = 0.025, P+ = 3e-8 / 4e-4 = 7.5e-5
    EXPECT_NEAR( locomotion_reference::computeFusedHeight( 0.1, 3e-4, 0.0, 1e-4 ), 0.025, TOLERANCE );
    EXPECT_NEAR( locomotion_reference::computeFusedVariance( 3e-4, 1e-4 ), 7.5e-5, TOLERANCE );
}


// alg:lr-foot-ground-prior: empty cell takes the prior, measured cell is fused, both marked inferred; outside R unchanged
TEST( GroundPrior, ApplyFillsEmptyAndFusesKnownCells )
{
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( 3, 3, 0.1f );
    Eigen::MatrixXf variance  = Eigen::MatrixXf::Constant( 3, 3, 3e-4f );
    elevation( 1, 1 ) = UNKNOWN;
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d( -0.1, -0.1 ), 0.1, elevation, variance, Eigen::MatrixXf() );

    // flat ground at z = 0: foot frames 0.022 m above it at the cell ( 0, 0 ) world position and nearby
    const std::vector<Eigen::Vector3d> points = { Eigen::Vector3d( 0.0, 0.0, 0.0 ), Eigen::Vector3d( 0.0, 0.1, 0.0 ), Eigen::Vector3d( 0.1, 0.0, 0.0 ) };
    locomotion_reference::GroundPriorParameters parameters;
    parameters.enabled = true;
    parameters.radius  = 0.05;     // only the centre cell ( 1, 1 ) at world ( 0, 0 )

    const locomotion_reference::TerrainMap fused = locomotion_reference::applyGroundPrior( terrain, points, Eigen::Vector2d::Zero(), parameters );
    EXPECT_NEAR( fused.getElevationLayer()( 1, 1 ), 0.0, FLOAT_TOLERANCE );
    EXPECT_NEAR( fused.getVarianceLayer()( 1, 1 ), 1e-4, FLOAT_TOLERANCE );
    EXPECT_EQ( fused.getInferredLayer()( 1, 1 ), 1.0f );
    EXPECT_NEAR( fused.getElevationLayer()( 0, 0 ), 0.1, FLOAT_TOLERANCE );
    EXPECT_TRUE( std::isnan( fused.getInferredLayer()( 0, 0 ) ) );

    // known cell at ( 0.1, 0 ): d = 0, sigma_p^2 = 1e-4: h+ = 0.025, P+ = 7.5e-5
    parameters.radius = 0.12;
    elevation( 1, 1 ) = 0.1f;
    const locomotion_reference::TerrainMap known( Eigen::Vector2d( -0.1, -0.1 ), 0.1, elevation, variance, Eigen::MatrixXf() );
    const locomotion_reference::TerrainMap fusedKnown = locomotion_reference::applyGroundPrior( known, points, Eigen::Vector2d::Zero(), parameters );
    EXPECT_NEAR( fusedKnown.getElevationLayer()( 2, 1 ), 0.025, FLOAT_TOLERANCE );
    EXPECT_NEAR( fusedKnown.getVarianceLayer()( 2, 1 ), 7.5e-5, 1e-9 );
    EXPECT_EQ( fusedKnown.getInferredLayer()( 2, 1 ), 1.0f );

    // disabled: unchanged
    parameters.enabled = false;
    const locomotion_reference::TerrainMap off = locomotion_reference::applyGroundPrior( terrain, points, Eigen::Vector2d::Zero(), parameters );
    EXPECT_TRUE( std::isnan( off.getElevationLayer()( 1, 1 ) ) );
}


// eq:lr-foot-ground-prior-contact: stance_only needs 3 feet in stance
TEST( GroundPrior, StanceOnlyWithTwoFeetGivesNoPrior )
{
    locomotion_reference::GroundPriorParameters parameters;
    parameters.enabled       = true;
    parameters.contactSource = locomotion_reference::GroundPriorContactSource::stance_only;
    const std::array<std::optional<Eigen::Vector3d>, 4> feet = { Eigen::Vector3d( 0.2, 0.15, 0.022 ), Eigen::Vector3d( 0.2, -0.15, 0.022 ),
                                                                 Eigen::Vector3d( -0.2, 0.15, 0.022 ), Eigen::Vector3d( -0.2, -0.15, 0.022 ) };
    const std::array<std::optional<double>, 4> times = { 10.0, 10.0, 10.0, 10.0 };
    const std::vector<Eigen::Vector3d> points = locomotion_reference::selectContactPoints( feet, times, { true, false, false, true }, 10.0, parameters );
    EXPECT_EQ( points.size(), 2u );

    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( 3, 3, UNKNOWN );
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d( -0.1, -0.1 ), 0.1, elevation, Eigen::MatrixXf(), Eigen::MatrixXf() );
    const locomotion_reference::TerrainMap fused = locomotion_reference::applyGroundPrior( terrain, points, Eigen::Vector2d::Zero(), parameters );
    EXPECT_TRUE( std::isnan( fused.getElevationLayer()( 1, 1 ) ) );
}


// eq:lr-foot-ground-prior-contact: latest_touchdown drops feet older than T_c
TEST( GroundPrior, LatestTouchdownTimeoutDropsOldFeet )
{
    locomotion_reference::GroundPriorParameters parameters;
    parameters.contactTimeout = 2.0;
    const std::array<std::optional<Eigen::Vector3d>, 4> feet = { Eigen::Vector3d( 0.2, 0.15, 0.022 ), Eigen::Vector3d( 0.2, -0.15, 0.022 ),
                                                                 Eigen::Vector3d( -0.2, 0.15, 0.022 ), std::nullopt };
    const std::array<std::optional<double>, 4> times = { 10.0, 8.0, 7.9, std::nullopt };
    const std::vector<Eigen::Vector3d> points = locomotion_reference::selectContactPoints( feet, times, { false, false, false, false }, 10.0, parameters );
    ASSERT_EQ( points.size(), 2u );     // FL (0 s old) and FR (2.0 s, at the limit); RL 2.1 s old, RR never touched down
    EXPECT_NEAR( points[ 0 ].z(), 0.0, TOLERANCE );
}
