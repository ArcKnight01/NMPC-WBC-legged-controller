/**
Unit tests of the contact constraints (ConstraintsManager) and the cost (CostManager), against values worked out by hand
*/

#include <cmath>

#include <gtest/gtest.h>

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"
#include "terrain_aware_legged_mpc/CostManager.hpp"


TEST( ContactFrame, IsOrthonormalWithTheNormalAsZ )
{
    const Eigen::Vector3d normal = Eigen::Vector3d( 0.2, -0.1, 1.0 ).normalized();

    const Eigen::Matrix3d R_WC = terrain_aware_legged_mpc::buildContactFrame( Eigen::Vector3d::UnitX(), normal );

    EXPECT_NEAR( ( R_WC.transpose() * R_WC - Eigen::Matrix3d::Identity() ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( R_WC.determinant(), 1.0, 1e-12 );
    EXPECT_NEAR( ( R_WC.col( 2 ) - normal ).norm(), 0.0, 1e-12 );

    // a force along the normal has only a normal component in the contact frame
    const Eigen::Vector3d contactFrameForce = terrain_aware_legged_mpc::expressContactForceInContactFrame( R_WC, 50.0 * normal );
    EXPECT_NEAR( contactFrameForce( 0 ), 0.0, 1e-12 );
    EXPECT_NEAR( contactFrameForce( 1 ), 0.0, 1e-12 );
    EXPECT_NEAR( contactFrameForce( 2 ), 50.0, 1e-12 );
}


TEST( FrictionCone, ValueMatchesTheFormula )
{
    // mu = 0.3, f = ( 3, 4, 100 ), epsilon^2 = 25: 30 - sqrt( 9 + 16 + 25 ) = 30 - sqrt( 50 )
    EXPECT_NEAR( terrain_aware_legged_mpc::computeFrictionConeValue( Eigen::Vector3d( 3.0, 4.0, 100.0 ), 0.3, 25.0 ), 30.0 - std::sqrt( 50.0 ), 1e-12 );
}


TEST( RelaxedBarrier, IsContinuousAtTheThreshold )
{
    const double w = 0.1, delta = 5.0;

    EXPECT_NEAR( terrain_aware_legged_mpc::computeRelaxedBarrierPenalty( delta + 1e-9, w, delta ),
                 terrain_aware_legged_mpc::computeRelaxedBarrierPenalty( delta, w, delta ), 1e-8 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeRelaxedBarrierPenalty( 10.0, w, delta ), -w * std::log( 10.0 ), 1e-12 );
}


TEST( Cost, FrictionConeCostSumsStanceFeetOnly )
{
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::computeCombinedFrictionConeCost( { 1.0, 2.0, 4.0, 8.0 }, { true, false, false, true } ), 9.0 );
}


TEST( Cost, TrackingStageAndHorizonCost )
{
    const Eigen::VectorXd dx = Eigen::VectorXd::Constant( 24, 1.0 );
    const Eigen::VectorXd du = Eigen::VectorXd::Constant( 24, 2.0 );

    // 1/2 * 24 * 1 + 1/2 * 24 * 4 = 60
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::computeTrackingStageCost( dx, du, Eigen::MatrixXd::Identity( 24, 24 ), Eigen::MatrixXd::Identity( 24, 24 ) ), 60.0 );
    EXPECT_DOUBLE_EQ( terrain_aware_legged_mpc::computeHorizonCost( { 1.0, 2.0, 3.0 }, { 0.1, 0.1, 0.2 } ), 0.9 );
}


TEST( Cost, InputWeightMapsTheJointBlockFromFootVelocities )
{
    const Eigen::MatrixXd forceWeight        = 2.0 * Eigen::MatrixXd::Identity( 12, 12 );
    const Eigen::MatrixXd footVelocityWeight = 3.0 * Eigen::MatrixXd::Identity( 12, 12 );
    const Eigen::MatrixXd footJacobian       = 0.5 * Eigen::MatrixXd::Identity( 12, 12 );

    const Eigen::MatrixXd R = terrain_aware_legged_mpc::computeInputWeightMatrix( forceWeight, footVelocityWeight, footJacobian );

    EXPECT_DOUBLE_EQ( R( 0, 0 ), 2.0 );
    EXPECT_DOUBLE_EQ( R( 12, 12 ), 0.75 );
    EXPECT_DOUBLE_EQ( R( 0, 12 ), 0.0 );
}


TEST( ContactEqualities, TouchdownAndClearance )
{
    EXPECT_NEAR( terrain_aware_legged_mpc::computeTouchdownResidual( Eigen::Vector3d( 1.0, 2.0, 0.02 ), Eigen::Vector3d( 1.0, 2.0, 0.0 ) )( 2 ), 0.02, 1e-12 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeSwingClearanceValue( Eigen::Vector3d( 0.0, 0.0, 0.15 ), 0.05, 0.08 ), 0.02, 1e-12 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeNormalVelocityResidual( Eigen::Vector3d( 0.3, 0.0, 0.2 ), Eigen::Vector3d( 0.0, 0.0, 0.1 ), Eigen::Vector3d::UnitZ() ), 0.1, 1e-12 );
}


TEST( FrictionCone, GradientAndHessianMatchFiniteDifferences )
{
    const Eigen::Vector3d force( 3.0, -2.0, 40.0 );
    const double          mu = 0.3, epsilon2 = 25.0, step = 1e-5;
    const Eigen::Vector3d gradient = terrain_aware_legged_mpc::computeFrictionConeGradient( force, mu, epsilon2 );
    const Eigen::Matrix3d hessian  = terrain_aware_legged_mpc::computeFrictionConeHessian( force, epsilon2 );
    for ( int k = 0; k < 3; ++k )
    {
        const Eigen::Vector3d delta = step * Eigen::Vector3d::Unit( k );
        EXPECT_NEAR( gradient[ k ], ( terrain_aware_legged_mpc::computeFrictionConeValue( force + delta, mu, epsilon2 )
                                      - terrain_aware_legged_mpc::computeFrictionConeValue( force - delta, mu, epsilon2 ) ) / ( 2 * step ), 1e-8 );
        const Eigen::Vector3d column = ( terrain_aware_legged_mpc::computeFrictionConeGradient( force + delta, mu, epsilon2 )
                                         - terrain_aware_legged_mpc::computeFrictionConeGradient( force - delta, mu, epsilon2 ) ) / ( 2 * step );
        EXPECT_LT( ( hessian.col( k ) - column ).cwiseAbs().maxCoeff(), 1e-8 );
    }
}


// Convex foothold regions (eq:perceptive-polygon-edge-normal, eq:perceptive-region-constraint-value,
// eq:perceptive-region-constraint-jacobian): a 0.2 m square centred on the foothold, flat ground

namespace
{
    std::vector<Eigen::Vector3d> squareAround( const Eigen::Vector3d & centre, double halfSide )
    {
        return { centre + Eigen::Vector3d( -halfSide, -halfSide, 0.0 ), centre + Eigen::Vector3d( halfSide, -halfSide, 0.0 ),
                 centre + Eigen::Vector3d( halfSide, halfSide, 0.0 ),   centre + Eigen::Vector3d( -halfSide, halfSide, 0.0 ) };
    }
}


TEST( FootholdRegion, EdgeNormalPointsOutOfACounterClockwisePolygon )
{
    const Eigen::Vector2d normal = terrain_aware_legged_mpc::computePolygonEdgeNormal( Eigen::Vector2d( -1.0, -1.0 ), Eigen::Vector2d( 1.0, -1.0 ) );
    EXPECT_NEAR( ( normal - Eigen::Vector2d( 0.0, -1.0 ) ).norm(), 0.0, 1e-12 );    // bottom edge, outward is -y
}


TEST( FootholdRegion, ChartCoordinatesProjectOntoTheTangentBasis )
{
    Eigen::Matrix<double, 3, 2> U;
    U << 1.0, 0.0, 0.0, 1.0, 0.0, 0.0;
    const Eigen::Vector2d u = terrain_aware_legged_mpc::computePlaneChartCoordinates( Eigen::Vector3d( 1.3, 2.4, 0.7 ), Eigen::Vector3d( 1.0, 2.0, 0.0 ), U );
    EXPECT_NEAR( ( u - Eigen::Vector2d( 0.3, 0.4 ) ).norm(), 0.0, 1e-12 );
}


TEST( FootholdRegion, ValuesArePositiveInsideAndNegativeOutside )
{
    const Eigen::Vector3d origin( 1.0, 2.0, 0.02 );
    const std::optional<terrain_aware_legged_mpc::FootholdRegion> region =
        terrain_aware_legged_mpc::buildFootholdRegion( squareAround( origin, 0.1 ), origin, Eigen::Vector3d::UnitZ() );
    ASSERT_TRUE( region.has_value() );
    ASSERT_EQ( region->vertices.size(), 4u );

    // centre: every edge 0.1 m away, minus r_patch 0.02 and m_edge 0.01
    const Eigen::VectorXd centre = terrain_aware_legged_mpc::computeRegionConstraintValues( Eigen::Vector2d::Zero(), *region, 0.02, 0.01 );
    for ( int j = 0; j < centre.size(); j++ )
    {
        EXPECT_NEAR( centre( j ), 0.07, 1e-12 );
    }

    // 0.05 m beyond the +x edge: that edge's value is -( 0.05 + 0.02 + 0.01 )
    const Eigen::VectorXd outside = terrain_aware_legged_mpc::computeRegionConstraintValues( Eigen::Vector2d( 0.15, 0.0 ), *region, 0.02, 0.01 );
    EXPECT_NEAR( outside.minCoeff(), -0.08, 1e-12 );
}


TEST( FootholdRegion, JacobianMatchesFiniteDifferences )
{
    const Eigen::Vector3d origin( 0.0, 0.0, 0.0 );
    const Eigen::Vector3d normal = Eigen::Vector3d( 0.2, -0.1, 1.0 ).normalized();    // sloped plane
    const std::optional<terrain_aware_legged_mpc::FootholdRegion> region =
        terrain_aware_legged_mpc::buildFootholdRegion( { Eigen::Vector3d( -0.1, -0.1, 0.0 ), Eigen::Vector3d( 0.1, -0.1, 0.0 ), Eigen::Vector3d( 0.0, 0.1, 0.0 ) },
                                                       origin, normal );
    ASSERT_TRUE( region.has_value() );

    // a linear foot map p( x ) = J x keeps the test free of kinematics
    const Eigen::MatrixXd J = Eigen::MatrixXd::Random( 3, 5 );
    const Eigen::VectorXd x = Eigen::VectorXd::Random( 5 ) * 0.05;
    const auto values = [ & ]( const Eigen::VectorXd & state )
    {
        const Eigen::Vector2d u = terrain_aware_legged_mpc::computePlaneChartCoordinates( J * state, region->origin, region->tangentBasis );
        return terrain_aware_legged_mpc::computeRegionConstraintValues( u, *region, 0.0, 0.0 );
    };
    const Eigen::MatrixXd jacobian = terrain_aware_legged_mpc::computeRegionConstraintJacobian( *region, J );
    const double          step     = 1e-6;
    for ( int k = 0; k < 5; k++ )
    {
        const Eigen::VectorXd delta  = Eigen::VectorXd::Unit( 5, k ) * step;
        const Eigen::VectorXd column = ( values( x + delta ) - values( x - delta ) ) / ( 2 * step );
        EXPECT_LT( ( jacobian.col( k ) - column ).cwiseAbs().maxCoeff(), 1e-8 );
    }
}


TEST( FootholdRegion, RejectsTooFewVerticesAndZeroLengthEdges )
{
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    EXPECT_FALSE( terrain_aware_legged_mpc::buildFootholdRegion( { origin, Eigen::Vector3d::UnitX() }, origin, Eigen::Vector3d::UnitZ() ).has_value() );
    EXPECT_FALSE( terrain_aware_legged_mpc::buildFootholdRegion( { origin, Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitX() }, origin,
                                                                 Eigen::Vector3d::UnitZ() ).has_value() );
}


// Signed distance field (eq:perceptive-sdf-trilinear, eq:perceptive-sdf-trilinear-gradient, eq:perceptive-sdf-clearance-jacobian)

namespace
{
    /** A 4 x 3 x 5 field sampled from d( c ) = g^T c + k, which trilinear interpolation reproduces exactly. */
    terrain_aware_legged_mpc::SignedDistanceField linearField( const Eigen::Vector3d & g, double k )
    {
        terrain_aware_legged_mpc::SignedDistanceField field{ Eigen::Vector3d( -0.1, 0.2, 0.0 ), 0.05, Eigen::Vector3i( 4, 3, 5 ), {} };
        for ( int c = 0; c < 5; c++ )
            for ( int b = 0; b < 3; b++ )
                for ( int a = 0; a < 4; a++ )
                    field.values.push_back( g.dot( field.origin + field.spacing * Eigen::Vector3d( a, b, c ) ) + k );
        return field;
    }
}


TEST( SignedDistanceField, TrilinearReproducesALinearField )
{
    const Eigen::Vector3d g( 0.3, -0.5, 0.8 );
    const terrain_aware_legged_mpc::SignedDistanceField field = linearField( g, 0.1 );

    const Eigen::Vector3d inside( -0.03, 0.27, 0.13 );
    const std::optional<double>          d        = terrain_aware_legged_mpc::computeSignedDistance( field, inside );
    const std::optional<Eigen::Vector3d> gradient = terrain_aware_legged_mpc::computeSignedDistanceGradient( field, inside );
    ASSERT_TRUE( d.has_value() );
    ASSERT_TRUE( gradient.has_value() );
    EXPECT_NEAR( *d, g.dot( inside ) + 0.1, 1e-12 );
    EXPECT_NEAR( ( *gradient - g ).norm(), 0.0, 1e-10 );

    // the far corner sample is inside the grid
    const Eigen::Vector3d corner = field.origin + field.spacing * Eigen::Vector3d( 3, 2, 4 );
    ASSERT_TRUE( terrain_aware_legged_mpc::computeSignedDistance( field, corner ).has_value() );
    EXPECT_NEAR( *terrain_aware_legged_mpc::computeSignedDistance( field, corner ), g.dot( corner ) + 0.1, 1e-12 );
}


TEST( SignedDistanceField, OutsideTheGridIsUnknown )
{
    const terrain_aware_legged_mpc::SignedDistanceField field = linearField( Eigen::Vector3d::UnitZ(), 0.0 );
    EXPECT_FALSE( terrain_aware_legged_mpc::computeSignedDistance( field, Eigen::Vector3d( -0.2, 0.25, 0.1 ) ).has_value() );
    EXPECT_FALSE( terrain_aware_legged_mpc::computeSignedDistanceGradient( field, Eigen::Vector3d( 0.0, 0.25, 0.5 ) ).has_value() );
}


TEST( SignedDistanceField, SphereCollisionValueAndJacobian )
{
    EXPECT_NEAR( terrain_aware_legged_mpc::computeSphereCollisionValue( 0.10, 0.03, 0.02 ), 0.05, 1e-12 );

    const Eigen::Vector3d    gradient( 0.0, 0.6, 0.8 );
    const Eigen::MatrixXd    J        = Eigen::MatrixXd::Random( 3, 4 );
    const Eigen::RowVectorXd jacobian = terrain_aware_legged_mpc::computeSphereCollisionJacobian( gradient, J );
    EXPECT_NEAR( ( jacobian - gradient.transpose() * J ).norm(), 0.0, 1e-12 );
}


TEST( SwingPhase, IsTheFractionOfTheSwingOfThatLeg )
{
    // stance ( 15 ), FL swing ( 7 = 15 - 8 ) from 1.0 s to 1.5 s, stance ( 15 )
    const ocs2::ModeSchedule schedule( { 1.0, 1.5 }, { 15, 7, 15 } );
    const std::optional<double> phase = terrain_aware_legged_mpc::computeSwingPhase( schedule, 0, 1.25 );
    ASSERT_TRUE( phase.has_value() );
    EXPECT_NEAR( *phase, 0.5, 1e-12 );
    EXPECT_FALSE( terrain_aware_legged_mpc::computeSwingPhase( schedule, 1, 1.25 ).has_value() );    // FR in stance
    EXPECT_FALSE( terrain_aware_legged_mpc::computeSwingPhase( schedule, 0, 0.5 ).has_value() );     // FL in stance
}
