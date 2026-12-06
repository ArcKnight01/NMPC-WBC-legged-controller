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
