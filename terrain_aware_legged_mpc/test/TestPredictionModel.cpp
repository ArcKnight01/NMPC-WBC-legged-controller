/**
Comparison of the explicit prediction model (buildStateDerivative) with OCS2's centroidal dynamics
(PinocchioCentroidalDynamics::getValue) on the Go2 model, and checks of the discretization
*/

#include <cmath>

#include <gtest/gtest.h>

#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_centroidal_model/PinocchioCentroidalDynamics.h>

#include "Go2TestModel.hpp"
#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"


namespace
{

    Eigen::VectorXd buildExampleState()
    {
        Eigen::VectorXd x( 24 );
        x << 0.4, -0.1, 0.05, 0.02, -0.03, 0.1,                                        // h_G / m
             0.5, 0.2, 0.32,                                                         // p_b
             0.6, 0.05, -0.04,                                                       // theta_b
             0.05, 0.75, -1.5, -0.04, 0.7, -1.4, 0.03, 0.8, -1.45, -0.02, 0.72, -1.5;  // q_j
        return x;
    }


    Eigen::VectorXd buildExampleInput()
    {
        Eigen::VectorXd u( 24 );
        u << 5.0, -2.0, 70.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -3.0, 1.0, 75.0,          // trot: FL and RR in stance
             0.5, -1.0, 2.0, -0.3, 0.8, -1.5, 0.2, -0.6, 1.2, 0.1, 0.4, -0.9;          // joint velocities
        return u;
    }

}


TEST( PredictionModel, StateDerivativeMatchesOcs2CentroidalDynamics )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    const Eigen::VectorXd x = buildExampleState();
    const Eigen::VectorXd u = buildExampleInput();


    const Eigen::VectorXd explicitDerivative = terrain_aware_legged_mpc::buildStateDerivative( x, u, model.pinocchioInterface,
                                                                                              model.centroidalModelInfo.robotMass,
                                                                                              Eigen::Vector3d( 0.0, 0.0, -9.81 ) );


    ocs2::PinocchioCentroidalDynamics ocs2Dynamics( model.centroidalModelInfo );
    ocs2Dynamics.setPinocchioInterface( model.pinocchioInterface );
    ocs2::updateCentroidalDynamics( model.pinocchioInterface, model.centroidalModelInfo, terrain_aware_legged_mpc::getConfigurationFromCentroidalState( x ) );
    const Eigen::VectorXd ocs2Derivative = ocs2Dynamics.getValue( 0.0, x, u );


    ASSERT_EQ( explicitDerivative.size(), 24 );
    EXPECT_NEAR( ( explicitDerivative - ocs2Derivative ).norm(), 0.0, 1e-8 );
}


TEST( PredictionModel, ClosedFormBaseInverseMatchesTheNumericalInverse )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    const Eigen::VectorXd q = terrain_aware_legged_mpc::getConfigurationFromCentroidalState( buildExampleState() );

    const Eigen::MatrixXd             A_G = terrain_aware_legged_mpc::computeCentroidalMomentumMatrix( model.pinocchioInterface, q );
    const Eigen::Matrix<double, 6, 6> A_b = A_G.leftCols<6>();

    const Eigen::Matrix<double, 6, 6> closedForm = terrain_aware_legged_mpc::computeBaseMomentumMatrixInverse( A_b, model.centroidalModelInfo.robotMass );

    EXPECT_NEAR( ( closedForm * A_b - Eigen::Matrix<double, 6, 6>::Identity() ).norm(), 0.0, 1e-9 );
}


TEST( PredictionModel, HeunStepAndShootingDefect )
{
    const Eigen::VectorXd x  = Eigen::VectorXd::Constant( 24, 1.0 );
    const Eigen::VectorXd k1 = Eigen::VectorXd::Constant( 24, 2.0 );
    const Eigen::VectorXd k2 = Eigen::VectorXd::Constant( 24, 4.0 );

    // x + dt/2 * ( k1 + k2 ) = 1 + 0.05 * 6 = 1.3
    const Eigen::VectorXd next = terrain_aware_legged_mpc::computeRungeKutta2Step( x, k1, k2, 0.1 );
    EXPECT_NEAR( next( 0 ), 1.3, 1e-12 );
    EXPECT_NEAR( terrain_aware_legged_mpc::computeShootingDefect( next, next ).norm(), 0.0, 1e-12 );
}


TEST( PredictionModel, StandingFootPositionsAreBelowTheBase )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    Eigen::VectorXd x = buildExampleState();
    x.segment<3>( 9 ).setZero();

    const std::array<Eigen::Vector3d, 4> feet = terrain_aware_legged_mpc::computeFootPositions( model.pinocchioInterface,
                                                                                                terrain_aware_legged_mpc::getConfigurationFromCentroidalState( x ) );

    // FL and FR ahead of RL and RR, left feet at larger y, all below the base
    EXPECT_GT( feet[ 0 ]( 0 ), feet[ 2 ]( 0 ) );
    EXPECT_GT( feet[ 0 ]( 1 ), feet[ 1 ]( 1 ) );
    for ( const Eigen::Vector3d & foot : feet )
    {
        EXPECT_LT( foot( 2 ), x( 8 ) );
    }
}
