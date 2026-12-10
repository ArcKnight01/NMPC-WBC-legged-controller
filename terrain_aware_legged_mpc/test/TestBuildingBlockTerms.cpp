/**
Comparison of each building-block term of the optimal control problem (BuildingBlockTerms) with the OCS2 class it can
replace, on the Go2 model with identical inputs: values and derivatives
*/

#include <memory>

#include <gtest/gtest.h>

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_centroidal_model/PinocchioCentroidalDynamics.h>
#include <ocs2_core/PreComputation.h>
#include <ocs2_legged_robot/constraint/FrictionConeConstraint.h>
#include <ocs2_legged_robot/constraint/ZeroForceConstraint.h>
#include <ocs2_legged_robot/cost/LeggedRobotQuadraticTrackingCost.h>
#include <ocs2_legged_robot/foot_planner/SwingTrajectoryPlanner.h>
#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>

#include "Go2TestModel.hpp"
#include "terrain_aware_legged_mpc/BuildingBlockTerms.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"


namespace
{

    constexpr double TEST_TIME = 0.5;    // inside the trot phase 9 (FL, RR stance; FR, RL swing)


    Eigen::VectorXd buildExampleState()
    {
        Eigen::VectorXd x( 24 );
        x << 0.4, -0.1, 0.05, 0.02, -0.03, 0.1,
             0.5, 0.2, 0.32,
             0.6, 0.05, -0.04,
             0.05, 0.75, -1.5, -0.04, 0.7, -1.4, 0.03, 0.8, -1.45, -0.02, 0.72, -1.5;
        return x;
    }


    Eigen::VectorXd buildExampleInput()
    {
        Eigen::VectorXd u( 24 );
        u << 3.0, -2.0, 70.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 4.0, 75.0,
             0.1, -0.2, 0.3, -0.1, 0.2, -0.3, 0.05, 0.1, -0.05, 0.2, -0.1, 0.15;
        return u;
    }


    /** A reference manager in a stance-then-trot schedule, read through preSolverRun as the solver does. */
    std::shared_ptr<terrain_aware_legged_mpc::TerrainAwareReferenceManager> buildReferenceManager( const Eigen::VectorXd & state )
    {
        const ocs2::legged_robot::ModeSequenceTemplate trot( { 0.0, 0.3, 0.6 }, { 9, 6 } );
        auto gaitSchedule  = std::make_shared<ocs2::legged_robot::GaitSchedule>( ocs2::ModeSchedule( {}, { 15 } ), trot, 0.0 );
        auto swingPlanner  = std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner>( ocs2::legged_robot::SwingTrajectoryPlanner::Config(), 4 );
        auto manager       = std::make_shared<terrain_aware_legged_mpc::TerrainAwareReferenceManager>( gaitSchedule, swingPlanner );

        manager->setModeSchedule( ocs2::ModeSchedule( { 0.2, 0.8 }, { 15, 9, 6 } ) );
        manager->setTargetTrajectories( ocs2::TargetTrajectories( { 0.0 }, { state }, { Eigen::VectorXd::Zero( 24 ) } ) );
        manager->preSolverRun( 0.0, 1.0, state );
        return manager;
    }

}


TEST( BuildingBlockTerms, FiniteDifferenceJacobianOfAKnownFunction )
{
    const auto function = []( const Eigen::VectorXd & z ) { return Eigen::Vector2d( z( 0 ) * z( 0 ), z( 0 ) * z( 1 ) ).eval(); };

    const Eigen::MatrixXd jacobian = terrain_aware_legged_mpc::computeFiniteDifferenceJacobian( function, Eigen::Vector2d( 2.0, 3.0 ) );

    EXPECT_NEAR( jacobian( 0, 0 ), 4.0, 1e-8 );
    EXPECT_NEAR( jacobian( 0, 1 ), 0.0, 1e-8 );
    EXPECT_NEAR( jacobian( 1, 0 ), 3.0, 1e-8 );
    EXPECT_NEAR( jacobian( 1, 1 ), 2.0, 1e-8 );
}


TEST( BuildingBlockTerms, DynamicsLinearizationMatchesOcs2 )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    const Eigen::VectorXd x = buildExampleState();
    const Eigen::VectorXd u = buildExampleInput();
    const Eigen::Vector3d gravity( 0.0, 0.0, -9.81 );

    terrain_aware_legged_mpc::BuildingBlockCentroidalDynamics buildingBlocks( model.pinocchioInterface, model.centroidalModelInfo.robotMass, gravity );
    const ocs2::VectorFunctionLinearApproximation explicitLinearization = buildingBlocks.linearApproximation( 0.0, x, u, ocs2::PreComputation() );

    // OCS2's analytic linearization (PinocchioCentroidalDynamics, the double version of LeggedRobotDynamicsAD)
    ocs2::PinocchioCentroidalDynamics ocs2Dynamics( model.centroidalModelInfo );
    ocs2Dynamics.setPinocchioInterface( model.pinocchioInterface );
    ocs2::CentroidalModelPinocchioMapping mapping( model.centroidalModelInfo );
    mapping.setPinocchioInterface( model.pinocchioInterface );
    const Eigen::VectorXd q = terrain_aware_legged_mpc::getConfigurationFromCentroidalState( x );
    ocs2::updateCentroidalDynamics( model.pinocchioInterface, model.centroidalModelInfo, q );
    const Eigen::VectorXd v = mapping.getPinocchioJointVelocity( x, u );
    ocs2::updateCentroidalDynamicsDerivatives( model.pinocchioInterface, model.centroidalModelInfo, q, v );
    const ocs2::VectorFunctionLinearApproximation ocs2Linearization = ocs2Dynamics.getLinearApproximation( 0.0, x, u );


    EXPECT_NEAR( ( explicitLinearization.f - ocs2Linearization.f ).norm(), 0.0, 1e-8 );
    EXPECT_NEAR( ( explicitLinearization.dfdx - ocs2Linearization.dfdx ).cwiseAbs().maxCoeff(), 0.0, 1e-5 );
    EXPECT_NEAR( ( explicitLinearization.dfdu - ocs2Linearization.dfdu ).cwiseAbs().maxCoeff(), 0.0, 1e-5 );
}


TEST( BuildingBlockTerms, TrackingCostMatchesOcs2 )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    const Eigen::VectorXd x = buildExampleState();
    const Eigen::VectorXd u = buildExampleInput();
    auto referenceManager   = buildReferenceManager( x );

    Eigen::VectorXd reference = x;
    reference.head<6>().setZero();
    reference( 8 ) = 0.3;
    const ocs2::TargetTrajectories targets( { 0.0 }, { reference }, { Eigen::VectorXd::Zero( 24 ) } );

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity( 24, 24 ) * 2.0;
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity( 24, 24 ) * 0.01;
    Q( 3, 7 ) = Q( 7, 3 ) = 0.5;

    const terrain_aware_legged_mpc::BuildingBlockTrackingCost         buildingBlocks( Q, R, model.centroidalModelInfo.robotMass, Eigen::Vector3d( 0.0, 0.0, -9.81 ), *referenceManager );
    const ocs2::legged_robot::LeggedRobotStateInputQuadraticCost      ocs2Cost( Q, R, model.centroidalModelInfo, *referenceManager );

    const ocs2::ScalarFunctionQuadraticApproximation explicitApproximation = buildingBlocks.getQuadraticApproximation( TEST_TIME, x, u, targets, ocs2::PreComputation() );
    const ocs2::ScalarFunctionQuadraticApproximation ocs2Approximation     = ocs2Cost.getQuadraticApproximation( TEST_TIME, x, u, targets, ocs2::PreComputation() );

    EXPECT_NEAR( explicitApproximation.f, ocs2Approximation.f, 1e-9 );
    EXPECT_NEAR( ( explicitApproximation.dfdx - ocs2Approximation.dfdx ).norm(), 0.0, 1e-9 );
    EXPECT_NEAR( ( explicitApproximation.dfdu - ocs2Approximation.dfdu ).norm(), 0.0, 1e-9 );
    EXPECT_NEAR( ( explicitApproximation.dfdxx - ocs2Approximation.dfdxx ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( explicitApproximation.dfduu - ocs2Approximation.dfduu ).norm(), 0.0, 1e-12 );
}


TEST( BuildingBlockTerms, FrictionConeAndZeroForceMatchOcs2OnFlatGround )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    const Eigen::VectorXd x = buildExampleState();
    const Eigen::VectorXd u = buildExampleInput();
    auto referenceManager   = buildReferenceManager( x );
    const ocs2::PreComputation preComputation;

    for ( std::size_t i = 0; i < 4; i++ )
    {
        // friction cone (stance feet FL, RR): normal z before any terrain reference, so OCS2's cone is the same cone
        const terrain_aware_legged_mpc::BuildingBlockFrictionConeConstraint buildingBlockCone( *referenceManager, { 0.3, 25.0 }, i );
        const ocs2::legged_robot::FrictionConeConstraint                    ocs2Cone( *referenceManager, ocs2::legged_robot::FrictionConeConstraint::Config( 0.3, 25.0 ),
                                                                                      i, model.centroidalModelInfo );

        EXPECT_EQ( buildingBlockCone.isActive( TEST_TIME ), ocs2Cone.isActive( TEST_TIME ) );
        EXPECT_NEAR( buildingBlockCone.getValue( TEST_TIME, x, u, preComputation )( 0 ), ocs2Cone.getValue( TEST_TIME, x, u, preComputation )( 0 ), 1e-9 );
        EXPECT_NEAR( ( buildingBlockCone.getLinearApproximation( TEST_TIME, x, u, preComputation ).dfdu
                     - ocs2Cone.getQuadraticApproximation( TEST_TIME, x, u, preComputation ).dfdu ).norm(), 0.0, 1e-6 );

        // zero force (swing feet FR, RL)
        const terrain_aware_legged_mpc::BuildingBlockZeroForceConstraint buildingBlockZeroForce( *referenceManager, i );
        const ocs2::legged_robot::ZeroForceConstraint                    ocs2ZeroForce( *referenceManager, i, model.centroidalModelInfo );

        EXPECT_EQ( buildingBlockZeroForce.isActive( TEST_TIME ), ocs2ZeroForce.isActive( TEST_TIME ) );
        EXPECT_NEAR( ( buildingBlockZeroForce.getValue( TEST_TIME, x, u, preComputation ) - ocs2ZeroForce.getValue( TEST_TIME, x, u, preComputation ) ).norm(), 0.0, 1e-12 );
        EXPECT_NEAR( ( buildingBlockZeroForce.getLinearApproximation( TEST_TIME, x, u, preComputation ).dfdu
                     - ocs2ZeroForce.getLinearApproximation( TEST_TIME, x, u, preComputation ).dfdu ).norm(), 0.0, 1e-12 );
    }
}


TEST( BuildingBlockTerms, TerrainConeUsesTheTerrainNormal )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    const Eigen::VectorXd x = buildExampleState();
    auto referenceManager   = buildReferenceManager( x );

    // a 0.3 slope along x: a force along the normal is deep inside the cone, a vertical one of the same size less so
    const terrain_aware_legged_mpc::TerrainPlane plane{ 0.0, 0.3, 0.0 };
    referenceManager->setTerrainReferences( {}, {}, plane, 0.02 );
    const Eigen::Vector3d normal = terrain_aware_legged_mpc::computeTerrainNormal( plane );

    Eigen::VectorXd alongNormal = Eigen::VectorXd::Zero( 24 );
    Eigen::VectorXd vertical    = Eigen::VectorXd::Zero( 24 );
    alongNormal.segment<3>( 0 ) = 100.0 * normal;
    vertical.segment<3>( 0 )    = Eigen::Vector3d( 0.0, 0.0, 100.0 );

    const terrain_aware_legged_mpc::BuildingBlockFrictionConeConstraint cone( *referenceManager, { 0.3, 25.0 }, 0 );
    const double valueAlongNormal = cone.getValue( TEST_TIME, x, alongNormal, ocs2::PreComputation() )( 0 );
    const double valueVertical    = cone.getValue( TEST_TIME, x, vertical, ocs2::PreComputation() )( 0 );

    EXPECT_NEAR( valueAlongNormal, 0.3 * 100.0 - 5.0, 1e-9 );
    EXPECT_LT( valueVertical, valueAlongNormal );
}


TEST( BuildingBlockTerms, ConeUsesEachFootsFootholdNormalAfterItsTouchdown )
{
    const Eigen::VectorXd x = buildExampleState();
    auto referenceManager   = buildReferenceManager( x );

    // flat support plane; FR's planned foothold lies on a 0.3 slope along x. Schedule { 0.2, 0.8 }, { 15, 9, 6 }:
    // FR swings in 9 ( 0.2 .. 0.8 ) and touches down at 0.8; FL's swing in 6 has its touchdown at the appended stance
    const Eigen::Vector3d tilted = Eigen::Vector3d( -0.3, 0.0, 1.0 ).normalized();
    const std::vector<terrain_aware_legged_mpc::Foothold> footholds = { { Eigen::Vector3d( 0.4, 0.15, 0.0 ), tilted, true },
                                                                        { Eigen::Vector3d( 0.4, -0.15, 0.1 ), tilted, true },
                                                                        { Eigen::Vector3d( 0.0, 0.15, 0.0 ), tilted, false },
                                                                        { Eigen::Vector3d( 0.0, -0.15, 0.0 ), tilted, true } };
    referenceManager->setTerrainReferences( {}, footholds, { 0.0, 0.0, 0.0 }, 0.02 );
    referenceManager->preSolverRun( 0.0, 1.0, x );

    // FR: support plane before its touchdown, the foothold normal from it on
    EXPECT_NEAR( ( referenceManager->getContactNormal( 1, 0.1 ) - Eigen::Vector3d::UnitZ() ).norm(), 0.0, 1e-12 );
    EXPECT_NEAR( ( referenceManager->getContactNormal( 1, 0.9 ) - tilted ).norm(), 0.0, 1e-12 );
    // RL's foothold is invalid: the support plane at every time
    EXPECT_NEAR( ( referenceManager->getContactNormal( 2, 0.9 ) - Eigen::Vector3d::UnitZ() ).norm(), 0.0, 1e-12 );
    // FL is still on its current stance at 0.5 (its touchdown comes after the horizon): the support plane
    EXPECT_NEAR( ( referenceManager->getContactNormal( 0, 0.5 ) - Eigen::Vector3d::UnitZ() ).norm(), 0.0, 1e-12 );

    // the cone follows: a force along the foothold normal sits at mu f_n - eps after FR's touchdown, inside less before
    Eigen::VectorXd alongNormal = Eigen::VectorXd::Zero( 24 );
    alongNormal.segment<3>( 3 ) = 100.0 * tilted;
    const terrain_aware_legged_mpc::BuildingBlockFrictionConeConstraint cone( *referenceManager, { 0.3, 25.0 }, 1 );
    EXPECT_NEAR( cone.getValue( 0.9, x, alongNormal, ocs2::PreComputation() )( 0 ), 0.3 * 100.0 - 5.0, 1e-9 );
    EXPECT_LT( cone.getValue( 0.1, x, alongNormal, ocs2::PreComputation() )( 0 ), 0.3 * 100.0 - 5.0 );

    // the quadratic approximation uses the same normal
    EXPECT_NEAR( cone.getQuadraticApproximation( 0.9, x, alongNormal, ocs2::PreComputation() ).f( 0 ), 0.3 * 100.0 - 5.0, 1e-9 );
}


TEST( BuildingBlockTerms, ZeroVelocityIsTheFootVelocityFromOcs2sMapping )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    const Eigen::VectorXd x = buildExampleState();
    const Eigen::VectorXd u = buildExampleInput();
    auto referenceManager   = buildReferenceManager( x );

    // foot velocity through OCS2: generalized velocity from CentroidalModelPinocchioMapping, then Pinocchio's frame velocity
    ocs2::CentroidalModelPinocchioMapping mapping( model.centroidalModelInfo );
    mapping.setPinocchioInterface( model.pinocchioInterface );
    const Eigen::VectorXd q = terrain_aware_legged_mpc::getConfigurationFromCentroidalState( x );
    ocs2::updateCentroidalDynamics( model.pinocchioInterface, model.centroidalModelInfo, q );
    const Eigen::VectorXd v = mapping.getPinocchioJointVelocity( x, u );

    const pinocchio::Model & pinocchioModel = model.pinocchioInterface.getModel();
    pinocchio::Data &        pinocchioData  = model.pinocchioInterface.getData();
    pinocchio::forwardKinematics( pinocchioModel, pinocchioData, q, v );
    pinocchio::updateFramePlacements( pinocchioModel, pinocchioData );

    for ( std::size_t i = 0; i < 4; i++ )
    {
        const Eigen::Vector3d ocs2FootVelocity = pinocchio::getFrameVelocity( pinocchioModel, pinocchioData, pinocchioModel.getFrameId( terrain_aware_legged_mpc::FOOT_FRAME_NAMES[ i ] ),
                                                                              pinocchio::LOCAL_WORLD_ALIGNED ).linear();

        const terrain_aware_legged_mpc::BuildingBlockZeroVelocityConstraint zeroVelocity( *referenceManager, model.pinocchioInterface, model.centroidalModelInfo.robotMass, 0.0, i );
        EXPECT_NEAR( ( zeroVelocity.getValue( TEST_TIME, x, u, ocs2::PreComputation() ) - ocs2FootVelocity ).norm(), 0.0, 1e-8 );

        // the position gain adds k_p * p_z to the vertical row, as OCS2's Ax( 2, 2 ) = k_p
        const terrain_aware_legged_mpc::BuildingBlockZeroVelocityConstraint withGain( *referenceManager, model.pinocchioInterface, model.centroidalModelInfo.robotMass, 2.0, i );
        const double footHeight = pinocchioData.oMf[ pinocchioModel.getFrameId( terrain_aware_legged_mpc::FOOT_FRAME_NAMES[ i ] ) ].translation().z();
        EXPECT_NEAR( withGain.getValue( TEST_TIME, x, u, ocs2::PreComputation() )( 2 ), ocs2FootVelocity.z() + 2.0 * footHeight, 1e-8 );
    }
}
