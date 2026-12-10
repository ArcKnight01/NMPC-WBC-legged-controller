/**
 * @file TestWbcModel.cpp
 * @brief Measured and desired model terms on the Go2 model: mass matrix, gravity, foot Jacobians and their drift
 *        against finite differences, the centroidal momentum matrix against the MPC's, its rate against a finite
 *        difference, and the rigid-body dynamics rows against Pinocchio's inverse dynamics.
 */

#include <gtest/gtest.h>

#include "Go2WbcTestFixture.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_wbc/WbcConstraints.hpp"
#include "terrain_aware_legged_wbc/WbcCost.hpp"


using namespace terrain_aware_legged_wbc;
using terrain_aware_legged_wbc_test::loadGo2WbcModel;


namespace
{

    constexpr double FINITE_DIFFERENCE_STEP = 1e-6;    // central differences: truncation ~1e-12, rounding ~1e-10

    /** A generic configuration and velocity away from symmetry (seeded, so the test is repeatable). */
    void buildGenericState( const terrain_aware_legged_wbc_test::Go2WbcModel & model, Eigen::VectorXd & q, Eigen::VectorXd & v )
    {
        std::srand( 7 );
        q = Eigen::VectorXd::Zero( 18 );
        q.head<3>()     = Eigen::Vector3d( 0.1, -0.05, 0.32 );
        q.segment<3>( 3 ) = Eigen::Vector3d( 0.3, 0.1, -0.08 );        // yaw, pitch, roll
        q.tail<12>()    = model.standingJoints + 0.1 * Eigen::VectorXd::Random( 12 );
        v = 0.5 * Eigen::VectorXd::Random( 18 );
    }

    std::array<Eigen::Vector3d, 4> computeFootPositionsAt( const pinocchio::Model & model, pinocchio::Data & data, const Eigen::VectorXd & q )
    {
        pinocchio::forwardKinematics( model, data, q );
        pinocchio::updateFramePlacements( model, data );
        std::array<Eigen::Vector3d, 4> positions;
        const std::array<const char *, 4> frames = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };
        for ( int i = 0; i < 4; ++i )
        {
            positions[ i ] = data.oMf[ model.getFrameId( frames[ i ] ) ].translation();
        }
        return positions;
    }

}


TEST( WbcModel, MassMatrixIsSymmetricPositiveDefinite )
{
    terrain_aware_legged_wbc_test::Go2WbcModel model = loadGo2WbcModel();
    Eigen::VectorXd q, v;
    buildGenericState( model, q, v );

    const Eigen::Matrix<double, 18, 18> M = computeMassMatrix( model.pinocchioInterface.getModel(), model.pinocchioInterface.getData(), q );
    EXPECT_TRUE( M.isApprox( M.transpose(), 1e-12 ) );
    EXPECT_EQ( Eigen::LLT<Eigen::MatrixXd>( M ).info(), Eigen::Success );
    EXPECT_NEAR( M( 0, 0 ), model.mass, 1e-9 );    // translational block of the free base is m I
}


TEST( WbcModel, NonlinearEffectsAtRestAreGravity )
{
    terrain_aware_legged_wbc_test::Go2WbcModel model = loadGo2WbcModel();
    Eigen::VectorXd q, v;
    buildGenericState( model, q, v );
    const pinocchio::Model & pinocchioModel = model.pinocchioInterface.getModel();
    pinocchio::Data          reference( pinocchioModel );

    const Eigen::VectorXd b = computeNonlinearEffects( pinocchioModel, model.pinocchioInterface.getData(), q, Eigen::VectorXd::Zero( 18 ) );
    EXPECT_TRUE( b.isApprox( pinocchio::computeGeneralizedGravity( pinocchioModel, reference, q ), 1e-10 ) );
    EXPECT_NEAR( b[ 2 ], model.mass * 9.81, 1e-6 );
}


TEST( WbcModel, FootJacobianMatchesFiniteDifference )
{
    terrain_aware_legged_wbc_test::Go2WbcModel model = loadGo2WbcModel();
    Eigen::VectorXd q, v;
    buildGenericState( model, q, v );
    const pinocchio::Model & pinocchioModel = model.pinocchioInterface.getModel();
    pinocchio::Data          scratch( pinocchioModel );

    const MeasuredModelTerms measured = computeMeasuredModelTerms( pinocchioModel, model.pinocchioInterface.getData(), q, v );
    Eigen::Matrix<double, 12, 18> numerical;
    for ( int k = 0; k < 18; ++k )
    {
        Eigen::VectorXd step = Eigen::VectorXd::Zero( 18 );
        step[ k ] = FINITE_DIFFERENCE_STEP;
        const std::array<Eigen::Vector3d, 4> plus  = computeFootPositionsAt( pinocchioModel, scratch, q + step );
        const std::array<Eigen::Vector3d, 4> minus = computeFootPositionsAt( pinocchioModel, scratch, q - step );
        for ( int i = 0; i < 4; ++i )
        {
            numerical.block<3, 1>( 3 * i, k ) = ( plus[ i ] - minus[ i ] ) / ( 2 * FINITE_DIFFERENCE_STEP );
        }
    }
    EXPECT_LT( ( measured.footJacobian - numerical ).cwiseAbs().maxCoeff(), 1e-7 );


    const std::array<Eigen::Vector3d, 4> positions = computeFootPositionsAt( pinocchioModel, scratch, q );
    for ( int i = 0; i < 4; ++i )
    {
        EXPECT_TRUE( measured.footPositions[ i ].isApprox( positions[ i ], 1e-12 ) );
        EXPECT_TRUE( measured.footVelocities[ i ].isApprox( measured.footJacobian.middleRows<3>( 3 * i ) * v, 1e-12 ) );
    }
}


TEST( WbcModel, FootDriftMatchesFiniteDifferenceAlongTheVelocity )
{
    terrain_aware_legged_wbc_test::Go2WbcModel model = loadGo2WbcModel();
    Eigen::VectorXd q, v;
    buildGenericState( model, q, v );
    const pinocchio::Model & pinocchioModel = model.pinocchioInterface.getModel();
    pinocchio::Data          scratch( pinocchioModel );

    // the ZYX root has v = qdot, so Jdot v = d/dt( J( q + t v ) ) v at t = 0
    const MeasuredModelTerms measured = computeMeasuredModelTerms( pinocchioModel, model.pinocchioInterface.getData(), q, v );
    const MeasuredModelTerms plus     = computeMeasuredModelTerms( pinocchioModel, scratch, q + FINITE_DIFFERENCE_STEP * v, v );
    const MeasuredModelTerms minus    = computeMeasuredModelTerms( pinocchioModel, scratch, q - FINITE_DIFFERENCE_STEP * v, v );
    const Eigen::Matrix<double, 12, 1> numerical = ( plus.footJacobian - minus.footJacobian ) / ( 2 * FINITE_DIFFERENCE_STEP ) * v;
    EXPECT_LT( ( measured.footJacobianRateTimesVelocity - numerical ).cwiseAbs().maxCoeff(), 1e-6 );
}


TEST( WbcModel, DesiredTermsMatchTheMeasuredKinematicsAndTheMpcMomentumMatrix )
{
    terrain_aware_legged_wbc_test::Go2WbcModel model = loadGo2WbcModel();
    Eigen::VectorXd q, v;
    buildGenericState( model, q, v );
    const pinocchio::Model & pinocchioModel = model.pinocchioInterface.getModel();
    pinocchio::Data          measuredData( pinocchioModel );
    ocs2::PinocchioInterface mpcModel = model.pinocchioInterface;

    // regression: dccrba must not leave stale Jacobians behind for the foot velocities
    const DesiredModelTerms  desired  = computeDesiredModelTerms( pinocchioModel, model.pinocchioInterface.getData(), q, v );
    const MeasuredModelTerms measured = computeMeasuredModelTerms( pinocchioModel, measuredData, q, v );
    for ( int i = 0; i < 4; ++i )
    {
        EXPECT_TRUE( desired.footPositions[ i ].isApprox( measured.footPositions[ i ], 1e-12 ) );
        EXPECT_TRUE( desired.footVelocities[ i ].isApprox( measured.footVelocities[ i ], 1e-10 ) );
    }
    pinocchio::Data comData( pinocchioModel );
    EXPECT_TRUE( desired.comPosition.isApprox( pinocchio::centerOfMass( pinocchioModel, comData, q ), 1e-12 ) );


    const Eigen::MatrixXd mpcMatrix = terrain_aware_legged_mpc::computeCentroidalMomentumMatrix( mpcModel, q );
    EXPECT_TRUE( desired.centroidalMomentumMatrix.isApprox( mpcMatrix, 1e-10 ) );
}


TEST( WbcModel, MomentumMatrixRateMatchesFiniteDifference )
{
    terrain_aware_legged_wbc_test::Go2WbcModel model = loadGo2WbcModel();
    Eigen::VectorXd q, v;
    buildGenericState( model, q, v );
    const pinocchio::Model & pinocchioModel = model.pinocchioInterface.getModel();
    ocs2::PinocchioInterface scratch        = model.pinocchioInterface;

    const Eigen::Matrix<double, 6, 18> rate = computeCentroidalMomentumMatrixRate( pinocchioModel, model.pinocchioInterface.getData(), q, v );
    const Eigen::MatrixXd plus  = terrain_aware_legged_mpc::computeCentroidalMomentumMatrix( scratch, q + FINITE_DIFFERENCE_STEP * v );
    const Eigen::MatrixXd minus = terrain_aware_legged_mpc::computeCentroidalMomentumMatrix( scratch, q - FINITE_DIFFERENCE_STEP * v );
    EXPECT_LT( ( rate - ( plus - minus ) / ( 2 * FINITE_DIFFERENCE_STEP ) ).cwiseAbs().maxCoeff(), 1e-6 );
}


TEST( WbcModel, DynamicsRowsMatchPinocchiosInverseDynamics )
{
    terrain_aware_legged_wbc_test::Go2WbcModel model = loadGo2WbcModel();
    Eigen::VectorXd q, v;
    buildGenericState( model, q, v );
    const pinocchio::Model & pinocchioModel = model.pinocchioInterface.getModel();
    pinocchio::Data          reference( pinocchioModel );

    // rows: M a + b - J^T f - ( 0_6, tau ).  With tau = joint rows of rnea( q, v, a ) - J^T f, the residual is the
    // unactuated base wrench ( ( rnea - J^T f )_base, 0_12 )
    const MeasuredModelTerms measured = computeMeasuredModelTerms( pinocchioModel, model.pinocchioInterface.getData(), q, v );
    const Eigen::VectorXd    a        = Eigen::VectorXd::Random( 18 );
    const Eigen::VectorXd    f        = 50.0 * Eigen::VectorXd::Random( 12 );
    const Eigen::VectorXd    tauGen   = pinocchio::rnea( pinocchioModel, reference, q, v, a ) - measured.footJacobian.transpose() * f;

    Eigen::VectorXd z( 42 );
    z << a, f, tauGen.tail<12>();
    Eigen::VectorXd expected = Eigen::VectorXd::Zero( 18 );
    expected.head<6>() = tauGen.head<6>();
    const Task dynamics = buildRigidBodyDynamicsConstraint( measured );
    EXPECT_LT( ( dynamics.A * z - dynamics.b - expected ).cwiseAbs().maxCoeff(), 1e-8 );
}
