#include <gtest/gtest.h>

#include "terrain_aware_legged_wbc/WbcCost.hpp"
#include "terrain_aware_legged_wbc/WbcQpAssembly.hpp"
#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"
#include <cmath>
#include <stdexcept>

namespace terrain_aware_legged_wbc{
int runMathematicsChecks(){

    MeasuredModelTerms measured{};
    measured.massMatrix.setIdentity();
    measured.nonlinearEffects.setOnes();
    measured.footJacobian.setRandom();
    measured.footJacobianRateTimesVelocity.setRandom();
    Eigen::VectorXd z = Eigen::VectorXd::Random( 42 );
    Task dynamics = buildRigidBodyDynamicsConstraint( measured );
    Eigen::VectorXd residual = z.head( 18 ) + measured.nonlinearEffects - measured.footJacobian.transpose() * z.segment( 18, 12 );
    residual.tail( 12 ) -= z.tail( 12 );
    if( !( dynamics.A * z - dynamics.b ).isApprox( residual ) ) throw std::runtime_error( "Dynamics signs" );
    std::array<Eigen::Matrix3d, 4> contactFrames;
    std::array<Eigen::Vector3d, 4> accelerationCommands;
    for( int i = 0; i < 4; ++i ){
        contactFrames[ i ].setIdentity();
        accelerationCommands[ i ].setZero();
    }
    const Eigen::Matrix<double, 5, 3> D = computeFrictionPyramidMatrix( 0.3 );
    for( int mode = 0; mode < 16; ++mode ){
        ContactFlags contactFlags;
        int count = 0;
        for( int i = 0; i < 4; ++i ){ contactFlags[ i ] = ( mode & ( 1 << i ) ) != 0; count += contactFlags[ i ]; }
        Task stance = buildPlannedStanceZeroAccelerationConstraint( measured, contactFlags );
        Task swing = buildPlannedSwingZeroForceConstraint( contactFlags );
        InequalityTask friction = buildPlannedStanceFrictionPyramidConstraint( D, contactFrames, contactFlags );
        ConstraintRows constraints = buildQpConstraintRows( { dynamics, stance, swing }, { friction } );
        if( constraints.A.rows() != 30 + 5 * count || stance.A.rows() != 3 * count || swing.A.rows() != 12 - 3 * count ) throw std::runtime_error( "Contact row counts" );
        Task task = buildSwingFootAccelerationTrackingTask( measured, accelerationCommands, contactFlags );
        if( task.A.rows() != 12 - 3 * count ) throw std::runtime_error( "Swing task rows" );
    }
    Task task{ Eigen::MatrixXd::Random( 7, 42 ), Eigen::VectorXd::Random( 7 ) };
    Task weighted = computeWeightedTask( task, 2.5 );
    Task stacked = buildStackedTask( { weighted, task } );
    if( std::abs( ( stacked.A * z - stacked.b ).squaredNorm() - 3.5 * ( task.A * z - task.b ).squaredNorm() ) > 1e-9 ) throw std::runtime_error( "Weight applied once" );
    if( !computeQpGradient( stacked ).isApprox( -stacked.A.transpose() * stacked.b ) ) throw std::runtime_error( "Gradient" );
    Eigen::VectorXd plannedState = Eigen::VectorXd::Random( 24 );
    Eigen::VectorXd plannedInput = Eigen::VectorXd::Random( 24 );
    Eigen::Matrix<double, 6, 18> centroidalMomentumMatrix = Eigen::Matrix<double, 6, 18>::Random();
    centroidalMomentumMatrix.leftCols( 6 ).setIdentity();
    Eigen::VectorXd desiredVelocity = computeDesiredGeneralizedVelocity( plannedState, plannedInput, centroidalMomentumMatrix, 15.0 );
    if( !( centroidalMomentumMatrix * desiredVelocity ).isApprox( 15.0 * plannedState.head( 6 ) ) ) throw std::runtime_error( "Momentum reconstruction" );
    if( !getDesiredConfigurationFromPlannedState( plannedState ).isApprox( plannedState.tail( 18 ) ) ) throw std::runtime_error( "State extraction" );
    Eigen::Matrix<double, 12, 1> previousDesiredJointVelocity = Eigen::Matrix<double, 12, 1>::Zero();
    Eigen::Matrix<double, 12, 1> desiredJointVelocity = Eigen::Matrix<double, 12, 1>::Ones();
    if( !computeDesiredJointAcceleration( desiredJointVelocity, previousDesiredJointVelocity, 0.5 ).isApprox( 2.0 * desiredJointVelocity ) || !previousDesiredJointVelocity.isZero() ) throw std::runtime_error( "Difference and history" );
    VariableBounds bounds = buildTorqueLimitBounds( 23.7 * desiredJointVelocity );
    if( !bounds.lower.tail( 12 ).isApprox( -23.7 * desiredJointVelocity ) || !getFeedforwardTorque( z ).isApprox( z.tail( 12 ) ) ) throw std::runtime_error( "Torque bounds/extraction" );
    return 0;
}

}
TEST( WbcMathematics, RowCountsSignsWeightsAndExtraction )
{
    EXPECT_NO_THROW( terrain_aware_legged_wbc::runMathematicsChecks() );
}


TEST( WbcMathematics, FrictionPyramidOnATiltedSurface )
{
    // Surface tilted by a = 0.3 rad about the world y axis, contact frame R_WC = [ t_1 t_2 n ] from the MPC building
    // block. Rows A z <= b with A = D R_WC^T on the force of foot 0 (z = [ a, f, tau ], f in W, ground on robot).
    const double          a      = 0.3;
    const double          mu     = 0.3;
    const Eigen::Vector3d normal( std::sin( a ), 0.0, std::cos( a ) );
    const Eigen::Matrix3d R_WC   = terrain_aware_legged_mpc::buildContactFrame( Eigen::Vector3d::UnitX(), normal );

    std::array<Eigen::Matrix3d, 4> contactFrames;
    contactFrames.fill( R_WC );
    const terrain_aware_legged_wbc::ContactFlags flags = { true, false, false, false };
    const terrain_aware_legged_wbc::InequalityTask inner = terrain_aware_legged_wbc::buildPlannedStanceFrictionPyramidConstraint(
        terrain_aware_legged_wbc::computeFrictionPyramidMatrix( mu ), contactFrames, flags );
    const terrain_aware_legged_wbc::InequalityTask outer = terrain_aware_legged_wbc::buildPlannedStanceFrictionPyramidConstraint(
        terrain_aware_legged_wbc::computeOuterFrictionPyramidMatrix( mu ), contactFrames, flags );
    const auto isInside = []( const terrain_aware_legged_wbc::InequalityTask & task, const Eigen::Vector3d & worldForce ){
        Eigen::VectorXd z = Eigen::VectorXd::Zero( 42 );
        z.segment<3>( 18 ) = worldForce;
        return ( ( task.A * z - task.b ).array() <= 1e-9 ).all();
    };

    // along the normal: inside both pyramids
    EXPECT_TRUE( isInside( inner, 100.0 * normal ) );
    EXPECT_TRUE( isInside( outer, 100.0 * normal ) );

    // world vertical: tangential 100 sin a = 29.55 N > mu f_n = 28.66 N, outside both (inside on flat ground)
    EXPECT_FALSE( isInside( inner, Eigen::Vector3d( 0.0, 0.0, 100.0 ) ) );
    EXPECT_FALSE( isInside( outer, Eigen::Vector3d( 0.0, 0.0, 100.0 ) ) );

    // f_C = ( 25, 0, 100 ): inside the cone and the outer pyramid ( 25 <= 30 ), outside the inner one ( 25 > 30 / sqrt 2 )
    const Eigen::Vector3d betweenForce = R_WC * Eigen::Vector3d( 25.0, 0.0, 100.0 );
    EXPECT_TRUE( isInside( outer, betweenForce ) );
    EXPECT_FALSE( isInside( inner, betweenForce ) );

    // f_C = ( 0, 20, 100 ): inside both ( 20 <= 21.2 )
    EXPECT_TRUE( isInside( inner, R_WC * Eigen::Vector3d( 0.0, 20.0, 100.0 ) ) );

    // pulling away from the surface violates the unilateral row
    EXPECT_FALSE( isInside( outer, -10.0 * normal ) );
}
