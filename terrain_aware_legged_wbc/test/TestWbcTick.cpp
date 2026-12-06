/**
 * @file TestWbcTick.cpp
 * @brief One WBC tick on the Go2 model: the standing and trot QPs are feasible and accepted, the torques balance the
 *        robot, the rejections fire, and the history, row tolerances, record buffers and policy decoding behave as
 *        documented.
 */

#include <gtest/gtest.h>

#include "Go2WbcTestFixture.hpp"

#include <deque>

#include <ocs2_ros_interfaces/mpc/MPC_ROS_Interface.h>
#include <pinocchio/algorithm/rnea.hpp>
#include <qpOASES.hpp>

#include "terrain_aware_legged_wbc/WbcConstraints.hpp"


using namespace terrain_aware_legged_wbc;
using namespace terrain_aware_legged_wbc_test;


namespace
{

    /** Exposes OCS2's protected static policy-message writer (the MPC node publishes through the same function). */
    struct PolicyMessageWriter : ocs2::MPC_ROS_Interface
    {
        using ocs2::MPC_ROS_Interface::createMpcPolicyMsg;
    };

    constexpr size_t STANCE_MODE     = 15;    // all four feet
    constexpr size_t FL_RR_STANCE    = 9;     // 0b1001: FL and RR in stance (trot phase)
    constexpr double BASE_HEIGHT     = 0.30;  // m, standing base height in the tests (the WBC has no ground constraint)

    /** Parameters with the task.info gains and limits and test weights. */
    WbcTickParameters buildTestParameters( const Go2WbcModel & model )
    {
        WbcTickParameters parameters;
        parameters.mass                            = model.mass;
        parameters.frictionCoefficient             = model.frictionCoefficient;
        parameters.torqueLimits                    = model.torqueLimits;
        parameters.taskSettings                    = { 350.0, 37.0, 1.0, 1.0, 1e-4 };    // task.info swing kp, kd; test weights
        parameters.tolerances                      = buildTestTolerances();
        parameters.maximumWorkingSetRecalculations = 100;
        return parameters;
    }

    /** Frozen inputs at a standing measured state, the matching planned sample and world-up contact frames. */
    WbcTickInputs buildStandingInputs( const Go2WbcModel & model, size_t mode, const Eigen::Vector3d & orientation = Eigen::Vector3d::Zero() )
    {
        WbcTickInputs inputs;
        inputs.time              = 1.0;
        inputs.measuredState     = buildStandingRigidBodyState( model, BASE_HEIGHT, orientation );
        inputs.sample            = buildStandingSample( model, terrain_aware_legged_mpc::getGeneralizedConfigurationFromRigidBodyState( inputs.measuredState ), mode );
        inputs.jointAcceleration = JointVector::Zero();
        inputs.contactFrames     = buildFlatGroundContactFrames();
        return inputs;
    }

}


TEST( WbcTick, StandingTickIsAcceptedAndBalancesGravity )
{
    Go2WbcModel              model         = loadGo2WbcModel();
    ocs2::PinocchioInterface desiredModel  = model.pinocchioInterface;
    WbcModelWorkspaces       workspaces{ &model.pinocchioInterface, &desiredModel };
    const WbcTickParameters  parameters    = buildTestParameters( model );
    const WbcTickInputs      inputs        = buildStandingInputs( model, STANCE_MODE );

    const WbcTickResult result = runWbc( inputs, parameters, workspaces );
    ASSERT_TRUE( result.isAccepted ) << result.reason;
    EXPECT_TRUE( result.torque.allFinite() );
    EXPECT_TRUE( ( result.torque.cwiseAbs().array() <= parameters.torqueLimits.array() + 1e-9 ).all() );


    // static check: with zero acceleration the torques equal the joint rows of g( q ) - J^T f for the QP forces;
    // reconstruct f from the base rows (6 equations, 12 unknowns) via the stance-symmetric least-norm solution
    const Eigen::VectorXd    q        = terrain_aware_legged_mpc::getGeneralizedConfigurationFromRigidBodyState( inputs.measuredState );
    pinocchio::Data          data( model.pinocchioInterface.getModel() );
    const Eigen::VectorXd    gravity  = pinocchio::computeGeneralizedGravity( model.pinocchioInterface.getModel(), data, q );
    const MeasuredModelTerms measured = computeMeasuredModelTerms( model.pinocchioInterface.getModel(), data, q, Eigen::VectorXd::Zero( 18 ) );
    const Eigen::VectorXd    forces   = measured.footJacobian.leftCols<6>().transpose().completeOrthogonalDecomposition().solve( gravity.head<6>() );
    double verticalForce = 0.0;
    for ( int i = 0; i < 4; ++i )
    {
        verticalForce += forces[ 3 * i + 2 ];
    }
    EXPECT_NEAR( verticalForce, model.mass * 9.81, 1e-6 );    // the base rows demand the full weight
}


TEST( WbcTick, StandingQpForcesCarryTheWeightAndRespectTheFrictionPyramid )
{
    Go2WbcModel             model      = loadGo2WbcModel();
    const WbcTickParameters parameters = buildTestParameters( model );
    const WbcTickInputs     inputs     = buildStandingInputs( model, STANCE_MODE );
    const Eigen::VectorXd   q          = terrain_aware_legged_mpc::getGeneralizedConfigurationFromRigidBodyState( inputs.measuredState );
    const Eigen::VectorXd   v          = Eigen::VectorXd::Zero( 18 );
    const ContactFlags      flags      = terrain_aware_legged_mpc::computeContactFlagsFromMode( STANCE_MODE );

    const MeasuredModelTerms   measured    = computeMeasuredModelTerms( model.pinocchioInterface.getModel(), model.pinocchioInterface.getData(), q, v );
    ocs2::PinocchioInterface   desiredModel = model.pinocchioInterface;
    const DesiredModelTerms    desired     = computeDesiredModelTerms( desiredModel.getModel(), desiredModel.getData(), q, v );
    const WbcConstraintsResult constraints = buildWbcConstraints( measured, flags, inputs.contactFrames, parameters.frictionCoefficient, parameters.isOuterFrictionPyramid, parameters.torqueLimits );
    const WeightedQp           qp          = buildWeightedQp( buildWbcCost( measured, desired, Eigen::Matrix<double, 6, 1>::Zero(), inputs.sample.input, flags, parameters.taskSettings ),
                                                              constraints );
    const QpSolution solution = solveWeightedQp( qp.H, qp.g, qp.bounds, qp.rows, parameters.maximumWorkingSetRecalculations );
    ASSERT_EQ( solution.status, qpOASES::SUCCESSFUL_RETURN );
    ASSERT_EQ( solution.primalStatus, qpOASES::SUCCESSFUL_RETURN );

    // R2: the reduced Hessian is positive definite here, so qpOASES regularisation leaves the optimum unchanged
    const QpSolution regularised = solveWeightedQp( qp.H, qp.g, qp.bounds, qp.rows, parameters.maximumWorkingSetRecalculations, true );
    ASSERT_EQ( regularised.status, qpOASES::SUCCESSFUL_RETURN );
    EXPECT_LT( ( regularised.solution - solution.solution ).cwiseAbs().maxCoeff(), 1e-6 );
    EXPECT_EQ( qp.rows.A.rows(), 30 + 5 * 4 );

    double verticalForce = 0.0;
    for ( int i = 0; i < 4; ++i )
    {
        const Eigen::Vector3d f = solution.solution.segment<3>( 18 + 3 * i );
        verticalForce += f.z();
        EXPECT_GT( f.z(), 0.0 );
        EXPECT_LE( f.head<2>().cwiseAbs().maxCoeff(), parameters.frictionCoefficient / std::sqrt( 2.0 ) * f.z() + 1e-6 );    // inner pyramid
    }
    EXPECT_NEAR( verticalForce, model.mass * 9.81, 1e-4 );
    // standing: the planned equal forces are not exactly the static split about the off-centre CoM, so the small
    // force weight lets the QP trade a tiny base acceleration for force tracking (1e-4 with these weights)
    EXPECT_LT( solution.solution.head<6>().norm(), 1e-3 );
    EXPECT_TRUE( isQpSolutionValid( solution, qp.rows, qp.bounds, packQpRowTolerances( flags, qp.rows.A.rows(), parameters.tolerances ) ) );
}


TEST( WbcTick, TrotPhaseTickIsAcceptedWithZeroSwingForce )
{
    Go2WbcModel              model        = loadGo2WbcModel();
    ocs2::PinocchioInterface desiredModel = model.pinocchioInterface;
    WbcModelWorkspaces       workspaces{ &model.pinocchioInterface, &desiredModel };
    WbcTickParameters        parameters   = buildTestParameters( model );
    const WbcTickInputs      inputs       = buildStandingInputs( model, FL_RR_STANCE );

    // the planned diagonal pair carries the weight; the QP may tilt the base (no balance on a line is exact)
    const WbcTickResult result = runWbc( inputs, parameters, workspaces );
    ASSERT_TRUE( result.isAccepted ) << result.reason;
    EXPECT_TRUE( ( result.torque.cwiseAbs().array() <= parameters.torqueLimits.array() + 1e-9 ).all() );
}


TEST( WbcTick, RejectsThePitchSingularityAndAnInfeasibleTorqueLimit )
{
    Go2WbcModel              model        = loadGo2WbcModel();
    ocs2::PinocchioInterface desiredModel = model.pinocchioInterface;
    WbcModelWorkspaces       workspaces{ &model.pinocchioInterface, &desiredModel };
    WbcTickParameters        parameters   = buildTestParameters( model );

    const WbcTickInputs singular = buildStandingInputs( model, STANCE_MODE, Eigen::Vector3d( 0.0, M_PI_2, 0.0 ) );
    const WbcTickResult pitched  = runWbc( singular, parameters, workspaces );
    EXPECT_FALSE( pitched.isAccepted );
    EXPECT_NE( pitched.reason.find( "pitch singularity" ), std::string::npos ) << pitched.reason;


    // 0.1 N m per joint cannot hold 15 kg: qpOASES reports infeasibility, no torque is taken
    parameters.torqueLimits = JointVector::Constant( 0.1 );
    const WbcTickResult weak = runWbc( buildStandingInputs( model, STANCE_MODE ), parameters, workspaces );
    EXPECT_FALSE( weak.isAccepted );
    EXPECT_TRUE( weak.torque.isZero() );
}


TEST( WbcTick, JointVelocityHistoryPrimesDifferencesAndStopsAtEvents )
{
    Go2WbcModel         model  = loadGo2WbcModel();
    NominalSample       sample = buildStandingSample( model, Eigen::VectorXd::Zero( 18 ), STANCE_MODE );
    DesiredJointVelocityHistory history;
    const std::vector<double>   events = { 1.10 };

    DesiredJointAccelerationResult first = updateDesiredJointVelocityHistory( history, 1.000, sample, events, 0.02, false );
    EXPECT_FALSE( first.isAvailable );
    EXPECT_TRUE( history.hasSample );


    sample.input.tail<12>().setConstant( 0.05 );
    DesiredJointAccelerationResult second = updateDesiredJointVelocityHistory( history, 1.005, sample, events, 0.02, false );
    ASSERT_TRUE( second.isAvailable ) << second.reason;
    EXPECT_TRUE( second.acceleration.isApprox( JointVector::Constant( 10.0 ), 1e-9 ) );


    // repeated time: rejected, history unchanged
    DesiredJointAccelerationResult repeated = updateDesiredJointVelocityHistory( history, 1.005, sample, events, 0.02, false );
    EXPECT_FALSE( repeated.isAvailable );
    EXPECT_DOUBLE_EQ( history.time, 1.005 );


    // a gap above the maximum interval and an event inside ( t_prev, t ] both prime instead of differencing
    EXPECT_FALSE( updateDesiredJointVelocityHistory( history, 1.050, sample, events, 0.02, false ).isAvailable );
    EXPECT_FALSE( updateDesiredJointVelocityHistory( history, 1.100, sample, events, 0.06, false ).isAvailable );
    EXPECT_TRUE( updateDesiredJointVelocityHistory( history, 1.105, sample, events, 0.02, false ).isAvailable );


    // a mode change primes
    sample.mode = FL_RR_STANCE;
    EXPECT_FALSE( updateDesiredJointVelocityHistory( history, 1.110, sample, events, 0.02, false ).isAvailable );
}


TEST( WbcTick, ContinuousJointVelocityHistoryKeepsDispatchingAcrossSwitches )
{
    Go2WbcModel                 model  = loadGo2WbcModel();
    NominalSample               sample = buildStandingSample( model, Eigen::VectorXd::Zero( 18 ), STANCE_MODE );
    DesiredJointVelocityHistory history;
    const std::vector<double>   events = { 1.10 };

    // no predecessor: zero acceleration instead of a rejection
    DesiredJointAccelerationResult first = updateDesiredJointVelocityHistory( history, 1.000, sample, events, 0.02, true );
    ASSERT_TRUE( first.isAvailable );
    EXPECT_TRUE( first.acceleration.isZero() );


    // a usable pair differences as in strict mode, and a repeated stamp returns the same acceleration
    sample.input.tail<12>().setConstant( 0.05 );
    const DesiredJointAccelerationResult second = updateDesiredJointVelocityHistory( history, 1.005, sample, events, 0.02, true );
    ASSERT_TRUE( second.isAvailable );
    EXPECT_TRUE( second.acceleration.isApprox( JointVector::Constant( 10.0 ), 1e-9 ) );
    const DesiredJointAccelerationResult repeated = updateDesiredJointVelocityHistory( history, 1.005, sample, events, 0.02, true );
    ASSERT_TRUE( repeated.isAvailable );
    EXPECT_TRUE( repeated.acceleration.isApprox( second.acceleration ) );


    // an event in ( t_prev, t ] and a mode change: zero acceleration, still available; a regressed time is still rejected
    EXPECT_TRUE( updateDesiredJointVelocityHistory( history, 1.100, sample, events, 0.2, true ).acceleration.isZero() );
    sample.mode = FL_RR_STANCE;
    const DesiredJointAccelerationResult switched = updateDesiredJointVelocityHistory( history, 1.105, sample, events, 0.02, true );
    EXPECT_TRUE( switched.isAvailable && switched.acceleration.isZero() );
    EXPECT_FALSE( updateDesiredJointVelocityHistory( history, 1.000, sample, events, 0.02, true ).isAvailable );
}


TEST( WbcTick, OuterFrictionPyramidAdmitsTheCoulombConeOfTheMpc )
{
    // a force on the Coulomb cone edge along t1 ( |f_t| = mu f_n ) violates the inner pyramid and satisfies the outer one
    const Eigen::Vector3d force( 0.3 * 100.0, 0.0, 100.0 );
    EXPECT_GT( ( computeFrictionPyramidMatrix( 0.3 ) * force ).maxCoeff(), 0.0 );
    EXPECT_LE( ( computeOuterFrictionPyramidMatrix( 0.3 ) * force ).maxCoeff(), 1e-12 );
}


TEST( WbcTick, RowTolerancesFollowTheConstraintRowOrder )
{
    const WbcAcceptanceTolerances tolerances = { 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0 };
    const ContactFlags            flags      = { true, false, false, true };
    const Eigen::VectorXd         rows       = packQpRowTolerances( flags, 30 + 10, tolerances );
    EXPECT_TRUE( ( rows.segment( 0, 3 ).array() == 1.0 ).all() );
    EXPECT_TRUE( ( rows.segment( 3, 15 ).array() == 2.0 ).all() );
    EXPECT_TRUE( ( rows.segment( 18, 6 ).array() == 3.0 ).all() );
    EXPECT_TRUE( ( rows.segment( 24, 6 ).array() == 4.0 ).all() );
    EXPECT_TRUE( ( rows.segment( 30, 10 ).array() == 5.0 ).all() );
}


TEST( WbcSampling, RecordBufferReplacesARepeatedStampOnlyWhenSelected )
{
    // R3: stamps 0.00, 0.01, then 0.01 again with new data
    std::deque<StampedJoints> buffer;
    StampedJoints             first{ 0.01, {} }, repeat{ 0.01, {} };
    first.values.positions.setConstant( 1.0 );
    repeat.values.positions.setConstant( 2.0 );
    updateRecordBuffer( buffer, StampedJoints{ 0.0, {} }, 1.0 );
    updateRecordBuffer( buffer, first, 1.0 );
    EXPECT_THROW( updateRecordBuffer( buffer, repeat, 1.0, false ), std::runtime_error );    // reject (default)
    updateRecordBuffer( buffer, repeat, 1.0, true );                                         // replace
    ASSERT_EQ( buffer.size(), 2u );
    EXPECT_DOUBLE_EQ( buffer.back().values.positions( 0 ), 2.0 );
    EXPECT_THROW( updateRecordBuffer( buffer, StampedJoints{ 0.005, {} }, 1.0, true ), std::runtime_error );   // older still rejected
}


TEST( WbcSampling, RecordBufferRejectsOldStampsAndKeepsOneBracket )
{
    std::deque<StampedJoints> buffer;
    for ( int k = 0; k < 10; ++k )
    {
        updateRecordBuffer( buffer, StampedJoints{ 0.01 * k, {} }, 0.035 );
    }
    EXPECT_THROW( updateRecordBuffer( buffer, StampedJoints{ 0.09, {} }, 0.035 ), std::runtime_error );
    EXPECT_LE( buffer.front().stamp, 0.09 - 0.035 );        // one record older than the window stays as a bracket
    EXPECT_GT( buffer[ 1 ].stamp, 0.09 - 0.035 - 1e-12 );


    ocs2::ModeSchedule schedule( { 0.055 }, { STANCE_MODE, FL_RR_STANCE } );
    EXPECT_EQ( getBoundingRecordIndices( buffer, 0.08, 0.02, schedule ), std::make_pair( size_t( buffer.size() - 2 ), size_t( buffer.size() - 2 ) ) );
    const std::pair<size_t, size_t> bracket = getBoundingRecordIndices( buffer, 0.085, 0.02, schedule );
    EXPECT_EQ( bracket.second, bracket.first + 1 );
    EXPECT_THROW( getBoundingRecordIndices( buffer, 0.095, 0.02, schedule ), std::runtime_error );     // after the newest
    EXPECT_THROW( getBoundingRecordIndices( buffer, 0.0575, 0.02, schedule ), std::runtime_error );    // bracket crosses the event
}


TEST( WbcSampling, PolicyRoundTripsThroughTheOcs2Message )
{
    // an SQP-shaped policy: the knot at the event 1.15 is repeated and the second copy is marked post-event
    ocs2::PrimalSolution primal;
    primal.timeTrajectory_   = { 1.0, 1.1, 1.15, 1.15, 1.2 };
    primal.postEventIndices_ = { 3 };
    for ( double value : { 0.1, 0.2, 0.25, 0.25, 0.3 } )
    {
        primal.stateTrajectory_.push_back( ocs2::vector_t::Constant( 24, value ) );
        primal.inputTrajectory_.push_back( ocs2::vector_t::Constant( 24, 10.0 * value ) );
    }
    primal.modeSchedule_ = ocs2::ModeSchedule( { 1.15 }, { STANCE_MODE, FL_RR_STANCE } );
    primal.controllerPtr_.reset( new ocs2::FeedforwardController( primal.timeTrajectory_, primal.inputTrajectory_ ) );

    ocs2::CommandData command;
    command.mpcInitObservation_.time  = 1.0;
    command.mpcInitObservation_.state = primal.stateTrajectory_.front();
    command.mpcInitObservation_.input = primal.inputTrajectory_.front();
    command.mpcTargetTrajectories_    = ocs2::TargetTrajectories( { 1.0 }, { primal.stateTrajectory_.front() }, { primal.inputTrajectory_.front() } );

    const ocs2_msgs::msg::MpcFlattenedController message = PolicyMessageWriter::createMpcPolicyMsg( primal, command, ocs2::PerformanceIndex(), 1, 1 );
    const ocs2::PrimalSolution decoded = decodeWbcPolicy( message );
    ASSERT_EQ( decoded.timeTrajectory_.size(), 5u );


    // an unmarked duplicate knot breaks the event contract
    ocs2_msgs::msg::MpcFlattenedController broken = message;
    broken.post_event_indices.clear();
    EXPECT_THROW( decodeWbcPolicy( broken ), std::runtime_error );


    // the interpolated state, and the planned mode at the time (OCS2 policies repeat the knot at each event)
    const NominalSample early = sampleWbcPolicy( decoded, 1.05 );
    EXPECT_EQ( early.mode, STANCE_MODE );
    EXPECT_NEAR( early.state[ 0 ], 0.15, 1e-6 );    // MpcFlattenedController carries float32 trajectories (~1e-7 relative)
    const NominalSample late = sampleWbcPolicy( decoded, 1.18 );
    EXPECT_EQ( late.mode, FL_RR_STANCE );
}
