/**
 * @file TestMpcSolve.cpp
 * @brief The whole MPC, assembled as MpcNode assembles it (go2_description task.info and reference.info), solves a
 *        standing problem: the SQP converges, the contact forces carry the weight, the base stays put, and the
 *        building-block implementations reach the same policy as OCS2's (config-selected) implementations.
 *        The first run generates the CppAD libraries in $HOME/ocs2_cpp_ad/terrain_aware_legged_mpc (minutes).
 */

#include <gtest/gtest.h>

#include <optional>

#include <pinocchio/fwd.hpp>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <cstdlib>
#include <numeric>
#include <functional>
#include <iostream>
#include <memory>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_legged_robot/common/ModelSettings.h>
#include <ocs2_legged_robot/foot_planner/SwingTrajectoryPlanner.h>
#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_sqp/SqpSettings.h>

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_mpc/CostManager.hpp"
#include "terrain_aware_legged_mpc/MpcSolver.hpp"
#include "terrain_aware_legged_mpc/OptimalControlProblem.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"
#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


using namespace terrain_aware_legged_mpc;


namespace
{

    constexpr double GRAVITY                    = -9.81;    // m/s^2, as MpcNode
    constexpr double FRICTION_CONE_REGULARIZATION = 25.0;   // N^2, MpcNode's DEFAULT_FRICTION_CONE_REGULARIZATION
    constexpr int    SOLVES                     = 20;       // receding-horizon solves (one SQP iteration each, task.info)
    constexpr double MPC_PERIOD                 = 0.01;     // s, 100 Hz
    constexpr double FOOT_RADIUS                  = 0.02;   // m, mpc.yaml foot_radius
    constexpr double CLEARANCE_BARRIER_WEIGHT     = 0.1;    // test values for the clearance barrier (not commissioned)
    constexpr double CLEARANCE_BARRIER_RELAXATION = 0.005;  // m

    /** Everything one MPC owns, built as MpcNode's constructor builds it. */
    struct StandingMpc{
        std::unique_ptr<ocs2::PinocchioInterface>     pinocchioInterface;
        ocs2::CentroidalModelInfo                     centroidalModelInfo;
        std::shared_ptr<TerrainAwareReferenceManager> referenceManager;
        std::unique_ptr<ocs2::Initializer>            initializer;
        std::unique_ptr<ocs2::SqpMpc>                 mpc;
        ReferenceParameters                           referenceParameters;
        Eigen::VectorXd                               initialState;
    };


    StandingMpc buildStandingMpc( const ProblemImplementation & implementation, bool isTerrainClearanceUsed = false )
    {
        const std::string share         = ament_index_cpp::get_package_share_directory( "go2_description" );
        const std::string taskPath      = share + "/config/ocs2/task.info";
        const std::string referencePath = share + "/config/ocs2/reference.info";
        const std::vector<std::string> jointNames = { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                                      "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" };
        const std::vector<std::string> footNames  = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };

        StandingMpc built;
        ocs2::legged_robot::ModelSettings modelSettings = ocs2::legged_robot::loadModelSettings( taskPath, "model_settings", false );
        modelSettings.jointNames       = jointNames;
        modelSettings.contactNames3DoF = footNames;
        modelSettings.modelFolderCppAd = std::string( std::getenv( "HOME" ) ) + "/ocs2_cpp_ad/terrain_aware_legged_mpc";    // the node's folder

        const ocs2::mpc::Settings mpcSettings = ocs2::mpc::loadSettings( taskPath, "mpc", false );
        ocs2::sqp::Settings       sqpSettings = ocs2::sqp::loadSettings( taskPath, "sqp", false );
        sqpSettings.printSolverStatistics = false;

        built.pinocchioInterface = std::make_unique<ocs2::PinocchioInterface>( ocs2::centroidal_model::createPinocchioInterface( share + "/urdf/robot.urdf", jointNames ) );
        const Eigen::VectorXd standingJoints = ocs2::centroidal_model::loadDefaultJointState( 12, referencePath );
        built.centroidalModelInfo = ocs2::centroidal_model::createCentroidalModelInfo( *built.pinocchioInterface, ocs2::centroidal_model::loadCentroidalType( taskPath ),
                                                                                       standingJoints, footNames, {} );

        auto gaitSchedule  = std::make_shared<ocs2::legged_robot::GaitSchedule>( ocs2::legged_robot::loadModeSchedule( referencePath, "initialModeSchedule", false ),
                                                                                 ocs2::legged_robot::loadModeSequenceTemplate( referencePath, "defaultModeSequenceTemplate", false ),
                                                                                 modelSettings.phaseTransitionStanceTime );
        auto swingPlanner  = std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner>( ocs2::legged_robot::loadSwingTrajectorySettings( taskPath, "swing_trajectory_config", false ), 4 );
        built.referenceManager = std::make_shared<TerrainAwareReferenceManager>( gaitSchedule, swingPlanner );
        built.referenceManager->setSwingHeightSource( SwingHeightSource::Ocs2FlatGround );

        Eigen::MatrixXd stateWeight( 24, 24 ), footSpaceInputWeight( 24, 24 );
        built.initialState.resize( 24 );
        ocs2::loadData::loadEigenMatrix( taskPath, "Q", stateWeight );
        ocs2::loadData::loadEigenMatrix( taskPath, "R", footSpaceInputWeight );
        ocs2::loadData::loadEigenMatrix( taskPath, "initialState", built.initialState );
        built.initialState.tail<12>() = standingJoints;    // start on the reference posture (task.info's 0.72 / -1.44 differs from reference.info)
        const Eigen::Matrix<double, 12, 12> footJointJacobian = computeFootJointJacobian( *built.pinocchioInterface, getConfigurationFromCentroidalState( built.initialState ) );
        const Eigen::MatrixXd inputWeight = computeInputWeightMatrix( footSpaceInputWeight.topLeftCorner( 12, 12 ), footSpaceInputWeight.bottomRightCorner( 12, 12 ), footJointJacobian );

        double frictionCoefficient = 0.0, barrierWeight = 0.0, barrierRelaxation = 0.0;
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.frictionCoefficient", frictionCoefficient );
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.mu", barrierWeight );
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.delta", barrierRelaxation );
        const OptimalControlProblemParameters parameters{ stateWeight, inputWeight, { frictionCoefficient, FRICTION_CONE_REGULARIZATION },
                                                          { barrierWeight, barrierRelaxation }, Eigen::Vector3d( 0.0, 0.0, GRAVITY ), 0.0,
                                                          isTerrainClearanceUsed, FOOT_RADIUS, { CLEARANCE_BARRIER_WEIGHT, CLEARANCE_BARRIER_RELAXATION } };

        const ocs2::OptimalControlProblem problem = buildOptimalControlProblem( *built.pinocchioInterface, built.centroidalModelInfo, *built.referenceManager,
                                                                                modelSettings, parameters, implementation );
        built.initializer = buildInitializer( built.centroidalModelInfo, *built.referenceManager );
        built.mpc         = buildSqpMpc( mpcSettings, sqpSettings, problem, *built.initializer, built.referenceManager );

        double nominalBaseClearance = 0.0;
        ocs2::loadData::loadCppDataType( referencePath, "comHeight", nominalBaseClearance );
        built.referenceParameters = { sqpSettings.dt, static_cast<int>( std::ceil( mpcSettings.timeHorizon_ / sqpSettings.dt ) ), nominalBaseClearance,
                                      built.centroidalModelInfo.robotMass, Eigen::Vector3d( 0.0, 0.0, GRAVITY ), standingJoints };
        return built;
    }


    /** The planned mode schedule at time t, as MpcNode builds it each tick. */
    using ScheduleAtTime = std::function<ocs2::ModeSchedule( double )>;

    /** Run the receding-horizon loop from the initial state (the robot follows the plan exactly); return the last policy. */
    MpcPolicy runStandingLoop( StandingMpc &          built,
                               const ScheduleAtTime & scheduleAt = []( double ){ return ocs2::ModeSchedule( {}, { 15 } ); },
                               std::vector<double> *  solveTimes = nullptr )
    {
        Eigen::VectorXd          state     = built.initialState;
        Eigen::VectorXd          lastInput = Eigen::VectorXd::Zero( 24 );
        MpcPolicy                policy;
        for ( int k = 0; k < SOLVES; ++k )
        {
            const double              time = k * MPC_PERIOD;
            const BaseEstimate        base{ time, state.segment<3>( 6 ), state.segment<3>( 9 ) };
            const MpcReferences       references = buildMpcReferences( base, SpatialVelocityCommand{ Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() }, scheduleAt( time ), {},
                                                                       TerrainPlane{ 0.0, 0.0, 0.0 }, built.referenceParameters );
            const ocs2::SystemObservation observation = buildOcs2SystemObservation( time, state, { true, true, true, true }, lastInput );
            if ( k == 0 )
            {
                initializeMpc( *built.mpc, references.targetTrajectories );
            }
            setOcs2References( *built.referenceManager, references );
            const auto solveStart = std::chrono::steady_clock::now();
            EXPECT_TRUE( updateMpc( *built.mpc, observation ) );
            if ( solveTimes != nullptr )
            {
                solveTimes->push_back( std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - solveStart ).count() );
            }
            policy    = getMpcPolicy( *built.mpc, observation );
            lastInput = policy.primalSolution.inputTrajectory_.front();
        }
        return policy;
    }


    /** The gait scheduler's trot window at t (period T, one period long), as convertGaitScheduleMessage gives it. */
    PlannedContactSchedule buildTrotWindow( double time, double period )
    {
        const ContactFlags flRr = { true, false, false, true };
        const ContactFlags frRl = { false, true, true, false };
        const long         k    = static_cast<long>( std::floor( time / ( period / 2 ) ) );
        PlannedContactSchedule window{ time, {}, { k % 2 == 0 ? flRr : frRl } };
        for ( long j = k + 1; j * period / 2 < time + period; ++j )
        {
            window.switchTimes.push_back( j * period / 2 );
            window.phaseContactFlags.push_back( j % 2 == 0 ? flRr : frRl );
        }
        return window;
    }


    double sumVerticalForce( const Eigen::VectorXd & input )
    {
        return input[ 2 ] + input[ 5 ] + input[ 8 ] + input[ 11 ];
    }

}


TEST( MpcSolve, Ocs2StandingPolicyCarriesTheWeightAndHoldsStill )
{
    StandingMpc     built  = buildStandingMpc( ProblemImplementation() );
    const MpcPolicy policy = runStandingLoop( built );
    const double    weight = built.centroidalModelInfo.robotMass * -GRAVITY;

    ASSERT_FALSE( policy.primalSolution.timeTrajectory_.empty() );
    const Eigen::VectorXd & u0 = policy.primalSolution.inputTrajectory_.front();
    const ocs2::vector_t    targetEnd = policy.commandData.mpcTargetTrajectories_.getDesiredState( policy.primalSolution.timeTrajectory_.back() );
    std::cout << "[ standing ] x_N        " << policy.primalSolution.stateTrajectory_.back().transpose() << "\n[ standing ] x_ref(t_N) " << targetEnd.transpose()
              << "\n[ standing ] x_0        " << policy.primalSolution.stateTrajectory_.front().transpose() << "\n[ standing ] u_0 forces " << u0.head<12>().transpose() << "\n";
    EXPECT_NEAR( sumVerticalForce( u0 ), weight, 0.02 * weight );
    EXPECT_LT( u0.tail<12>().cwiseAbs().maxCoeff(), 0.05 );                                              // joint rates, rad/s
    // momentum over the first half of the horizon (the last knots rise slightly: no terminal cost, by design)
    const std::vector<double> & times = policy.primalSolution.timeTrajectory_;
    for ( size_t k = 0; k < times.size() && times[ k ] < times.front() + 0.5; ++k )
    {
        EXPECT_LT( policy.primalSolution.stateTrajectory_[ k ].head<6>().cwiseAbs().maxCoeff(), 0.01 ) << "t = " << times[ k ];
    }
    EXPECT_LT( policy.performanceIndices.dynamicsViolationSSE, 1e-6 );
    for ( int leg = 0; leg < 4; ++leg )
    {
        EXPECT_GT( u0[ 3 * leg + 2 ], 0.1 * weight );    // every foot pushes
    }
}


TEST( MpcSolve, BuildingBlockImplementationsReachTheOcs2Policy )
{
    // each term alone, then all four: the building block replaces the OCS2 call selected by the YAML parameter
    StandingMpc     ocs2Mpc    = buildStandingMpc( ProblemImplementation() );
    const MpcPolicy ocs2Policy = runStandingLoop( ocs2Mpc );
    const Eigen::VectorXd & ocs2Input = ocs2Policy.primalSolution.inputTrajectory_.front();

    for ( int term = 0; term < 5; ++term )
    {
        ProblemImplementation implementation;
        implementation.predictionModel    = ( term == 0 || term == 4 ) ? Implementation::BuildingBlocks : Implementation::Ocs2;
        implementation.trackingCost       = ( term == 1 || term == 4 ) ? Implementation::BuildingBlocks : Implementation::Ocs2;
        implementation.frictionCone       = ( term == 2 || term == 4 ) ? Implementation::BuildingBlocks : Implementation::Ocs2;
        implementation.contactConstraints = ( term == 3 || term == 4 ) ? Implementation::BuildingBlocks : Implementation::Ocs2;
        const char * names[] = { "prediction_model", "tracking_cost", "friction_cone", "contact_constraints", "all four" };
        SCOPED_TRACE( names[ term ] );

        StandingMpc             blockMpc    = buildStandingMpc( implementation );
        const MpcPolicy         blockPolicy = runStandingLoop( blockMpc );
        const Eigen::VectorXd & blockInput  = blockPolicy.primalSolution.inputTrajectory_.front();
        const double forceDifference = ( ocs2Input.head<12>() - blockInput.head<12>() ).cwiseAbs().maxCoeff();
        const double rateDifference  = ( ocs2Input.tail<12>() - blockInput.tail<12>() ).cwiseAbs().maxCoeff();
        const double stateDifference = ( ocs2Policy.primalSolution.stateTrajectory_.back() - blockPolicy.primalSolution.stateTrajectory_.back() ).cwiseAbs().maxCoeff();
        std::cout << "[ building blocks: " << names[ term ] << " ] max |df| " << forceDifference << " N, max |dqdot| " << rateDifference
                  << " rad/s, max |dx_N| " << stateDifference << ", u0 forces z " << blockInput[ 2 ] << " " << blockInput[ 5 ] << " " << blockInput[ 8 ]
                  << " " << blockInput[ 11 ] << " (ocs2 " << ocs2Input[ 2 ] << " " << ocs2Input[ 5 ] << " " << ocs2Input[ 8 ] << " " << ocs2Input[ 11 ] << ")\n";
        std::cout << "    ocs2 u0 f  " << ocs2Input.head<12>().transpose() << "\n    block u0 f " << blockInput.head<12>().transpose() << "\n";
        EXPECT_LT( forceDifference, 0.5 );     // N; the building blocks use finite-difference derivatives
        EXPECT_LT( rateDifference, 0.02 );     // rad/s
        EXPECT_LT( stateDifference, 0.01 );
    }
}


TEST( MpcSolve, PlannedTrotReachesThePolicy )
{
    // the gait scheduler's one-period window (T = 0.6 s, gait.yaml), extended and converted as MpcNode does
    constexpr double PERIOD = 0.6;
    StandingMpc      built  = buildStandingMpc( ProblemImplementation() );
    const double     horizon = 1.0;
    // each window is merged with the stored history as MpcNode does (updatePlannedContactSchedule): rebuilding it
    // fresh each tick moves the stance prefix to the window start, and OCS2's TrajectorySpreading then reads past the
    // old schedule's active modes (undefined behaviour, a segfault here)
    std::optional<PlannedContactSchedule> stored;
    const MpcPolicy  policy = runStandingLoop( built, [ & ]( double time ){
        const PlannedContactSchedule received = buildTrotWindow( time, PERIOD );
        stored = stored ? updatePlannedContactSchedule( *stored, received, horizon ) : received;
        return buildOcs2ModeSchedule( extendPlannedContactSchedule( *stored, time + 2.0 * horizon ) ); } );

    // at the last solve t = 0.19: FL+RR (0b1001) until 0.3, FR+RL (0b0110) until 0.6, then FL+RR again past the window
    const ocs2::ModeSchedule & solved = policy.primalSolution.modeSchedule_;
    EXPECT_EQ( solved.modeAtTime( 0.25 ), 9u );
    EXPECT_EQ( solved.modeAtTime( 0.45 ), 6u );
    EXPECT_EQ( solved.modeAtTime( 0.75 ), 9u );
    EXPECT_EQ( solved.modeAtTime( 1.05 ), 6u );


    // planned swing feet carry no force (the OCS2 zero-force equality), and the stance pair carries the weight
    const double                weight = built.centroidalModelInfo.robotMass * -GRAVITY;
    const std::vector<double> & times  = policy.primalSolution.timeTrajectory_;
    for ( size_t k = 0; k < times.size(); ++k )
    {
        if ( times[ k ] > 0.31 && times[ k ] < 0.59 )
        {
            const Eigen::VectorXd & u = policy.primalSolution.inputTrajectory_[ k ];
            EXPECT_LT( u.segment<3>( 0 ).norm() + u.segment<3>( 9 ).norm(), 1e-6 ) << "FL/RR swing force at t = " << times[ k ];
            EXPECT_NEAR( u[ 5 ] + u[ 8 ], weight, 0.3 * weight ) << "FR/RL stance force at t = " << times[ k ];
        }
    }
}


TEST( MpcSolve, ImplementationMixesUnderAPlannedTrot )
{
    // every ProblemImplementation mix the node's YAML can select, on the planned trot (history merged as MpcNode
    // does): the policy against all-OCS2 and the update time per solve (CppAD generation is outside the timing; the
    // first solve, a cold start, is dropped)
    constexpr double PERIOD  = 0.6;
    const double     horizon = 1.0;
    const auto runTrot = [ & ]( const ProblemImplementation & implementation, std::vector<double> & solveTimes ){
        StandingMpc                           built = buildStandingMpc( implementation );
        std::optional<PlannedContactSchedule> stored;
        return runStandingLoop( built, [ & ]( double time ){
            const PlannedContactSchedule received = buildTrotWindow( time, PERIOD );
            stored = stored ? updatePlannedContactSchedule( *stored, received, horizon ) : received;
            return buildOcs2ModeSchedule( extendPlannedContactSchedule( *stored, time + 2.0 * horizon ) ); }, &solveTimes );
    };

    struct Mix{ const char * name; ProblemImplementation implementation; };
    const Implementation O = Implementation::Ocs2, B = Implementation::BuildingBlocks;
    const std::vector<Mix> mixes = { { "all ocs2",                 { O, O, O, O } },
                                     { "prediction_model",         { B, O, O, O } },
                                     { "tracking_cost",            { O, B, O, O } },
                                     { "friction_cone",            { O, O, B, O } },
                                     { "contact_constraints",      { O, O, O, B } },
                                     { "cost + cone (analytic)",   { O, B, B, O } },
                                     { "all building blocks",      { B, B, B, B } } };

    MpcPolicy reference;
    for ( const Mix & mix : mixes )
    {
        SCOPED_TRACE( mix.name );
        std::vector<double> solveTimes;
        const MpcPolicy     policy = runTrot( mix.implementation, solveTimes );
        if ( reference.primalSolution.inputTrajectory_.empty() )
        {
            reference = policy;
        }
        solveTimes.erase( solveTimes.begin() );
        const double meanTime = std::accumulate( solveTimes.begin(), solveTimes.end(), 0.0 ) / solveTimes.size();
        const double maxTime  = *std::max_element( solveTimes.begin(), solveTimes.end() );
        const Eigen::VectorXd & u0 = policy.primalSolution.inputTrajectory_.front();
        const Eigen::VectorXd & r0 = reference.primalSolution.inputTrajectory_.front();
        const double forceDifference = ( u0.head<12>() - r0.head<12>() ).cwiseAbs().maxCoeff();
        const double rateDifference  = ( u0.tail<12>() - r0.tail<12>() ).cwiseAbs().maxCoeff();
        std::cout << "[ trot mix: " << mix.name << " ] update mean " << meanTime << " ms, max " << maxTime << " ms; max |df0| "
                  << forceDifference << " N, max |dqdot0| " << rateDifference << " rad/s\n";
        EXPECT_TRUE( u0.allFinite() );
        EXPECT_LT( forceDifference, 0.5 );
        EXPECT_LT( rateDifference, 0.05 );
    }

    // the same update time with all four feet in stance (twice the trot's stance constraints per node), for comparison
    // with the node's wall-time log while the robot stands
    for ( const Mix & mix : { mixes[ 0 ], mixes[ 3 ] } )
    {
        StandingMpc         built = buildStandingMpc( mix.implementation );
        std::vector<double> solveTimes;
        const std::clock_t  cpuStart = std::clock();    // process CPU time, all threads
        runStandingLoop( built, []( double ){ return ocs2::ModeSchedule( {}, { 15 } ); }, &solveTimes );
        const double        cpuPerSolve = 1e3 * ( std::clock() - cpuStart ) / CLOCKS_PER_SEC / solveTimes.size();
        solveTimes.erase( solveTimes.begin() );
        std::cout << "[ stand mix: " << mix.name << " ] update mean "
                  << std::accumulate( solveTimes.begin(), solveTimes.end(), 0.0 ) / solveTimes.size() << " ms, process CPU "
                  << cpuPerSolve << " ms per solve (loop, cold start included)\n";
    }
}


TEST( MpcSolve, TerrainClearanceKeepsThePolicyOnFlatGroundAndItsGradientMatches )
{
    // the swing-foot clearance against the (flat, z = 0) terrain plane: inactive in stance, active in swing, its LQ
    // gradient matches a central difference of its value, and on flat ground the trot policy barely changes
    constexpr double PERIOD  = 0.6;
    const double     horizon = 1.0;
    const auto runTrot = [ & ]( StandingMpc & built ){
        std::optional<PlannedContactSchedule> stored;
        return runStandingLoop( built, [ & ]( double time ){
            const PlannedContactSchedule received = buildTrotWindow( time, PERIOD );
            stored = stored ? updatePlannedContactSchedule( *stored, received, horizon ) : received;
            return buildOcs2ModeSchedule( extendPlannedContactSchedule( *stored, time + 2.0 * horizon ) ); } );
    };
    StandingMpc     plain       = buildStandingMpc( ProblemImplementation() );
    StandingMpc     clearance   = buildStandingMpc( ProblemImplementation(), true );
    const MpcPolicy plainPolicy = runTrot( plain );
    const MpcPolicy policy      = runTrot( clearance );


    // the soft-constraint collection of the problem the solver owns is not reachable; rebuild one for the check
    const std::string share = ament_index_cpp::get_package_share_directory( "go2_description" );
    ocs2::legged_robot::ModelSettings modelSettings = ocs2::legged_robot::loadModelSettings( share + "/config/ocs2/task.info", "model_settings", false );
    modelSettings.jointNames       = { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                       "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" };
    modelSettings.contactNames3DoF = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };
    modelSettings.modelFolderCppAd = std::string( std::getenv( "HOME" ) ) + "/ocs2_cpp_ad/terrain_aware_legged_mpc";
    const OptimalControlProblemParameters parameters{ Eigen::MatrixXd::Identity( 24, 24 ), Eigen::MatrixXd::Identity( 24, 24 ), { 0.3, 25.0 }, { 0.1, 5.0 },
                                                      Eigen::Vector3d( 0.0, 0.0, GRAVITY ), 0.0, true, FOOT_RADIUS,
                                                      { CLEARANCE_BARRIER_WEIGHT, CLEARANCE_BARRIER_RELAXATION } };
    const ocs2::OptimalControlProblem problem = buildOptimalControlProblem( *clearance.pinocchioInterface, clearance.centroidalModelInfo,
                                                                            *clearance.referenceManager, modelSettings, parameters );
    const ocs2::ModeSchedule & schedule = clearance.referenceManager->getModeSchedule();
    double swingTime = -1.0, stanceTime = -1.0;
    for ( double t = 0.2; t < 0.9; t += 0.01 )
    {
        const size_t mode = schedule.modeAtTime( t );
        if ( mode == 9u && swingTime < 0 ) { swingTime = t + 0.005; }
        if ( mode == 15u && stanceTime < 0 ) { stanceTime = t + 0.005; }
    }
    ASSERT_GT( swingTime, 0.0 );
    size_t termIndex = 0;
    EXPECT_TRUE( problem.stateSoftConstraintPtr->getTermIndex( "FL_foot_terrain_clearance", termIndex ) );


    const ocs2::vector_t &           x      = policy.primalSolution.stateTrajectory_.front();
    const ocs2::TargetTrajectories & target = clearance.referenceManager->getTargetTrajectories();
    const ocs2::ScalarFunctionQuadraticApproximation lq = problem.stateSoftConstraintPtr->getQuadraticApproximation( swingTime, x, target, *problem.preComputationPtr );
    ocs2::vector_t numerical( x.size() );
    for ( int k = 0; k < x.size(); ++k )
    {
        ocs2::vector_t step = ocs2::vector_t::Zero( x.size() );
        step[ k ] = 1e-6;
        numerical[ k ] = ( problem.stateSoftConstraintPtr->getValue( swingTime, x + step, target, *problem.preComputationPtr ) -
                           problem.stateSoftConstraintPtr->getValue( swingTime, x - step, target, *problem.preComputationPtr ) ) / 2e-6;
    }
    std::cout << "[ terrain clearance ] swing-time penalty " << lq.f << ", max |grad - FD| " << ( lq.dfdx - numerical ).cwiseAbs().maxCoeff() << "\n";
    EXPECT_GT( lq.f, 0.0 );                                     // swing legs (FR, RL in mode 9) carry the barrier
    EXPECT_LT( ( lq.dfdx - numerical ).cwiseAbs().maxCoeff(), 1e-4 * std::max( 1.0, lq.dfdx.cwiseAbs().maxCoeff() ) );
    if ( stanceTime > 0 )
    {
        EXPECT_EQ( problem.stateSoftConstraintPtr->getValue( stanceTime, x, target, *problem.preComputationPtr ), 0.0 );    // no swing leg
    }


    const Eigen::VectorXd & u0 = policy.primalSolution.inputTrajectory_.front();
    const Eigen::VectorXd & r0 = plainPolicy.primalSolution.inputTrajectory_.front();
    std::cout << "[ terrain clearance ] trot max |df0| " << ( u0.head<12>() - r0.head<12>() ).cwiseAbs().maxCoeff() << " N, max |dqdot0| "
              << ( u0.tail<12>() - r0.tail<12>() ).cwiseAbs().maxCoeff() << " rad/s\n";
    EXPECT_TRUE( u0.allFinite() );
    EXPECT_LT( ( u0.head<12>() - r0.head<12>() ).cwiseAbs().maxCoeff(), 5.0 );
}


TEST( MpcSolve, ScheduleWithoutHistorySurvivesTrajectorySpreading )
{
    // regression for the vendored ocs2 TrajectorySpreading bound patch: a window rebuilt fresh each tick (no history,
    // as after a dropped history merge) puts a stance prefix at each window start that the previous schedule's active
    // modes do not contain. Unpatched OCS2 segfaults here; patched, it erases the old trajectory and solves.
    constexpr double PERIOD  = 0.6;
    StandingMpc      built   = buildStandingMpc( ProblemImplementation() );
    const double     horizon = 1.0;
    const MpcPolicy  policy  = runStandingLoop( built, [ & ]( double time ){
        return buildOcs2ModeSchedule( extendPlannedContactSchedule( buildTrotWindow( time, PERIOD ), time + 2.0 * horizon ) ); } );
    ASSERT_FALSE( policy.primalSolution.inputTrajectory_.empty() );
    EXPECT_TRUE( policy.primalSolution.inputTrajectory_.front().allFinite() );
}


TEST( PlannedSchedule, TrotWindowIsRepeatedPastTheWindow )
{
    const PlannedContactSchedule window   = buildTrotWindow( 0.19, 0.6 );        // switches 0.3, 0.6
    const PlannedContactSchedule extended = extendPlannedContactSchedule( window, 2.19 );
    ASSERT_GE( extended.switchTimes.size(), 8u );
    EXPECT_EQ( extended.phaseContactFlags.back(), ( ContactFlags{ true, true, true, true } ) );        // closing stance
    for ( size_t k = 0; k + 1 < extended.switchTimes.size(); ++k )
    {
        EXPECT_NEAR( extended.switchTimes[ k ], 0.3 * ( k + 1 ), 1e-12 );
        EXPECT_EQ( extended.phaseContactFlags[ k + 1 ], extended.phaseContactFlags[ ( k + 1 ) % 2 ] );
    }
    EXPECT_GE( extended.switchTimes.back(), 2.19 );


    // stance last: unchanged;  no complete phase: a planned stop at the end time
    const PlannedContactSchedule stance{ 0.0, { 0.3 }, { { true, false, false, true }, { true, true, true, true } } };
    EXPECT_EQ( extendPlannedContactSchedule( stance, 2.0 ).switchTimes.size(), 1u );
    const PlannedContactSchedule single{ 0.0, { 0.3 }, { { true, false, false, true }, { false, true, true, false } } };
    const PlannedContactSchedule stopped = extendPlannedContactSchedule( single, 2.0 );
    ASSERT_EQ( stopped.switchTimes.size(), 2u );
    EXPECT_DOUBLE_EQ( stopped.switchTimes.back(), 2.0 );
}


TEST( MpcSolve, TouchdownTargetIsReturnedOnlyAtTheMatchingTouchdownEvent )
{
    StandingMpc built = buildStandingMpc( ProblemImplementation() );

    // FL swings in [ 0.2, 0.5 ): its touchdown event is 0.5 (mode 0b0111 -> 0b1111)
    const ocs2::ModeSchedule schedule( { 0.2, 0.5 }, { 15, 7, 15 } );
    built.referenceManager->setModeSchedule( schedule );
    built.referenceManager->preSolverRun( 0.0, 1.0, built.initialState );        // swaps the buffered schedule in, as the solver does
    std::vector<Foothold> footholds( 4 );
    for ( Foothold & foothold : footholds )
    {
        foothold.position      = Eigen::Vector3d( 0.3, 0.15, 0.0 );
        foothold.normal        = Eigen::Vector3d::UnitZ();
        foothold.isValid       = true;
        foothold.touchdownTime = 0.5;
    }
    built.referenceManager->setTerrainReferences( { Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() },
                                                  footholds, TerrainPlane{ 0.0, 0.0, 0.0 }, 0.02 );

    const std::optional<Eigen::Vector2d> target = built.referenceManager->getTouchdownTarget( 0, 0.5 );
    ASSERT_TRUE( target.has_value() );
    EXPECT_TRUE( target->isApprox( Eigen::Vector2d( 0.3, 0.15 ) ) );
    EXPECT_FALSE( built.referenceManager->getTouchdownTarget( 0, 0.2 ).has_value() );    // a lift-off event
    EXPECT_FALSE( built.referenceManager->getTouchdownTarget( 1, 0.5 ).has_value() );    // FR does not touch down at 0.5
    EXPECT_FALSE( built.referenceManager->getTouchdownTarget( 0, 0.49 ).has_value() );   // not an event time
}
