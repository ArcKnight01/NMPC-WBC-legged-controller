/**
 * @file MpcNode.cpp
 * @brief ROS 2 component of the Go2 MPC: builds the OCS2 problem once, solves on a timer, publishes the policy.
 */


// Register the input subscriptions.
// Register the policy publisher.
// Run the MPC update at the MPC rate.
// Subscription callbacks only store what arrived; the timer callback runs the solve and publishes.


#include "terrain_aware_legged_mpc/MpcNode.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>

#include <pinocchio/fwd.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_legged_robot/common/ModelSettings.h>
#include <ocs2_legged_robot/foot_planner/SwingTrajectoryPlanner.h>
#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_sqp/SqpSettings.h>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_mpc/CostManager.hpp"
#include "terrain_aware_legged_mpc/MessageConversions.hpp"
#include "terrain_aware_legged_mpc/OptimalControlProblem.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"


namespace
{

    constexpr double DEFAULT_MPC_RATE                     = 100.0;     // Hz: the MPC solves at about 100 Hz, slower than the 200 Hz controller
    constexpr double DEFAULT_FRICTION_CONE_REGULARIZATION = 25.0;      // N^2: epsilon^2, OCS2's default, keeps the cone differentiable at zero force
    constexpr double GRAVITY                              = -9.81;     // m/s^2, along z of W
    constexpr double DEFAULT_FOOT_RADIUS                  = 0.02;      // m: the Go2 foot frame is the centre of its 0.02 m foot sphere (foothold height test)
    constexpr char   DEFAULT_ROBOT_DESCRIPTION_PACKAGE[]  = "go2_description";                       // holds the URDF and the OCS2 task and reference files
    constexpr char   DEFAULT_MODEL_FOLDER_CPP_AD[]        = "ocs2_cpp_ad/terrain_aware_legged_mpc";  // relative to $HOME: our own CppAD libraries, separate from legubiao's

    const std::vector<std::string> DEFAULT_JOINT_NAMES = { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                                                           "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                                           "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                                                           "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" };    // model order FL, FR, RL, RR
    const std::vector<std::string> DEFAULT_FOOT_NAMES  = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };


    rcl_interfaces::msg::ParameterDescriptor describeParameter( const std::string & description )
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.description = description;
        return descriptor;
    }

}


namespace terrain_aware_legged_mpc{

    MpcNode::MpcNode( const rclcpp::NodeOptions& options )
        : rclcpp::Node( "mpc_node", options ){
        const auto stateQos = rclcpp::SensorDataQoS();
        const auto latestQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable();
        const auto policyQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable().transient_local();


        // --- parameters
        const std::string descriptionShare = ament_index_cpp::get_package_share_directory( DEFAULT_ROBOT_DESCRIPTION_PACKAGE );

        const std::string taskFile      = declare_parameter( "task_file", descriptionShare + "/config/ocs2/task.info", describeParameter( "OCS2 task file: weights, solver and MPC settings." ) );
        const std::string referenceFile = declare_parameter( "reference_file", descriptionShare + "/config/ocs2/reference.info", describeParameter( "OCS2 reference file: default gait, standing joint angles, nominal height." ) );
        const std::string urdfFile      = declare_parameter( "urdf_file", descriptionShare + "/urdf/robot.urdf", describeParameter( "Robot URDF." ) );
        std::string modelFolderCppAd    = declare_parameter( "model_folder_cpp_ad", std::string( DEFAULT_MODEL_FOLDER_CPP_AD ), describeParameter( "Folder of the generated CppAD libraries; relative paths start at $HOME." ) );
        jointNames                      = declare_parameter( "joint_names", DEFAULT_JOINT_NAMES, describeParameter( "The 12 joint names in the model's order FL, FR, RL, RR (hip, thigh, calf)." ) );
        const std::vector<std::string> footNames = declare_parameter( "foot_names", DEFAULT_FOOT_NAMES, describeParameter( "Foot frame names, order FL, FR, RL, RR." ) );
        const double coneRegularization = declare_parameter( "friction_cone_regularization", DEFAULT_FRICTION_CONE_REGULARIZATION, describeParameter( "epsilon^2 of the smoothed friction cone, N^2." ) );
        const double mpcRate            = declare_parameter<double>( "mpc_rate", DEFAULT_MPC_RATE, describeParameter( "Rate of the MPC solve, Hz." ) );
        footRadius                      = declare_parameter<double>( "foot_radius", DEFAULT_FOOT_RADIUS, describeParameter( "Foot sphere radius, m: foot-frame heights minus this are terrain heights." ) );


        const auto implementation = [this](const char * name, const char * value) {
            const auto strategy = declare_parameter<std::string>(name, value);
            if (strategy == "ocs2") return Implementation::Ocs2;
            if (strategy == "building_blocks") return Implementation::BuildingBlocks;
            throw std::invalid_argument(name);
        };
        observationImplementation = implementation("observation_implementation", "building_blocks");
        ProblemImplementation problemImplementation;
        problemImplementation.predictionModel = implementation("prediction_model", "ocs2");
        problemImplementation.trackingCost = implementation("tracking_cost", "ocs2");
        problemImplementation.frictionCone = implementation("friction_cone", "ocs2");
        problemImplementation.contactConstraints = implementation("contact_constraints", "ocs2");
        const auto terrain = declare_parameter<std::string>("terrain_source", "foothold_plan");
        if (terrain == "foothold_plan") terrainSource = TerrainSource::FootholdPlan;
        else if (terrain == "measured_stance_feet") terrainSource = TerrainSource::MeasuredStanceFeet;
        else if (terrain == "flat_ground") terrainSource = TerrainSource::FlatGround;
        else throw std::invalid_argument("terrain_source");
        const bool terrainSwing = declare_parameter("terrain_swing_heights", terrainSource != TerrainSource::FlatGround);
        const auto swingHeightSource = terrainSwing ? SwingHeightSource::TerrainAware : SwingHeightSource::Ocs2FlatGround;
        touchdownTracking = declare_parameter("touchdown_xy_tracking", terrainSource == TerrainSource::FootholdPlan);
        const double touchdownWeight = declare_parameter("touchdown_xy_weight", 0.0);
        if (touchdownTracking && (terrainSource != TerrainSource::FootholdPlan || !std::isfinite(touchdownWeight) || touchdownWeight <= 0))
            throw std::invalid_argument("touchdown_xy_tracking requires foothold_plan and positive touchdown_xy_weight (cost/m^2)");
        commandTimeout = declare_parameter("cmd_vel_timeout", 0.5);
        inputTimeout = declare_parameter("input_timeout", 0.1);
        terrainTimeout = declare_parameter("terrain_timeout", 2.0);
        odomFrame = declare_parameter<std::string>("odom_frame", "odom");
        baseFrame = declare_parameter<std::string>("base_frame", "base");
        if (jointNames != DEFAULT_JOINT_NAMES || footNames != DEFAULT_FOOT_NAMES ||
            !(inputTimeout > 0 && terrainTimeout > 0 && commandTimeout > 0 && mpcRate > 0) ||
            !std::isfinite(inputTimeout + terrainTimeout + commandTimeout + mpcRate))
            throw std::invalid_argument("Go2 order, input ages or mpc_rate");

        // an empty path in the YAML means the go2_description default
        const std::string taskPath      = taskFile.empty() ? descriptionShare + "/config/ocs2/task.info" : taskFile;
        const std::string referencePath = referenceFile.empty() ? descriptionShare + "/config/ocs2/reference.info" : referenceFile;
        const std::string urdfPath      = urdfFile.empty() ? descriptionShare + "/urdf/robot.urdf" : urdfFile;

        if ( !modelFolderCppAd.empty() && modelFolderCppAd.front() != '/' && std::getenv( "HOME" ) != nullptr )
        {
            modelFolderCppAd = std::string( std::getenv( "HOME" ) ) + "/" + modelFolderCppAd;
        }


        // --- robot model: OCS2 settings, Pinocchio model and centroidal model info
        ocs2::legged_robot::ModelSettings modelSettings = ocs2::legged_robot::loadModelSettings( taskPath, "model_settings", false );
        modelSettings.jointNames       = jointNames;
        modelSettings.contactNames3DoF = footNames;
        modelSettings.modelFolderCppAd = modelFolderCppAd;

        const ocs2::mpc::Settings mpcSettings = ocs2::mpc::loadSettings( taskPath, "mpc", false );
        const ocs2::sqp::Settings sqpSettings = ocs2::sqp::loadSettings( taskPath, "sqp", false );
        timeHorizon = mpcSettings.timeHorizon_;

        pinocchioInterface  = std::make_unique<ocs2::PinocchioInterface>( ocs2::centroidal_model::createPinocchioInterface( urdfPath, jointNames ) );
        const Eigen::VectorXd standingJointPositions = ocs2::centroidal_model::loadDefaultJointState( jointNames.size(), referencePath );
        centroidalModelInfo = ocs2::centroidal_model::createCentroidalModelInfo( *pinocchioInterface, ocs2::centroidal_model::loadCentroidalType( taskPath ),
                                                                                 standingJointPositions, modelSettings.contactNames3DoF,
                                                                                 modelSettings.contactNames6DoF );
        rbdConversions = std::make_unique<ocs2::CentroidalModelRbdConversions>( *pinocchioInterface, centroidalModelInfo );    // OCS2 observation path


        // --- reference manager: OCS2 gait schedule (overwritten by our planned schedule each solve) and swing planner
        auto gaitSchedule = std::make_shared<ocs2::legged_robot::GaitSchedule>( ocs2::legged_robot::loadModeSchedule( referencePath, "initialModeSchedule", false ),
                                                                                ocs2::legged_robot::loadModeSequenceTemplate( referencePath, "defaultModeSequenceTemplate", false ),
                                                                                modelSettings.phaseTransitionStanceTime );
        auto swingTrajectoryPlanner = std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner>( ocs2::legged_robot::loadSwingTrajectorySettings( taskPath, "swing_trajectory_config", false ),
                                                                                                    footNames.size() );
        referenceManager = std::make_shared<TerrainAwareReferenceManager>( gaitSchedule, swingTrajectoryPlanner );
        referenceManager->setSwingHeightSource( swingHeightSource );


        // --- weights: Q as given; R with the joint-velocity block mapped from foot velocities at the nominal posture
        Eigen::MatrixXd stateWeight( centroidalModelInfo.stateDim, centroidalModelInfo.stateDim );
        Eigen::MatrixXd footSpaceInputWeight( centroidalModelInfo.inputDim, centroidalModelInfo.inputDim );
        Eigen::VectorXd initialState( centroidalModelInfo.stateDim );
        ocs2::loadData::loadEigenMatrix( taskPath, "Q", stateWeight );
        ocs2::loadData::loadEigenMatrix( taskPath, "R", footSpaceInputWeight );
        ocs2::loadData::loadEigenMatrix( taskPath, "initialState", initialState );

        const Eigen::Matrix<double, 12, 12> footJointJacobian = computeFootJointJacobian( *pinocchioInterface, getConfigurationFromCentroidalState( initialState ) );
        const Eigen::MatrixXd               inputWeight       = computeInputWeightMatrix( footSpaceInputWeight.topLeftCorner( 12, 12 ),
                                                                                          footSpaceInputWeight.bottomRightCorner( 12, 12 ), footJointJacobian );


        // --- friction cone: mu, and the relaxed barrier w, delta
        double frictionCoefficient = 0.0;
        double barrierWeight       = 0.0;
        double barrierRelaxation   = 0.0;
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.frictionCoefficient", frictionCoefficient );
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.mu", barrierWeight );
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.delta", barrierRelaxation );

        const OptimalControlProblemParameters problemParameters{ stateWeight, inputWeight, { frictionCoefficient, coneRegularization },
                                                                 { barrierWeight, barrierRelaxation }, Eigen::Vector3d( 0.0, 0.0, GRAVITY ), touchdownTracking ? touchdownWeight : 0.0 };


        // --- optimal control problem and solver (the first start generates the CppAD libraries, which takes minutes)
        RCLCPP_INFO( get_logger(), "Building the optimal control problem (CppAD libraries in %s)", modelFolderCppAd.c_str() );

        const ocs2::OptimalControlProblem problem = buildOptimalControlProblem( *pinocchioInterface, centroidalModelInfo, *referenceManager, modelSettings,
                                                                                problemParameters, problemImplementation );
        initializer = buildInitializer( centroidalModelInfo, *referenceManager );
        mpc         = buildSqpMpc( mpcSettings, sqpSettings, problem, *initializer, referenceManager );


        // --- reference generation parameters: sampled at the SQP time step over the MPC horizon
        double nominalBaseClearance = 0.0;
        ocs2::loadData::loadCppDataType( referencePath, "comHeight", nominalBaseClearance );        // reference.info comHeight: the base height on flat ground

        referenceParameters.timeStep               = sqpSettings.dt;
        referenceParameters.numberOfSteps          = static_cast<int>( std::ceil( timeHorizon / sqpSettings.dt ) );
        referenceParameters.nominalBaseClearance      = nominalBaseClearance;
        referenceParameters.robotMass              = centroidalModelInfo.robotMass;
        referenceParameters.gravity                = Eigen::Vector3d( 0.0, 0.0, GRAVITY );
        referenceParameters.standingJointPositions = standingJointPositions;


        // --- subscriptions, publisher and timer
        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( "odom", stateQos, std::bind( &MpcNode::odometryCallback, this, std::placeholders::_1 ) );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( "joint_states", stateQos, std::bind( &MpcNode::jointStatesCallback, this, std::placeholders::_1 ) );
        cmdVelSubscription = create_subscription<geometry_msgs::msg::Twist>( "cmd_vel", latestQos, std::bind( &MpcNode::cmdVelCallback, this, std::placeholders::_1 ) );

        // Contact schedule source: keep exactly one of the two options (and the matching line in mpcUpdate).
        // Option A: locomotion_reference's gait_scheduler, the schedule its foothold planner and swing controller also use
        gaitScheduleSubscription = create_subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>( "gait_scheduler/gait_schedule", latestQos, std::bind( &MpcNode::gaitScheduleCallback, this, std::placeholders::_1 ) );
        // Option B: an OCS2 gait template ( event times 0..T, mode sequence ), as OCS2's gait keyboard publisher sends
        // modeScheduleSubscription = create_subscription<ocs2_msgs::msg::ModeSchedule>( "mpc_mode_schedule", latestQos, std::bind( &MpcNode::modeScheduleCallback, this, std::placeholders::_1 ) );

        // Terrain source T2: the foothold plan of locomotion_reference's foothold_planner
        if ( terrainSource == TerrainSource::FootholdPlan )
        {
            footholdPlanSubscription = create_subscription<traversability_aware_legged_interfaces::msg::FootholdPlan>( "foothold_planner/foothold_plan", latestQos, std::bind( &MpcNode::footholdPlanCallback, this, std::placeholders::_1 ) );
        }

        policyPublisher = create_publisher<ocs2_msgs::msg::MpcFlattenedController>( "mpc_policy", policyQos );

        mpcTimer = create_wall_timer( std::chrono::duration<double>( 1.0 / mpcRate ), std::bind( &MpcNode::mpcUpdate, this ) );

        RCLCPP_INFO( get_logger(), "MPC ready: horizon %.2f s, %d reference samples, %.0f Hz", timeHorizon, referenceParameters.numberOfSteps + 1, mpcRate );
    }


    // Subscribers:

    // State Vector (36,) from state estimation
    void MpcNode::odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message )
    {
        latestOdometry = message;
    }

    void MpcNode::jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message )
    {
        // a message missing a model joint, a position or a velocity is dropped (convertJointStateMessageToJointVectors throws)
        try
        {
            convertJointStateMessageToJointVectors( *message, jointNames );
            latestJointStates = message;
        }
        catch ( const std::runtime_error & error )
        {
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "Dropping joint state: %s", error.what() );
        }
    }

    // Twist command input
    void MpcNode::cmdVelCallback( geometry_msgs::msg::Twist::ConstSharedPtr message )
    {
        commandReceipt = now().seconds();
        latestVelocityCommand = convertTwistMessageToVelocityCommand( *message );
    }

    // Contact schedule, option A: planned contact schedule from gait_scheduler
    void MpcNode::gaitScheduleCallback( traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr message )
    {


        // pseudo-code:
        // plannedContactSchedule = convertGaitScheduleMessageToPlannedContactSchedule( message )
        // plannedContactSchedule = updatePlannedContactSchedule( stored schedule, plannedContactSchedule, horizon )        (keeps the lift-off of the swing in progress)


        if ( message->event_times.empty() || message->gait_session.empty() || !message->gait_revision ||
             message->contacts.size() != message->event_times.size() || message->phase_ids.size() != message->contacts.size() ) {
            latestPlannedContactSchedule.reset();
            return;
        }
        for ( size_t k = 0; k < message->contacts.size(); ++k ) {
            if ( message->contacts[k] > 15 || !std::isfinite(message->event_times[k]) ||
                 (k && (message->phase_ids[k] <= message->phase_ids[k-1] || message->event_times[k] <= message->event_times[k-1])) ) {
                latestPlannedContactSchedule.reset();
                return;
            }
        }
        if ( gaitRecord && (message->gait_session != gaitRecord->gait_session || message->gait_revision != gaitRecord->gait_revision) ) {
            latestPlannedContactSchedule.reset();
            latestPolicy.reset();
            previousYaw.reset();
            supportPositions.reset();
            isMpcInitialized = false;
            ++resetEpoch;
            policySequence = 0;
            lastSolveTime = 0;
        } else if (gaitRecord && message->event_times.front() <= gaitRecord->event_times.front()) return;
        gaitRecord = message;
        const PlannedContactSchedule receivedSchedule = convertGaitScheduleMessageToPlannedContactSchedule( *message );

        latestPlannedContactSchedule = latestPlannedContactSchedule.has_value()
                                     ? updatePlannedContactSchedule( *latestPlannedContactSchedule, receivedSchedule, timeHorizon )
                                     : receivedSchedule;
    }

    // Contact schedule, option B: OCS2 gait template
    void MpcNode::modeScheduleCallback( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr message )
    {


        // pseudo-code:
        // modeSequenceTemplate = convertModeScheduleMessageToModeSequenceTemplate( message )


        latestModeSequenceTemplate = convertModeScheduleMessageToModeSequenceTemplate( *message );
    }


    // Terrain source T2: planned footholds from foothold_planner
    void MpcNode::footholdPlanCallback( traversability_aware_legged_interfaces::msg::FootholdPlan::ConstSharedPtr message )
    {


        // pseudo-code:
        // drop the plan if its frame is not the odometry frame
        // footholds = convertFootholdPlanMessageToFootholds( message )


        footholdRecord = message;

    }


    bool MpcNode::hasReceivedInputs() const
    {
        const bool hasContactSchedule = latestPlannedContactSchedule.has_value() || latestModeSequenceTemplate.has_value();

        return latestOdometry != nullptr && latestJointStates != nullptr && latestVelocityCommand.has_value() && hasContactSchedule;
    }


    // MPC loop
    void MpcNode::mpcUpdate()
    {


        // pseudo-code:
        // if the odometry, joint states, command or contact schedule ( option A or B ) has not arrived yet: return
        //
        // s           = buildRigidBodyState( odometry, convertJointStateMessageToJointVectors( joint states, names ) )
        // x_est       = buildCentroidalState( s, previous yaw, model, m )                                         (building blocks)
        //             = convertRigidBodyStateToCentroidalState( s ), yaw = computeUnwrappedYaw( yaw, previous )   (OCS2)
        // observation = buildOcs2SystemObservation( t, x_est, measured contacts, last input )
        //
        // keep the line of the contact schedule option chosen in the constructor:
        // modeSchedule = buildOcs2ModeSchedule( plannedContactSchedule )                                          (option A)
        // modeSchedule = buildModeScheduleFromOcs2GaitTemplate( modeSequenceTemplate, t, t + horizon )               (option B)
        //
        // p_sup        = updateFootSupportPositions( p_sup, computeFootPositions( model, q( x_est ) ), planned flags at t )
        // plane        = ( 0, 0, 0 )                                                                         (FlatGround)
        //              = computeTerrainPlaneFromFootPositions( p_sup, r_foot )                              (T1, measured stance feet)
        //              = computeTerrainPlaneFromFootPositions( buildTerrainSupportPoints( p_sup, footholds, flags ), r_foot )   (T2)
        //
        // references  = buildMpcReferences( base estimate, convertTwistMessageToVelocityCommand( cmd_vel ), modeSchedule,
        //                                   footholds, plane, parameters )
        // setOcs2References( referenceManager, references )
        // referenceManager.setTerrainReferences( p_sup, footholds, plane, r_foot )
        //
        // if updateMpc( mpc, observation ):
        //     policy = getMpcPolicy( mpc, observation )
        //     publish convertMpcPolicyToFlattenedControllerMessage( policy, resetEpoch, ++policySequence ) on mpc_policy


        if ( !hasReceivedInputs() )
        {
            RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 5000, "Waiting for odom, joint_states, cmd_vel and the contact schedule" );
            return;
        }


        // observation: what is happening now
        const double         time           = convertTimeToSeconds( latestOdometry->header.stamp );
        const double currentTime = now().seconds();
        const auto fresh = [currentTime](double stamp, double age) {
            return stamp > 0 && stamp <= currentTime && currentTime - stamp <= age;
        };
        const auto & orientation = latestOdometry->pose.pose.orientation;
        if ( time <= lastSolveTime || !fresh(time,inputTimeout) || !fresh(convertTimeToSeconds(latestJointStates->header.stamp),inputTimeout) ||
             !fresh(commandReceipt,commandTimeout) || !fresh(convertTimeToSeconds(gaitRecord->header.stamp),inputTimeout) ||
             latestOdometry->header.frame_id != odomFrame || latestOdometry->child_frame_id != baseFrame ||
              !Eigen::internal::isApprox(Eigen::Quaterniond(orientation.w,orientation.x,orientation.y,orientation.z).squaredNorm(), 1.0, Eigen::NumTraits<double>::dummy_precision()) ||
             !latestVelocityCommand->planarVelocity.allFinite() || !std::isfinite(latestVelocityCommand->yawRate) ) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Rejected MPC state, command or schedule time/frame");
            return;
        }
        const JointVectors   jointVectors   = convertJointStateMessageToJointVectors( *latestJointStates, jointNames );
        const RigidBodyState rigidBodyState = buildRigidBodyState( *latestOdometry, jointVectors );

        if (!rigidBodyState.allFinite()) return;
        // Observation: two interchangeable implementations (observationImplementation)
        Eigen::VectorXd estimatedState;
        if ( observationImplementation == Implementation::BuildingBlocks )
        {
            estimatedState = buildCentroidalState( rigidBodyState, previousYaw.value_or( rigidBodyState( 0 ) ),
                                                   *pinocchioInterface, centroidalModelInfo.robotMass );
        }
        else
        {
            estimatedState      = convertRigidBodyStateToCentroidalState( rigidBodyState, *rbdConversions );
            estimatedState( 9 ) = computeUnwrappedYaw( estimatedState( 9 ), previousYaw.value_or( estimatedState( 9 ) ) );    // yaw continuity, kept separate
        }
        previousYaw = estimatedState( 9 );


        // keep the line of the contact schedule option chosen in the constructor
        const ocs2::ModeSchedule modeSchedule = buildOcs2ModeSchedule( *latestPlannedContactSchedule );                                   // option A
        // const ocs2::ModeSchedule modeSchedule = buildModeScheduleFromOcs2GaitTemplate( *latestModeSequenceTemplate, time, time + timeHorizon );   // option B


        // No measured-contact topic exists yet (state_estimation computes the flags but does not publish them), so the
        // observation carries the planned mode at t. The SQP solve reads only the observation's time and state; the mode
        // and input travel to the WBC inside the policy message.
        RCLCPP_WARN_ONCE( get_logger(), "No measured contacts: observation.mode is the planned mode until a contact topic exists" );
        const ContactFlags plannedContactFlags = computeContactFlagsFromMode( modeSchedule.modeAtTime( time ) );

        const Eigen::VectorXd lastInput = latestPolicy.has_value()
                                        ? latestPolicy->primalSolution.controllerPtr_->computeInput( time, estimatedState )
                                        : buildInputReference( plannedContactFlags, referenceParameters );

        const ocs2::SystemObservation observation = buildOcs2SystemObservation( time, estimatedState, plannedContactFlags, lastInput );


        // terrain: support positions from the measured configuration, then the plane of the chosen source (terrainSource)
        const std::array<Eigen::Vector3d, 4> footPositions = computeFootPositions( *pinocchioInterface, getConfigurationFromCentroidalState( estimatedState ) );
        supportPositions = supportPositions.has_value() ? updateFootSupportPositions( *supportPositions, footPositions, plannedContactFlags )
                                                        : footPositions;        // first tick: all four feet assumed on the ground

        if (terrainSource == TerrainSource::FootholdPlan) {
            if (!footholdRecord || footholdRecord->header.frame_id != odomFrame ||
                footholdRecord->terrain_header.frame_id != odomFrame ||
                !fresh(convertTimeToSeconds(footholdRecord->header.stamp),inputTimeout) ||
                !fresh(convertTimeToSeconds(footholdRecord->terrain_header.stamp),terrainTimeout) ||
                footholdRecord->gait_session != gaitRecord->gait_session || footholdRecord->gait_revision != gaitRecord->gait_revision) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Rejected foothold plan provenance or age");
                return;
            }
            latestFootholds = convertFootholdPlanMessageToFootholds(*footholdRecord);
            for (size_t leg = 0; leg < 4; ++leg) {
                const auto & foot = footholdRecord->footholds[leg];
                auto & target = latestFootholds[leg];
                if (!foot.has_touchdown && plannedContactFlags[leg]) { target.isValid = false; continue; }
                const auto phase = std::find(gaitRecord->phase_ids.begin(), gaitRecord->phase_ids.end(), foot.touchdown_phase_id);
                const size_t k = phase - gaitRecord->phase_ids.begin();
                const unsigned mask = 1U << (3-leg);
                if (!foot.has_touchdown || !foot.is_valid || !target.position.allFinite() || k == 0 || phase == gaitRecord->phase_ids.end() ||
                    (gaitRecord->contacts[k-1] & mask) || !(gaitRecord->contacts[k] & mask) ||
                    gaitRecord->event_times[k] != foot.touchdown_time || foot.touchdown_time <= time) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Rejected touchdown for leg %zu",leg);
                    return;
                }
                target.touchdownTime = foot.touchdown_time;
            }
        }
        const std::vector<Foothold> footholds = ( terrainSource == TerrainSource::FootholdPlan ) ? latestFootholds : std::vector<Foothold>();

        TerrainPlane terrainPlane = { 0.0, 0.0, 0.0 };                                                                                              // FlatGround
        if ( terrainSource == TerrainSource::MeasuredStanceFeet )
        {
            terrainPlane = computeTerrainPlaneFromFootPositions( *supportPositions, footRadius );                                                    // T1
        }
        else if ( terrainSource == TerrainSource::FootholdPlan )
        {
            terrainPlane = computeTerrainPlaneFromFootPositions( buildTerrainSupportPoints( *supportPositions, footholds, plannedContactFlags ), footRadius );   // T2
        }


        // references: where we want the robot to go
        const BaseEstimate  baseEstimate{ time, estimatedState.segment<3>( 6 ), estimatedState.segment<3>( 9 ) };
        const MpcReferences references = buildMpcReferences( baseEstimate, *latestVelocityCommand, modeSchedule, footholds, terrainPlane, referenceParameters );

        if ( !isMpcInitialized )
        {
            initializeMpc( *mpc, references.targetTrajectories );
            isMpcInitialized = true;
        }
        setOcs2References( *referenceManager, references );
        referenceManager->setTerrainReferences( *supportPositions, footholds, terrainPlane, footRadius );        // swing heights and terrain normal: a separate route


        // solve and hand off the policy
        if ( updateMpc( *mpc, observation ) )
        {
            latestPolicy = getMpcPolicy( *mpc, observation );
            policySequence++;
            lastSolveTime = time;

            policyPublisher->publish( convertMpcPolicyToFlattenedControllerMessage( *latestPolicy, resetEpoch, policySequence ) );
        }
    }

    //TODO add support for recieving the normal forces (check if this is already in ocs2_msgs::msg::)


}  // namespace terrain_aware_legged_mpc

RCLCPP_COMPONENTS_REGISTER_NODE( terrain_aware_legged_mpc::MpcNode )
