#include "terrain_aware_legged_mpc/MpcReferenceNode.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "terrain_aware_legged_mpc/MotionReference.hpp"


namespace terrain_aware_legged_mpc
{

    /// Default rebuild and publish rate (update_rate), Hz; the OCS2 MPC rate (task.info mpcDesiredFrequency).
    constexpr double DEFAULT_PUBLISH_RATE              = 100.0;

    /// Default command timeout, s; OCS2's TargetManager keeps a twist for frequency / 5 ticks, 0.2 s.
    constexpr double DEFAULT_COMMAND_TIMEOUT           = 0.2;

    /// Default horizon, s; OCS2 mpc.timeHorizon for the Go2.
    constexpr double DEFAULT_HORIZON                   = 1.0;

    /// Default largest knot spacing, s; OCS2 sqp.dt for the Go2.
    constexpr double DEFAULT_TIME_STEP                 = 0.015;

    /// Default base height above the support surface, m; OCS2 reference.info comHeight for the Go2.
    constexpr double DEFAULT_NOMINAL_BASE_HEIGHT       = 0.35;

    /// Default posture convergence time, s; height, pitch and roll reach nominal within a fifth of the horizon.
    constexpr double DEFAULT_POSTURE_CONVERGENCE_TIME  = 0.2;

    /// Default robot mass, kg; sum of the link masses in the Go2 URDF (go2_description).
    constexpr double DEFAULT_ROBOT_MASS                = 15.098;

    /// Default gravitational acceleration, m/s^2.
    constexpr double DEFAULT_GRAVITY                   = 9.81;

    /// Default gait period, s; same as swing_leg_controller config/gait.yaml.
    constexpr double DEFAULT_GAIT_PERIOD               = 1.2;

    /// Default duty factor, 1; same as swing_leg_controller config/gait.yaml.
    constexpr double DEFAULT_DUTY_FACTOR               = 0.75;

    /// Default phase offset of the front-left leg, fraction of the period; same as swing_leg_controller config/gait.yaml.
    constexpr double DEFAULT_FRONT_LEFT_OFFSET         = 0.25;

    /// Default phase offset of the front-right leg, fraction of the period; same as swing_leg_controller config/gait.yaml.
    constexpr double DEFAULT_FRONT_RIGHT_OFFSET        = 0.75;

    /// Default phase offset of the rear-left leg, fraction of the period; same as swing_leg_controller config/gait.yaml.
    constexpr double DEFAULT_REAR_LEFT_OFFSET          = 0.0;

    /// Default phase offset of the rear-right leg, fraction of the period; same as swing_leg_controller config/gait.yaml.
    constexpr double DEFAULT_REAR_RIGHT_OFFSET         = 0.5;

    /// Default contact schedule source: all feet in stance unless the gait scheduler is chosen.
    const std::string         DEFAULT_CONTACT_SCHEDULE_SOURCE   = "stance";

    /// Default standing joint angles, rad, order FL, FR, RL, RR x (hip, thigh, calf); OCS2 reference.info defaultJointState.
    const std::vector<double> DEFAULT_STANDING_JOINT_POSITIONS  = { 0.0, 0.72, -1.44, 0.0, 0.72, -1.44,
                                                                    0.0, 0.72, -1.44, 0.0, 0.72, -1.44 };


    MpcReferenceNode::MpcReferenceNode( const rclcpp::NodeOptions & options )
        : rclcpp::Node( "mpc_reference", options )
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;


        descriptor.description = "Rate at which the reference is rebuilt and published, Hz.";

        // update_rate is the Legubiao quadruped_ros2_control baseline's name; publish_rate is read for one release when set
        double publishRate = declare_parameter( "update_rate", DEFAULT_PUBLISH_RATE, descriptor );
        const double deprecatedPublishRate = declare_parameter( "publish_rate", std::numeric_limits<double>::quiet_NaN() );
        if ( std::isfinite( deprecatedPublishRate ) )
        {
            RCLCPP_WARN( get_logger(), "publish_rate is deprecated; use update_rate" );
            publishRate = deprecatedPublishRate;
        }
        descriptor.description = "A cmd_vel older than this is replaced by a zero command, s.";
        commandTimeout = declare_parameter( "command_timeout", DEFAULT_COMMAND_TIMEOUT, descriptor );


        ReferenceParameters referenceParameters;
        descriptor.description = "Length of the reference (the MPC horizon), s.";
        referenceParameters.horizon = declare_parameter( "horizon", DEFAULT_HORIZON, descriptor );
        descriptor.description = "Largest spacing between reference knots (the MPC time step), s.";
        referenceParameters.timeStep = declare_parameter( "time_step", DEFAULT_TIME_STEP, descriptor );
        descriptor.description = "Base height above the support surface, m.";
        referenceParameters.nominalBaseHeight = declare_parameter( "nominal_base_height", DEFAULT_NOMINAL_BASE_HEIGHT, descriptor );
        descriptor.description = "Time for the reference height, pitch and roll to go from the estimate to nominal, s; 0 jumps at once.";
        referenceParameters.postureConvergenceTime = declare_parameter( "posture_convergence_time", DEFAULT_POSTURE_CONVERGENCE_TIME, descriptor );
        descriptor.description = "Total robot mass used for the gravity-compensating forces, kg.";
        referenceParameters.robotMass = declare_parameter( "robot_mass", DEFAULT_ROBOT_MASS, descriptor );
        descriptor.description = "Gravitational acceleration, m/s^2.";
        referenceParameters.gravity = declare_parameter( "gravity", DEFAULT_GRAVITY, descriptor );
        descriptor.description = "Standing joint angles, rad, order FL, FR, RL, RR x (hip, thigh, calf).";
        const std::vector<double> standingJointPositions = declare_parameter( "standing_joint_positions", DEFAULT_STANDING_JOINT_POSITIONS, descriptor );
        referenceParameters.standingJointPositions = Eigen::Map<const JointVector>( standingJointPositions.data() );
        referenceGenerator = std::make_unique<ReferenceGenerator>( referenceParameters );


        swing_leg_controller::GaitParameters gaitParameters;
        descriptor.description = "Contact schedule source: 'stance' (all feet down) or 'gait_scheduler' (swing_leg_controller's GaitScheduler).";
        const std::string contactScheduleSourceName = declare_parameter( "contact_schedule_source", DEFAULT_CONTACT_SCHEDULE_SOURCE, descriptor );
        descriptor.description = "Gait period, s.";
        gaitParameters.period = declare_parameter( "gait.period", DEFAULT_GAIT_PERIOD, descriptor );
        descriptor.description = "Fraction of the period each foot is in stance.";
        gaitParameters.dutyFactor = declare_parameter( "gait.duty_factor", DEFAULT_DUTY_FACTOR, descriptor );
        descriptor.description = "Phase offset of each leg, fraction of the period.";
        gaitParameters.phaseOffsets[ static_cast<int>( swing_leg_controller::Leg::FrontLeft ) ]  = declare_parameter( "gait.front_left", DEFAULT_FRONT_LEFT_OFFSET, descriptor );
        gaitParameters.phaseOffsets[ static_cast<int>( swing_leg_controller::Leg::FrontRight ) ] = declare_parameter( "gait.front_right", DEFAULT_FRONT_RIGHT_OFFSET, descriptor );
        gaitParameters.phaseOffsets[ static_cast<int>( swing_leg_controller::Leg::RearLeft ) ]   = declare_parameter( "gait.rear_left", DEFAULT_REAR_LEFT_OFFSET, descriptor );
        gaitParameters.phaseOffsets[ static_cast<int>( swing_leg_controller::Leg::RearRight ) ]  = declare_parameter( "gait.rear_right", DEFAULT_REAR_RIGHT_OFFSET, descriptor );
        gaitScheduler         = std::make_unique<swing_leg_controller::GaitScheduler>( gaitParameters );
        contactScheduleSource = contactScheduleSourceName == "gait_scheduler" ? ContactScheduleSource::GaitScheduler
                                                                              : ContactScheduleSource::Stance;


        hasBaseEstimate = false;
        hasCommand      = false;
        gaitStartTime   = 0.0;


        // topic names ( subscribers.<name>.topic_name, publishers.<name>.topic_name; defaults: the names used before ) and
        // publisher rates ( publishers.<name>.fps, Hz; 0 publishes every message ), read once at start
        descriptor.description = "Topic of the odometry subscription.";
        const std::string odometryTopicName = declare_parameter( "subscribers.odometry.topic_name", std::string( "odometry" ), descriptor );
        descriptor.description = "Topic of the cmd_vel subscription.";
        const std::string cmdVelTopicName = declare_parameter( "subscribers.cmd_vel.topic_name", std::string( "cmd_vel" ), descriptor );
        descriptor.description = "Topic of the mpc_target_trajectories publisher.";
        const std::string mpcTargetTrajectoriesTopicName = declare_parameter( "publishers.mpc_target_trajectories.topic_name", std::string( "mpc_target_trajectories" ), descriptor );
        descriptor.description = "Most mpc_target_trajectories messages per second, Hz; 0 publishes every one.";
        mpcTargetTrajectoriesFps = declare_parameter( "publishers.mpc_target_trajectories.fps", 0.0, descriptor );
        if ( !( std::isfinite( mpcTargetTrajectoriesFps ) && mpcTargetTrajectoriesFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.mpc_target_trajectories.fps must be finite and nonnegative" );
        }
        descriptor.description = "Topic of the mpc_mode_schedule publisher.";
        const std::string mpcModeScheduleTopicName = declare_parameter( "publishers.mpc_mode_schedule.topic_name", std::string( "mpc_mode_schedule" ), descriptor );
        descriptor.description = "Most mpc_mode_schedule messages per second, Hz; 0 publishes every one.";
        mpcModeScheduleFps = declare_parameter( "publishers.mpc_mode_schedule.fps", 0.0, descriptor );
        if ( !( std::isfinite( mpcModeScheduleFps ) && mpcModeScheduleFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.mpc_mode_schedule.fps must be finite and nonnegative" );
        }
        descriptor.description = "Topic of the mpc_reference_path publisher.";
        const std::string mpcReferencePathTopicName = declare_parameter( "publishers.mpc_reference_path.topic_name", std::string( "mpc_reference_path" ), descriptor );
        descriptor.description = "Most mpc_reference_path messages per second, Hz; 0 publishes every one.";
        mpcReferencePathFps = declare_parameter( "publishers.mpc_reference_path.fps", 0.0, descriptor );
        if ( !( std::isfinite( mpcReferencePathFps ) && mpcReferencePathFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.mpc_reference_path.fps must be finite and nonnegative" );
        }

        // odometry: best effort, so it matches both a reliable and a best-effort estimator; only the latest estimate is used
        // cmd_vel: reliable, as command publishers are; depth 10 as in swing_leg_controller
        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( odometryTopicName, rclcpp::SensorDataQoS().keep_last( 5 ),
            std::bind( &MpcReferenceNode::odometryCallback, this, std::placeholders::_1 ) );
        cmdVelSubscription   = create_subscription<geometry_msgs::msg::Twist>( cmdVelTopicName, rclcpp::QoS( 10 ).reliable(),
            std::bind( &MpcReferenceNode::cmdVelCallback, this, std::placeholders::_1 ) );


        // the MPC keeps only the latest reference: reliable, depth 1, as OCS2's RosReferenceManager subscribes
        mpcTargetTrajectoriesPublisher = create_publisher<ocs2_msgs::msg::MpcTargetTrajectories>( mpcTargetTrajectoriesTopicName, rclcpp::QoS( 1 ).reliable() );
        mpcModeSchedulePublisher       = create_publisher<ocs2_msgs::msg::ModeSchedule>( mpcModeScheduleTopicName, rclcpp::QoS( 1 ).reliable() );
        mpcReferencePathPublisher      = create_publisher<nav_msgs::msg::Path>( mpcReferencePathTopicName, rclcpp::QoS( 1 ).reliable() );


        // the node clock, not the wall clock, so that simulation time and bag replay set the rate
        referenceTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( 1.0 / publishRate ),
                                               std::bind( &MpcReferenceNode::referenceTimerCallback, this ) );


        RCLCPP_INFO( get_logger(), "MPC reference: %.2f s horizon, %.3f s step, %.0f Hz, contact schedule '%s'.",
                     referenceParameters.horizon, referenceParameters.timeStep, publishRate, contactScheduleSourceName.c_str() );
    }


    void MpcReferenceNode::odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message )
    {
        const BaseEstimate estimate = convertOdometryMessageToBaseEstimate( *message );
        const double       yaw      = hasBaseEstimate ? computeUnwrappedYaw( baseEstimate.eulerZyx( 0 ), estimate.eulerZyx( 0 ) )
                                                      : estimate.eulerZyx( 0 );


        gaitStartTime            = hasBaseEstimate ? gaitStartTime : estimate.time;
        baseEstimate             = estimate;
        baseEstimate.eulerZyx( 0 ) = yaw;
        odometryFrameId          = message->header.frame_id;
        hasBaseEstimate          = true;
    }


    void MpcReferenceNode::cmdVelCallback( const geometry_msgs::msg::Twist::SharedPtr message )
    {
        commandedTwist     = convertTwistMessageToCommandedTwist( *message );
        commandReceiveTime = now();
        hasCommand         = true;
    }


    void MpcReferenceNode::referenceTimerCallback()
    {
        if ( !hasBaseEstimate )
        {
            return;
        }


        const CommandedTwist          command         = hasFreshCommand() ? commandedTwist : CommandedTwist();
        const ContactScheduleFunction contactSchedule = buildContactSchedule();
        const ReferenceTrajectory     reference       = referenceGenerator->buildReferenceTrajectory( baseEstimate, command,
                                                                                                      terrainReference, contactSchedule );


        // publishers.mpc_target_trajectories.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double mpcTargetTrajectoriesClockTime = get_clock()->now().seconds();
        if ( !( mpcTargetTrajectoriesFps > 0.0 && mpcTargetTrajectoriesClockTime >= lastMpcTargetTrajectoriesMessageTime && mpcTargetTrajectoriesClockTime - lastMpcTargetTrajectoriesMessageTime < 1.0 / mpcTargetTrajectoriesFps ) )
        {
            lastMpcTargetTrajectoriesMessageTime = mpcTargetTrajectoriesClockTime;
            mpcTargetTrajectoriesPublisher->publish( convertReferenceTrajectoryToTargetTrajectoriesMessage( reference ) );
        }

        // publishers.mpc_mode_schedule.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double mpcModeScheduleClockTime = get_clock()->now().seconds();
        if ( !( mpcModeScheduleFps > 0.0 && mpcModeScheduleClockTime >= lastMpcModeScheduleMessageTime && mpcModeScheduleClockTime - lastMpcModeScheduleMessageTime < 1.0 / mpcModeScheduleFps ) )
        {
            lastMpcModeScheduleMessageTime = mpcModeScheduleClockTime;
            mpcModeSchedulePublisher->publish( convertModeScheduleToModeScheduleMessage( reference.modeSchedule ) );
        }

        // publishers.mpc_reference_path.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double mpcReferencePathClockTime = get_clock()->now().seconds();
        if ( !( mpcReferencePathFps > 0.0 && mpcReferencePathClockTime >= lastMpcReferencePathMessageTime && mpcReferencePathClockTime - lastMpcReferencePathMessageTime < 1.0 / mpcReferencePathFps ) )
        {
            lastMpcReferencePathMessageTime = mpcReferencePathClockTime;
            mpcReferencePathPublisher->publish( convertReferenceTrajectoryToPathMessage( reference, odometryFrameId ) );
        }
    }


    bool MpcReferenceNode::hasFreshCommand() const
    {
        return hasCommand && ( now() - commandReceiveTime ).seconds() <= commandTimeout;
    }


    ContactScheduleFunction MpcReferenceNode::buildContactSchedule() const
    {
        switch ( contactScheduleSource )
        {
            case ContactScheduleSource::GaitScheduler:
            {
                const swing_leg_controller::GaitScheduler * scheduler = gaitScheduler.get();
                const double                                startTime = gaitStartTime;

                return [ scheduler, startTime ]( double time ) -> ContactFlags
                {
                    return convertLegPhasesToContactFlags( scheduler->buildLegPhases( time - startTime ) );
                };
            }
            case ContactScheduleSource::Stance:
            default:
                return ContactScheduleFunction();
        }
    }


    BaseEstimate MpcReferenceNode::convertOdometryMessageToBaseEstimate( const nav_msgs::msg::Odometry & message )
    {
        const geometry_msgs::msg::Pose & pose = message.pose.pose;


        BaseEstimate estimate;
        estimate.time     = rclcpp::Time( message.header.stamp ).seconds();
        estimate.position = Eigen::Vector3d( pose.position.x, pose.position.y, pose.position.z );
        estimate.eulerZyx = computeEulerZyxFromQuaternion( Eigen::Quaterniond( pose.orientation.w, pose.orientation.x,
                                                                               pose.orientation.y, pose.orientation.z ) );


        return estimate;
    }


    CommandedTwist MpcReferenceNode::convertTwistMessageToCommandedTwist( const geometry_msgs::msg::Twist & message )
    {
        CommandedTwist command;
        command.planarVelocity = Eigen::Vector2d( message.linear.x, message.linear.y );
        command.yawRate        = message.angular.z;


        return command;
    }


    ContactFlags MpcReferenceNode::convertLegPhasesToContactFlags(
        const std::array<swing_leg_controller::LegPhase, swing_leg_controller::NUM_LEGS> & legPhases )
    {
        ContactFlags contactFlags;


        for ( int i = 0; i < NUM_LEGS; i++ )
        {
            contactFlags[ i ] = legPhases[ i ].isInStance;
        }


        return contactFlags;
    }


    ocs2_msgs::msg::MpcTargetTrajectories MpcReferenceNode::convertReferenceTrajectoryToTargetTrajectoriesMessage(
        const ReferenceTrajectory & reference )
    {
        ocs2_msgs::msg::MpcTargetTrajectories message;


        for ( std::size_t k = 0; k < reference.times.size(); k++ )
        {
            ocs2_msgs::msg::MpcState state;
            ocs2_msgs::msg::MpcInput input;
            state.value.assign( reference.states[ k ].data(), reference.states[ k ].data() + STATE_DIMENSION );
            input.value.assign( reference.inputs[ k ].data(), reference.inputs[ k ].data() + INPUT_DIMENSION );

            message.time_trajectory.push_back( reference.times[ k ] );
            message.state_trajectory.push_back( state );
            message.input_trajectory.push_back( input );
        }


        return message;
    }


    ocs2_msgs::msg::ModeSchedule MpcReferenceNode::convertModeScheduleToModeScheduleMessage( const ModeSchedule & modeSchedule )
    {
        ocs2_msgs::msg::ModeSchedule message;
        message.event_times.assign( modeSchedule.eventTimes.begin(), modeSchedule.eventTimes.end() );
        message.mode_sequence.assign( modeSchedule.modeSequence.begin(), modeSchedule.modeSequence.end() );


        return message;
    }


    nav_msgs::msg::Path MpcReferenceNode::convertReferenceTrajectoryToPathMessage( const ReferenceTrajectory & reference,
                                                                                    const std::string &         frameId )
    {
        nav_msgs::msg::Path message;
        message.header.stamp    = rclcpp::Time( static_cast<int64_t>( reference.times.front() * 1e9 ) );
        message.header.frame_id = frameId;


        for ( std::size_t k = 0; k < reference.times.size(); k++ )
        {
            const Eigen::Quaterniond orientation = computeQuaternionFromEulerZyx( reference.states[ k ].segment<3>( 9 ) );

            geometry_msgs::msg::PoseStamped pose;
            pose.header.stamp       = rclcpp::Time( static_cast<int64_t>( reference.times[ k ] * 1e9 ) );
            pose.header.frame_id    = frameId;
            pose.pose.position.x    = reference.states[ k ]( 6 );
            pose.pose.position.y    = reference.states[ k ]( 7 );
            pose.pose.position.z    = reference.states[ k ]( 8 );
            pose.pose.orientation.w = orientation.w();
            pose.pose.orientation.x = orientation.x();
            pose.pose.orientation.y = orientation.y();
            pose.pose.orientation.z = orientation.z();

            message.poses.push_back( pose );
        }


        return message;
    }

}


RCLCPP_COMPONENTS_REGISTER_NODE( terrain_aware_legged_mpc::MpcReferenceNode )
