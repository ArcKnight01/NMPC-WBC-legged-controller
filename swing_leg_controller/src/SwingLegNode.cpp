/**
This node connects the swing leg classes to ROS, and is the gait-timing master of the walking controller

It switches between walking and standing on the operator's command, always a lead time in the future, and publishes
the gait schedule for the controller's MPC to follow. Every control period it reads the robot's odometry, the commanded
velocity and the joint states, runs the gait scheduler, the Raibert heuristic, the swing trajectory and the leg inverse
kinematics, and publishes the swing legs' joint references for the controller's whole-body controller to track
*/

#include "swing_leg_controller/SwingLegNode.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>


namespace swing_leg_controller{

    constexpr double DEFAULT_CONTROL_PERIOD = 0.005;    // s: 200 Hz, the rate of the walking controller

    constexpr double DEFAULT_GAIT_PERIOD        = 1.2;     // s: same as config/gait.yaml
    constexpr double DEFAULT_DUTY_FACTOR        = 0.75;    // three feet on the ground at all times, same as config/gait.yaml
    constexpr double DEFAULT_FRONT_LEFT_OFFSET  = 0.25;    // fraction of the gait period, same as config/gait.yaml
    constexpr double DEFAULT_FRONT_RIGHT_OFFSET = 0.75;    // fraction of the gait period, same as config/gait.yaml
    constexpr double DEFAULT_REAR_LEFT_OFFSET   = 0.0;     // fraction of the gait period, same as config/gait.yaml
    constexpr double DEFAULT_REAR_RIGHT_OFFSET  = 0.5;     // fraction of the gait period, same as config/gait.yaml

    constexpr double DEFAULT_FOOT_OFFSET_X = 0.1934;    // m: Go2 hip position along x, same as config/geometry.yaml
    constexpr double DEFAULT_FOOT_OFFSET_Y = 0.142;     // m: Go2 hip position along y, same as config/geometry.yaml

    constexpr double DEFAULT_LEG_OFFSET_X  = 0.1934;    // m: Go2 hip joint along x (const.xacro leg_offset_x)
    constexpr double DEFAULT_LEG_OFFSET_Y  = 0.0465;    // m: Go2 hip joint along y (const.xacro leg_offset_y)
    constexpr double DEFAULT_THIGH_OFFSET  = 0.0955;    // m: Go2 thigh joint from the hip joint along y (const.xacro thigh_offset)
    constexpr double DEFAULT_THIGH_LENGTH  = 0.213;     // m: Go2 thigh (const.xacro thigh_length)
    constexpr double DEFAULT_CALF_LENGTH   = 0.213;     // m: Go2 calf (const.xacro calf_length)

    constexpr double DEFAULT_NOMINAL_HEIGHT = 0.35;     // m: the Go2's body height in OCS2 (comHeight in reference.info)
    constexpr double DEFAULT_SWING_HEIGHT   = 0.08;     // m: the Go2's swing height (swingHeight in task.info)

    constexpr double DEFAULT_SWITCH_LEAD_TIME       = 1.2;     // s: longer than the MPC's 1.0 s horizon, so the MPC sees every switch before it happens
    constexpr double DEFAULT_SWING_TIME_FRACTION    = 0.85;    // the trajectory ends early and holds the foothold, so the foot is down by touchdown (swingTimeFraction in task.info)
    constexpr double DEFAULT_VELOCITY_FILTER_TIME   = 0.5;     // s: low-pass of the base velocity in the Raibert feedback term (velocityFilterTime in task.info)
    constexpr double GAIT_SCHEDULE_REPUBLISH_PERIOD = 1.0;     // s: the gait schedule is published again at 1 Hz for late or restarted listeners

    constexpr int COMMAND_PASSIVE  = 1;    // control_input command: passive (joints limp); the node stands
    constexpr int COMMAND_STAND_UP = 2;    // control_input command: stand up; the node stands
    constexpr int COMMAND_TROT     = 3;    // control_input command: the walking controller; the node walks with its gait


    SwingLegNode::SwingLegNode( const rclcpp::NodeOptions & options ) : rclcpp::Node( "swing_leg_controller", options )
    {
        // setup: parameters
        controlPeriod = declare_parameter( "control_period", DEFAULT_CONTROL_PERIOD,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Time between control steps, s." ) );
        const double switchLeadTime = declare_parameter( "switch_lead_time", DEFAULT_SWITCH_LEAD_TIME,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Time from a walk or stand command to the switch it schedules, s; longer than the MPC horizon." ) );


        gaitParameters.period     = declare_parameter( "gait.period", DEFAULT_GAIT_PERIOD,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Time for one full gait cycle, s." ) );
        gaitParameters.dutyFactor = declare_parameter( "gait.duty_factor", DEFAULT_DUTY_FACTOR,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Fraction of the cycle each foot is on the ground." ) );
        gaitParameters.phaseOffsets[ static_cast<int>( Leg::FrontLeft ) ]  = declare_parameter( "gait.front_left", DEFAULT_FRONT_LEFT_OFFSET,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "When the front left leg's cycle starts, fraction of the period." ) );
        gaitParameters.phaseOffsets[ static_cast<int>( Leg::FrontRight ) ] = declare_parameter( "gait.front_right", DEFAULT_FRONT_RIGHT_OFFSET,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "When the front right leg's cycle starts, fraction of the period." ) );
        gaitParameters.phaseOffsets[ static_cast<int>( Leg::RearLeft ) ]   = declare_parameter( "gait.rear_left", DEFAULT_REAR_LEFT_OFFSET,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "When the rear left leg's cycle starts, fraction of the period." ) );
        gaitParameters.phaseOffsets[ static_cast<int>( Leg::RearRight ) ]  = declare_parameter( "gait.rear_right", DEFAULT_REAR_RIGHT_OFFSET,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "When the rear right leg's cycle starts, fraction of the period." ) );


        const std::vector<double> frontLeftOffset  = declare_parameter( "geometry.nominal_foot_offsets.front_left",
            std::vector<double>{ DEFAULT_FOOT_OFFSET_X, DEFAULT_FOOT_OFFSET_Y },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Front left nominal foot [x, y] in the base frame, m." ) );
        const std::vector<double> frontRightOffset = declare_parameter( "geometry.nominal_foot_offsets.front_right",
            std::vector<double>{ DEFAULT_FOOT_OFFSET_X, -DEFAULT_FOOT_OFFSET_Y },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Front right nominal foot [x, y] in the base frame, m." ) );
        const std::vector<double> rearLeftOffset   = declare_parameter( "geometry.nominal_foot_offsets.rear_left",
            std::vector<double>{ -DEFAULT_FOOT_OFFSET_X, DEFAULT_FOOT_OFFSET_Y },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Rear left nominal foot [x, y] in the base frame, m." ) );
        const std::vector<double> rearRightOffset  = declare_parameter( "geometry.nominal_foot_offsets.rear_right",
            std::vector<double>{ -DEFAULT_FOOT_OFFSET_X, -DEFAULT_FOOT_OFFSET_Y },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Rear right nominal foot [x, y] in the base frame, m." ) );


        const double legOffsetX  = declare_parameter( "geometry.leg_offset_x", DEFAULT_LEG_OFFSET_X,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Hip joint along x from the base, m." ) );
        const double legOffsetY  = declare_parameter( "geometry.leg_offset_y", DEFAULT_LEG_OFFSET_Y,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Hip joint along y from the base, m." ) );
        const double thighOffset = declare_parameter( "geometry.thigh_offset", DEFAULT_THIGH_OFFSET,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Thigh joint along y from the hip joint, m." ) );
        const double thighLength = declare_parameter( "geometry.thigh_length", DEFAULT_THIGH_LENGTH,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Thigh joint to calf joint, m." ) );
        const double calfLength  = declare_parameter( "geometry.calf_length", DEFAULT_CALF_LENGTH,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Calf joint to foot, m." ) );


        // the Go2's joints in Leg order (front left, front right, rear left, rear right), each hip, thigh, calf
        const std::vector<std::string> jointNameList = declare_parameter( "joint_names",
            std::vector<std::string>{ "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                      "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Joint names, front left, front right, rear left, rear right; hip, thigh, calf each." ) );


        RaibertParameters raibertParameters;
        raibertParameters.hipOffsets[ static_cast<int>( Leg::FrontLeft ) ]  = Eigen::Vector2d( frontLeftOffset[ 0 ], frontLeftOffset[ 1 ] );
        raibertParameters.hipOffsets[ static_cast<int>( Leg::FrontRight ) ] = Eigen::Vector2d( frontRightOffset[ 0 ], frontRightOffset[ 1 ] );
        raibertParameters.hipOffsets[ static_cast<int>( Leg::RearLeft ) ]   = Eigen::Vector2d( rearLeftOffset[ 0 ], rearLeftOffset[ 1 ] );
        raibertParameters.hipOffsets[ static_cast<int>( Leg::RearRight ) ]  = Eigen::Vector2d( rearRightOffset[ 0 ], rearRightOffset[ 1 ] );
        raibertParameters.nominalHeight = declare_parameter( "raibert.nominal_height", DEFAULT_NOMINAL_HEIGHT,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Body height used for the Raibert gain, m." ) );


        const double swingHeight = declare_parameter( "swing.height", DEFAULT_SWING_HEIGHT,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "How high the foot rises at mid-swing, m." ) );
        swingTimeFraction = declare_parameter( "swing_time_fraction", DEFAULT_SWING_TIME_FRACTION,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Fraction of the swing the trajectory takes; after it the foot holds the foothold." ) );
        velocityFilterTime = declare_parameter( "raibert.velocity_filter_time", DEFAULT_VELOCITY_FILTER_TIME,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Time constant of the low-pass on the base velocity in the Raibert feedback term, s." ) );


        // setup: core objects
        startTime         = now();
        gaitScheduler     = std::make_unique<GaitScheduler>( gaitParameters );
        gaitSwitcher      = std::make_unique<GaitSwitcher>( gaitScheduler.get(), switchLeadTime, 0.0 );    // standing from the start
        raibertHeuristics = std::make_unique<RaibertHeuristics>( raibertParameters );
        swingTrajectory   = std::make_unique<SwingTrajectory>( swingHeight );


        // each leg's geometry: front legs at +x, left legs at +y
        const std::array<Eigen::Vector2d, NUM_LEGS> legSides = { Eigen::Vector2d( 1.0, 1.0 ), Eigen::Vector2d( 1.0, -1.0 ),
                                                                 Eigen::Vector2d( -1.0, 1.0 ), Eigen::Vector2d( -1.0, -1.0 ) };
        for( int i = 0; i < NUM_LEGS; ++i ){
            LegGeometry legGeometry;
            legGeometry.hipPosition = Eigen::Vector3d( legSides[ i ].x() * legOffsetX, legSides[ i ].y() * legOffsetY, 0.0 );
            legGeometry.thighOffset = Eigen::Vector3d( 0.0, legSides[ i ].y() * thighOffset, 0.0 );
            legGeometry.thighLength = thighLength;
            legGeometry.calfLength  = calfLength;
            legKinematics.emplace_back( legGeometry );
            jointNames[ i ] = { jointNameList[ 3 * i ], jointNameList[ 3 * i + 1 ], jointNameList[ 3 * i + 2 ] };
        }


        filteredBaseVelocity = Eigen::Vector3d::Zero();
        hasOdometry          = false;
        hasJointStates       = false;
        hasLiftOffPosition.fill( false );
        liftOffPositions.fill( Eigen::Vector3d::Zero() );


        // setup: subscriptions, publishers and timers
        // reliable with depth 10, the same as the estimator's odom publisher and teleop's cmd_vel publishers; only the latest message is used
        odometrySubscription    = create_subscription<nav_msgs::msg::Odometry>( "/odom", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const nav_msgs::msg::Odometry::SharedPtr message ){ odometryCallback( message ); } );
        cmdVelSubscription      = create_subscription<geometry_msgs::msg::Twist>( "/cmd_vel", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const geometry_msgs::msg::Twist::SharedPtr message ){ cmdVelCallback( message ); } );
        // reliable with depth 10, the same as joint_state_broadcaster's publisher
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( "/joint_states", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const sensor_msgs::msg::JointState::SharedPtr message ){ jointStatesCallback( message ); } );
        // reliable with depth 10, the same as the keyboard and joystick input publishers; a command must not be lost
        controlInputSubscription = create_subscription<control_input_msgs::msg::Inputs>( "/control_input", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const control_input_msgs::msg::Inputs::SharedPtr message ){ controlInputCallback( message ); } );


        // the gait schedule: reliable, and transient local so a controller that starts later still receives the
        // latest one; depth 1, since only the latest schedule matters
        gaitSchedulePublisher    = create_publisher<swing_leg_controller_interfaces::msg::GaitSchedule>( "/swing_leg_controller/gait_schedule",
            rclcpp::QoS( 1 ).reliable().transient_local() );
        // the swing references: reliable with depth 1, since only the latest reference is tracked
        swingReferencesPublisher = create_publisher<swing_leg_controller_interfaces::msg::SwingLegReferences>( "/swing_leg_controller/swing_references",
            rclcpp::QoS( 1 ).reliable() );


        // the node clock, so the timers follow simulation time when use_sim_time is set
        controlTimer      = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( controlPeriod ),
            [ this ](){ controlTimerCallback(); } );
        gaitScheduleTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( GAIT_SCHEDULE_REPUBLISH_PERIOD ),
            [ this ](){ gaitScheduleTimerCallback(); } );


        // the initial schedule: standing
        publishGaitSchedule();
    }


    void SwingLegNode::odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message )
    {
        baseState     = convertOdometryMessageToBaseState( *message );
        odometryStamp = rclcpp::Time( message->header.stamp, RCL_ROS_TIME );
        hasOdometry   = true;
    }


    void SwingLegNode::cmdVelCallback( const geometry_msgs::msg::Twist::SharedPtr message )
    {
        targetTwist = convertTwistMessageToTwist( *message );
    }


    void SwingLegNode::jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr message )
    {
        // joint_states lists the joints by name, in its own order: pick out each leg's hip, thigh and calf
        for( size_t k = 0; k < message->name.size(); ++k ){
            for( int i = 0; i < NUM_LEGS; ++i ){
                for( int j = 0; j < 3; ++j ){
                    if( message->name[ k ] == jointNames[ i ][ j ] ){
                        jointStates[ i ].positions( j )  = k < message->position.size() ? message->position[ k ] : 0.0;
                        jointStates[ i ].velocities( j ) = k < message->velocity.size() ? message->velocity[ k ] : 0.0;
                    }
                }
            }
        }
        hasJointStates = true;
    }


    void SwingLegNode::controlInputCallback( const control_input_msgs::msg::Inputs::SharedPtr message )
    {


        // pseudo-code:
        // request = walk (command 3), stand (commands 1, 2), or nothing
        // a request for a state other than the last scheduled one is scheduled at now + lead time
        // a new schedule is published at once, long before it takes effect


        const WalkingRequest walkingRequest     = parseControlInputMessage( *message );
        const double         time               = ( now() - startTime ).seconds();
        const bool           hasScheduleChanged = gaitSwitcher->updateWalkingRequest( walkingRequest, time );


        if( hasScheduleChanged ){
            const ScheduledGait latestGait = gaitSwitcher->getLatestGait();

            RCLCPP_INFO( get_logger(), "Scheduled %s from %.3f s (in %.3f s)", latestGait.isWalking ? "walking" : "standing",
                         ( startTime + rclcpp::Duration::from_seconds( latestGait.phaseZeroTime ) ).seconds(), latestGait.phaseZeroTime - time );

            publishGaitSchedule();
        }
    }


    void SwingLegNode::controlTimerCallback()
    {


        // pseudo-code:
        // t          = now - start time
        // phases     = gait switcher( t ): the gait of the active schedule, or every leg in stance when standing
        // low-pass the base's horizontal velocity
        // record each foot's position (forward kinematics of its joints, then into the odom frame) at the first step of its swing
        // footholds  = p_base + R_yaw Raibert( commanded twist, heading base state, stance duration ), at the lift-off height
        // publish the joint reference of every leg in swing


        if( !hasOdometry || !hasJointStates ){
            return;
        }


        const double                         time      = ( now() - startTime ).seconds();
        const std::array<LegPhase, NUM_LEGS> legPhases = gaitSwitcher->buildLegPhases( time );


        updateFilteredBaseVelocity();
        updateLiftOffPositions( legPhases );


        const std::array<Eigen::Vector3d, NUM_LEGS> footholds = buildFootholds();


        swingReferencesPublisher->publish( buildSwingLegReferencesMessage( legPhases, footholds ) );
    }


    void SwingLegNode::gaitScheduleTimerCallback()
    {
        publishGaitSchedule();
    }


    void SwingLegNode::updateFilteredBaseVelocity()
    {


        // pseudo-code:
        // v_h  = ( v_x, v_y, 0 )                                   horizontal base velocity, odom frame
        // v_f += min( dt / tau, 1 ) ( v_h - v_f )                  first-order low-pass, dt the control period


        const Eigen::Vector3d horizontalVelocity( baseState.v.x(), baseState.v.y(), 0.0 );
        const double          blend = std::min( controlPeriod / velocityFilterTime, 1.0 );


        filteredBaseVelocity += blend * ( horizontalVelocity - filteredBaseVelocity );
    }


    void SwingLegNode::updateLiftOffPositions( const std::array<LegPhase, NUM_LEGS> & legPhases )
    {


        // pseudo-code:
        // stance:                      forget the lift-off position
        // first control step of swing: p_lift_off = p_base + R r_foot( q_measured )     odom frame


        for( int i = 0; i < NUM_LEGS; ++i ){
            if( legPhases[ i ].isInStance ){
                hasLiftOffPosition[ i ] = false;
                continue;
            }


            // in the odom frame, so the lift-off point stays fixed on the ground while the body moves on
            if( !hasLiftOffPosition[ i ] ){
                liftOffPositions[ i ]   = baseState.p + baseState.q * legKinematics[ i ].computeFootPosition( jointStates[ i ].positions );
                hasLiftOffPosition[ i ] = true;
            }
        }
    }


    std::array<Eigen::Vector3d, NUM_LEGS> SwingLegNode::buildFootholds() const
    {


        // pseudo-code:
        // yaw         = atan2( R( 1, 0 ), R( 0, 0 ) )                          heading of the base (ZYX Euler angles)
        // heading     = base position, orientation R_yaw, low-passed velocity
        // r_i         = Raibert( commanded twist, heading, stance duration )   heading frame, z = -nominal height
        // foothold_i  = p_base + R_yaw r_i, with z = lift-off z                odom frame; flat ground: the foot lands at the height it left
        //
        // The heading frame is level: in the body frame a roll or pitch would tilt the footholds sideways and into the
        // ground. The commanded twist is given in the body frame, which matches the heading frame on level ground.


        const Eigen::Matrix3d R   = baseState.q.toRotationMatrix();
        const double          yaw = std::atan2( R( 1, 0 ), R( 0, 0 ) );


        BaseState headingBaseState;
        headingBaseState.p = baseState.p;
        headingBaseState.q = Eigen::Quaterniond( Eigen::AngleAxisd( yaw, Eigen::Vector3d::UnitZ() ) );
        headingBaseState.v = filteredBaseVelocity;


        const std::array<Eigen::Vector3d, NUM_LEGS> footholdsInHeading = raibertHeuristics->getOptimalFootPlacement(
            targetTwist, headingBaseState, gaitScheduler->computeStanceDuration() );


        std::array<Eigen::Vector3d, NUM_LEGS> footholds;
        for( int i = 0; i < NUM_LEGS; ++i ){
            footholds[ i ]     = headingBaseState.p + headingBaseState.q * footholdsInHeading[ i ];
            footholds[ i ].z() = liftOffPositions[ i ].z();
        }


        return footholds;
    }


    swing_leg_controller_interfaces::msg::SwingLegReferences SwingLegNode::buildSwingLegReferencesMessage(
        const std::array<LegPhase, NUM_LEGS> &        legPhases,
        const std::array<Eigen::Vector3d, NUM_LEGS> & footholds ) const
    {


        // pseudo-code, for every leg in swing:
        // t               = phase * T_swing                                 time since lift-off
        // T_trajectory    = swing time fraction * T_swing
        // p, v, a         = SwingTrajectory( p_lift_off, foothold, min( t, T_trajectory ), T_trajectory )     odom frame
        // after T_trajectory the foot holds the foothold: v = a = 0
        // q, qdot, qddot  = buildJointReference( leg kinematics, reference, measured base, measured q )
        // legs in stance: is_in_swing false, every other field zero


        swing_leg_controller_interfaces::msg::SwingLegReferences message;
        message.header.stamp    = odometryStamp;    // the state the references were computed from
        message.header.frame_id = "odom";


        const double swingDuration      = gaitScheduler->computeSwingDuration();
        const double trajectoryDuration = swingTimeFraction * swingDuration;


        for( int i = 0; i < NUM_LEGS; ++i ){
            swing_leg_controller_interfaces::msg::LegSwingReference & legReference = message.legs[ i ];
            legReference.is_in_swing = !legPhases[ i ].isInStance;
            if( !legReference.is_in_swing ){
                continue;
            }


            const double  swingTime         = legPhases[ i ].phase * swingDuration;
            const bool    isHoldingFoothold = swingTime >= trajectoryDuration;
            FootReference footReference     = swingTrajectory->computeFootReference( liftOffPositions[ i ], footholds[ i ],
                                                                                     std::min( swingTime, trajectoryDuration ), trajectoryDuration );

            // holding the foothold, the reference is at rest (the trajectory's acceleration at its end is not zero)
            if( isHoldingFoothold ){
                footReference.velocity.setZero();
                footReference.acceleration.setZero();
            }


            // the numerical inverse kinematics, seeded with the measured angles so it stays on the same knee branch
            const JointReference jointReference = buildJointReference( legKinematics[ i ], footReference, baseState, jointStates[ i ].positions );


            legReference.swing_progress = legPhases[ i ].phase;
            for( int j = 0; j < 3; ++j ){
                legReference.positions[ j ]     = jointReference.positions( j );
                legReference.velocities[ j ]    = jointReference.velocities( j );
                legReference.accelerations[ j ] = jointReference.accelerations( j );
            }
            legReference.foothold.x = footholds[ i ].x();
            legReference.foothold.y = footholds[ i ].y();
            legReference.foothold.z = footholds[ i ].z();
        }


        return message;
    }


    void SwingLegNode::publishGaitSchedule()
    {
        gaitSchedulePublisher->publish( convertScheduledGaitToGaitScheduleMessage( gaitSwitcher->getLatestGait() ) );
    }


    swing_leg_controller_interfaces::msg::GaitSchedule SwingLegNode::convertScheduledGaitToGaitScheduleMessage(
        const ScheduledGait & scheduledGait ) const
    {
        swing_leg_controller_interfaces::msg::GaitSchedule message;
        message.header.stamp    = now();
        message.is_walking      = scheduledGait.isWalking;
        message.phase_zero_time = startTime + rclcpp::Duration::from_seconds( scheduledGait.phaseZeroTime );
        message.period          = gaitParameters.period;
        message.duty_factor     = gaitParameters.dutyFactor;
        for( int i = 0; i < NUM_LEGS; ++i ){
            message.phase_offsets[ i ] = gaitParameters.phaseOffsets[ i ];
        }


        return message;
    }


    WalkingRequest SwingLegNode::parseControlInputMessage( const control_input_msgs::msg::Inputs & message )
    {
        switch( message.command ){
            case COMMAND_TROT:
                return WalkingRequest::Walk;
            case COMMAND_STAND_UP:
            case COMMAND_PASSIVE:
                return WalkingRequest::Stand;
            default:
                return WalkingRequest::None;
        }
    }


    BaseState SwingLegNode::convertOdometryMessageToBaseState( const nav_msgs::msg::Odometry & message )
    {
        BaseState state;
        state.p = Eigen::Vector3d( message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z );
        state.q = Eigen::Quaterniond( message.pose.pose.orientation.w,     // Eigen takes w first
                                      message.pose.pose.orientation.x,
                                      message.pose.pose.orientation.y,
                                      message.pose.pose.orientation.z );


        // the odometry twist is in the base frame, and BaseState is in the world frame, so rotate it by the orientation
        const Eigen::Vector3d linearVelocityBody( message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z );
        const Eigen::Vector3d angularVelocityBody( message.twist.twist.angular.x, message.twist.twist.angular.y, message.twist.twist.angular.z );
        state.v = state.q * linearVelocityBody;
        state.w = state.q * angularVelocityBody;


        return state;
    }


    Twist SwingLegNode::convertTwistMessageToTwist( const geometry_msgs::msg::Twist & message )
    {
        Twist twist;
        twist.v = Eigen::Vector3d( message.linear.x, message.linear.y, message.linear.z );
        twist.w = Eigen::Vector3d( message.angular.x, message.angular.y, message.angular.z );


        return twist;
    }

}


RCLCPP_COMPONENTS_REGISTER_NODE( swing_leg_controller::SwingLegNode )
