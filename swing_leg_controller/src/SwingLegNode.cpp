/**
This node connects the swing leg classes to ROS

It reads the robot's odometry, the commanded velocity and the joint states, runs the gait scheduler, the Raibert
heuristic, the swing trajectory and the leg inverse kinematics, and publishes the swing legs' joint references
*/

#include "swing_leg_controller/SwingLegNode.h"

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


    SwingLegNode::SwingLegNode( const rclcpp::NodeOptions & options ) : rclcpp::Node( "swing_leg_controller", options )
    {
        // setup: parameters
        const double controlPeriod = declare_parameter( "control_period", DEFAULT_CONTROL_PERIOD,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Time between control steps, s." ) );


        GaitParameters gaitParameters;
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


        // setup: core objects
        gaitScheduler     = std::make_unique<GaitScheduler>( gaitParameters );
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


        hasJointStates = false;
        wasInStance.fill( true );
        hasLiftOffPosition.fill( false );
        liftOffPositions.fill( Eigen::Vector3d::Zero() );
        startTime = now();


        // setup: subscriptions, publisher and timer
        // reliable with depth 10, the same as the estimator's odom publisher and teleop's cmd_vel publishers; only the latest message is used
        odometrySubscription    = create_subscription<nav_msgs::msg::Odometry>( "odom", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const nav_msgs::msg::Odometry::SharedPtr message ){ odometryCallback( message ); } );
        cmdVelSubscription      = create_subscription<geometry_msgs::msg::Twist>( "cmd_vel", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const geometry_msgs::msg::Twist::SharedPtr message ){ cmdVelCallback( message ); } );
        // reliable with depth 10, the same as joint_state_broadcaster's publisher
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( "joint_states", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const sensor_msgs::msg::JointState::SharedPtr message ){ jointStatesCallback( message ); } );


        // the node's only output: the swing legs' joint references, reliable with depth 10
        swingJointReferencesPublisher = create_publisher<sensor_msgs::msg::JointState>( "swing_joint_references", rclcpp::QoS( 10 ).reliable() );


        // the node clock, so the timer follows simulation time when use_sim_time is set
        controlTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( controlPeriod ),
            [ this ](){ controlTimerCallback(); } );
    }


    void SwingLegNode::odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message )
    {
        baseState = convertOdometryMessageToBaseState( *message );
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


    void SwingLegNode::controlTimerCallback()
    {


        // pseudo-code:
        // t          = now - start time
        // phases     = gait scheduler( t )
        // footholds  = Raibert( commanded twist, base state, stance duration )
        // record each foot's position (forward kinematics of its joints) when it lifts off
        // publish the joint reference of every leg in swing


        if( !hasJointStates ){
            return;
        }


        const double                                time           = ( now() - startTime ).seconds();
        const std::array<LegPhase, NUM_LEGS>        legPhases      = gaitScheduler->buildLegPhases( time );
        const double                                stanceDuration = gaitScheduler->computeStanceDuration();
        const double                                swingDuration  = gaitScheduler->computeSwingDuration();
        const std::array<Eigen::Vector3d, NUM_LEGS> footholds      = raibertHeuristics->getOptimalFootPlacement( targetTwist, baseState, stanceDuration );


        updateLiftOffPositions( legPhases );


        swingJointReferencesPublisher->publish( buildSwingJointReferences( legPhases, footholds, swingDuration ) );
    }


    void SwingLegNode::updateLiftOffPositions( const std::array<LegPhase, NUM_LEGS> & legPhases )
    {
        for( int i = 0; i < NUM_LEGS; ++i ){
            const bool isLiftingOff = wasInStance[ i ] && !legPhases[ i ].isInStance;


            // the foot's position in the base frame, from its measured joint angles
            if( isLiftingOff ){
                liftOffPositions[ i ]   = legKinematics[ i ].computeFootPosition( jointStates[ i ].positions );
                hasLiftOffPosition[ i ] = true;
            }


            wasInStance[ i ] = legPhases[ i ].isInStance;
        }
    }


    sensor_msgs::msg::JointState SwingLegNode::buildSwingJointReferences( const std::array<LegPhase, NUM_LEGS> &        legPhases,
                                                                          const std::array<Eigen::Vector3d, NUM_LEGS> & footholds,
                                                                          double                                        swingDuration ) const
    {
        sensor_msgs::msg::JointState message;
        message.header.stamp = now();


        // the swing reference is in the base frame, so the base state for the inverse kinematics is the identity
        const BaseState baseFrame;


        for( int i = 0; i < NUM_LEGS; ++i ){
            if( legPhases[ i ].isInStance || !hasLiftOffPosition[ i ] ){
                continue;
            }


            const double         swingTime      = legPhases[ i ].phase * swingDuration;
            const FootReference  footReference  = swingTrajectory->computeFootReference( liftOffPositions[ i ], footholds[ i ], swingTime, swingDuration );
            const JointReference jointReference = buildJointReference( legKinematics[ i ], footReference, baseFrame, jointStates[ i ].positions );


            for( int j = 0; j < 3; ++j ){
                message.name.push_back( jointNames[ i ][ j ] );
                message.position.push_back( jointReference.positions( j ) );
                message.velocity.push_back( jointReference.velocities( j ) );
            }
        }


        return message;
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
