/**
This node connects the swing leg classes to ROS

It reads the robot's odometry, the commanded velocity and the foot positions, runs the gait scheduler,
the Raibert heuristic and the swing trajectory, and draws the result in RViz
*/

#include "swing_leg_controller/SwingLegNode.h"

#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/exceptions.h>


namespace swing_leg_controller{

    constexpr double DEFAULT_CONTROL_PERIOD = 0.02;     // s: 50 Hz is plenty to draw the swing paths
    constexpr char   DEFAULT_BASE_FRAME[]   = "base";   // the Go2's base link, which the foot transforms are relative to

    constexpr double DEFAULT_GAIT_PERIOD        = 1.2;     // s: same as config/gait.yaml
    constexpr double DEFAULT_DUTY_FACTOR        = 0.75;    // three feet on the ground at all times, same as config/gait.yaml
    constexpr double DEFAULT_FRONT_LEFT_OFFSET  = 0.25;    // fraction of the gait period, same as config/gait.yaml
    constexpr double DEFAULT_FRONT_RIGHT_OFFSET = 0.75;    // fraction of the gait period, same as config/gait.yaml
    constexpr double DEFAULT_REAR_LEFT_OFFSET   = 0.0;     // fraction of the gait period, same as config/gait.yaml
    constexpr double DEFAULT_REAR_RIGHT_OFFSET  = 0.5;     // fraction of the gait period, same as config/gait.yaml

    constexpr double DEFAULT_FOOT_OFFSET_X = 0.1934;    // m: Go2 hip position along x, same as config/geometry.yaml
    constexpr double DEFAULT_FOOT_OFFSET_Y = 0.142;     // m: Go2 hip position along y, same as config/geometry.yaml

    constexpr double DEFAULT_NOMINAL_HEIGHT = 0.35;     // m: the Go2's body height in OCS2 (comHeight in reference.info)
    constexpr double DEFAULT_SWING_HEIGHT   = 0.08;     // m: the Go2's swing height in OCS2 (swingHeight in task.info)

    constexpr int SWING_PATH_SAMPLES = 20;              // points used to draw each swing path


    SwingLegNode::SwingLegNode( const rclcpp::NodeOptions & options ) : rclcpp::Node( "swing_leg_controller", options )
    {
        // setup: parameters
        const double controlPeriod = declare_parameter( "control_period", DEFAULT_CONTROL_PERIOD,
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Time between control steps, s." ) );
        baseFrame = declare_parameter( "base_frame", std::string( DEFAULT_BASE_FRAME ),
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Frame the footholds and swing paths are drawn in." ) );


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
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Front left hip [x, y] in the base frame, m." ) );
        const std::vector<double> frontRightOffset = declare_parameter( "geometry.nominal_foot_offsets.front_right",
            std::vector<double>{ DEFAULT_FOOT_OFFSET_X, -DEFAULT_FOOT_OFFSET_Y },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Front right hip [x, y] in the base frame, m." ) );
        const std::vector<double> rearLeftOffset   = declare_parameter( "geometry.nominal_foot_offsets.rear_left",
            std::vector<double>{ -DEFAULT_FOOT_OFFSET_X, DEFAULT_FOOT_OFFSET_Y },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Rear left hip [x, y] in the base frame, m." ) );
        const std::vector<double> rearRightOffset  = declare_parameter( "geometry.nominal_foot_offsets.rear_right",
            std::vector<double>{ -DEFAULT_FOOT_OFFSET_X, -DEFAULT_FOOT_OFFSET_Y },
            rcl_interfaces::msg::ParameterDescriptor().set__description( "Rear right hip [x, y] in the base frame, m." ) );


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


        footFrames = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };    // the Go2's foot links, in Leg order
        wasInStance.fill( true );
        hasLiftOffPosition.fill( false );
        liftOffPositions.fill( Eigen::Vector3d::Zero() );
        startTime = now();


        // setup: foot positions come from TF (robot_state_publisher publishes base to each foot)
        transformBuffer   = std::make_shared<tf2_ros::Buffer>( get_clock() );
        transformListener = std::make_shared<tf2_ros::TransformListener>( *transformBuffer );


        // setup: subscriptions, publisher and timer
        // reliable with depth 10, the same as the estimator's odom publisher and teleop's cmd_vel publishers; only the latest message is used
        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( "odom", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const nav_msgs::msg::Odometry::SharedPtr message ){ odometryCallback( message ); } );
        cmdVelSubscription   = create_subscription<geometry_msgs::msg::Twist>( "cmd_vel", rclcpp::QoS( 10 ).reliable(),
            [ this ]( const geometry_msgs::msg::Twist::SharedPtr message ){ cmdVelCallback( message ); } );


        // reliable with depth 10, which RViz subscribes to by default
        swingMarkersPublisher = create_publisher<visualization_msgs::msg::MarkerArray>( "swing_markers", rclcpp::QoS( 10 ).reliable() );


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


    void SwingLegNode::controlTimerCallback()
    {


        // pseudo-code:
        // t          = now - start time
        // phases     = gait scheduler( t )
        // footholds  = Raibert( commanded twist, base state, stance duration )
        // record each foot's position when it lifts off
        // publish the swing path of every leg in swing


        const double                                time      = ( now() - startTime ).seconds();
        const std::array<LegPhase, NUM_LEGS>        legPhases = gaitScheduler->buildLegPhases( time );
        const double                                stanceDuration = gaitScheduler->computeStanceDuration();
        const double                                swingDuration  = gaitScheduler->computeSwingDuration();
        const std::array<Eigen::Vector3d, NUM_LEGS> footholds = raibertHeuristics->getOptimalFootPlacement( targetTwist, baseState, stanceDuration );


        updateLiftOffPositions( legPhases );


        swingMarkersPublisher->publish( buildSwingMarkers( legPhases, footholds, swingDuration ) );
    }


    void SwingLegNode::updateLiftOffPositions( const std::array<LegPhase, NUM_LEGS> & legPhases )
    {
        for( int i = 0; i < NUM_LEGS; ++i ){
            const bool isLiftingOff = wasInStance[ i ] && !legPhases[ i ].isInStance;


            // the TF lookup throws if the transform is not available yet, so the leg is skipped until it is
            if( isLiftingOff ){
                try{
                    liftOffPositions[ i ]   = convertTransformToPosition( transformBuffer->lookupTransform( baseFrame, footFrames[ i ], tf2::TimePointZero ) );
                    hasLiftOffPosition[ i ] = true;
                }catch( const tf2::TransformException & exception ){
                    hasLiftOffPosition[ i ] = false;
                    RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 2000, "No transform from %s to %s: %s",
                                          baseFrame.c_str(), footFrames[ i ].c_str(), exception.what() );
                }
            }


            wasInStance[ i ] = legPhases[ i ].isInStance;
        }
    }


    visualization_msgs::msg::MarkerArray SwingLegNode::buildSwingMarkers( const std::array<LegPhase, NUM_LEGS> &        legPhases,
                                                                          const std::array<Eigen::Vector3d, NUM_LEGS> & footholds,
                                                                          double                                        swingDuration ) const
    {
        visualization_msgs::msg::MarkerArray markers;
        const rclcpp::Time                   stamp = now();


        // clear last step's markers, so legs that went back into stance disappear
        visualization_msgs::msg::Marker clearMarker;
        clearMarker.action = visualization_msgs::msg::Marker::DELETEALL;
        markers.markers.push_back( clearMarker );


        for( int i = 0; i < NUM_LEGS; ++i ){
            if( legPhases[ i ].isInStance || !hasLiftOffPosition[ i ] ){
                continue;
            }


            // the whole swing path, from lift-off to the foothold
            visualization_msgs::msg::Marker pathMarker;
            pathMarker.header.frame_id    = baseFrame;
            pathMarker.header.stamp       = stamp;
            pathMarker.ns                 = "swing_path";
            pathMarker.id                 = i;
            pathMarker.type               = visualization_msgs::msg::Marker::LINE_STRIP;
            pathMarker.action             = visualization_msgs::msg::Marker::ADD;
            pathMarker.pose.orientation.w = 1.0;
            pathMarker.scale.x            = 0.01;
            pathMarker.color.r            = 0.2;
            pathMarker.color.g            = 0.6;
            pathMarker.color.b            = 1.0;
            pathMarker.color.a            = 1.0;
            for( int k = 0; k < SWING_PATH_SAMPLES; ++k ){
                const double        sampleTime = swingDuration * k / ( SWING_PATH_SAMPLES - 1 );
                const FootReference sample     = swingTrajectory->computeFootReference( liftOffPositions[ i ], footholds[ i ], sampleTime, swingDuration );
                pathMarker.points.push_back( convertPositionToPointMessage( sample.position ) );
            }
            markers.markers.push_back( pathMarker );


            // where the foot will land
            visualization_msgs::msg::Marker footholdMarker = pathMarker;
            footholdMarker.ns            = "foothold";
            footholdMarker.type          = visualization_msgs::msg::Marker::SPHERE;
            footholdMarker.points.clear();
            footholdMarker.pose.position = convertPositionToPointMessage( footholds[ i ] );
            footholdMarker.scale.x       = 0.04;
            footholdMarker.scale.y       = 0.04;
            footholdMarker.scale.z       = 0.04;
            footholdMarker.color.r       = 1.0;
            footholdMarker.color.g       = 0.3;
            footholdMarker.color.b       = 0.2;
            markers.markers.push_back( footholdMarker );


            // where the foot should be right now
            const double        swingTime = legPhases[ i ].phase * swingDuration;
            const FootReference reference = swingTrajectory->computeFootReference( liftOffPositions[ i ], footholds[ i ], swingTime, swingDuration );
            visualization_msgs::msg::Marker referenceMarker = footholdMarker;
            referenceMarker.ns            = "swing_reference";
            referenceMarker.pose.position = convertPositionToPointMessage( reference.position );
            referenceMarker.scale.x       = 0.03;
            referenceMarker.scale.y       = 0.03;
            referenceMarker.scale.z       = 0.03;
            referenceMarker.color.r       = 0.2;
            referenceMarker.color.g       = 1.0;
            referenceMarker.color.b       = 0.3;
            markers.markers.push_back( referenceMarker );
        }


        return markers;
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


    Eigen::Vector3d SwingLegNode::convertTransformToPosition( const geometry_msgs::msg::TransformStamped & transform )
    {
        return Eigen::Vector3d( transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z );
    }


    geometry_msgs::msg::Point SwingLegNode::convertPositionToPointMessage( const Eigen::Vector3d & position )
    {
        geometry_msgs::msg::Point point;
        point.x = position.x();
        point.y = position.y();
        point.z = position.z();


        return point;
    }

}


RCLCPP_COMPONENTS_REGISTER_NODE( swing_leg_controller::SwingLegNode )
