/**
 * @file MpcNode.cpp
 * @brief ROS 2 component scaffold for the Go2 MPC.
 */


// Register the input subscriptions.
// Register the policy publisher.
// Leave all callbacks empty until the MPC interfaces are connected.


#include "terrain_aware_legged_mpc/MpcNode.hpp"

#include <functional>

#include <rclcpp_components/register_node_macro.hpp>

namespace terrain_aware_legged_mpc{

    MpcNode::MpcNode( const rclcpp::NodeOptions& options )
        : rclcpp::Node( "mpc_node", options ){
        const auto stateQos = rclcpp::SensorDataQoS();
        const auto latestQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable();
        const auto policyQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable().transient_local();

        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( "odom", stateQos, std::bind( &MpcNode::odometryCallback, this, std::placeholders::_1 ) );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( "joint_states", stateQos, std::bind( &MpcNode::jointStatesCallback, this, std::placeholders::_1 ) );
        cmdVelSubscription = create_subscription<geometry_msgs::msg::Twist>( "cmd_vel", latestQos, std::bind( &MpcNode::cmdVelCallback, this, std::placeholders::_1 ) );
        modeScheduleSubscription = create_subscription<ocs2_msgs::msg::ModeSchedule>( "mpc_mode_schedule", latestQos, std::bind( &MpcNode::modeScheduleCallback, this, std::placeholders::_1 ) );
        
        policyPublisher = create_publisher<ocs2_msgs::msg::MpcFlattenedController>( "mpc_policy", policyQos );
        
    }


    // Subscribers:
    
    // State Vector (36,) from state estimation
    void MpcNode::odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr ) {}

    void MpcNode::jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr ) {}

    // Twist command input
    void MpcNode::cmdVelCallback( geometry_msgs::msg::Twist::ConstSharedPtr ) {}

    // Mode schedule input
    void MpcNode::modeScheduleCallback( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr ) {}

    //TODO add support for recieving the normal forces (check if this is already in ocs2_msgs::msg::)


}  // namespace terrain_aware_legged_mpc

RCLCPP_COMPONENTS_REGISTER_NODE( terrain_aware_legged_mpc::MpcNode )
