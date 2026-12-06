/**
 * @file WbcNode.cpp
 * @brief ROS 2 component scaffold for the Go2 WBC.
 */


// Register the input subscriptions: the MPC policy (MRT side), the estimated base state and the joint states.
// Register the feedforward-torque publisher read by execution_interface.
// Run the control update at the controller rate.
// Leave all callbacks empty until the MRT and WBC interfaces are connected.


#include "terrain_aware_legged_wbc/WbcNode.hpp"

#include <chrono>
#include <functional>

#include <rclcpp_components/register_node_macro.hpp>

namespace terrain_aware_legged_wbc{

    WbcNode::WbcNode( const rclcpp::NodeOptions& options )
        : rclcpp::Node( "wbc_node", options ){
        const auto stateQos = rclcpp::SensorDataQoS();
        const auto policyQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable().transient_local();
        const auto torqueQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).best_effort();  // matches execution_interface's subscription

        const double controlRate = declare_parameter<double>( "control_rate", 200.0 );  // Hz; Gazebo controller rate (gazebo.yaml)

        policySubscription = create_subscription<ocs2_msgs::msg::MpcFlattenedController>( "mpc_policy", policyQos, std::bind( &WbcNode::policyCallback, this, std::placeholders::_1 ) );
        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( "odom", stateQos, std::bind( &WbcNode::odometryCallback, this, std::placeholders::_1 ) );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( "joint_states", stateQos, std::bind( &WbcNode::jointStatesCallback, this, std::placeholders::_1 ) );

        torquePublisher = create_publisher<std_msgs::msg::Float64MultiArray>( "ctrl_msgs/torque_output", torqueQos );

        controlTimer = create_wall_timer( std::chrono::duration<double>( 1.0 / controlRate ), std::bind( &WbcNode::controlTimerCallback, this ) );
    }


    // Subscribers:

    // MRT input: optimized state x*, optimized input u* = (f*, dq_j*) and the mode schedule
    void WbcNode::policyCallback( ocs2_msgs::msg::MpcFlattenedController::ConstSharedPtr ) {}

    // State
    void WbcNode::odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr ) {}

    void WbcNode::jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr ) {}


    // Control update: evaluate the policy at the current time, solve the weighted QP for
    // z* = (dv*, f*, tau*) and publish tau_ff = z*[30:42] (12 joint torques) on ctrl_msgs/torque_output
    void WbcNode::controlTimerCallback() {}

    //TODO add the terrain contact geometry input (normals, contact frames, mu) from terrain processing
    //TODO add the measured foot contacts for the contact-consistency check

    // TODO constraints
    // TODO cost function

    //TODO add the QP assembly function 

    // qpOASES input

}  // namespace terrain_aware_legged_wbc

RCLCPP_COMPONENTS_REGISTER_NODE( terrain_aware_legged_wbc::WbcNode )
