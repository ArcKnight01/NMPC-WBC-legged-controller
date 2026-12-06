/**
 * @file WbcNode.hpp
 * @brief Declaration of the ROS 2 WBC component.
 */

#ifndef TERRAIN_AWARE_LEGGED_WBC__WBC_NODE_HPP_
#define TERRAIN_AWARE_LEGGED_WBC__WBC_NODE_HPP_

#include <nav_msgs/msg/odometry.hpp>
#include <ocs2_msgs/msg/mpc_flattened_controller.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace terrain_aware_legged_wbc{

    class WbcNode : public rclcpp::Node{
        public:
            explicit WbcNode( const rclcpp::NodeOptions& options );
            ~WbcNode() override;

        private:
            struct ControlState;
            std::unique_ptr<ControlState> state;
            void policyCallback( ocs2_msgs::msg::MpcFlattenedController::ConstSharedPtr message, const rclcpp::MessageInfo &info );
            void odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message );
            void jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message );
            void controlTimerCallback();

            rclcpp::Subscription<ocs2_msgs::msg::MpcFlattenedController>::SharedPtr policySubscription;
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometrySubscription;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStatesSubscription;
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torquePublisher;
            rclcpp::TimerBase::SharedPtr controlTimer;
    };

}  // namespace terrain_aware_legged_wbc

#endif  // TERRAIN_AWARE_LEGGED_WBC__WBC_NODE_HPP_
