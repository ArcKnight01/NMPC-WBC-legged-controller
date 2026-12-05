/**
 * @file MpcNode.hpp
 * @brief Declaration of the ROS 2 MPC component.
 */

#ifndef TERRAIN_AWARE_LEGGED_MPC__MPC_NODE_HPP_
#define TERRAIN_AWARE_LEGGED_MPC__MPC_NODE_HPP_

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ocs2_msgs/msg/mode_schedule.hpp>
#include <ocs2_msgs/msg/mpc_flattened_controller.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

namespace terrain_aware_legged_mpc{

    class MpcNode : public rclcpp::Node{
        public:
            explicit MpcNode( const rclcpp::NodeOptions& options );

        private:
            void odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message );
            void jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message );
            void cmdVelCallback( geometry_msgs::msg::Twist::ConstSharedPtr message );
            // Contact schedule: both callbacks exist; the constructor subscribes to one of them (option A or B)
            void gaitScheduleCallback( traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr message );
            void modeScheduleCallback( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr message );
            void mpcUpdate();

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometrySubscription;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStatesSubscription;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSubscription;
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitScheduleSubscription;    // option A
            rclcpp::Subscription<ocs2_msgs::msg::ModeSchedule>::SharedPtr modeScheduleSubscription;                                  // option B
            
            rclcpp::Publisher<ocs2_msgs::msg::MpcFlattenedController>::SharedPtr policyPublisher;

            rclcpp::TimerBase::SharedPtr mpcTimer;
    };

}  // namespace terrain_aware_legged_mpc

#endif  // TERRAIN_AWARE_LEGGED_MPC__MPC_NODE_HPP_
