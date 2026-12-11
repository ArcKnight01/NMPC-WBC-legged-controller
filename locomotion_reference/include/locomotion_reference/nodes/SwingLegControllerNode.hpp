#pragma once
#include <limits>
#include <array>
#include <memory>
#include <optional>
#include <string>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include "locomotion_reference/Constants.hpp"
#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/swing_leg_controller/RobotKinematics.hpp"
#include "locomotion_reference/swing_leg_controller/SwingTrajectory.hpp"


namespace locomotion_reference
{

    /**
     * This node turns the footholds into joint angle references for the legs.
     *
     * Subscribes
     *   gait_scheduler/gait_schedule  traversability_aware_legged_interfaces/GaitSchedule  which legs swing, and until when
     *   foothold_planner/footholds    std_msgs/Float64MultiArray  next touchdown point per leg, [ x, y, z ] x FL FR RL RR, odom frame
     *   state_estimation/odom         nav_msgs/Odometry          base pose, odom frame
     *   joint_states                  sensor_msgs/JointState     measured joint angles (IK seed, first lift-off positions)
     * Publishes
     *   ~/joint_positions ( /swing_leg_controller/joint_positions )  std_msgs/Float64MultiArray  12 joint angles, rad,
     *                     in the joint_names order (the same order as /effort_controller/commands)
     *
     * Each control step:
     *   swing leg:   1. at lift-off, remember the time and the foot position (odom frame): where the foot was planted,
     *                   or, before its first touchdown, the measured foot (Pinocchio forward kinematics)
     *                2. SwingTrajectory: the desired foot position between the lift-off point and the foothold
     *                3. RobotKinematics (Pinocchio IK): the joint angles that put the foot there, seeded with the measured angles
     *   stance leg:  holds the foot where its swing ended (odom frame) through the same IK, so the reference is continuous
     *                at touchdown and lift-off; before the leg's first swing it repeats the measured angles
     * If any input is older than input_timeout, nothing is published (downstream must not act on a frozen reference).
     */
    class SwingLegControllerNode : public rclcpp::Node
    {
        public:
            /**
             * Load the parameters and the robot model, and create the publisher, the subscriptions and the timer.
             *
             * @param options  Node options; a component container passes its own.
             * @throws std::invalid_argument when joint_names does not list 12 joints, foot_frames does not list 4 feet,
             *         or a joint or frame is not in the URDF.
             */
            explicit SwingLegControllerNode( const rclcpp::NodeOptions & options );

        private:
            // parameters
            double controlPeriod;
            double swingTimeFraction;
            double inputTimeout;
            double inverseKinematicsWarnResidual;
            std::array<std::string, NUM_JOINTS> jointNames;

            // core objects
            std::unique_ptr<RobotKinematics> robotKinematics;
            std::unique_ptr<SwingTrajectory> swingTrajectory;

            // latest inputs, converted, and when each arrived (node clock)
            std::optional<ContactSchedule> latestGaitSchedule;
            std::optional<BaseState>       latestOdometry;                       // odom frame
            std::optional<std::array<Eigen::Vector3d, NUM_LEGS>> footholds;     // odom frame
            JointVector  measuredJointPositions = JointVector::Zero();           // joint_names order
            rclcpp::Time gaitScheduleTime{ 0, 0, RCL_ROS_TIME };
            rclcpp::Time footholdsTime{ 0, 0, RCL_ROS_TIME };
            rclcpp::Time odometryTime{ 0, 0, RCL_ROS_TIME };
            rclcpp::Time jointStatesTime{ 0, 0, RCL_ROS_TIME };                // only set when all 12 joints were found

            // per-leg state
            std::array<bool, NUM_LEGS>                           isSwinging{};
            std::array<double, NUM_LEGS>                         liftOffTimes{};
            std::array<Eigen::Vector3d, NUM_LEGS>                liftOffPositions;   // odom frame
            std::array<Eigen::Vector3d, NUM_LEGS>                lastSwingTargets;   // odom frame, the latest swing foot reference
            std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> plantedPositions;   // odom frame, where the last swing ended

            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitScheduleSubscription;
            rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr                          footholdsSubscription;
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                                   odometrySubscription;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr                              jointStatesSubscription;
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr                             jointPositionsPublisher;
            double jointPositionsFps = 0.0;    // publishers.joint_positions.fps, Hz; 0: every message
            double lastJointPositionsMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            rclcpp::TimerBase::SharedPtr                                                               controlTimer;

            /**
             * Store the latest gait schedule and when it arrived.
             *
             * @param message  Gait schedule from gait_scheduler.
             */
            void gaitScheduleCallback( const traversability_aware_legged_interfaces::msg::GaitSchedule::SharedPtr message );

            /**
             * Store the latest footholds and when they arrived; a message without exactly 12 values is ignored.
             *
             * @param message  Footholds from foothold_planner, [ x, y, z ] per leg, FL FR RL RR, odom frame, m.
             */
            void footholdsCallback( const std_msgs::msg::Float64MultiArray::SharedPtr message );

            /**
             * Store the latest base state (odom frame) and when it arrived.
             *
             * @param message  Odometry: pose in the odom frame, twist in the base frame.
             */
            void odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message );

            /**
             * Store the measured joint angles in the joint_names order and when they arrived; only a message with all
             * 12 joints counts.
             *
             * @param message  Measured joint states, in their own order.
             */
            void jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr message );

            /**
             * Compute and publish the 12 joint angle references from the latest inputs.
             */
            void controlTimerCallback();

            /**
             * Compute the age of an input.
             *
             * @param arrival  Arrival time on the node clock; zero when it never arrived.
             * @return         Age, s; infinite when it never arrived.
             */
            double computeAge( const rclcpp::Time & arrival ) const;
    };
}
