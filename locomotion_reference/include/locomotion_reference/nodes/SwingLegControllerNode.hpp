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
     * Implements the swing_leg_controller node: turns the footholds into joint angle references for the legs.
     *
     * Callbacks only store the latest inputs with their node-clock arrival times; the control timer (node clock) does
     * the work and keeps the per-leg swing state (lift-off time and position, planted position) between steps.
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
     *
     * @see design.md
     * @see ../../../pseudocode/SwingLegControllerNode.md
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
            /// Time between control steps, s: 1 / update_rate, or the deprecated control_period; also the shortest swing.
            double controlPeriod;

            /// Fraction of the lift-off-to-touchdown time the foot trajectory takes (swing_time_fraction), in ( 0, 1 ].
            double swingTimeFraction;

            /// Age of any input after which nothing is published (input_timeout), s.
            double inputTimeout;

            /// Inverse kinematics residual above which a foot target is reported out of reach (ik.warn_residual), m.
            double inverseKinematicsWarnResidual;

            /// The 12 joint names (joints), FL FR RL RR, each hip thigh calf: the order of every joint vector.
            std::array<std::string, NUM_JOINTS> jointNames;

            // core objects
            /// Forward and inverse kinematics of the legs from the URDF.
            std::unique_ptr<RobotKinematics> robotKinematics;

            /// Swing foot curve with the configured swing height.
            std::unique_ptr<SwingTrajectory> swingTrajectory;

            // latest inputs, converted, and when each arrived (node clock)
            /// Latest gait schedule.
            std::optional<ContactSchedule> latestGaitSchedule;

            /// Latest base state, odom frame.
            std::optional<BaseState>       latestOdometry;

            /// Latest foothold of each leg, m, odom frame.
            std::optional<std::array<Eigen::Vector3d, NUM_LEGS>> footholds;

            /// Latest measured joint angles, rad, joint_names order.
            JointVector  measuredJointPositions = JointVector::Zero();

            /// Node-clock arrival time of the latest gait schedule; zero until one arrives.
            rclcpp::Time gaitScheduleTime{ 0, 0, RCL_ROS_TIME };

            /// Node-clock arrival time of the latest footholds; zero until they arrive.
            rclcpp::Time footholdsTime{ 0, 0, RCL_ROS_TIME };

            /// Node-clock arrival time of the latest odometry; zero until one arrives.
            rclcpp::Time odometryTime{ 0, 0, RCL_ROS_TIME };

            /// Node-clock arrival time of the latest joint states; only set when all 12 joints were found.
            rclcpp::Time jointStatesTime{ 0, 0, RCL_ROS_TIME };

            // per-leg state
            /// Whether each leg was swinging at the previous control step.
            std::array<bool, NUM_LEGS>                           isSwinging{};

            /// Lift-off time of each leg's current swing, s (ROS time).
            std::array<double, NUM_LEGS>                         liftOffTimes{};

            /// Foot position at lift-off of each leg's current swing, m, odom frame.
            std::array<Eigen::Vector3d, NUM_LEGS>                liftOffPositions;

            /// The latest swing foot reference of each leg, m, odom frame.
            std::array<Eigen::Vector3d, NUM_LEGS>                lastSwingTargets;

            /// Where each leg's last swing ended, m, odom frame; none before its first swing.
            std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> plantedPositions;

            /// Subscription to the gait schedule.
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitScheduleSubscription;

            /// Subscription to the footholds.
            rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr                          footholdsSubscription;

            /// Subscription to the odometry.
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                                   odometrySubscription;

            /// Subscription to the measured joint states.
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr                              jointStatesSubscription;

            /// Publisher of the 12 joint angle references.
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr                             jointPositionsPublisher;

            /// Most joint positions messages per second (publishers.joint_positions.fps), Hz; 0 publishes every message.
            double jointPositionsFps = 0.0;

            /// Node-clock time of the last published joint positions message, s.
            double lastJointPositionsMessageTime = -std::numeric_limits<double>::infinity();

            /// Timer that runs a control step every controlPeriod, on the node clock.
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
