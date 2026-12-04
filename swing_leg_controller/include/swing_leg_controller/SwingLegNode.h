#pragma once
#include <array>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <control_input_msgs/msg/inputs.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <swing_leg_controller_interfaces/msg/gait_schedule.hpp>
#include <swing_leg_controller_interfaces/msg/swing_leg_references.hpp>

#include "swing_leg_controller/Constants.h"
#include "swing_leg_controller/GaitScheduler.h"
#include "swing_leg_controller/GaitSwitcher.h"
#include "swing_leg_controller/LegKinematics.h"
#include "swing_leg_controller/RaibertHeuristics.h"
#include "swing_leg_controller/SwingTrajectory.h"
#include "swing_leg_controller/Types.h"


namespace swing_leg_controller{

    /**
     * ROS wrapper around the gait scheduler, the Raibert foothold heuristic, the swing trajectory and the leg inverse
     * kinematics. The node is the gait-timing master of the walking controller.
     *
     * It switches between walking and standing on the operator's command (control_input), always a lead time in the
     * future, and publishes the gait schedule on gait_schedule so the controller's MPC can follow it. Every control
     * period it reads the base state from odom, the commanded velocity from cmd_vel and the joint angles from
     * joint_states, and publishes the joint reference of every leg in swing on swing_references, which the
     * controller's whole-body controller tracks.
     */
    class SwingLegNode : public rclcpp::Node{
        public:
            /**
             * Read the parameters, build the core objects, and create the subscriptions, publishers and timers.
             *
             * @param options  Node options, passed in by the component container or by main().
             */
            explicit SwingLegNode( const rclcpp::NodeOptions & options );

        private:
            /**
             * Store the latest base state and its time stamp.
             *
             * @param message  Odometry: pose in the odom frame, twist in the base frame.
             */
            void odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message );

            /**
             * Store the latest commanded velocity.
             *
             * @param message  Commanded twist, in the base frame.
             */
            void cmdVelCallback( const geometry_msgs::msg::Twist::SharedPtr message );

            /**
             * Store the latest joint angles and velocities of every leg.
             *
             * @param message  Joint states, by joint name.
             */
            void jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr message );

            /**
             * Schedule a switch to walking (command 3) or standing (commands 1 and 2), and publish the new gait
             * schedule at once if there is one.
             *
             * @param message  Operator input: the command and the stick positions (only the command is used).
             */
            void controlInputCallback( const control_input_msgs::msg::Inputs::SharedPtr message );

            /**
             * Run one control step: leg phases, lift-off positions, footholds, swing references and inverse
             * kinematics, and publish the swing references.
             */
            void controlTimerCallback();

            /**
             * Publish the latest gait schedule again, so that a late or restarted listener has it.
             */
            void gaitScheduleTimerCallback();

            /**
             * Low-pass the base's horizontal velocity, which the Raibert feedback term uses, so the footholds correct
             * the body's drift and not its step-by-step rocking.
             */
            void updateFilteredBaseVelocity();

            /**
             * Record where each foot is, in the odom (world) frame, at the first control step of its swing, and forget
             * it when the leg is back in stance.
             *
             * @param legPhases  Stance or swing, and progress, for every leg, indexed by Leg.
             */
            void updateLiftOffPositions( const std::array<LegPhase, NUM_LEGS> & legPhases );

            /**
             * Build every leg's foothold from the Raibert heuristic, in the heading (yaw only) frame, then moved into
             * the odom (world) frame at the lift-off height (flat ground).
             *
             * @return  Touchdown positions in the odom frame, m, indexed by Leg (the height is meaningful only for
             *          legs with a lift-off position).
             */
            std::array<Eigen::Vector3d, NUM_LEGS> buildFootholds() const;

            /**
             * Build the swing reference message: the joint reference of every leg in swing, and stance for the rest.
             *
             * @param legPhases  Stance or swing, and progress, for every leg, indexed by Leg.
             * @param footholds  Touchdown positions in the odom frame, m, indexed by Leg.
             * @return           The swing references, stamped with the odometry time, frame odom.
             */
            swing_leg_controller_interfaces::msg::SwingLegReferences buildSwingLegReferencesMessage(
                const std::array<LegPhase, NUM_LEGS> &        legPhases,
                const std::array<Eigen::Vector3d, NUM_LEGS> & footholds ) const;

            /**
             * Publish the most recently scheduled gait (which may still lie in the future).
             */
            void publishGaitSchedule();

            /**
             * Convert a scheduled gait to a gait schedule message, with the gait parameters of the walking gait.
             *
             * @param scheduledGait  Walking or standing, and its phaseZeroTime in s since the node started.
             * @return               The gait schedule, stamped now, with phase_zero_time in ROS time.
             */
            swing_leg_controller_interfaces::msg::GaitSchedule convertScheduledGaitToGaitScheduleMessage(
                const ScheduledGait & scheduledGait ) const;

            /**
             * Interpret the operator's command as a walking request.
             *
             * @param message  Operator input: command 3 is trot, 2 (stand up) and 1 (passive) stand; others change nothing.
             * @return         Walk, Stand, or None.
             */
            static WalkingRequest parseControlInputMessage( const control_input_msgs::msg::Inputs & message );

            /**
             * Convert an odometry message to the base state.
             *
             * @param message  Odometry: pose in the odom frame, twist in the base frame.
             * @return         Base state with every quantity in the world (odom) frame.
             */
            static BaseState convertOdometryMessageToBaseState( const nav_msgs::msg::Odometry & message );

            /**
             * Convert a twist message to the core twist type.
             *
             * @param message  Commanded twist, in the base frame.
             * @return         Commanded twist, in the base frame.
             */
            static Twist convertTwistMessageToTwist( const geometry_msgs::msg::Twist & message );

            GaitParameters                     gaitParameters;
            std::unique_ptr<GaitScheduler>     gaitScheduler;
            std::unique_ptr<GaitSwitcher>      gaitSwitcher;
            std::unique_ptr<RaibertHeuristics> raibertHeuristics;
            std::unique_ptr<SwingTrajectory>   swingTrajectory;
            std::vector<LegKinematics>         legKinematics;    // indexed by Leg

            double controlPeriod;           // s
            double swingTimeFraction;       // fraction of the swing the trajectory takes, then it holds the foothold
            double velocityFilterTime;      // s, time constant of the base velocity low-pass

            BaseState       baseState;               // world (odom) frame
            Eigen::Vector3d filteredBaseVelocity;    // world (odom) frame, horizontal, m/s
            rclcpp::Time    odometryStamp;
            bool            hasOdometry;
            Twist           targetTwist;

            std::array<std::array<std::string, 3>, NUM_LEGS> jointNames;          // hip, thigh, calf of each leg
            std::array<JointState, NUM_LEGS>                  jointStates;
            bool                                              hasJointStates;
            std::array<bool, NUM_LEGS>                        hasLiftOffPosition;
            std::array<Eigen::Vector3d, NUM_LEGS>             liftOffPositions;    // odom (world) frame

            rclcpp::Time startTime;    // node clock at construction: the gait switcher's times are seconds since then

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                         odometrySubscription;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr                       cmdVelSubscription;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr                    jointStatesSubscription;
            rclcpp::Subscription<control_input_msgs::msg::Inputs>::SharedPtr                 controlInputSubscription;
            rclcpp::Publisher<swing_leg_controller_interfaces::msg::GaitSchedule>::SharedPtr       gaitSchedulePublisher;
            rclcpp::Publisher<swing_leg_controller_interfaces::msg::SwingLegReferences>::SharedPtr swingReferencesPublisher;
            rclcpp::TimerBase::SharedPtr                                                     controlTimer;
            rclcpp::TimerBase::SharedPtr                                                     gaitScheduleTimer;
    };
}
