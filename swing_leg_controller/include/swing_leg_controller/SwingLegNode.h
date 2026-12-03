#pragma once
#include <array>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "swing_leg_controller/Constants.h"
#include "swing_leg_controller/GaitScheduler.h"
#include "swing_leg_controller/LegKinematics.h"
#include "swing_leg_controller/RaibertHeuristics.h"
#include "swing_leg_controller/SwingTrajectory.h"
#include "swing_leg_controller/Types.h"


namespace swing_leg_controller{

    /**
     * ROS wrapper around the gait scheduler, the Raibert foothold heuristic, the swing trajectory and the leg inverse
     * kinematics.
     *
     * Reads the base state from odometry, the commanded velocity from cmd_vel and the joint angles from joint_states,
     * then publishes the joint reference (angles and velocities) of every leg in swing on swing_joint_references.
     */
    class SwingLegNode : public rclcpp::Node{
        public:
            /**
             * Read the parameters, build the core objects, and create the subscriptions, publisher and timer.
             *
             * @param options  Node options, passed in by the component container or by main().
             */
            explicit SwingLegNode( const rclcpp::NodeOptions & options );

        private:
            /**
             * Store the latest base state.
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
             * Run one control step: leg phases, footholds, swing references, inverse kinematics, and publish the joints.
             */
            void controlTimerCallback();

            /**
             * Record where each foot is, in the base frame, at the moment it lifts off.
             *
             * @param legPhases  Stance or swing, and progress, for every leg, indexed by Leg.
             */
            void updateLiftOffPositions( const std::array<LegPhase, NUM_LEGS> & legPhases );

            /**
             * Build the joint reference message of every leg in swing.
             *
             * @param legPhases      Stance or swing, and progress, for every leg, indexed by Leg.
             * @param footholds      Touchdown positions from the Raibert heuristic, base frame, m, indexed by Leg.
             * @param swingDuration  Time a swing takes, s.
             * @return               Joint angles (rad) and velocities (rad/s) of the swing legs' joints, by name.
             */
            sensor_msgs::msg::JointState buildSwingJointReferences( const std::array<LegPhase, NUM_LEGS> &        legPhases,
                                                                    const std::array<Eigen::Vector3d, NUM_LEGS> & footholds,
                                                                    double                                        swingDuration ) const;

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

            std::unique_ptr<GaitScheduler>     gaitScheduler;
            std::unique_ptr<RaibertHeuristics> raibertHeuristics;
            std::unique_ptr<SwingTrajectory>   swingTrajectory;
            std::vector<LegKinematics>         legKinematics;    // indexed by Leg

            BaseState baseState;
            Twist     targetTwist;

            std::array<std::array<std::string, 3>, NUM_LEGS> jointNames;          // hip, thigh, calf of each leg
            std::array<JointState, NUM_LEGS>                  jointStates;
            bool                                              hasJointStates;
            std::array<bool, NUM_LEGS>                        wasInStance;
            std::array<bool, NUM_LEGS>                        hasLiftOffPosition;
            std::array<Eigen::Vector3d, NUM_LEGS>             liftOffPositions;

            rclcpp::Time startTime;

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr      odometrySubscription;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr    cmdVelSubscription;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStatesSubscription;
            rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr    swingJointReferencesPublisher;
            rclcpp::TimerBase::SharedPtr                                  controlTimer;
    };
}
