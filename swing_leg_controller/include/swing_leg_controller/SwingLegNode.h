#pragma once
#include <array>
#include <memory>
#include <string>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "swing_leg_controller/Constants.h"
#include "swing_leg_controller/GaitScheduler.h"
#include "swing_leg_controller/RaibertHeuristics.h"
#include "swing_leg_controller/SwingTrajectory.h"
#include "swing_leg_controller/Types.h"


namespace swing_leg_controller{

    /**
     * ROS wrapper around the gait scheduler, the Raibert foothold heuristic and the swing trajectory.
     *
     * Reads the base state from odometry, the commanded velocity from cmd_vel and each foot's position from TF,
     * then publishes the swing trajectory of every leg in swing as RViz markers in the base frame.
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
             * Run one control step: leg phases, footholds, swing references, and publish the markers.
             */
            void controlTimerCallback();

            /**
             * Record where each foot is at the moment it lifts off.
             *
             * @param legPhases  Stance or swing, and progress, for every leg, indexed by Leg.
             */
            void updateLiftOffPositions( const std::array<LegPhase, NUM_LEGS> & legPhases );

            /**
             * Build the RViz markers for every leg in swing: the full path, the foothold and the current reference.
             *
             * @param legPhases      Stance or swing, and progress, for every leg, indexed by Leg.
             * @param footholds      Touchdown positions from the Raibert heuristic, base frame, m, indexed by Leg.
             * @param swingDuration  Time a swing takes, s.
             * @return               Marker array in the base frame.
             */
            visualization_msgs::msg::MarkerArray buildSwingMarkers( const std::array<LegPhase, NUM_LEGS> &        legPhases,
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

            /**
             * Convert a transform to the position of its child frame.
             *
             * @param transform  Transform from the parent frame to the child frame.
             * @return           Child frame origin in the parent frame, shape (3), m.
             */
            static Eigen::Vector3d convertTransformToPosition( const geometry_msgs::msg::TransformStamped & transform );

            /**
             * Convert a position to a point message.
             *
             * @param position  Position, shape (3), m.
             * @return          The same position as a point message.
             */
            static geometry_msgs::msg::Point convertPositionToPointMessage( const Eigen::Vector3d & position );

            std::unique_ptr<GaitScheduler>     gaitScheduler;
            std::unique_ptr<RaibertHeuristics> raibertHeuristics;
            std::unique_ptr<SwingTrajectory>   swingTrajectory;

            BaseState baseState;
            Twist     targetTwist;

            std::array<std::string, NUM_LEGS>     footFrames;
            std::array<bool, NUM_LEGS>            wasInStance;
            std::array<bool, NUM_LEGS>            hasLiftOffPosition;
            std::array<Eigen::Vector3d, NUM_LEGS> liftOffPositions;

            std::string  baseFrame;
            rclcpp::Time startTime;

            std::shared_ptr<tf2_ros::Buffer>            transformBuffer;
            std::shared_ptr<tf2_ros::TransformListener> transformListener;

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr        odometrySubscription;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr      cmdVelSubscription;
            rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr swingMarkersPublisher;
            rclcpp::TimerBase::SharedPtr                                    controlTimer;
    };
}
