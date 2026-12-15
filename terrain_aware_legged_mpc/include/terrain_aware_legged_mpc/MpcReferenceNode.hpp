#pragma once
#include <limits>
#include <array>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <ocs2_msgs/msg/mode_schedule.hpp>
#include <ocs2_msgs/msg/mpc_target_trajectories.hpp>
#include <rclcpp/rclcpp.hpp>
#include <swing_leg_controller/GaitScheduler.h>

#include "terrain_aware_legged_mpc/ReferenceGenerator.hpp"
#include "terrain_aware_legged_mpc/ReferenceTypes.hpp"


namespace terrain_aware_legged_mpc
{

    /**
     * Where the planned contact schedule comes from.
     */
    enum class ContactScheduleSource
    {

        /// Every foot in stance over the whole horizon.
        Stance,

        /// swing_leg_controller's GaitScheduler, sampled over the horizon.
        GaitScheduler
    };


    /**
     * Implements the ROS wrapper around the reference generator.
     *
     * Reads the base estimate from odometry and the commanded twist from cmd_vel, and on a timer publishes the MPC target
     * trajectories (ocs2_msgs/MpcTargetTrajectories), the mode schedule (ocs2_msgs/ModeSchedule) and the reference base
     * path (nav_msgs/Path, for RViz).
     *
     * @see ../../src/design.md
     */
    class [[deprecated( "Not wired in (code audit 2026-12-14): its target needs the package swing_leg_controller, which no longer exists, so it is never built or launched; MpcNode with TerrainAwareReferenceManager replaces it. See CODE_REVIEW.md" )]] MpcReferenceNode : public rclcpp::Node
    {
        public:

            /**
             * Read the parameters, build the generator and the gait scheduler, and create the subscriptions, publishers and timer.
             *
             * @param options  Node options, passed in by the component container or by main().
             */
            explicit MpcReferenceNode( const rclcpp::NodeOptions & options );

        private:

            /**
             * Store the latest base estimate, with the yaw kept continuous.
             *
             * @param message  Odometry: pose of the base in the odom frame; the twist is not used.
             */
            void odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message );

            /**
             * Store the latest commanded twist and when it arrived.
             *
             * @param message  Commanded twist in the base (heading) frame.
             */
            void cmdVelCallback( const geometry_msgs::msg::Twist::SharedPtr message );

            /**
             * Build the reference from the latest estimate and command, and publish it.
             */
            void referenceTimerCallback();

            /**
             * Decide whether the latest command is recent enough to use.
             *
             * @return  True if a command arrived within command_timeout of now.
             */
            bool hasFreshCommand() const;

            /**
             * Build the contact schedule function for the configured source.
             *
             * @return  Contact flags as a function of odometry time; empty for ContactScheduleSource::Stance.
             */
            ContactScheduleFunction buildContactSchedule() const;

            /**
             * Convert an odometry message to the base estimate.
             *
             * @param message  Odometry: pose in the odom frame.
             * @return         Base estimate: stamp time, s; position, m; ZYX angles, rad (yaw in (-pi, pi]).
             */
            static BaseEstimate convertOdometryMessageToBaseEstimate( const nav_msgs::msg::Odometry & message );

            /**
             * Convert a twist message to the commanded planar twist.
             *
             * @param message  Commanded twist in the base frame; linear.z, angular.x and angular.y are ignored.
             * @return         (v_x, v_y), m/s, and the yaw rate, rad/s.
             */
            static CommandedTwist convertTwistMessageToCommandedTwist( const geometry_msgs::msg::Twist & message );

            /**
             * Convert the leg phases of the gait scheduler to stance flags.
             *
             * @param legPhases  Stance or swing of each leg, indexed by swing_leg_controller::Leg (FL, FR, RL, RR).
             * @return           Stance flag of each leg, order FL, FR, RL, RR.
             */
            static ContactFlags convertLegPhasesToContactFlags(
                const std::array<swing_leg_controller::LegPhase, swing_leg_controller::NUM_LEGS> & legPhases );

            /**
             * Convert the reference to an OCS2 target trajectories message.
             *
             * @param reference  Knot times, x_ref and u_ref.
             * @return           time_trajectory, state_trajectory and input_trajectory, one entry per knot.
             */
            static ocs2_msgs::msg::MpcTargetTrajectories convertReferenceTrajectoryToTargetTrajectoriesMessage(
                const ReferenceTrajectory & reference );

            /**
             * Convert the mode schedule to an OCS2 mode schedule message.
             *
             * @param modeSchedule  Switching times and modes.
             * @return              event_times and mode_sequence.
             */
            static ocs2_msgs::msg::ModeSchedule convertModeScheduleToModeScheduleMessage( const ModeSchedule & modeSchedule );

            /**
             * Convert the reference base poses to a path message.
             *
             * @param reference  Knot times and x_ref.
             * @param frameId    Frame of the poses (the odometry frame).
             * @return           One pose per knot, stamped with the knot time.
             */
            static nav_msgs::msg::Path convertReferenceTrajectoryToPathMessage( const ReferenceTrajectory & reference,
                                                                                const std::string &         frameId );

            /// Builder of the reference over the horizon.
            std::unique_ptr<ReferenceGenerator>                 referenceGenerator;

            /// Gait scheduler sampled for the contact schedule (contact_schedule_source gait_scheduler).
            std::unique_ptr<swing_leg_controller::GaitScheduler> gaitScheduler;

            /// Source of the planned contact schedule.
            ContactScheduleSource                               contactScheduleSource;

            /// Latest base estimate, with the yaw unwrapped against the previous estimate.
            BaseEstimate     baseEstimate;

            /// Frame ID of the latest odometry, used as the frame of the reference path.
            std::string      odometryFrameId;

            /// An odometry message has arrived.
            bool             hasBaseEstimate;

            /// Odometry time of the first estimate, s: the gait clock starts there.
            double           gaitStartTime;

            /// Latest commanded planar twist.
            CommandedTwist   commandedTwist;

            /// Node-clock time the latest command arrived.
            rclcpp::Time     commandReceiveTime;

            /// A command has arrived.
            bool             hasCommand;

            /// Age after which a command is replaced by a zero command (command_timeout), s.
            double           commandTimeout;

            /// Terrain under the base; flat ground until terrain processing provides it.
            TerrainReference terrainReference;

            /// Subscription to the base odometry.
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr         odometrySubscription;

            /// Subscription to the commanded twist.
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr       cmdVelSubscription;

            /// Publisher of the target trajectories.
            rclcpp::Publisher<ocs2_msgs::msg::MpcTargetTrajectories>::SharedPtr mpcTargetTrajectoriesPublisher;

            /// Publisher of the mode schedule.
            rclcpp::Publisher<ocs2_msgs::msg::ModeSchedule>::SharedPtr       mpcModeSchedulePublisher;

            /// Publisher of the reference base path, for RViz.
            rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr                mpcReferencePathPublisher;

            /// Most mpc_target_trajectories messages per second (publishers.mpc_target_trajectories.fps), Hz; 0 publishes every reference.
            double mpcTargetTrajectoriesFps = 0.0;

            /// Node-clock time of the last published mpc_target_trajectories message, s.
            double lastMpcTargetTrajectoriesMessageTime = -std::numeric_limits<double>::infinity();

            /// Most mpc_mode_schedule messages per second (publishers.mpc_mode_schedule.fps), Hz; 0 publishes every reference.
            double mpcModeScheduleFps = 0.0;

            /// Node-clock time of the last published mpc_mode_schedule message, s.
            double lastMpcModeScheduleMessageTime = -std::numeric_limits<double>::infinity();

            /// Most mpc_reference_path messages per second (publishers.mpc_reference_path.fps), Hz; 0 publishes every reference.
            double mpcReferencePathFps = 0.0;

            /// Node-clock time of the last published mpc_reference_path message, s.
            double lastMpcReferencePathMessageTime = -std::numeric_limits<double>::infinity();

            /// Timer that rebuilds and publishes the reference at update_rate.
            rclcpp::TimerBase::SharedPtr                                     referenceTimer;
    };

}
