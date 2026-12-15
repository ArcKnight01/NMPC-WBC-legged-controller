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
        Stance,           // every foot in stance over the whole horizon
        GaitScheduler     // swing_leg_controller's GaitScheduler, sampled over the horizon
    };


    /**
     * ROS wrapper around the reference generator.
     *
     * Reads the base estimate from odometry and the commanded twist from cmd_vel, and on a timer publishes the MPC target
     * trajectories (ocs2_msgs/MpcTargetTrajectories), the mode schedule (ocs2_msgs/ModeSchedule) and the reference base
     * path (nav_msgs/Path, for RViz).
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

            std::unique_ptr<ReferenceGenerator>                 referenceGenerator;
            std::unique_ptr<swing_leg_controller::GaitScheduler> gaitScheduler;
            ContactScheduleSource                               contactScheduleSource;

            BaseEstimate     baseEstimate;
            std::string      odometryFrameId;
            bool             hasBaseEstimate;
            double           gaitStartTime;       // odometry time of the first estimate, s: the gait clock starts there
            CommandedTwist   commandedTwist;
            rclcpp::Time     commandReceiveTime;
            bool             hasCommand;
            double           commandTimeout;      // s
            TerrainReference terrainReference;    // flat ground until terrain processing provides it

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr         odometrySubscription;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr       cmdVelSubscription;
            rclcpp::Publisher<ocs2_msgs::msg::MpcTargetTrajectories>::SharedPtr mpcTargetTrajectoriesPublisher;
            rclcpp::Publisher<ocs2_msgs::msg::ModeSchedule>::SharedPtr       mpcModeSchedulePublisher;
            rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr                mpcReferencePathPublisher;
            double mpcTargetTrajectoriesFps = 0.0;    // publishers.mpc_target_trajectories.fps, Hz; 0: every message
            double lastMpcTargetTrajectoriesMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            double mpcModeScheduleFps = 0.0;    // publishers.mpc_mode_schedule.fps, Hz; 0: every message
            double lastMpcModeScheduleMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            double mpcReferencePathFps = 0.0;    // publishers.mpc_reference_path.fps, Hz; 0: every message
            double lastMpcReferencePathMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            rclcpp::TimerBase::SharedPtr                                     referenceTimer;
    };

}
