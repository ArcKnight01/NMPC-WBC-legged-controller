#pragma once
#include <limits>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include "locomotion_reference/gait_scheduler/GaitSchedule.hpp"


namespace locomotion_reference
{

    /**
     * Implements the gait_scheduler node: publishes the contact schedule of the configured gait over one period from now.
     *
     * Runs one timer on the node clock; the gait.preset callback and the timer share gaitParameters and revision on the
     * node's single-threaded executor.
     *
     * Publishes
     *   ~/gait_schedule ( /gait_scheduler/gait_schedule )  traversability_aware_legged_interfaces/GaitSchedule
     *                   the gait's contact masks over one period from now ( stand, walk, trot, pace, bound or configured )
     *
     * @see design.md
     * @see ../../../pseudocode/GaitScheduler.md
     */
    class GaitScheduler : public rclcpp::Node
    {
        public:

            /**
             * Load the gait parameters, refuse an invalid gait, and start the publishing timer.
             *
             * @param options  Node options; a component container passes its own.
             * @throws std::invalid_argument when the gait is invalid or gait.preset is unknown.
             */
            explicit GaitScheduler( const rclcpp::NodeOptions & options );

        private:

            /// Random UUID, fixed for the life of the node; lets readers tell a restarted scheduler apart.
            std::string         session;

            /// Schedule revision, raised each time the clock goes back or gait.preset changes.
            uint64_t            revision        = 1;

            /// Time of the previous schedule, s (ROS time); a later time below it raises the revision.
            double              lastPublishTime = 0.0;

            /// Gait period T (gait.period), s.
            double              period;

            /// Configured duty factor beta (gait.duty_factor), used when gait.preset is empty.
            double              dutyFactor;

            /// Configured phase offsets FL FR RL RR (gait.phi), fractions of the period, used when gait.preset is empty.
            std::vector<double> phi;

            /// Time between schedule publications, s: 1 / update_rate, or the deprecated publish_period.
            double              publishPeriod;

            /// The gait in use: the preset, or ( duty factor, phi ).
            GaitParameters      gaitParameters;

            /// Publisher of the gait schedule.
            rclcpp::Publisher<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitSchedulePublisher;

            /// Most gait schedule messages per second (publishers.gait_schedule.fps), Hz; 0 publishes every schedule.
            double gaitScheduleFps             = 0.0;

            /// Node-clock time of the last published schedule, s.
            double lastGaitScheduleMessageTime = -std::numeric_limits<double>::infinity();

            /// Timer that builds and publishes the schedule every publishPeriod, on the node clock.
            rclcpp::TimerBase::SharedPtr                                                            scheduleTimer;

            /// Handle that keeps the gait.preset change callback registered.
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr                       parameterCallback;

            /**
             * Build the gait schedule from the current time and publish it.
             */
            void scheduleTimerCallback();
    };
}
