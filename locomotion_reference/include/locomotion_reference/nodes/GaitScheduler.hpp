#pragma once
#include <limits>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include "locomotion_reference/gait_scheduler/GaitSchedule.hpp"


namespace locomotion_reference
{

    /**
     * This node is responsible for publishing a schedule of when each foot will touch the ground.
     *
     * Publishes
     *   ~/gait_schedule ( /gait_scheduler/gait_schedule )  traversability_aware_legged_interfaces/GaitSchedule
     *                   the gait's contact masks over one period from now ( stand, walk, trot or configured )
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
            std::string         session;                  // random UUID, fixed for the life of the node
            uint64_t            revision        = 1;      // raised each time the clock goes back
            double              lastPublishTime = 0.0;    // s
            double              period;
            double              dutyFactor;
            std::vector<double> phi;
            double              publishPeriod;
            GaitParameters      gaitParameters;           // the gait in use: the preset, or ( duty factor, phi )

            rclcpp::Publisher<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitSchedulePublisher;
            double gaitScheduleFps             = 0.0;                                         // publishers.gait_schedule.fps, Hz; 0: every schedule
            double lastGaitScheduleMessageTime = -std::numeric_limits<double>::infinity();   // node clock, s
            rclcpp::TimerBase::SharedPtr                                                            scheduleTimer;
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr                       parameterCallback;

            /**
             * Build the gait schedule from the current time and publish it.
             */
            void scheduleTimerCallback();
    };
}
