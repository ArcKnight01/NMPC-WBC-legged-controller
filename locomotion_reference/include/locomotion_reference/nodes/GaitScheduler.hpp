#pragma once
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>


namespace locomotion_reference
{

    /**
     * This node is responsible for publishing a schedule of when each foot will touch the ground.
     *
     * Publishes
     *   ~/gait_schedule ( /gait_scheduler/gait_schedule )  traversability_aware_legged_interfaces/GaitSchedule
     *                   the trot's contact masks over one period from now
     */
    class GaitScheduler : public rclcpp::Node
    {
        public:
            /**
             * Load the gait parameters, refuse any gait but the trot, and start the publishing timer.
             *
             * @param options  Node options; a component container passes its own.
             * @throws std::invalid_argument when gait.period <= 0 or the gait is not the trot.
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

            rclcpp::Publisher<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitSchedulePublisher;
            rclcpp::TimerBase::SharedPtr                                                            scheduleTimer;

            /**
             * Build the trot schedule from the current time and publish it.
             */
            void scheduleTimerCallback();
    };
}
