/**
 * This node is responsible for publishing a schedule of when each foot will touch the ground
 */

#include "locomotion_reference/nodes/GaitScheduler.hpp"

#include <functional>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <stdexcept>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/gait_scheduler/TrotGait.hpp"
#include "locomotion_reference/nodes/MessageConversions.hpp"


namespace locomotion_reference
{

    // Defaults: OCS2's trot, so a missing gait.yaml still gives a sensible gait
    constexpr double          DEFAULT_GAIT_PERIOD           = 0.6;                     // s: one full gait cycle of OCS2's Go2 trot
    constexpr double          DEFAULT_GAIT_DUTY_FACTOR      = 0.5;                     // fraction of the cycle each foot is down; 0.5 is the trot
    const std::vector<double> DEFAULT_GAIT_PHI              = { 0.0, 0.5, 0.5, 0.0 };  // FL FR RL RR phase offsets of the trot
    constexpr double          DEFAULT_PUBLISH_PERIOD        = 0.01;                    // s: 100 Hz, at least as fast as foothold_planner plans
    constexpr char            DEFAULT_GAIT_SCHEDULE_TOPIC[] = "~/gait_schedule";       // resolves to /gait_scheduler/gait_schedule


    GaitScheduler::GaitScheduler( const rclcpp::NodeOptions & options ) : Node( "gait_scheduler", options )
    {


        // pseudo-code:
        // T, beta, phi, publish period, output topic = parameters ( gait.yaml )
        // refuse T <= 0, and any gait that is not the trot ( isTrotGait( beta, phi ) )
        // create the gait schedule publisher and the schedule timer ( every publish period )
        // session = a random UUID, fixed for the life of the node


        session = boost::uuids::to_string( boost::uuids::random_generator()() );


        // Load the relevant parameters from the .yaml file
        rcl_interfaces::msg::ParameterDescriptor descriptor;

        descriptor.description = "Gait period: time of one full gait cycle, s.";
        period = declare_parameter( "gait.period", DEFAULT_GAIT_PERIOD, descriptor );

        descriptor.description = "Fraction of the gait cycle each foot is on the ground; only 0.5 (the trot) is implemented.";
        dutyFactor = declare_parameter( "gait.duty_factor", DEFAULT_GAIT_DUTY_FACTOR, descriptor );

        descriptor.description = "Phase offset of each leg (FL FR RL RR) as a fraction of the period; only [0.0, 0.5, 0.5, 0.0] is implemented.";
        phi = declare_parameter( "gait.phi", DEFAULT_GAIT_PHI, descriptor );

        descriptor.description = "Time between gait schedule publications, s.";
        publishPeriod = declare_parameter( "publish_period", DEFAULT_PUBLISH_PERIOD, descriptor );

        descriptor.description = "Output topic of the gait schedule.";
        const std::string gaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string( DEFAULT_GAIT_SCHEDULE_TOPIC ), descriptor );


        if ( period <= 0.0 )
        {
            throw std::invalid_argument( "gait.period must be > 0" );
        }


        // Only the trot is implemented (diagonal pairs alternating every half period, FL + RR first), so any other
        // duty factor or phase offsets would be silently ignored: refuse them instead
        if ( !isTrotGait( dutyFactor, phi ) )
        {
            throw std::invalid_argument( "Only the trot is implemented: gait.duty_factor must be 0.5 and gait.phi [0.0, 0.5, 0.5, 0.0] (FL FR RL RR)" );
        }


        RCLCPP_INFO( get_logger(), "gait: period %.3f s, duty factor %.2f", period, dutyFactor );


        // Publisher of the Gait Schedule: reliable with depth 1, since every reader only needs the latest schedule
        gaitSchedulePublisher = create_publisher<traversability_aware_legged_interfaces::msg::GaitSchedule>( gaitScheduleTopic, rclcpp::QoS( 1 ).reliable() );


        // Create a timer to periodically publish the gait, on the node clock so it follows sim time
        scheduleTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( publishPeriod ),
                                              std::bind( &GaitScheduler::scheduleTimerCallback, this ) );
    }


    void GaitScheduler::scheduleTimerCallback()
    {


        // Reference: alg:locomotion-schedule-timer-callback
        // Companion: ../../pseudocode/GaitScheduler.md#scheduletimercallback-pseudocode
        // pseudo-code:
        // t        = now
        // schedule = buildTrotSchedule( t, T )             the current phase, then every phase boundary in ( t, t + T )
        // publish the schedule stamped t, with session, revision ( +1 when t < previous t ) and phase ids


        // Get the current time
        const rclcpp::Time stamp = now();
        const double       tNow  = stamp.seconds();

        // Wait for the clock to start
        if ( tNow == 0 )
        {
            return;
        }


        // Figure out which half-period (trot phase) we are in and every later phase boundary inside the window
        const ContactSchedule schedule = buildTrotSchedule( tNow, period );


        // Send it, with its provenance: the session of this node, a revision raised when the clock goes back, and the
        // absolute half-period index of every listed phase (consumers match a touchdown by phase id and time)
        traversability_aware_legged_interfaces::msg::GaitSchedule message = convertContactScheduleToGaitScheduleMessage( schedule, stamp );
        if ( tNow < lastPublishTime )
        {
            ++revision;
        }
        lastPublishTime       = tNow;
        message.gait_session  = session;
        message.gait_revision = revision;
        const auto firstPhase = computeTrotPhaseIndex( tNow, period / 2 );
        for ( size_t k = 0; k < message.contacts.size(); ++k )
        {
            message.phase_ids.push_back( firstPhase + k );
        }
        gaitSchedulePublisher->publish( message );
    }
}


RCLCPP_COMPONENTS_REGISTER_NODE( locomotion_reference::GaitScheduler )
