/**
 * This node is responsible for publishing a schedule of when each foot will touch the ground
 */

#include "locomotion_reference/nodes/GaitScheduler.hpp"

#include <cmath>
#include <limits>
#include <functional>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <stdexcept>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/gait_scheduler/GaitSchedule.hpp"
#include "locomotion_reference/nodes/MessageConversions.hpp"


namespace locomotion_reference
{

    // Defaults: OCS2's trot, so a node started without a parameter file still gives a sensible gait
    /// Default gait period: one full gait cycle of OCS2's Go2 trot, s.
    constexpr double          DEFAULT_GAIT_PERIOD           = 0.6;

    /// Default duty factor: fraction of the cycle each foot is down; 0.5 is the trot.
    constexpr double          DEFAULT_GAIT_DUTY_FACTOR      = 0.5;

    /// Default FL FR RL RR phase offsets: those of the trot, fractions of the period.
    const std::vector<double> DEFAULT_GAIT_PHI              = { 0.0, 0.5, 0.5, 0.0 };

    /// Default time between schedule publications: 100 Hz, at least as fast as foothold_planner plans, s.
    constexpr double          DEFAULT_PUBLISH_PERIOD        = 0.01;

    /// Default output topic; resolves to /gait_scheduler/gait_schedule.
    constexpr char            DEFAULT_GAIT_SCHEDULE_TOPIC[] = "~/gait_schedule";

    /// Default gait preset; empty: the configured duty factor and offsets.
    constexpr char            DEFAULT_GAIT_PRESET[]         = "";


    GaitScheduler::GaitScheduler( const rclcpp::NodeOptions & options ) : Node( "gait_scheduler", options )
    {


        // pseudo-code:
        // T, beta, phi, preset, publish period, output topic = parameters ( gait.yaml )
        // ( beta, phi ) = getGaitPreset( preset ) when the preset is set
        // refuse an invalid gait ( isGaitValid( T, beta, phi ) )
        // accept later changes of gait.preset ( stand, walk, trot ), raising the revision
        // create the gait schedule publisher and the schedule timer ( every publish period )
        // session = a random UUID, fixed for the life of the node


        session = boost::uuids::to_string( boost::uuids::random_generator()() );


        // Gait, rate and topic parameters (core_param.yaml, design_config.yaml); read once, except gait.preset, which
        // the callback below accepts at run time
        rcl_interfaces::msg::ParameterDescriptor descriptor;

        descriptor.description = "Gait period: time of one full gait cycle, s.";
        period = declare_parameter( "gait.period", DEFAULT_GAIT_PERIOD, descriptor );

        descriptor.description = "Fraction of the gait cycle each foot is on the ground, 0 < beta <= 1 (used when gait.preset is empty).";
        dutyFactor = declare_parameter( "gait.duty_factor", DEFAULT_GAIT_DUTY_FACTOR, descriptor );

        descriptor.description = "Phase offset of each leg (FL FR RL RR) as a fraction of the period, in [0, 1) (used when gait.preset is empty).";
        phi = declare_parameter( "gait.phi", DEFAULT_GAIT_PHI, descriptor );

        descriptor.description = "Named gait: stand, walk, trot, pace or bound; empty uses gait.duty_factor and gait.phi. Settable at run time.";
        const std::string preset = declare_parameter( "gait.preset", std::string( DEFAULT_GAIT_PRESET ), descriptor );

        // update_rate (Hz) is the Legubiao quadruped_ros2_control baseline's name; publish_period (s) is read for one release when set
        descriptor.description = "Rate of gait schedule publications, Hz.";
        publishPeriod = 1.0 / declare_parameter( "update_rate", 1.0 / DEFAULT_PUBLISH_PERIOD, descriptor );
        descriptor.description = "Deprecated: time between gait schedule publications, s; use update_rate.";
        const double deprecatedPublishPeriod = declare_parameter( "publish_period", std::numeric_limits<double>::quiet_NaN(), descriptor );
        if ( std::isfinite( deprecatedPublishPeriod ) )
        {
            RCLCPP_WARN( get_logger(), "publish_period is deprecated; use update_rate (Hz)" );
            publishPeriod = deprecatedPublishPeriod;
        }

        // publishers: topic name and rate ( fps, Hz; 0 publishes every schedule ); gait_schedule_topic is read for one release when set
        descriptor.description = "Output topic of the gait schedule.";
        std::string gaitScheduleTopic = declare_parameter( "publishers.gait_schedule.topic_name", std::string( DEFAULT_GAIT_SCHEDULE_TOPIC ), descriptor );
        descriptor.description = "Most gait schedule messages per second, Hz; 0 publishes every schedule.";
        gaitScheduleFps = declare_parameter( "publishers.gait_schedule.fps", 0.0, descriptor );
        descriptor.description = "Deprecated name of publishers.gait_schedule.topic_name.";
        const std::string deprecatedGaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string(), descriptor );
        if ( !deprecatedGaitScheduleTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "gait_schedule_topic is deprecated; use publishers.gait_schedule.topic_name" );
            gaitScheduleTopic = deprecatedGaitScheduleTopic;
        }
        if ( !( std::isfinite( gaitScheduleFps ) && gaitScheduleFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.gait_schedule.fps must be finite and nonnegative" );
        }


        // The gait: a named preset, or the configured duty factor and offsets (getGaitPreset throws on an unknown name)
        gaitParameters = preset.empty() ? GaitParameters{ dutyFactor, phi } : getGaitPreset( preset );

        if ( !isGaitValid( period, gaitParameters ) )
        {
            throw std::invalid_argument( "Invalid gait: need gait.period > 0, 0 < gait.duty_factor <= 1 and four gait.phi in [0, 1) (FL FR RL RR)" );
        }


        RCLCPP_INFO( get_logger(), "gait: %s, period %.3f s, duty factor %.2f", preset.empty() ? "configured" : preset.c_str(), period,
                     gaitParameters.dutyFactor );


        // Switching the gait at run time (ros2 param set /gait_scheduler gait.preset walk): the phase ids of the new
        // gait count a different grid, so the revision is raised and every reader starts afresh
        parameterCallback = add_on_set_parameters_callback( [ this ]( const std::vector<rclcpp::Parameter> & parameters )
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            for ( const rclcpp::Parameter & parameter : parameters )
            {
                if ( parameter.get_name() != "gait.preset" )
                {
                    continue;
                }
                try
                {
                    const std::string name = parameter.as_string();
                    gaitParameters         = name.empty() ? GaitParameters{ dutyFactor, phi } : getGaitPreset( name );
                    ++revision;
                    RCLCPP_INFO( get_logger(), "gait: switched to %s (revision %lu)", name.empty() ? "configured" : name.c_str(),
                                 static_cast<unsigned long>( revision ) );
                }
                catch ( const std::exception & error )
                {
                    result.successful = false;
                    result.reason     = error.what();
                }
            }


            return result;
        } );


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
        // schedule = buildGaitSchedule( t, T, beta, phi )  the current interval, then every touchdown and lift-off in ( t, t + T )
        // publish the schedule stamped t, with session, revision ( +1 when t < previous t ) and phase ids
        //         phase id k = computeGaitPhaseIndex( t, T, computeEventPhases( beta, phi ) ) + k


        const rclcpp::Time stamp = now();
        const double       tNow  = stamp.seconds();

        // Time zero: the simulation clock has not started yet (use_sim_time before the first /clock message)
        if ( tNow == 0 )
        {
            return;
        }


        // Figure out which gait interval we are in and every later touchdown or lift-off inside the window
        const ContactSchedule schedule = buildGaitSchedule( tNow, period, gaitParameters );


        // Send it, with its provenance: the session of this node, a revision raised when the clock goes back, and the
        // absolute index of every listed gait interval (consumers match a touchdown by phase id and time)
        traversability_aware_legged_interfaces::msg::GaitSchedule message = convertContactScheduleToGaitScheduleMessage( schedule, stamp );
        if ( tNow < lastPublishTime )
        {
            ++revision;
        }
        lastPublishTime       = tNow;
        message.gait_session  = session;
        message.gait_revision = revision;
        const auto firstPhase = computeGaitPhaseIndex( tNow, period, computeEventPhases( gaitParameters ) );
        for ( size_t k = 0; k < message.contacts.size(); ++k )
        {
            message.phase_ids.push_back( firstPhase + k );
        }

        // fps > 0: skip a schedule within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double clockTime = get_clock()->now().seconds();
        if ( gaitScheduleFps > 0.0 && clockTime >= lastGaitScheduleMessageTime && clockTime - lastGaitScheduleMessageTime < 1.0 / gaitScheduleFps )
        {
            return;
        }
        lastGaitScheduleMessageTime = clockTime;
        gaitSchedulePublisher->publish( message );
    }
}


RCLCPP_COMPONENTS_REGISTER_NODE( locomotion_reference::GaitScheduler )
