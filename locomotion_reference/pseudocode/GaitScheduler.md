# GaitScheduler

[`GaitScheduler.hpp`](../include/locomotion_reference/nodes/GaitScheduler.hpp)

![Locomotion Reference: Gait Scheduler](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Gait_Scheduler/locomotion_reference_gait_scheduler.svg)

## 1. Set up the node

$$
\mathcal N = \big(T, \beta, \boldsymbol\delta, \Delta t_{pub},\ \text{publisher},\ \text{timer}\big)
$$

- Inputs: `gait.period` $T$ (s), `gait.duty_factor` $\beta$, `gait.phi` $\boldsymbol\delta$, `publish_period` $\Delta t_{pub}$ (s), `gait_schedule_topic`.
- Outputs: the node with the `~/gait_schedule` publisher and the schedule timer; `std::invalid_argument` when the gait is invalid (`isGaitValid`) or `gait.preset` is unknown; a later `gait.preset` change (stand, walk, trot) is accepted and raises the revision.

<!-- CODE src/nodes/GaitScheduler.cpp GaitScheduler::GaitScheduler -->

```cpp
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


    // Load the relevant parameters from the .yaml file
    rcl_interfaces::msg::ParameterDescriptor descriptor;

    descriptor.description = "Gait period: time of one full gait cycle, s.";
    period = declare_parameter( "gait.period", DEFAULT_GAIT_PERIOD, descriptor );

    descriptor.description = "Fraction of the gait cycle each foot is on the ground, 0 < beta <= 1 (used when gait.preset is empty).";
    dutyFactor = declare_parameter( "gait.duty_factor", DEFAULT_GAIT_DUTY_FACTOR, descriptor );

    descriptor.description = "Phase offset of each leg (FL FR RL RR) as a fraction of the period, in [0, 1) (used when gait.preset is empty).";
    phi = declare_parameter( "gait.phi", DEFAULT_GAIT_PHI, descriptor );

    descriptor.description = "Named gait: stand, walk, trot, pace or bound; empty uses gait.duty_factor and gait.phi. Settable at run time.";
    const std::string preset = declare_parameter( "gait.preset", std::string( DEFAULT_GAIT_PRESET ), descriptor );

    descriptor.description = "Time between gait schedule publications, s.";
    publishPeriod = declare_parameter( "publish_period", DEFAULT_PUBLISH_PERIOD, descriptor );

    descriptor.description = "Output topic of the gait schedule.";
    const std::string gaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string( DEFAULT_GAIT_SCHEDULE_TOPIC ), descriptor );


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
```

The publisher is reliable with depth 1, since only the latest schedule matters.

## 2. Publish the gait schedule

<a id="scheduletimercallback-pseudocode"></a>

[alg:locomotion-schedule-timer-callback](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#alg:locomotion-schedule-timer-callback) · [`lrg_system` / `schedule`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-scheduletimercallback) · [`locomotion_reference::GaitScheduler::scheduleTimerCallback()`](../src/nodes/GaitScheduler.cpp#L126) · Exact · live gait publisher.


$$
\mathcal S(t) = \operatorname{buildGaitSchedule}(t, T, \beta, \boldsymbol\delta)
$$

- Inputs: $t$ (s), the node clock's time; $T$ (s).
- Outputs: $\mathcal S(t)$ on `~/gait_schedule`, stamped $t$.

<!-- CODE src/nodes/GaitScheduler.cpp GaitScheduler::scheduleTimerCallback -->

```cpp
void GaitScheduler::scheduleTimerCallback()
{


    // pseudo-code:
    // t        = now
    // schedule = buildGaitSchedule( t, T, beta, phi )  the current interval, then every touchdown and lift-off in ( t, t + T )
    // publish the schedule stamped t, with session, revision ( +1 when t < previous t ) and phase ids
    //         phase id k = computeGaitPhaseIndex( t, T, computeEventPhases( beta, phi ) ) + k


    // Get the current time
    const rclcpp::Time stamp = now();
    const double       tNow  = stamp.seconds();

    // Wait for the clock to start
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
    gaitSchedulePublisher->publish( message );
}
```

The timer runs on the node clock, so the schedule follows sim time.

## Sources

- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- [gait_scheduler.md](../docs/gait_scheduler.md), the component document with the derivations and hand-checked examples.

## Notes

- 100 Hz publishing keeps the schedule at least as fresh as the foothold planner's 100 Hz planning.
