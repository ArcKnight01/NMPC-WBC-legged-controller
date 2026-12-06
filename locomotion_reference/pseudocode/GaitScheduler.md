# GaitScheduler

[`GaitScheduler.hpp`](../include/locomotion_reference/nodes/GaitScheduler.hpp)

![Locomotion Reference: Gait Scheduler](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Gait_Scheduler/locomotion_reference_gait_scheduler.svg)

## 1. Set up the node

$$
\mathcal N = \big(T, \beta, \boldsymbol\delta, \Delta t_{pub},\ \text{publisher},\ \text{timer}\big)
$$

- Inputs: `gait.period` $T$ (s), `gait.duty_factor` $\beta$, `gait.phi` $\boldsymbol\delta$, `publish_period` $\Delta t_{pub}$ (s), `gait_schedule_topic`.
- Outputs: the node with the `~/gait_schedule` publisher and the schedule timer; `std::invalid_argument` when $T \le 0$ or the gait is not the trot.

<!-- CODE src/nodes/GaitScheduler.cpp GaitScheduler::GaitScheduler -->

```cpp
GaitScheduler::GaitScheduler( const rclcpp::NodeOptions & options ) : Node( "gait_scheduler", options )
{


    // pseudo-code:
    // T, beta, phi, publish period, output topic = parameters ( gait.yaml )
    // refuse T <= 0, and any gait that is not the trot ( isTrotGait( beta, phi ) )
    // create the gait schedule publisher and the schedule timer ( every publish period )


    RCLCPP_INFO( get_logger(), "gait_scheduler started" );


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
```

The publisher is reliable with depth 1, since only the latest schedule matters.

## 2. Publish the trot schedule

<a id="scheduletimercallback-pseudocode"></a>

[alg:locomotion-schedule-timer-callback](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#alg:locomotion-schedule-timer-callback) · [`lrg_system` / `schedule`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-scheduletimercallback) · [`locomotion_reference::GaitScheduler::scheduleTimerCallback()`](../src/nodes/GaitScheduler.cpp#L91) · Exact · live gait publisher.


$$
\mathcal S(t) = \operatorname{buildTrotSchedule}(t, T)
$$

- Inputs: $t$ (s), the node clock's time; $T$ (s).
- Outputs: $\mathcal S(t)$ on `~/gait_schedule`, stamped $t$.

<!-- CODE src/nodes/GaitScheduler.cpp GaitScheduler::scheduleTimerCallback -->

```cpp
void GaitScheduler::scheduleTimerCallback()
{


    // pseudo-code:
    // t        = now
    // schedule = buildTrotSchedule( t, T )             the current phase, then every phase boundary in ( t, t + T )
    // publish the schedule stamped t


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


    // Send it
    gaitSchedulePublisher->publish( convertContactScheduleToGaitScheduleMessage( schedule, stamp ) );
}
```

The timer runs on the node clock, so the schedule follows sim time.

## Sources

- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- [gait_scheduler.md](../docs/gait_scheduler.md), the component document with the derivations and hand-checked examples.

## Notes

- 100 Hz publishing keeps the schedule at least as fresh as the foothold planner's 100 Hz planning.
