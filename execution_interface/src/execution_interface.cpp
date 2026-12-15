/**
 * Forward the whole-body controller's joint torques to the effort controller (/effort_controller/commands), which
 * applies them in Gazebo or on the robot.
 *
 * It is the last node before the motors, so it
 *   - forwards only well-formed commands: 12 finite torques and joint rates (the effort controller's joint order)
 *   - sends zero torques once if the WBC stops for longer than command_timeout, instead of letting the effort
 *     controller hold the last torque forever (zero torque with damping leaves the joints damped limp, the safe failure)
 *
 * The Go2 hardware (gz_quadruped_hardware, and the Unitree SDK hardware) applies, per joint,
 *     tau = tau_cmd + kp ( q_cmd - q ) + kd ( qdot_cmd - qdot )
 * so with each torque it also sends kp = 0, kd = default_kd and qdot_cmd = the WBC's planned joint rate
 * (from the same ctrl_msgs/joint_effort_command sample) to the kp, kd and velocity forward command controllers.
 * This is the joint damping of the Legubiao quadruped_ros2_control baseline's StateOCS2 (kp 0, kd default_kd,
 * vel_des). Sending kp = 0 also clears the stand gains a previous controller left in the hardware (they otherwise keep
 * pulling the legs to the stand pose). default_kd 0 is torque only. On the watchdog, the torque and qdot_cmd are zeroed
 * and kd stays (damped limp).
 */

#include <rclcpp/rclcpp.hpp>
#include <traversability_aware_legged_interfaces/msg/joint_effort_command.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

/**
 * Implements the last relay between the whole-body controller and the ros2_control command interfaces.
 *
 * Owns one subscription (WBC torque and planned joint-rate samples), four publishers (effort, velocity, kp, kd forward
 * command controllers) and a 20 ms watchdog timer. All callbacks run on the single-threaded executor of main(), so
 * jointDamping, lastCommandTime and isZeroed are never accessed concurrently. Invariant: at most one zero-torque
 * command is sent per WBC silence; isZeroed is cleared only by a forwarded command.
 *
 * @see ../pseudocode/execution_interface.md
 * @see ../docs/README.md
 */
class ExecutionInterface : public rclcpp::Node
{
public:

    /**
     * Declare the parameters and create the publishers, the subscriptions and the watchdog timer.
     */
    ExecutionInterface()
    : Node( "execution_interface" )
    {


        // pseudo-code:
        // command_timeout, joint_damping ( kd >= 0, finite )
        // publishers: effort, velocity, kp and kd forward command controllers
        // subscriptions: WBC torque, WBC planned joint rates ; watchdog every 20 ms on watchdog_clock ( steady | ros )


        RCLCPP_INFO( get_logger(), "execution_interface started" );

        // Every parameter is read once at startup ( read_only ), except default_kd ( tuning_config.yaml ), which can be
        // set live: the callback below range-checks it and the next forwarded command carries it
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;

        // How long the WBC may be silent before the torques are zeroed (s)
        commandTimeout = declare_parameter( "command_timeout", 0.1, descriptor );
        if ( !std::isfinite( commandTimeout ) || commandTimeout <= 0.0 )
        {
            throw std::invalid_argument( "command_timeout must be finite and positive" );
        }

        // Joint damping kd of the hardware PD law, N m s/rad; 0 = torque only (kp is always sent as 0)
        rcl_interfaces::msg::ParameterDescriptor tuningDescriptor;
        tuningDescriptor.description = "Joint damping kd sent with every torque, N m s/rad; live-tunable (>= 0, finite).";
        jointDamping   = declare_parameter( "default_kd", 0.0, tuningDescriptor );

        // default_kd is the Legubiao quadruped_ros2_control baseline's name; the deprecated joint_damping, when set,
        // overrides it for one release
        const double deprecatedJointDamping = declare_parameter( "joint_damping", std::numeric_limits<double>::quiet_NaN(), descriptor );
        if ( std::isfinite( deprecatedJointDamping ) )
        {
            RCLCPP_WARN( get_logger(), "joint_damping is deprecated; use default_kd" );
            jointDamping = deprecatedJointDamping;
        }
        if ( !std::isfinite( jointDamping ) || jointDamping < 0.0 )
        {
            throw std::invalid_argument( "default_kd must be finite and non-negative" );
        }

        // Clock of the watchdog: steady (real elapsed time) or ros (the node clock: simulated time with use_sim_time,
        // which stops when the simulation stalls, so a stall the robot cannot feel does not zero the torques)
        const std::string clockName = declare_parameter( "watchdog_clock", std::string( "steady" ), descriptor );
        if ( clockName != "steady" && clockName != "ros" )
        {
            throw std::invalid_argument( "watchdog_clock must be steady or ros" );
        }
        watchdogClock   = ( clockName == "ros" ) ? get_clock() : std::make_shared<rclcpp::Clock>( RCL_STEADY_TIME );
        lastCommandTime = watchdogClock->now();

        // // Joint State Subscriber
        // jointSubscriber = create_subscription<sensor_msgs::msg::JointState>( "/joint_states", rclcpp::QoS( 10 ).reliable(),
        //   [this](const sensor_msgs::msg::JointState::SharedPtr msg ){
        //     jointCallback(msg);
        //   }
        // );

        // Topic names ( publishers.<name>.topic_name, subscribers.<name>.topic_name; defaults: the names used before ), read
        // once at start. The publishers carry hardware commands sent with every WBC command, so they have no fps
        descriptor.description = "Topic of the effort_command publisher.";
        const std::string effortCommandTopicName = declare_parameter( "publishers.effort_command.topic_name", std::string( "/effort_controller/commands" ), descriptor );
        descriptor.description = "Topic of the velocity_command publisher.";
        const std::string velocityCommandTopicName = declare_parameter( "publishers.velocity_command.topic_name", std::string( "/velocity_controller/commands" ), descriptor );
        descriptor.description = "Topic of the kp_command publisher.";
        const std::string kpCommandTopicName = declare_parameter( "publishers.kp_command.topic_name", std::string( "/kp_controller/commands" ), descriptor );
        descriptor.description = "Topic of the kd_command publisher.";
        const std::string kdCommandTopicName = declare_parameter( "publishers.kd_command.topic_name", std::string( "/kd_controller/commands" ), descriptor );
        descriptor.description = "Topic of the joint_effort_command subscriber.";
        const std::string jointEffortCommandTopicName = declare_parameter( "subscribers.joint_effort_command.topic_name", std::string( "ctrl_msgs/joint_effort_command" ), descriptor );

        // Publisher of Torques to Robot
        torquePublisher   = create_publisher<std_msgs::msg::Float64MultiArray>( effortCommandTopicName, 10 );

        // Publishers of the hardware PD terms (forward command controllers on the velocity, kp and kd interfaces)
        velocityPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( velocityCommandTopicName, 10 );
        kpPublisher       = create_publisher<std_msgs::msg::Float64MultiArray>( kpCommandTopicName, 10 );
        kdPublisher       = create_publisher<std_msgs::msg::Float64MultiArray>( kdCommandTopicName, 10 );

        // Subscription to the WBC samples (QoS depth 1, best effort: only the newest sample is kept and a lost one is not resent)
        wbcSubscriber = create_subscription<traversability_aware_legged_interfaces::msg::JointEffortCommand>(
            jointEffortCommandTopicName, rclcpp::QoS( 1 ).best_effort(),
            [ this ]( const traversability_aware_legged_interfaces::msg::JointEffortCommand::SharedPtr msg ) { onWBCCommand( msg ); } );

        // Watchdog every 20 ms, on the same clock it measures the silence with
        watchdogTimer = ( clockName == "ros" ) ? rclcpp::create_timer( this, get_clock(), rclcpp::Duration( std::chrono::milliseconds( 20 ) ), [ this ]() { onWatchdog(); } ) :
                        create_wall_timer( std::chrono::milliseconds( 20 ), [ this ]() { onWatchdog(); } );


        // Live tuning of default_kd: the single-threaded executor runs this between commands
        tuningCallbackHandle = add_on_set_parameters_callback( [ this ]( const std::vector<rclcpp::Parameter> & parameters ){
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for ( const rclcpp::Parameter & parameter : parameters )
            {
                if ( parameter.get_name() != "default_kd" ) continue;
                if ( !( std::isfinite( parameter.as_double() ) && parameter.as_double() >= 0.0 ) )
                {
                    result.successful = false;
                    result.reason     = "default_kd must be nonnegative and finite";
                    return result;
                }
                jointDamping = parameter.as_double();
                RCLCPP_INFO( get_logger(), "tuning: default_kd = %g from the next command", jointDamping );
            }
            return result;
        } );
    }

private:

    /// Number of actuated joints, the length of every forwarded command, in the effort controller's joint order.
    static constexpr std::size_t NUM_JOINTS = 12;

    /// WBC silence after which the watchdog sends zero torques once ( command_timeout ), s.
    double              commandTimeout;

    /// Joint damping kd sent with every torque ( default_kd, live-tunable ), N m s/rad.
    double              jointDamping;

    /// Keeps the default_kd range-check callback registered for the node's lifetime.
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr tuningCallbackHandle;

    /// Clock on which the watchdog measures WBC silence.
    rclcpp::Clock::SharedPtr watchdogClock;    // steady, or the node clock ( watchdog_clock )

    /// Time of the last forwarded WBC command, on watchdogClock.
    rclcpp::Time        lastCommandTime;

    /// Whether no WBC torque is being held (nothing forwarded yet, or zero torques already sent), so the watchdog stays silent.
    bool                isZeroed = true;     // nothing has been forwarded yet

    /// Subscription to the WBC torque and planned joint-rate samples ( subscribers.joint_effort_command.topic_name ).
    rclcpp::Subscription<traversability_aware_legged_interfaces::msg::JointEffortCommand>::SharedPtr wbcSubscriber;

    /// Publisher of the joint torques tau_cmd, N m, to the effort controller.
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr    torquePublisher;

    /// Publisher of the joint velocity targets qdot_cmd, rad/s, to the velocity forward command controller.
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr    velocityPublisher;

    /// Publisher of the hardware stiffness kp ( always 0 ) to the kp forward command controller.
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr    kpPublisher;

    /// Publisher of the hardware damping kd, N m s/rad, to the kd forward command controller.
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr    kdPublisher;

    /// Timer that runs the watchdog every 20 ms on the watchdog clock.
    rclcpp::TimerBase::SharedPtr                                      watchdogTimer;

    /**
     * Wrap values in a Float64MultiArray message.
     *
     * @param values  Message data, one value per joint in the controller's joint order.
     * @return        The message.
     */
    static std_msgs::msg::Float64MultiArray makeArray( const std::vector<double> & values )
    {


        // pseudo-code:
        // message.data = values


        std_msgs::msg::Float64MultiArray message;
        message.data = values;


        return message;
    }

    /**
     * Publish the hardware PD terms that go with one torque command.
     *
     * Publishes velocities on velocityPublisher, NUM_JOINTS zeros on kpPublisher and NUM_JOINTS copies of
     * jointDamping (default_kd) on kdPublisher (topics from publishers.<velocity|kp|kd>_command.topic_name).
     *
     * @param velocities  Joint velocity targets qdot_cmd, rad/s, 12 values in the controller's joint order.
     */
    void publishJointGains( const std::vector<double> & velocities )
    {


        // Reference: contract:execution-effort-relay
        // Companion: ../pseudocode/execution_interface.md#publishjointgains-pseudocode
        // pseudo-code:
        // kp = 0 always; kd = joint_damping; qdot_cmd = the planned joint rates (zeros without a reference)


        velocityPublisher->publish( makeArray( velocities ) );
        kpPublisher->publish( makeArray( std::vector<double>( NUM_JOINTS, 0.0 ) ) );
        kdPublisher->publish( makeArray( std::vector<double>( NUM_JOINTS, jointDamping ) ) );
    }

    /**
     * Forward torque and damping reference from the same admitted WBC sample.
     *
     * Ignores the whole command (throttled warning, nothing published, watchdog not refreshed) when any of the
     * NUM_JOINTS torques or joint-rate references is nonfinite. Otherwise calls publishJointGains( joint_rate_reference ),
     * publishes torque on torquePublisher, sets lastCommandTime to the watchdog clock now and clears isZeroed.
     *
     * @param msg  One WBC sample from the joint_effort_command subscriber: torque, N m, and joint_rate_reference,
     *             rad/s, 12 values each in the configured joint order.
     */
    void onWBCCommand( const traversability_aware_legged_interfaces::msg::JointEffortCommand::SharedPtr msg )
    {
        for ( std::size_t joint = 0; joint < NUM_JOINTS; ++joint )
        {
            if ( !std::isfinite( msg->torque[ joint ] ) || !std::isfinite( msg->joint_rate_reference[ joint ] ) )
            {
                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Nonfinite WBC command ignored" );
                return;
            }
        }

        publishJointGains( std::vector<double>( msg->joint_rate_reference.begin(), msg->joint_rate_reference.end() ) );
        torquePublisher->publish( makeArray( std::vector<double>( msg->torque.begin(), msg->torque.end() ) ) );
        lastCommandTime = watchdogClock->now();
        isZeroed        = false;
    }

    /**
     * Return whether the WBC has been silent for longer than the timeout.
     *
     * @param now              Time now, on the watchdog clock.
     * @param lastCommandTime  Time of the last forwarded command, on the same clock.
     * @param commandTimeout   s, command_timeout.
     * @return                 now - lastCommandTime > commandTimeout.
     *                         Also true when now < lastCommandTime (clock rewind).
     */
    static bool isCommandTimedOut( const rclcpp::Time & now, const rclcpp::Time & lastCommandTime, double commandTimeout )
    {


        // Reference: contract:execution-watchdog
        // Companion: ../pseudocode/execution_interface.md#iscommandtimedout-pseudocode
        // pseudo-code:
        // return now - lastCommandTime > commandTimeout        (both stamps from the same clock: steady or the node clock)


        return now < lastCommandTime || ( now - lastCommandTime ).seconds() > commandTimeout;
    }

    /**
     * Zero the torques once when the WBC has been silent for longer than command_timeout.
     *
     * Returns without publishing when isZeroed is already set or isCommandTimedOut( watchdog clock now,
     * lastCommandTime, commandTimeout ) is false. Otherwise calls publishJointGains with NUM_JOINTS zero rates,
     * publishes NUM_JOINTS zero torques on torquePublisher, sets isZeroed and logs a warning.
     */
    void onWatchdog()
    {


        // Reference: contract:execution-watchdog
        // Companion: ../pseudocode/execution_interface.md#onwatchdog-pseudocode
        // pseudo-code:
        // WBC silent too long: send zero torques once, so the effort controller does not hold the last command
        // qdot_cmd = 0, kp = 0, kd = joint_damping ( damped limp )


        if ( isZeroed || !isCommandTimedOut( watchdogClock->now(), lastCommandTime, commandTimeout ) )
        {
            return;
        }


        std_msgs::msg::Float64MultiArray zeroMsg;
        zeroMsg.data.assign( NUM_JOINTS, 0.0 );
        publishJointGains( std::vector<double>( NUM_JOINTS, 0.0 ) );
        torquePublisher->publish( zeroMsg );
        isZeroed = true;

        RCLCPP_WARN( get_logger(), "No WBC command for %.3f s (command_timeout): sent zero torques", commandTimeout );
    }
};


int main( int argc, char ** argv )
{


    // pseudo-code:
    // initialize ROS ; spin the node until shutdown ; shut down


    rclcpp::init( argc, argv );
    rclcpp::spin( std::make_shared<ExecutionInterface>() );   // Block until Ctrl+C
    rclcpp::shutdown();


    return 0;
}
