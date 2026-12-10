# drive_robot_node

[`drive_robot_node.py`](../state_estimation/drive_robot_node.py)

## 1. Set up the node

$$
\text{parameters} \mapsto \mathcal N = \big(\mathcal S = \operatorname{build\_schedule}(\dots),\ t_0 = \varnothing,\ \text{joint state subscription},\ \text{two publishers},\ \text{50 Hz timer}\big)
$$

- Inputs: The ROS parameters `scenario`, `speed` (m/s), `side_length` (m), `stand_time` (s), `speed_scale`, `turn_scale`, `turn_mode`, `turn_rx`, `ramp_time` (s) and `turn_angle_deg` (deg); the timing parameters `publish_period_s` $T_{\mathrm{pub}}$ (s), `discovery_margin_s` $T_{\mathrm{disc}}$ (s), `joint_motion_rad` $\epsilon$ (rad), `first_command_timeout_s` $T_{\mathrm{out}}$ (s) and `command_hold_s` $T_{\mathrm{hold}}$ (s) ([config/drive_robot.yaml](../config/drive_robot.yaml)).
- Outputs: $\mathcal N$, the node: the schedule $\mathcal S$ ([gait_commands](gait_commands.md)), a `sensor_msgs/JointState` subscription (best effort), the `control_input_msgs/Inputs` and `std_msgs/String` segment publishers (reliable) and a timer of period $T_{\mathrm{pub}}$ (0.02 s) on the steady clock.

<!-- CODE state_estimation/drive_robot_node.py DriveRobotNode.__init__ -->

```python
def __init__( self ) -> None:
    """Declare parameters, build the schedule, and create the publishers and timer."""


    # pseudo-code:
    # segments = build_schedule( scenario and its parameters ) ; timing and detection settings from the parameters
    # start time, subscription time and initial joints = none until the controller is ready
    # subscribe to the joint states ; create the control input and segment publishers and the steady-clock command timer


    super().__init__( "drive_robot" )


    scenario        = Scenario( self.declare_parameter( "scenario", str( DEFAULT_SCENARIO ), ParameterDescriptor( description = "Schedule name (stand, straight, square, box, ...)." ) ).value )
    self.__segments = build_schedule( scenario,
                                      speed          = float( self.declare_parameter( "speed", DEFAULT_SPEED, ParameterDescriptor( description = "Commanded forward speed, m/s." ) ).value ),
                                      side_length    = float( self.declare_parameter( "side_length", DEFAULT_SIDE_LENGTH, ParameterDescriptor( description = "Distance per straight segment, m." ) ).value ),
                                      stand_time     = float( self.declare_parameter( "stand_time", DEFAULT_STAND_TIME, ParameterDescriptor( description = "Standing duration, s." ) ).value ),
                                      speed_scale    = float( self.declare_parameter( "speed_scale", DEFAULT_SPEED_SCALE, ParameterDescriptor( description = "Actual / commanded speed." ) ).value ),
                                      turn_scale     = float( self.declare_parameter( "turn_scale", DEFAULT_TURN_SCALE, ParameterDescriptor( description = "Actual / commanded yaw rate." ) ).value ),
                                      turn_mode      = TurnMode( self.declare_parameter( "turn_mode", str( DEFAULT_TURN_MODE ), ParameterDescriptor( description = "arc or in_place." ) ).value ),
                                      turn_rx        = float( self.declare_parameter( "turn_rx", DEFAULT_TURN_RX, ParameterDescriptor( description = "Stick value during turns." ) ).value ),
                                      ramp_time      = float( self.declare_parameter( "ramp_time", DEFAULT_RAMP_TIME, ParameterDescriptor( description = "Turn ramp time, s." ) ).value ),
                                      turn_angle_deg = float( self.declare_parameter( "turn_angle_deg", DEFAULT_TURN_ANGLE_DEG, ParameterDescriptor( description = "Turn angle for turn_test, deg." ) ).value ) )


    publish_period_s               = float( self.declare_parameter( "publish_period_s", PUBLISH_PERIOD_S, ParameterDescriptor( description = "Time between published commands, s (steady clock)." ) ).value )
    self.__discovery_margin_s      = float( self.declare_parameter( "discovery_margin_s", DISCOVERY_MARGIN_S, ParameterDescriptor( description = "Sim time after the controller subscribes before the schedule starts, s." ) ).value )
    self.__joint_motion_rad        = float( self.declare_parameter( "joint_motion_rad", JOINT_MOTION_RAD, ParameterDescriptor( description = "Joint change that confirms the first transition, rad." ) ).value )
    self.__first_command_timeout_s = float( self.declare_parameter( "first_command_timeout_s", FIRST_COMMAND_TIMEOUT_S, ParameterDescriptor( description = "Give up if the legs have not moved this long after the controller subscribed, s." ) ).value )
    self.__command_hold_s          = float( self.declare_parameter( "command_hold_s", COMMAND_HOLD_S, ParameterDescriptor( description = "How long each transition command is sent before it resets to 0, s." ) ).value )


    self.__start_time        = None
    self.__subscribed_time   = None
    self.__initial_joints    = None
    self.__has_joints_moved  = False
    self.__last_segment_name = None
    self.__is_done           = False


    self.__joint_states_subscription = self.create_subscription( JointState, "joint_states", self.joint_states_callback, SENSOR_QOS )
    self.__control_input_publisher   = self.create_publisher( Inputs, "control_input", COMMAND_QOS )
    self.__segment_publisher         = self.create_publisher( String, "drive_robot/segment", COMMAND_QOS )
    self.__command_timer             = self.create_timer( publish_period_s, self.command_timer_callback,
                                                          clock = Clock( clock_type = ClockType.STEADY_TIME ) )


    self.get_logger().info( f"Scenario '{scenario}': {len( self.__segments )} segments, "
                            f"{compute_schedule_duration( self.__segments ):.1f} s sim time" )
```

The timer runs on the steady clock so it fires before `/clock` arrives, while the schedule itself is timed in simulation time.

## 2. Check whether the schedule has finished

$$
\text{done} = \text{schedule sent} \ \vee\ \text{first transition timed out}
$$

- Inputs: The node's done flag.
- Outputs: $\text{done} \in \{\text{true}, \text{false}\}$.

<!-- CODE state_estimation/drive_robot_node.py DriveRobotNode.is_done -->

```python
def is_done( self ) -> bool:
    """
    Determine whether the schedule has finished (or the driver gave up).

    Returns
    -------
    bool
        True once the last segment has been sent or the first transition timed out.
    """


    # pseudo-code:
    # done = is_done


    return self.__is_done
```

[main](#6-create-the-driver-and-spin-it-until-the-schedule-finishes) polls it to exit after the last segment.

## 3. Record the initial joints and detect leg motion

**First message**, or a changed joint count.

$$
\mathbf q_0 \leftarrow \mathbf q
$$

**Later messages.**

$$
\text{moved} \leftarrow \max_j \lvert q_j - q_{0,j}\rvert > \epsilon
$$

- Inputs: $m$, the `sensor_msgs/JointState`; $\mathbf q \in \mathbb R^J$ (rad), its angles in message order; $\epsilon$ (rad), `joint_motion_rad`, 0.05.
- Outputs: $\mathbf q_0$ (rad), the stored initial angles, reset when the joint count changes; the moved flag, set once.

<!-- CODE state_estimation/drive_robot_node.py DriveRobotNode.joint_states_callback -->

```python
def joint_states_callback( self, message : JointState ) -> None:
    """
    Record the initial joint angles and detect the first leg motion.

    Parameters
    ----------
    message : JointState
        Joint angles, rad, in the message's own order.
    """


    # pseudo-code:
    # q = the message's joint angles
    # first message ( or a different joint count ): q_0 = q ; otherwise moved = has_joints_moved( q, q_0, threshold )


    joint_positions = convert_joint_state_message_to_position_array( message )
    if self.__initial_joints is None or len( self.__initial_joints ) != len( joint_positions ):
        self.__initial_joints = joint_positions
    elif has_joints_moved( joint_positions, self.__initial_joints, self.__joint_motion_rad ):
        self.__has_joints_moved = True
```

Leg motion is the only evidence that the controller accepted the first transition, because it does not publish its FSM state.

## 4. Publish the command for the current schedule time

$$
(k,\ c) = \operatorname{get\_command\_at}(\mathcal S,\ t - t_0,\ T_{\mathrm{hold}})
$$

$$
(c,\ l_{x,k},\ l_{y,k},\ r_{x,k}) \mapsto m
$$

- Inputs: $t$ (s), the simulation time; $t_0$ (s), the schedule start, or none; the schedule $\mathcal S$; $T_{\mathrm{hold}}$ (s), `command_hold_s`, 0.3.
- Outputs: $m$, the `control_input_msgs/Inputs` on `/control_input`, and the segment name on `/drive_robot/segment`; one zero input and done after the last segment; nothing before `/clock` arrives.

<!-- CODE state_estimation/drive_robot_node.py DriveRobotNode.command_timer_callback -->

```python
def command_timer_callback( self ) -> None:
    """Publish the command for the current schedule time."""


    # pseudo-code:
    # t = sim time ; return before /clock arrives
    # not started: wait for the controller and the first transition, then start
    # ( segment, command ) = get_command_at( segments, t - t_start, hold )
    # past the end: publish a zero input and finish ; otherwise publish ( command, lx, ly, rx ) and the segment name


    now = self.get_clock().now().nanoseconds * 1e-9
    if now <= 0.0:
        return  # /clock not received yet
    if self.__start_time is None:
        self.__initialize_schedule_when_ready( now )
        return


    segment, command = get_command_at( self.__segments, now - self.__start_time, self.__command_hold_s )
    if segment is None:
        self.__control_input_publisher.publish( convert_sticks_to_inputs_message() )

        self.get_logger().info( "Schedule finished." )

        self.__is_done = True
        return


    self.__control_input_publisher.publish( convert_sticks_to_inputs_message( segment.lx, segment.ly, segment.rx, command ) )
    if segment.name != self.__last_segment_name:
        self.get_logger().info( f"t={now - self.__start_time:6.2f} s: {segment.name}" )

        self.__last_segment_name = segment.name
    self.__segment_publisher.publish( String( data = segment.name ) )
```

Before $t_0$ is set the tick goes to [block 5](#5-wait-for-the-controller-then-start-the-schedule-clock) instead.

## 5. Wait for the controller, then start the schedule clock

$$
\text{waiting} \xrightarrow{\ n_{\mathrm{sub}} > 0,\ t_{\mathrm{sub}} = t\ } \text{discovery} \xrightarrow{\ t - t_{\mathrm{sub}} \ge T_{\mathrm{disc}}\ } \text{first command} \xrightarrow{\ \text{moved},\ t_0 = t\ } \text{running}
$$

$$
\text{first command} \xrightarrow{\ t - t_{\mathrm{sub}} > T_{\mathrm{out}}\ } \text{done}
$$

- Inputs: $t$ (s), the simulation time; $n_{\mathrm{sub}}$, the subscriber count of `/control_input`; the moved flag of [block 3](#3-record-the-initial-joints-and-detect-leg-motion); $T_{\mathrm{disc}}$ (s), `discovery_margin_s`, 2; $T_{\mathrm{out}}$ (s), `first_command_timeout_s`, 60.
- Outputs: Zero inputs during discovery; the first segment's command $c_0$, resent every tick, in the first-command state; $t_0$ (s), the schedule start; or done after the timeout.

<!-- CODE state_estimation/drive_robot_node.py DriveRobotNode.__initialize_schedule_when_ready -->

```python
def __initialize_schedule_when_ready( self, now : float ) -> None:
    """
    Wait for the controller, confirm the first transition, then start the schedule clock.

    Parameters
    ----------
    now : float
        Current sim time, s.
    """


    # pseudo-code:
    # no controller subscribed: return
    # first subscribed tick: t_sub = t ; until t - t_sub >= discovery margin: publish a zero input
    # legs not moving: resend the first transition command ( give up after the timeout )
    # legs moving: t_start = t


    # Messages sent before discovery completes are silently lost, and a
    # lost transition command shifts the whole FSM sequence
    if self.__control_input_publisher.get_subscription_count() == 0:
        return
    if self.__subscribed_time is None:
        self.__subscribed_time = now

        self.get_logger().info( "Controller subscribed to /control_input" )
    if now - self.__subscribed_time < self.__discovery_margin_s:
        self.__control_input_publisher.publish( convert_sticks_to_inputs_message() )
        return


    # The controller ignores input until its robot model is ready, so a
    # short pulse can be missed: keep sending the first transition
    # command until the legs start moving, then start the schedule
    if not self.__has_joints_moved:
        if now - self.__subscribed_time > self.__first_command_timeout_s:
            self.get_logger().error( "Robot never left Passive; giving up." )

            self.__is_done = True
            return
        self.__control_input_publisher.publish( convert_sticks_to_inputs_message( command = self.__segments[ 0 ].command ) )
        return


    self.get_logger().info( "Legs moving: first transition confirmed, starting schedule" )

    self.__start_time = now
```

A single short pulse was lost because the controller ignores inputs until it has built its model from `/robot_description`, which shifted the whole FSM sequence (REPORT.md, Phase 3).

## 6. Create the driver and spin it until the schedule finishes

$$
\text{init} \to \operatorname{spin\_once}(\mathcal N)\ \text{until done} \to \text{destroy},\ \text{shutdown}
$$

- Inputs: The command-line arguments for rclpy.
- Outputs: None; the process exits when the schedule finishes or the first transition times out.

<!-- CODE state_estimation/drive_robot_node.py main -->

```python
def main( args : list[ str ] | None = None ) -> None:
    """
    Create the driver and spin it until the schedule finishes.

    Parameters
    ----------
    args : list[ str ] | None
        Command-line arguments for rclpy; None uses sys.argv.
    """


    # pseudo-code:
    # initialize rclpy ; node = DriveRobotNode()
    # spin once at a time until the schedule is done ; destroy the node


    rclpy.init( args = args )
    node = DriveRobotNode()


    try:
        while rclpy.ok() and not node.is_done():
            rclpy.spin_once( node, timeout_sec = 0.1 )
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

Exiting on its own lets a run script wait for the driver and then start the next step, such as the waypoint follower after `stand_trot`.

## Sources

- legubiao, quadruped_ros2_control (`unitree_guide_controller`, `control_input_msgs`, `go2_description`, Gazebo playground), https://github.com/legubiao/quadruped_ros2_control
- Open Robotics, *Quality of Service settings*, ROS 2 Jazzy documentation, https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- [REPORT.md](../REPORT.md), the development report

## Notes

- The schedule is open loop: `speed_scale` (1.27 measured in simulation) corrects segment durations for the controller's speed overshoot, but distances and turn angles remain nominal (REPORT.md, Phase 3).
