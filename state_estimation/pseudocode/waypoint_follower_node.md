# waypoint_follower_node

[`waypoint_follower_node.py`](../state_estimation/waypoint_follower_node.py)

## 1. Set up the node

$$
\text{parameters} \mapsto \mathcal N = \big(\mathbf w_{1:4},\ \text{FollowerGains},\ k = 0,\ \text{MOVE},\ \text{feedback subscription},\ \text{two publishers},\ \text{50 Hz timer}\big)
$$

- Inputs: The ROS parameters `feedback_topic`, `side_length` $s$ (m), `gain` $k$ (1/s), `max_speed` and `min_speed` (m/s), `tolerance` $d_{\mathrm{tol}}$ (m), `yaw_gain` $k_\psi$ (1/s), `max_yaw_rate` $\omega_{\max}$ (rad/s), `dwell_s` $T_{\mathrm{dwell}}$ (s), `waypoint_timeout_s` $T_{\mathrm{out}}$ (s), `publish_period_s` $T_{\mathrm{pub}}$ (s) and `event_subscriber_wait_s` $T_{\mathrm{wait}}$ (s) ([config/waypoint_follower.yaml](../config/waypoint_follower.yaml)).
- Outputs: $\mathcal N$, the node: the square's corners ([waypoint_follower](waypoint_follower.md)), the gains, a `nav_msgs/Odometry` feedback subscription, the `control_input_msgs/Inputs` and `std_msgs/String` event publishers (all reliable, depth 10) and a timer of period $T_{\mathrm{pub}}$ (0.02 s) on the steady clock.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.__init__ -->

```python
def __init__( self ) -> None:
    """Declare parameters and create the subscription, publishers and timer."""


    # pseudo-code:
    # waypoints = get_square_waypoints( side ) ; gains, dwell, timeout, command period and events wait from the parameters
    # pose and origin = none until feedback arrives ; corner 0, phase MOVE
    # subscribe to the feedback ; create the control input and events publishers and the steady-clock control timer


    super().__init__( "waypoint_follower" )


    self.__feedback_topic     = self.declare_parameter( "feedback_topic", DEFAULT_FEEDBACK_TOPIC, ParameterDescriptor( description = "nav_msgs/Odometry used as feedback." ) ).value
    self.__waypoints          = get_square_waypoints( float( self.declare_parameter( "side_length", DEFAULT_SIDE_LENGTH, ParameterDescriptor( description = "Square side, m." ) ).value ) )
    self.__gains              = FollowerGains( gain         = float( self.declare_parameter( "gain", DEFAULT_GAIN, ParameterDescriptor( description = "Proportional gain, 1/s." ) ).value ),
                                               max_speed    = float( self.declare_parameter( "max_speed", DEFAULT_MAX_SPEED, ParameterDescriptor( description = "Speed limit, m/s." ) ).value ),
                                               min_speed    = float( self.declare_parameter( "min_speed", DEFAULT_MIN_SPEED, ParameterDescriptor( description = "Speed floor, m/s." ) ).value ),
                                               tolerance    = float( self.declare_parameter( "tolerance", DEFAULT_TOLERANCE, ParameterDescriptor( description = "Corner tolerance, m." ) ).value ),
                                               yaw_gain     = float( self.declare_parameter( "yaw_gain", DEFAULT_YAW_GAIN, ParameterDescriptor( description = "Heading-hold gain, 1/s." ) ).value ),
                                               max_yaw_rate = float( self.declare_parameter( "max_yaw_rate", DEFAULT_MAX_YAW_RATE, ParameterDescriptor( description = "Heading-hold limit, rad/s." ) ).value ) )
    self.__dwell_s            = float( self.declare_parameter( "dwell_s", DEFAULT_DWELL_S, ParameterDescriptor( description = "Hold at each corner, s." ) ).value )
    self.__waypoint_timeout_s = float( self.declare_parameter( "waypoint_timeout_s", DEFAULT_WAYPOINT_TIMEOUT_S, ParameterDescriptor( description = "Time limit per corner, s." ) ).value )


    publish_period_s               = float( self.declare_parameter( "publish_period_s", PUBLISH_PERIOD_S, ParameterDescriptor( description = "Time between published commands, s (steady clock)." ) ).value )
    self.__event_subscriber_wait_s = float( self.declare_parameter( "event_subscriber_wait_s", EVENT_SUBSCRIBER_WAIT_S, ParameterDescriptor( description = "Sim time to wait for an events subscriber before fixing the origin, s." ) ).value )


    self.__pose        = None
    self.__origin      = None
    self.__index       = 0
    self.__phase       = FollowerPhase.MOVE
    self.__phase_start = None
    self.__is_done     = False


    self.__feedback_subscription   = self.create_subscription( Odometry, self.__feedback_topic, self.feedback_callback, FEEDBACK_QOS )
    self.__control_input_publisher = self.create_publisher( Inputs, "control_input", COMMAND_QOS )
    self.__events_publisher        = self.create_publisher( String, "waypoint_follower/events", COMMAND_QOS )
    self.__control_timer           = self.create_timer( publish_period_s, self.control_timer_callback,
                                                        clock = Clock( clock_type = ClockType.STEADY_TIME ) )


    self.get_logger().info( f"Waypoint follower: square of {len( self.__waypoints )} corners, feedback {self.__feedback_topic}" )
```

The feedback is the estimator by default and `/ground_truth/odom` for the upper-bound run, so the same follower scores both.

## 2. Check whether every corner has been visited

$$
\text{done} = (k \text{ passed the last corner})
$$

- Inputs: The node's done flag.
- Outputs: $\text{done} \in \{\text{true}, \text{false}\}$.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.is_done -->

```python
def is_done( self ) -> bool:
    """
    Determine whether every corner has been visited.

    Returns
    -------
    bool
        True after the last corner's event.
    """


    # pseudo-code:
    # done = is_done


    return self.__is_done
```

[main](#9-create-the-follower-and-spin-it-until-the-square-is-done) polls it to stop spinning.

## 3. Store the latest feedback pose

$$
m \mapsto (t,\ \mathbf p,\ \psi)
$$

- Inputs: $m$, the feedback `nav_msgs/Odometry`.
- Outputs: $t$ (s), its stamp; $\mathbf p \in \mathbb R^2$ (m), the horizontal position; $\psi$ (rad), the yaw; all in the feedback frame $F$.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.feedback_callback -->

```python
def feedback_callback( self, message : Odometry ) -> None:
    """
    Store the latest planar pose from the feedback source.

    Parameters
    ----------
    message : Odometry
        Feedback odometry; only its stamp, horizontal position and yaw are used.
    """


    # pseudo-code:
    # pose = ( stamp, ( x, y ), yaw ) of the message


    self.__pose = convert_odometry_message_to_planar_pose( message )
```

The conversion is [ros_conversions block 7](ros_conversions.md#7-convert-odometry-to-a-planar-pose); only the latest pose is kept.

## 4. Publish a follower event

$$
(\text{event},\ k,\ t,\ \mathbf p,\ \psi,\ \text{feedback topic},\ \text{fields}) \mapsto \text{JSON}
$$

- Inputs: The `FollowerEvent` (start, reached, dwell_done, timeout, done); $k$, the corner index; the stored pose $(t, \mathbf p, \psi)$; extra fields (distances in m, times in s, waypoints in m).
- Outputs: One `std_msgs/String` on `/waypoint_follower/events` holding the JSON object, and the same line in the log.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.publish_event -->

```python
def publish_event( self, event : FollowerEvent, **fields : object ) -> None:
    """
    Publish one follower event as JSON (and log it).

    Parameters
    ----------
    event : FollowerEvent
        The event.
    **fields : object
        Extra JSON fields (distances in m, times in s, waypoints in m).
    """


    # pseudo-code:
    # payload = { event, corner index, feedback stamp, xy and yaw, feedback topic, fields }
    # publish json( payload ) and log it


    stamp, xy, yaw = self.__pose
    payload        = { "event"          : str( event ),
                       "index"          : self.__index,
                       "stamp"          : stamp,
                       "feedback_xy"    : xy.tolist(),
                       "feedback_yaw"   : yaw,
                       "feedback_topic" : self.__feedback_topic,
                       **fields }


    self.__events_publisher.publish( String( data = json.dumps( payload ) ) )

    self.get_logger().info( json.dumps( payload ) )
```

The evaluation falls back to the logged JSON when the bag recorder missed an event (REPORT.md, Task A).

## 5. Publish stick values with no FSM command

$$
(0,\ l_x,\ l_y,\ r_x) \mapsto m
$$

- Inputs: $l_x$, $l_y$, $r_x \in [-1, 1]$, the stick values, zero by default.
- Outputs: $m$, the `control_input_msgs/Inputs` on `/control_input`, with command 0.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.publish_sticks -->

```python
def publish_sticks( self, lx : float = 0.0, ly : float = 0.0, rx : float = 0.0 ) -> None:
    """
    Publish one control input with the given stick values and no FSM command.

    Parameters
    ----------
    lx : float
        Left stick x (lateral), in [-1, 1].
    ly : float
        Left stick y (forward), in [-1, 1].
    rx : float
        Right stick x (yaw; negative turns left), in [-1, 1].
    """


    # pseudo-code:
    # publish ( command 0, lx, ly, rx )


    self.__control_input_publisher.publish( convert_sticks_to_inputs_message( lx, ly, rx ) )
```

Command 0 leaves the controller in Trotting, where `drive_robot` with `stand_trot` put it.

## 6. Advance the follower and publish the command

$$
{}^{F}\mathbf w_k = \mathbf p_0 + \mathbf R(\psi_0)\,\mathbf w_k
$$

**Control law (MOVE)**, with $\mathbf e = {}^{F}\mathbf w_k - \mathbf p$, $d = \lVert\mathbf e\rVert$, and each stick clipped to $[-1, 1]$.

$$
{}^{B}\mathbf v = \mathbf R(\psi)^\top\operatorname{clip}\big(k\,d,\ v_{\min},\ v_{\max}\big)\,\frac{\mathbf e}{d}
$$

$$
\omega = \operatorname{clip}\big(k_\psi\,\operatorname{wrap}(\psi_0 - \psi),\ -\omega_{\max},\ \omega_{\max}\big)
$$

$$
(l_x,\ l_y,\ r_x) = \Big(-\frac{v_y}{0.3},\ \frac{v_x}{0.4},\ -\frac{\omega}{0.5}\Big)
$$

**Transitions**, with $t_{\mathrm{ph}}$ the start of the current phase; DWELL sends zero sticks.

$$
\text{MOVE} \xrightarrow{\ d < d_{\mathrm{tol}}\ } \text{DWELL}
$$

$$
\text{DWELL} \xrightarrow{\ t - t_{\mathrm{ph}} \ge T_{\mathrm{dwell}}\ } \text{MOVE},\ k \leftarrow k + 1
$$

$$
\text{MOVE} \xrightarrow{\ t - t_{\mathrm{ph}} > T_{\mathrm{out}}\ } \text{MOVE},\ k \leftarrow k + 1
$$

- Inputs: $(t, \mathbf p, \psi)$, the latest feedback pose; $(\mathbf p_0, \psi_0)$, the start pose, or none; $\mathbf w_k$ (m), the current corner in the start frame; the gains and limits of [block 1](#1-set-up-the-node).
- Outputs: $m$, the `control_input_msgs/Inputs` with $(l_x, l_y, r_x)$; the reached, dwell_done and timeout events; nothing until feedback has arrived and the controller has subscribed.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.control_timer_callback -->

```python
def control_timer_callback( self ) -> None:
    """Advance the follower state machine and publish the velocity command."""


    # pseudo-code:
    # wait for feedback and a subscribed controller ; fix the origin first
    # target = corner index in the feedback frame
    # DWELL: zero sticks ; after the dwell, next corner
    # MOVE: ( v_b, d ) = compute_body_velocity_command ; d < tolerance: REACHED, DWELL ; too long: TIMEOUT, next corner
    #       otherwise sticks from v_b and rx from the heading-hold yaw rate


    if self.__pose is None or self.__control_input_publisher.get_subscription_count() == 0 or self.__is_done:
        return
    stamp, xy, yaw = self.__pose
    if self.__origin is None:
        self.__set_origin_when_recorded( stamp, xy, yaw )
        return
    target = compute_waypoint_in_feedback_frame( self.__waypoints[ self.__index ], *self.__origin )


    match self.__phase:
        case FollowerPhase.DWELL:
            self.publish_sticks()
            if self.__dwell_s <= 0.0 or stamp - self.__phase_start >= self.__dwell_s:
                self.publish_event( FollowerEvent.DWELL_DONE, distance = float( np.linalg.norm( target - xy ) ) )
                self.__update_waypoint( stamp )
        case FollowerPhase.MOVE:
            v_body, distance = compute_body_velocity_command( xy, yaw, target, self.__gains )
            if distance < self.__gains.tolerance:
                self.publish_sticks()
                self.publish_event( FollowerEvent.REACHED, distance = distance, elapsed = stamp - self.__phase_start )
                self.__phase, self.__phase_start = FollowerPhase.DWELL, stamp
            elif stamp - self.__phase_start > self.__waypoint_timeout_s:
                self.publish_event( FollowerEvent.TIMEOUT, distance = distance )
                self.__update_waypoint( stamp )
            else:
                rx = compute_rx_from_yaw_rate( compute_yaw_rate_command( yaw, self.__origin[ 1 ], self.__gains ) )
                self.publish_sticks( *compute_sticks_from_body_velocity( v_body ), rx )
```

Phase times come from the feedback stamps, so the dwell and the timeout are in simulation time although the timer runs on the steady clock; the control law is that of [waypoint_follower](waypoint_follower.md) blocks 3 to 7.

## 7. Fix the start frame once the events are recorded

$$
(\mathbf p_0,\ \psi_0) = (\mathbf p,\ \psi)
$$

This happens once $n_{\mathrm{ev}} > 0$ or $t - t_{\mathrm{first}} \ge T_{\mathrm{wait}}$ (`event_subscriber_wait_s`, 5 s), with $n_{\mathrm{ev}}$ the subscriber count of the events topic and $t_{\mathrm{first}}$ the first stamp seen.

- Inputs: $(t, \mathbf p, \psi)$, the feedback stamp (s), position (m) and yaw (rad); $n_{\mathrm{ev}}$.
- Outputs: $(\mathbf p_0, \psi_0)$, the start pose in the feedback frame; $t_{\mathrm{ph}} = t$; the start event with the waypoints.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.__set_origin_when_recorded -->

```python
def __set_origin_when_recorded( self, stamp : float, xy : np.ndarray, yaw : float ) -> None:
    """
    Fix the start frame once a recorder listens to the events (or after a wait).

    Parameters
    ----------
    stamp : float
        Feedback stamp, s (sim time).
    xy : ndarray, shape (2,)
        Feedback position, m, feedback frame.
    yaw : float
        Feedback yaw, rad.
    """


    # pseudo-code:
    # no events subscriber yet and waited less than the limit: return
    # origin = ( xy, yaw ) ; phase start = stamp ; publish START with the waypoints


    # Let the recorder discover the events publisher first, or the
    # start event (which defines the origin) is lost from the bag
    if self.__events_publisher.get_subscription_count() == 0:
        if self.__phase_start is None:
            self.__phase_start = stamp
        if stamp - self.__phase_start < self.__event_subscriber_wait_s:
            return


    self.__origin      = ( xy.copy(), yaw )
    self.__phase_start = stamp
    self.publish_event( FollowerEvent.START, waypoints = self.__waypoints.tolist() )
```

The start event defines the origin for the evaluation, so the follower waits for the recorder to discover the events publisher before sending it.

## 8. Move on to the next corner, or finish

$$
k \leftarrow k + 1
$$

$$
t_{\mathrm{ph}} \leftarrow t
$$

$$
k = 4 \ \Rightarrow\ \text{zero sticks},\ \text{done event},\ \text{done}
$$

- Inputs: $t$ (s), the feedback stamp; $k$, the corner index.
- Outputs: The new index and phase start (phase MOVE); after the last corner a zero input, the done event and the done flag, with $k$ held at the last corner.

<!-- CODE state_estimation/waypoint_follower_node.py WaypointFollowerNode.__update_waypoint -->

```python
def __update_waypoint( self, stamp : float ) -> None:
    """
    Move on to the next corner, or finish after the last one.

    Parameters
    ----------
    stamp : float
        Feedback stamp, s; the start of the new MOVE phase.
    """


    # pseudo-code:
    # index = index + 1 ; phase = MOVE from stamp
    # past the last corner: zero sticks, publish DONE, finish


    self.__index                    += 1
    self.__phase, self.__phase_start = FollowerPhase.MOVE, stamp
    if self.__index >= len( self.__waypoints ):
        self.publish_sticks()
        self.__index = len( self.__waypoints ) - 1
        self.publish_event( FollowerEvent.DONE )
        self.__is_done = True
```

Holding $k$ at the last corner keeps the done event's index valid for the evaluation.

## 9. Create the follower and spin it until the square is done

$$
\text{init} \to \operatorname{spin\_once}(\mathcal N)\ \text{until done} \to 10 \times \text{zero input} \to \text{destroy},\ \text{shutdown}
$$

- Inputs: The command-line arguments for rclpy.
- Outputs: None; the process exits after the square and ten zero inputs.

<!-- CODE state_estimation/waypoint_follower_node.py main -->

```python
def main( args : list[ str ] | None = None ) -> None:
    """
    Create the follower and spin it until the square is done.

    Parameters
    ----------
    args : list[ str ] | None
        Command-line arguments for rclpy; None uses sys.argv.
    """


    # pseudo-code:
    # initialize rclpy ; node = WaypointFollowerNode()
    # spin once at a time until the square is done, then send the final zero commands ; destroy the node


    rclpy.init( args = args )
    node = WaypointFollowerNode()


    try:
        while rclpy.ok() and not node.is_done():
            rclpy.spin_once( node, timeout_sec = 0.1 )
        for _ in range( FINAL_ZERO_COMMANDS ):  # make sure the final zero command goes out
            node.publish_sticks()
            rclpy.spin_once( node, timeout_sec = 0.05 )
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

The repeated zero inputs make sure the last command the controller receives stops the robot.

## Sources

- legubiao, quadruped_ros2_control (`unitree_guide_controller`, `control_input_msgs`, `go2_description`, Gazebo playground), https://github.com/legubiao/quadruped_ros2_control
- Open Robotics, `nav_msgs/msg/Odometry` message definition, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg
- Open Robotics, *Quality of Service settings*, ROS 2 Jazzy documentation, https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- Go2 equation reference, 07_navigation/03_trajectory_follower.md (Trajectory follower)
- [REPORT.md](../REPORT.md), the development report

## Notes

- The node's default `dwell_s` is 2 s, but a zero-velocity hold at a corner made the robot fall in trials, so the waypoint runs use `dwell_s:=0` and a corner is left at the 0.05 m/s floor (REPORT.md, Task A).
