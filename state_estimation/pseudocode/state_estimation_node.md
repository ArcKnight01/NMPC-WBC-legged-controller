# state_estimation_node

[`state_estimation_node.py`](../state_estimation/state_estimation_node.py)

![State Estimation](../../docs/diagrams/components/State_Estimation/state_estimation.svg)

## 1. Set up the node

$$
\text{parameters},\ \text{URDF} \mapsto \mathcal N = \big(\text{leg kinematics},\ \hat{\mathbf x} = \varnothing,\ \text{six subscriptions},\ \text{odometry publisher},\ \text{TF broadcaster}\big)
$$

- Inputs: The ROS parameters: topics; `odom_frame`, `base_frame`; $f_{\mathrm{th}}$ (N), `foot_force_threshold`; $\tau$ (s), `foot_force_timeout`; `assume_stance_without_force`; $N_{\mathrm{dec}}$, `imu_decimation`; `publish_tf`; `twist_frame`; $r$ (m), `rolling_foot_radius`; $T_{\mathrm{hold}}$ (s), `no_contact_hold_time`; `sensor_qos_depth`; `orientation_source`; $\Delta t_{\max}$ (s), `max_dt`; `odometry_qos_depth`; $g$ (m/s²), `gravity`; `noise.*` (`EkfNoise`); and the Go2 URDF at `urdf_path`.
- Outputs: $\mathcal N$, the node: the Pinocchio leg kinematics model, an empty state, subscriptions to `sensor_msgs/Imu`, `sensor_msgs/JointState` and four `geometry_msgs/WrenchStamped` (FL, FR, RL, RR), the `nav_msgs/Odometry` publisher (reliable, depth `odometry_qos_depth`) and, with `publish_tf`, a TF broadcaster; `RuntimeError` when `foot_force_topics` does not list four topics or `urdf_path` is empty.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.__init__ -->

```python
def __init__( self ) -> None:
    """Declare parameters, load the kinematics, and create subscriptions and publishers."""


    # pseudo-code:
    # read the topics, frames, contact policy, output options, time-gap limit, gravity and EKF noise from the parameters
    # kinematics = load_leg_kinematics_model( urdf_path )
    # state = none until the first IMU sample ; subscribe to the IMU, joint states and four foot forces ; create the publisher


    super().__init__( "state_estimation" )


    urdf_path    = self.declare_parameter( "urdf_path", DEFAULT_URDF_PATH, ParameterDescriptor( description = "Path to the Go2 URDF." ) ).value
    imu_topic    = self.declare_parameter( "imu_topic", DEFAULT_IMU_TOPIC, ParameterDescriptor( description = "sensor_msgs/Imu topic." ) ).value
    joint_topic  = self.declare_parameter( "joint_states_topic", DEFAULT_JOINT_STATES_TOPIC, ParameterDescriptor( description = "sensor_msgs/JointState topic." ) ).value
    force_topics = list( self.declare_parameter( "foot_force_topics", DEFAULT_FOOT_FORCE_TOPICS,
                                                 ParameterDescriptor( description = "WrenchStamped topics, order FL, FR, RL, RR." ) ).value )
    output_topic = self.declare_parameter( "output_topic", DEFAULT_OUTPUT_TOPIC, ParameterDescriptor( description = "nav_msgs/Odometry output topic." ) ).value
    self.__odom_frame                  = self.declare_parameter( "odom_frame", DEFAULT_ODOM_FRAME, ParameterDescriptor( description = "Odometry frame id." ) ).value
    self.__base_frame                  = self.declare_parameter( "base_frame", DEFAULT_BASE_FRAME, ParameterDescriptor( description = "Base frame id." ) ).value
    self.__foot_force_threshold        = float( self.declare_parameter( "foot_force_threshold", DEFAULT_FOOT_FORCE_THRESHOLD,
                                                                        ParameterDescriptor( description = "Stance when |force| exceeds this, N." ) ).value )
    self.__foot_force_release_threshold = float( self.declare_parameter( "foot_force_release_threshold", -1.0 ).value )
    if ( not np.isfinite( self.__foot_force_threshold ) or self.__foot_force_threshold <= 0.0
         or not ( self.__foot_force_release_threshold == -1.0
                  or 0.0 < self.__foot_force_release_threshold < self.__foot_force_threshold ) ):
        raise ValueError( "Require a positive foot force threshold and a release threshold below it, or -1 to disable hysteresis" )
    self.__foot_force_timeout          = float( self.declare_parameter( "foot_force_timeout", DEFAULT_FOOT_FORCE_TIMEOUT,
                                                                        ParameterDescriptor( description = "Older force readings count as missing, s." ) ).value )
    self.__assume_stance_without_force = self.declare_parameter( "assume_stance_without_force", DEFAULT_ASSUME_STANCE_WITHOUT_FORCE,
                                                                 ParameterDescriptor( description = "Without forces: true = all feet in stance, false = skip samples." ) ).value
    self.__imu_decimation              = max( 1, int( self.declare_parameter( "imu_decimation", DEFAULT_IMU_DECIMATION,
                                                                              ParameterDescriptor( description = "Process every Nth IMU message." ) ).value ) )
    self.__publish_tf                  = bool( self.declare_parameter( "publish_tf", DEFAULT_PUBLISH_TF,
                                                                       ParameterDescriptor( description = "Broadcast odom_frame -> base_frame." ) ).value )
    self.__twist_frame                 = TwistFrame( self.declare_parameter( "twist_frame", str( DEFAULT_TWIST_FRAME ),
                                                                             ParameterDescriptor( description = "Twist frame: base (REP 105) or world." ) ).value )
    self.__rolling_foot_radius         = float( self.declare_parameter( "rolling_foot_radius", DEFAULT_ROLLING_FOOT_RADIUS,
                                                                        ParameterDescriptor( description = "Foot sphere radius for the rolling-foot term, m; 0 turns it off." ) ).value )
    self.__no_contact_hold_time        = float( self.declare_parameter( "no_contact_hold_time", DEFAULT_NO_CONTACT_HOLD_TIME,
                                                                        ParameterDescriptor( description = "With no stance foot for longer than this, s, reinitialize from IMU and kinematics every sample; 0 turns it off." ) ).value )
    sensor_qos_depth                   = int( self.declare_parameter( "sensor_qos_depth", DEFAULT_SENSOR_QOS_DEPTH,
                                                                      ParameterDescriptor( description = "Queue depth of the sensor subscriptions; smaller drops stale samples instead of queueing them (lower latency, fewer samples)." ) ).value )
    self.__orientation_source          = OrientationSource( self.declare_parameter( "orientation_source", str( DEFAULT_ORIENTATION_SOURCE ),
                                                                                    ParameterDescriptor( description = "filter, imu_tilt (IMU roll and pitch as a measurement) or imu_full (full IMU orientation as a measurement)." ) ).value )
    self.__max_dt                      = float( self.declare_parameter( "max_dt", MAX_DT,
                                                                        ParameterDescriptor( description = "Largest IMU time step propagated, s; a larger gap resets the time reference and skips the sample." ) ).value )
    odometry_qos_depth                 = int( self.declare_parameter( "odometry_qos_depth", DEFAULT_ODOMETRY_QOS_DEPTH,
                                                                      ParameterDescriptor( description = "Queue depth of the odometry publisher." ) ).value )
    self.__measured_contact_period     = float( self.declare_parameter( "measured_contact_period", DEFAULT_MEASURED_CONTACT_PERIOD,
                                                                        ParameterDescriptor( description = "Smallest time between a foot's measured-contact messages while its flag and touchdown do not change, s; 0 publishes every force sample." ) ).value )
    self.__is_foot_height_measured     = bool( self.declare_parameter( "foot_height_measurement", False,
                                                                        ParameterDescriptor( description = "Measure stance feet at the start plane's height (flat ground; legubiao's KF feet_heights), noise noise.foot_height_noise." ) ).value )
    decimation_mode                    = self.declare_parameter( "imu_decimation_mode", DEFAULT_IMU_DECIMATION_MODE,
                                                                 ParameterDescriptor( description = "count (every Nth received IMU message) or stamp (samples imu_decimation IMU periods apart by stamp)." ) ).value
    self.__imu_period                  = float( self.declare_parameter( "imu_period", DEFAULT_IMU_PERIOD,
                                                                        ParameterDescriptor( description = "Nominal IMU period for imu_decimation_mode stamp, s." ) ).value )
    joint_matching                     = self.declare_parameter( "joint_state_matching", DEFAULT_JOINT_STATE_MATCHING,
                                                                 ParameterDescriptor( description = "latest (newest received joint state) or at_or_before (newest at or before the IMU stamp)." ) ).value
    if decimation_mode not in ( "count", "stamp" ) or joint_matching not in ( "latest", "at_or_before" ):
        raise ValueError( "imu_decimation_mode must be count or stamp, joint_state_matching latest or at_or_before" )
    self.__is_stamp_decimated          = decimation_mode == "stamp"
    self.__is_joint_state_matched      = joint_matching == "at_or_before"
    executor                           = self.declare_parameter( "executor", DEFAULT_EXECUTOR,
                                                                 ParameterDescriptor( description = "single_threaded (bounded memory; samples the node cannot serve are dropped by DDS) or events (rclpy EventsExecutor; its event queue grows without bound while the node is CPU-bound)." ) ).value
    if executor not in ( "single_threaded", "events" ):
        raise ValueError( "executor must be single_threaded or events" )
    self.__gravity                     = float( self.declare_parameter( "gravity", DEFAULT_GRAVITY,
                                                                        ParameterDescriptor( description = "Gravity magnitude used in the IMU prediction, m/s^2." ) ).value )
    imu_propagation                    = self.declare_parameter( "imu_propagation", DEFAULT_IMU_PROPAGATION,
                                                                 ParameterDescriptor( description = "every_sample (every received IMU sample propagates; imu_decimation sets only the correction rate) or at_tick (one propagation per correction tick)." ) ).value
    kinematic_update                   = self.declare_parameter( "kinematic_update", DEFAULT_KINEMATIC_UPDATE,
                                                                 ParameterDescriptor( description = "all (every foot, constant noise noise.kinematics_noise) or stance (slip-tested stance feet, touchdown re-anchor, Jacobian-propagated noise; opt-in)." ) ).value
    if imu_propagation not in ( "every_sample", "at_tick" ) or kinematic_update not in ( "stance", "all" ):
        raise ValueError( "imu_propagation must be every_sample or at_tick, kinematic_update stance or all" )
    self.__is_every_sample_propagated  = imu_propagation == "every_sample"
    self.__is_stance_conditioned       = kinematic_update == "stance"
    self.__joint_position_noise        = float( self.declare_parameter( "joint_position_noise", DEFAULT_JOINT_POSITION_NOISE,
                                                                        ParameterDescriptor( description = "Joint encoder noise sigma_q in R_KF = sigma_s^2 I + sigma_q^2 J J^T, rad." ) ).value )
    self.__joint_velocity_noise        = float( self.declare_parameter( "joint_velocity_noise", DEFAULT_JOINT_VELOCITY_NOISE,
                                                                        ParameterDescriptor( description = "Joint velocity noise sigma_qdot of the slip test, rad/s." ) ).value )
    self.__slip_velocity_noise         = float( self.declare_parameter( "slip_velocity_noise", DEFAULT_SLIP_VELOCITY_NOISE,
                                                                        ParameterDescriptor( description = "Allowed stance-foot velocity sigma_slip of the slip test, m/s." ) ).value )
    self.__slip_gate                   = float( self.declare_parameter( "slip_gate", DEFAULT_SLIP_GATE,
                                                                        ParameterDescriptor( description = "Chi-square bound on the slip statistic D^2 (3 DOF); larger values reject fewer feet." ) ).value )


    external_odometry_topic                = self.declare_parameter( "external_odometry_topic", "",
                                                                     ParameterDescriptor( description = "nav_msgs/Odometry to fuse by covariance intersection (e.g. FAST-LIO /Odometry); empty = off." ) ).value
    self.__external_odometry_max_offset    = float( self.declare_parameter( "external_odometry_max_time_offset", 0.05 ).value )   # s
    self.__external_odometry_gate          = float( self.declare_parameter( "external_odometry_gate", 22.46 ).value )             # chi^2_6, p = 0.001 (covariance_intersection)
    # sequential: ordinary EKF update (default, 2026-12-07); covariance_intersection gave FAST-LIO zero weight (omega = 1) in replay
    self.__external_odometry_update        = OdometryUpdate( self.declare_parameter( "external_odometry_update", "sequential" ).value )
    self.__external_odometry_increment_position_max = float( self.declare_parameter( "external_odometry_increment_position_max", 0.05 ).value )   # m per sample (sequential)
    self.__external_odometry_increment_rotation_max = float( self.declare_parameter( "external_odometry_increment_rotation_max", 0.05 ).value )   # rad per sample
    self.__external_odometry_criterion     = IntersectionCriterion( self.declare_parameter( "external_odometry_criterion", "determinant" ).value )
    self.__external_odometry_position_std  = float( self.declare_parameter( "external_odometry_position_std", 0.05 ).value )      # m, used when the message covariance is not positive definite
    self.__external_odometry_rotation_std  = float( self.declare_parameter( "external_odometry_rotation_std", 0.02 ).value )      # rad
    self.__external_odometry_layout        = OdometryCovarianceLayout( self.declare_parameter( "external_odometry_covariance_layout", "nav_msgs",
                                                                                               ParameterDescriptor( description = "nav_msgs ((position, rotation), fixed-axis rotation; VIO, localizers) or fast_lio ((rotation, position), body-axis rotation)." ) ).value )
    self.__external_odometry_dof           = OdometryDegreesOfFreedom( self.declare_parameter( "external_odometry_dof", "position_yaw",
                                                                                               ParameterDescriptor( description = "Fused components (sequential): pose, position_yaw (roll and pitch stay with gravity) or planar_yaw." ) ).value )
    self.__external_odometry_max_delay     = float( self.declare_parameter( "external_odometry_max_delay", 0.2,
                                                                            ParameterDescriptor( description = "Oldest odometry stamp fused against the filter's pose history, s (sequential)." ) ).value )
    self.__external_odometry_scale         = float( self.declare_parameter( "external_odometry_covariance_scale", 1.0,
                                                                            ParameterDescriptor( description = "kappa >= 1 on the odometry covariance: allowance for the shared IMU and time-correlated drift (sequential)." ) ).value )
    self.__external_odometry_min_interval  = float( self.declare_parameter( "external_odometry_min_interval", 0.0,
                                                                            ParameterDescriptor( description = "Smallest stamp interval between fused odometry samples, s; 0 fuses every sample (sequential)." ) ).value )
    self.__transform_body_base             = np.array( self.declare_parameter( "external_odometry_body_to_base",
                                                                               np.eye( 4 ).flatten().tolist() ).value, dtype = float ).reshape( 4, 4 )   # T_body,B; identity for the Go2 (imu_link = trunk)


    defaults     = EkfNoise()
    self.__noise = EkfNoise( **{ name : self.declare_parameter( f"noise.{name}", getattr( defaults, name ),
                                                                 ParameterDescriptor( description = f"EKF noise parameter {name}." ) ).value
                                 for name in defaults.__dataclass_fields__ } )


    if len( force_topics ) != len( FOOT_NAMES ):
        raise RuntimeError( f"Parameter 'foot_force_topics' needs {len( FOOT_NAMES )} topics (FL, FR, RL, RR)." )
    if not urdf_path:
        raise RuntimeError( "Parameter 'urdf_path' is empty; point it at the Go2 URDF." )
    self.__kinematics = load_leg_kinematics_model( urdf_path )


    self.__state             = None
    self.__last_imu_time     = None
    self.__last_node_time    = None
    self.__joint_positions   = None
    self.__joint_velocities  = {}
    self.__contact_flags     = None
    self.__force_magnitudes  = np.zeros( len( FOOT_NAMES ) )
    self.__touchdown_times   = np.zeros( len( FOOT_NAMES ) )   # s, last swing-to-stance edge per foot; 0 when unknown
    self.__last_force_times  = np.full( len( FOOT_NAMES ), np.nan )
    self.__contact_history = [ deque( maxlen = CONTACT_HISTORY_CAPACITY ) for _ in FOOT_NAMES ]
    self.__last_contact_messages = [ None ] * len( FOOT_NAMES )        # ( stamp, in_contact, touchdown ) last published per foot
    self.__imu_count         = 0
    self.__last_tick_time    = None                                    # s, stamp of the last correction tick
    self.__previous_valid_flags = np.zeros( len( FOOT_NAMES ), dtype = bool )   # c_valid at the previous tick (touchdown edges)
    self.__pose_history      = deque( maxlen = POSE_HISTORY_CAPACITY )  # ( t, p_hat, R_hat ) after each tick, for delayed odometry
    self.__last_odometry_fused_time = None                             # s, stamp of the last fused odometry sample
    self.__joint_state_history = []                                    # ( stamp, positions, velocities ), joint_state_matching at_or_before
    self.__last_contact_time = None
    self.__external_odometry_sample = None                             # latest ( t, p, R, Sigma ) not yet fused
    self.__transform_world_odom     = None                             # T_WO, anchored at the first aligned sample
    self.__external_odometry_previous = None                           # ( p_odo, R_odo, p_hat, R_hat ) in W at the previous sample, after its fusion


    sensor_qos                       = QoSProfile( reliability = ReliabilityPolicy.BEST_EFFORT, history = HistoryPolicy.KEEP_LAST,
                                                   depth = max( 1, sensor_qos_depth ) )   # 1 kHz sensors; older samples are useless to the filter
    odometry_qos                     = QoSProfile( reliability = ReliabilityPolicy.RELIABLE, history = HistoryPolicy.KEEP_LAST,
                                                   depth = max( 1, odometry_qos_depth ) )   # consumers want the latest estimate
    self.__imu_subscription          = self.create_subscription( Imu, imu_topic, self.imu_callback, sensor_qos )
    self.__joint_states_subscription = self.create_subscription( JointState, joint_topic, self.joint_states_callback, sensor_qos )
    self.__foot_force_subscriptions  = [ self.create_subscription( WrenchStamped, topic,
                                                                   lambda message, i = foot_index: self.foot_force_callback( message, i ),
                                                                   sensor_qos )
                                         for foot_index, topic in enumerate( force_topics ) ]
    self.__external_odometry_subscription = ( self.create_subscription( Odometry, external_odometry_topic, self.external_odometry_callback, sensor_qos )
                                              if external_odometry_topic else None )
    self.__measured_contact_publisher = self.create_publisher( MeasuredFootContact, "state_estimation/measured_contact", 10 )   # reliable; read by the WBC
    self.__odometry_publisher        = self.create_publisher( Odometry, output_topic, odometry_qos )
    self.__innovation_publisher      = self.create_publisher( Float64MultiArray, "state_estimation/innovation", 10 )   # [ t, NIS_kin, dof_kin, NIS_odo, dof_odo ]
    self.__transform_broadcaster     = TransformBroadcaster( self ) if self.__publish_tf else None


    self.get_logger().info( f"State estimation running; publishing {output_topic}" )
```

The sensor subscriptions are best effort with depth `sensor_qos_depth` (1 by default; 50 left the node 50 ms behind) because a late sample is useless to the filter, while the odometry publisher is reliable with depth 10.

## 2. Store the latest joint angles and rates

$$
m \mapsto (\mathbf q_j,\ \dot{\mathbf q}_j)
$$

- Inputs: $m$, the `sensor_msgs/JointState` message.
- Outputs: $\mathbf q_j$ (rad) and $\dot{\mathbf q}_j$ (rad/s), dictionaries keyed by joint name, stored on the node.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.joint_states_callback -->

```python
def joint_states_callback( self, message : JointState ) -> None:
    """
    Store the latest joint angles and rates.

    Parameters
    ----------
    message : JointState
        Joint names, angles (rad), and angular velocities (rad/s).

    Returns
    -------
    None
    """


    # pseudo-code:
    # joint_positions = positions indexed by joint name
    # joint_velocities = velocities indexed by joint name
    # at_or_before: append ( stamp, positions, velocities ) to the history, drop entries older than its span,
    #               then keep at most JOINT_STATE_HISTORY_CAPACITY newest entries (repeated or frozen stamps stop the span trim)


    self.__joint_positions  = convert_joint_state_message_to_positions( message )
    self.__joint_velocities = convert_joint_state_message_to_velocities( message )
    if self.__is_joint_state_matched:
        stamp = convert_stamp_to_seconds( message )
        self.__joint_state_history.append( ( stamp, self.__joint_positions, self.__joint_velocities ) )
        self.__joint_state_history.sort( key = lambda entry: entry[ 0 ] )
        cutoff = self.__joint_state_history[ -1 ][ 0 ] - JOINT_STATE_HISTORY_SPAN
        while len( self.__joint_state_history ) > 1 and self.__joint_state_history[ 1 ][ 0 ] < cutoff:
            self.__joint_state_history.pop( 0 )
        del self.__joint_state_history[ : -JOINT_STATE_HISTORY_CAPACITY ]
```

With `joint_state_matching: at_or_before` the history is bounded twice: by time (the span $T_h$ = `JOINT_STATE_HISTORY_SPAN`, 0.1 s, measured from the newest source stamp) and by count ($N_h$ = `JOINT_STATE_HISTORY_CAPACITY`, 512 entries). The time bound alone fails when source stamps repeat or freeze while messages keep arriving: the cutoff then stops advancing. In both bounds the length is $|\mathcal H| \le N_h$.

The filter uses the latest stored joints at each IMU sample, a zero-order hold with no time alignment between the two streams.

## 3. Store a foot force and refresh the contact flags

<a id="foot-force-callback-pseudocode"></a>

[contract:se-foot-force-message](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#contract:se-foot-force-message) · [`se_corr` / `ccl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-foot-force-callback) · [`state_estimation.state_estimation_node.StateEstimationNode.foot_force_callback()`](../state_estimation/state_estimation_node.py#L373) · Exact · estimator function.


$$
\lVert\tilde{\mathbf f}_i\rVert,\ t_{f,i} \leftarrow m
$$

$$
c_l = \mathbb 1\big[\lVert\tilde{\mathbf f}_l\rVert > f_{\mathrm{th}}\big]
$$

- Inputs: $m$, the `geometry_msgs/WrenchStamped` of foot $i \in \{0, 1, 2, 3\}$ (FL, FR, RL, RR); $f_{\mathrm{th}}$ (N), the stance threshold.
- Outputs: $\lVert\tilde{\mathbf f}_i\rVert$ (N) and $t_{f,i}$ (s), the stored magnitude and stamp; $\mathbf c \in \{0, 1\}^4$, the contact flags of all four feet $l$, from the latest stored magnitudes.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.foot_force_callback -->

```python
def foot_force_callback( self, message : WrenchStamped, foot_index : int ) -> None:
    """
    Store one foot's force magnitude and stamp and refresh the contact flags.

    Publishes the foot's measured contact with the stamp of its last observed swing-to-stance edge.

    Parameters
    ----------
    message : WrenchStamped
        Timestamped foot force, N.
    foot_index : int
        Index in FL, FR, RL, RR order.

    Returns
    -------
    None
    """


    # Reference: contract:se-foot-force-message
    # Companion: ../pseudocode/state_estimation_node.md#foot-force-callback-pseudocode
    # pseudo-code:
    # if force is not finite, or stamp <= 0, or stamp <= last_force_time[i]: ignore the sample
    # force_magnitude[i] = norm(force)
    # last_force_time[i] = stamp
    # contact_flags = apply the threshold or configured hysteresis to the force magnitudes
    # store the resulting ( stamp, contact flag ) in this foot's bounded history
    # touchdown_time[i] = 0      if foot i is in swing, or the previous sample is missing or older than the timeout
    #                   = stamp  if foot i just changed from swing to stance
    #                   (kept)   otherwise
    # publish MeasuredFootContact( header, i, touchdown_time[i], contact_flags[i] ) if the flag or touchdown changed,
    #     or measured_contact_period has passed since foot i's last message (every sample when the period is 0)


    stamp            = convert_stamp_to_seconds( message )
    previous_stamp   = self.__last_force_times[ foot_index ]
    if stamp <= 0 or stamp <= previous_stamp:
        return                                       # repeated or old stamp: return before any work (executor load, L8)
    previous_contact = self.__contact_flags is not None and self.__contact_flags[ foot_index ]
    magnitude        = compute_force_magnitude( convert_wrench_message_to_force( message ) )
    if not np.isfinite( magnitude ):
        return


    self.__force_magnitudes[ foot_index ] = magnitude
    self.__last_force_times[ foot_index ] = stamp
    is_contact_continuous = np.isfinite( previous_stamp ) and stamp - previous_stamp <= self.__foot_force_timeout
    if self.__foot_force_release_threshold < 0.0:
        self.__contact_flags = is_foot_in_stance( self.__force_magnitudes, self.__foot_force_threshold )
    else:
        previous_flags = self.__contact_flags.copy() if self.__contact_flags is not None else np.zeros( len( FOOT_NAMES ), dtype = bool )
        previous_flags[ foot_index ] = previous_contact and is_contact_continuous
        self.__contact_flags = is_foot_in_stance_with_hysteresis(
            self.__force_magnitudes, previous_flags, self.__foot_force_threshold, self.__foot_force_release_threshold )

    if not self.__contact_flags[ foot_index ] or not is_contact_continuous:
        self.__touchdown_times[ foot_index ] = 0.0
    elif not previous_contact:
        self.__touchdown_times[ foot_index ] = stamp


    # each message costs the Python executor time that the IMU callback needs (four 1 kHz force topics)
    in_contact = bool( self.__contact_flags[ foot_index ] )
    self.__contact_history[ foot_index ].append( ( stamp, in_contact ) )
    touchdown  = float( self.__touchdown_times[ foot_index ] )
    last       = self.__last_contact_messages[ foot_index ]
    if last is not None and last[ 1 ] == in_contact and last[ 2 ] == touchdown and stamp - last[ 0 ] < self.__measured_contact_period:
        return
    self.__last_contact_messages[ foot_index ] = ( stamp, in_contact, touchdown )
    self.__measured_contact_publisher.publish( MeasuredFootContact( header         = message.header,
                                                                    foot_index     = foot_index,
                                                                    touchdown_time = touchdown,
                                                                    in_contact     = in_contact ) )
```

The 15 N default sits between the measured swing (0.5 to 8 N) and stance (33 to 100 N) forces in simulation ([contact](contact.md)).

## 4. Run the filter on an IMU sample and publish

<a id="imu-callback-pseudocode"></a>

[contract:se-imu-tick](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#contract:se-imu-tick) · [`se_pred` / `init`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-imu-callback) · [`state_estimation.state_estimation_node.StateEstimationNode.imu_callback()`](../state_estimation/state_estimation_node.py#L448) · Exact · estimator function.


$$
\Delta t_k = t_k - t_{k-1}
$$

**No-contact hold**, when $t_k - t_c > T_{\mathrm{hold}}$, with $t_c$ the last stamp at which a foot was in stance.

$$
\hat{\mathbf x}_k = \operatorname{reinit}\big(\hat{\mathbf x}_{k-1},\ \mathbf R(\mathbf q_k),\ {}^{B}\mathbf r_{1:4}(\mathbf q_j)\big)
$$

**Filter step**, otherwise, after the optional rolling-foot shift of the stance anchors.

$$
\hat{\mathbf x}_k = \operatorname{update}\big(\hat{\mathbf x}_{k-1},\ \tilde{\mathbf a}_k,\ \tilde{\boldsymbol\omega}_k,\ {}^{B}\mathbf r_{1:4}(\mathbf q_j),\ \mathbf c,\ \Delta t_k,\ \mathbf R(\mathbf q_k),\ g\big)
$$

- Inputs: $m_k$, the `sensor_msgs/Imu` sample: stamp $t_k$ (s), $\mathbf q_k$, $\tilde{\mathbf a}_k$ (m/s²), $\tilde{\boldsymbol\omega}_k$ (rad/s), base frame; the stored $\mathbf q_j$ (rad), $\dot{\mathbf q}_j$ (rad/s) and contact flags $\mathbf c \in \{0, 1\}^4$; $\hat{\mathbf x}_{k-1}$, the previous `EkfState`; $\Delta t_{\max}$ (s), `max_dt`, 0.1 in the YAML; $g$ (m/s²), `gravity`, 9.81 in the YAML.
- Outputs: $\hat{\mathbf x}_k$, the updated `EkfState`, published by [block 5](#5-publish-the-estimate-as-odometry); nothing when the joints or flags are missing, the sample is decimated, or $\Delta t_k \notin (0, \Delta t_{\max}]$; the first eligible sample only initializes $\hat{\mathbf x}$; ${}^{B}\mathbf r_{1:4}$ (m), the foot positions in the base frame.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.imu_callback -->

```python
def imu_callback( self, message : Imu ) -> None:
    """
    Process an eligible IMU sample, update the filter, and publish the estimate.

    Parameters
    ----------
    message : Imu
        Timestamped orientation, acceleration (m/s^2), and angular velocity (rad/s).

    Returns
    -------
    None
    """


    # Reference: contract:se-imu-tick
    # Companion: ../pseudocode/state_estimation_node.md#imu-callback-pseudocode
    # pseudo-code:
    # if joint states or contact flags are unavailable: return
    # tick = uninitialized, or is_imu_sample_due( t, t_tick, N, T_IMU ) ( stamp ), or every Nth message ( count )      eq:se-correction-tick
    # every_sample and initialized: dt = t - t_last ; dt <= 0: return ; dt > max_dt: t_tick = t, return
    #                               x = apply_imu_prediction( x, imu, c, dt )                                        eq:se-per-sample-step
    # if not tick: return
    # joints = latest | select_joint_state_at_or_before( history, stamp ) ; none: return ; z = forward_kinematics( q )
    # if uninitialized: initialize state, t_last and t_tick; return
    # dt_tick = t - t_tick ; t_tick = t ; skip if dt_tick <= 0 or dt_tick > max_dt
    # if no-contact hold is active: reinitialize state; publish; return
    # if rolling correction enabled: apply rolling foot motion over dt_tick
    # stance: ( at_tick: x = apply_imu_prediction( x, imu, c, dt_tick ) )
    #         J = leg Jacobians ; r_dot = J q_dot ; c_valid = get_valid_stance_flags( x, w_m, z, r_dot, J, c )
    #         x, eta, m = correct_state_at_tick( x, z, c_valid, c_valid_prev, R_KF( J ) [, R_m, h_0] )
    # all:    at_tick: x = update_state_estimate( x, imu, z, c, dt_tick [, R_m, h_0] )
    #         every_sample: eta = NIS of every foot ; x = update_state_with_kinematics( x, z ) [, foot heights, orientation ]
    # append ( t, p, R ) to the pose history ; fuse external odometry ; publish [ t, eta, m, eta_odo, m_odo ] and the odometry


    node_time = self.get_clock().now().nanoseconds
    if self.__last_node_time is not None and node_time < self.__last_node_time:
        self.__state = None
        self.__last_imu_time = None
        self.__last_contact_time = None
        self.__imu_count = 0
        self.__last_tick_time = None
        self.__previous_valid_flags = np.zeros( len( FOOT_NAMES ), dtype = bool )
        self.__pose_history.clear()
        self.__last_odometry_fused_time = None
        self.__joint_positions = None
        self.__joint_velocities = {}
        self.__joint_state_history.clear()
        self.__force_magnitudes.fill( 0.0 )
        self.__last_force_times.fill( np.nan )
        self.__touchdown_times.fill( 0.0 )
        self.__contact_flags = None
        for history in self.__contact_history:
            history.clear()
        self.__last_contact_messages = [ None ] * len( FOOT_NAMES )
    self.__last_node_time = node_time

    contact = self.__get_contact_flags( convert_stamp_to_seconds( message ) )
    if not self.__has_received_joint_states() or contact is None:
        return

    # every_sample: each received sample propagates the state (eq:se-per-sample-step); the correction runs only at a tick,
    # imu_decimation IMU periods after the last tick in sensor time ( stamp ) or every Nth message ( count ) (eq:se-correction-tick)
    stamp             = convert_stamp_to_seconds( message )
    self.__imu_count += 1
    quat, accel, gyro = convert_imu_message_to_arrays( message )
    is_tick           = ( self.__state is None or ( is_imu_sample_due( stamp, self.__last_tick_time, self.__imu_decimation, self.__imu_period )
                                                    if self.__is_stamp_decimated else self.__imu_count % self.__imu_decimation == 0 ) )
    if self.__state is not None and self.__is_every_sample_propagated:
        dt = stamp - self.__last_imu_time
        if dt <= 0.0:
            return                                   # repeated or out-of-order sample
        self.__last_imu_time = stamp
        if dt > self.__max_dt:
            self.__last_tick_time = stamp            # gap: restart the time reference without propagating
            return
        self.__state = apply_imu_prediction( self.__state, accel, gyro, contact, dt, self.__noise, self.__gravity )
    if not is_tick:
        return


    joints = ( select_joint_state_at_or_before( self.__joint_state_history, stamp ) if self.__is_joint_state_matched
               else ( stamp, self.__joint_positions, self.__joint_velocities ) )
    if joints is None or stamp - joints[ 0 ] > self.__max_dt:
        return
    _, joint_positions, joint_velocities = joints
    foot_body = compute_foot_positions_body( self.__kinematics, joint_positions )


    if self.__state is None:
        rotation                 = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else np.eye( 3 )
        self.__state             = get_initial_state( rotation, foot_body, self.__noise )
        self.__last_imu_time     = stamp
        self.__last_tick_time    = stamp
        self.__last_contact_time = stamp
        return


    dt                    = stamp - self.__last_tick_time    # tick interval: the rolling-foot motion and the at_tick propagation
    self.__last_tick_time = stamp
    if not self.__is_every_sample_propagated:
        self.__last_imu_time = stamp
    if dt <= 0.0 or dt > self.__max_dt:
        return


    # no stance foot for longer than the hold time (lying with limp legs, lifted): velocity is unobservable, so
    # hold the state from the IMU orientation and the kinematics instead of integrating the IMU alone
    if np.any( contact ):
        self.__last_contact_time = stamp
    if self.__no_contact_hold_time > 0.0 and stamp - self.__last_contact_time > self.__no_contact_hold_time:
        rotation     = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else self.__state.rotation
        self.__state = get_reinitialized_state( self.__state, rotation, foot_body, self.__noise )
        self.publish_odometry( message, gyro )
        return


    if self.__rolling_foot_radius > 0.0:
        omega_relative         = compute_foot_angular_velocities_body( self.__kinematics, joint_positions, joint_velocities )
        foot_center_velocities = compute_rolling_foot_center_velocities_body( gyro - self.__state.gyro_bias, omega_relative,
                                                                              self.__state.rotation, self.__rolling_foot_radius )
        self.__state           = apply_rolling_foot_motion( self.__state, foot_center_velocities, contact, dt )


    # orientation_source imu_tilt / imu_full: the IMU's orientation output as a measurement (an unset quaternion is not used)
    rotation_measured = ( compute_rotation_from_quaternion( quat ) if self.__orientation_source != OrientationSource.FILTER
                          and np.linalg.norm( quat ) > MIN_QUATERNION_NORM else None )
    ground_height     = 0.0 if self.__is_foot_height_measured else None    # h_0 = 0: the feet's mean height at initialization
    nis_kinematics, dof_kinematics = float( "nan" ), 0
    if self.__is_stance_conditioned:
        if not self.__is_every_sample_propagated:
            self.__state = apply_imu_prediction( self.__state, accel, gyro, contact, dt, self.__noise, self.__gravity )
        leg_jacobians   = compute_leg_jacobians_body( self.__kinematics, joint_positions )
        foot_velocities = compute_foot_velocities_body( self.__kinematics, joint_positions, joint_velocities )
        valid_flags     = get_valid_stance_flags( self.__state, gyro, foot_body, foot_velocities, leg_jacobians, contact,
                                                  self.__joint_velocity_noise, self.__slip_velocity_noise, self.__slip_gate )
        kinematic_noise = compute_kinematics_measurement_noise( leg_jacobians, self.__noise.kinematics_noise, self.__joint_position_noise )
        self.__state, nis_kinematics, dof_kinematics = correct_state_at_tick( self.__state, foot_body, valid_flags, self.__previous_valid_flags,
                                                                              kinematic_noise, self.__noise, rotation_measured,
                                                                              self.__orientation_source, ground_height )
        self.__previous_valid_flags = valid_flags
    elif not self.__is_every_sample_propagated:
        self.__state = update_state_estimate( self.__state, accel, gyro, foot_body, contact, dt, self.__noise, rotation_measured,
                                              self.__orientation_source, self.__gravity, ground_height )
    else:
        # every_sample: the state is already propagated to this tick, so only the corrections of update_state_estimate run
        all_feet                       = np.ones( len( FOOT_NAMES ), dtype = bool )
        residual, innovation           = compute_stance_kinematics_innovation( self.__state, foot_body, all_feet,
                                                                               self.__noise.kinematics_noise**2 * np.eye( 3 * len( FOOT_NAMES ) ) )
        nis_kinematics, dof_kinematics = compute_normalized_innovation_squared( residual, innovation ), residual.size
        self.__state                   = update_state_with_kinematics( self.__state, foot_body, self.__noise )
        if ground_height is not None:
            self.__state = update_state_with_foot_heights( self.__state, contact, ground_height, self.__noise )
        if self.__orientation_source != OrientationSource.FILTER and rotation_measured is not None:
            self.__state = update_state_with_imu_orientation( self.__state, rotation_measured, self.__orientation_source, self.__noise )
    self.__pose_history.append( ( stamp, self.__state.position, self.__state.rotation ) )
    nis_odometry, dof_odometry = self.fuse_external_odometry( stamp )
    # when the innovation publisher is due:
    #     data = [ stamp, NIS_kin, dof_kin, NIS_odo, dof_odo ]
    #     if include_odometry_rejection_count: append the cumulative count to data
    #     publish data
    # on a node-clock rewind reset the count along with the anchor
    self.publish_odometry( message, gyro )
```

With $N_{\mathrm{dec}} > 1$ only every $N_{\mathrm{dec}}$-th sample is processed and $\Delta t_k$ spans the skipped ones; the attitude measurement $\mathbf R(\mathbf q_k)$ is passed only for `imu_tilt` or `imu_full`, and the steps themselves are in [ekf_core](ekf_core.md).

### Count sequential external odometry rejections

<a id="fuse-external-odometry-pseudocode"></a>

[eq:se-odometry-increment-reference](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-increment-reference) · [Live method](../state_estimation/state_estimation_node.py#L960)

```python
def fuse_external_odometry( self, stamp : float ) -> tuple[ float, int ]:

    # pseudo-code:
    # covariance intersection: apply its existing admission and update, with no sequential increment count
    # sequential: align the sample and retrieve the estimate at the source stamp
    # first usable sample: initialize the anchor and increment reference
    # otherwise: transform the source pose and evaluate the increment gate
    # consistent: apply the delayed residual update and save the post-update reference
    # rejected and rejection_anchor = keep (C4 test, eq:se-odometry-increment-reference-keep): increment the count,
    #     reference <- ( p_B, R_B, p_hat( t_o ), R_hat( t_o ) ), T_WO unchanged, return
    # rejected: increment the count, re-anchor and reset the reference as in eq:se-odometry-increment-reference
```

The counter measures failed sequential increment-gate checks. Expired, future, rate-limited or unaligned samples and the initial anchor do not increment it. The covariance-intersection branch does not use this gate. The existing five innovation fields keep their order and default size.

## 5. Publish the estimate as odometry

<a id="publish-odometry-pseudocode"></a>

[alg:se-publish-odometry](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-publish-odometry) · [`se_fuse` / `pub`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-publish-odometry) · [`state_estimation.state_estimation_node.StateEstimationNode.publish_odometry()`](../state_estimation/state_estimation_node.py#L724) · Exact · custom estimator runtime.


$$
\big(\hat{\mathbf x}_k,\ \tilde{\boldsymbol\omega}_k,\ t_k\big) \mapsto m
$$

$$
m \mapsto \mathbf T_{\text{odom} \to \text{base}}
$$

- Inputs: $\hat{\mathbf x}_k$, the current `EkfState`; $\tilde{\boldsymbol\omega}_k \in \mathbb R^3$ (rad/s), the gyro sample, base frame; $t_k$, the IMU header stamp.
- Outputs: $m$, the `nav_msgs/Odometry` published on `output_topic`; $\mathbf T$, the transform, only with `publish_tf`.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.publish_odometry -->

```python
def publish_odometry( self, imu_message : Imu, gyro : np.ndarray ) -> None:
    """
    Publish the current estimate as nav_msgs/Odometry (and the odom -> base transform if enabled).

    Parameters
    ----------
    imu_message : Imu
        IMU sample supplying the estimate timestamp.
    gyro : np.ndarray
        Gyroscope measurement in the base frame, rad/s, shape (3,).

    Returns
    -------
    None
    """


    # Reference: alg:se-publish-odometry
    # Companion: ../pseudocode/state_estimation_node.md#publish-odometry-pseudocode
    # pseudo-code:
    # odometry = convert_state_to_odometry_message( state, gyro, IMU stamp, frames, twist frame, sigma_g )
    # publish odometry ; if TF is enabled, publish the odom -> base transform


    # twist_frame "base": R^T v, w_b (REP 105); "world": v, R w_b (for OCS2 FromOdomTopic)
    # Covariances: pose = [position, orientation]; twist linear in the published twist frame
    odom = convert_state_to_odometry_message( self.__state, gyro, imu_message.header.stamp, self.__odom_frame, self.__base_frame,
                                              self.__twist_frame, self.__noise.gyro_noise )


    self.__odometry_publisher.publish( odom )
    if self.__transform_broadcaster is not None:
        self.publish_transform( odom )
```

The estimate carries the IMU stamp rather than the node clock, so processing latency does not shift it in time; the conversion is [ros_conversions block 10](ros_conversions.md#10-convert-the-filter-estimate-to-odometry).

## 6. Broadcast the odom to base transform

<a id="publish-transform-pseudocode"></a>

[alg:se-publish-transform](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-publish-transform) · [`se_fuse` / `pub`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-publish-transform) · [`state_estimation.state_estimation_node.StateEstimationNode.publish_transform()`](../state_estimation/state_estimation_node.py#L759) · Exact · custom estimator runtime.


$$
m \mapsto \mathbf T_{\text{odom} \to \text{base}} = (\hat{\mathbf p},\ \mathbf q(\hat{\mathbf R}_{WB}))
$$

- Inputs: $m$, the published `nav_msgs/Odometry`.
- Outputs: $\mathbf T$, the `geometry_msgs/TransformStamped` sent on `/tf`.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.publish_transform -->

```python
def publish_transform( self, odom : Odometry ) -> None:
    """
    Broadcast odom_frame -> base_frame from the estimate's pose.

    Parameters
    ----------
    odom : Odometry
        The published estimate; its header, child frame and pose define the transform.
    """


    # Reference: alg:se-publish-transform
    # Companion: ../pseudocode/state_estimation_node.md#publish-transform-pseudocode
    # pseudo-code:
    # broadcast convert_odometry_message_to_transform( odom )


    self.__transform_broadcaster.sendTransform( convert_odometry_message_to_transform( odom ) )
```

TF is off by default so it cannot conflict with another publisher of `odom` to `base` ([team_integration](../docs/team_integration.md)).

## 6b. Broadcast the external odometry anchor (added 2026-12-15)

<a id="publish-anchor-transform-pseudocode"></a>

[contract:se-odometry-anchor-transform-message](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-odometry-anchor-transform-message) · [`se_fuse`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-publish-anchor-transform) · [`state_estimation.state_estimation_node.StateEstimationNode.publish_anchor_transform()`](../state_estimation/state_estimation_node.py#L1057) · Exact · live with external odometry.


$$
\mathbf T_{WO} \mapsto \mathbf T_{\text{odom} \to O} = \big(\mathbf t_{WO},\ \mathbf q(\mathbf R_{WO})\big)
$$

- Inputs: $t_o$, the stamp of the external odometry sample that set $\mathbf T_{WO}$ (s); the stored $\mathbf T_{WO}$ and the odometry's `header.frame_id` $O$.
- Outputs: the `geometry_msgs/TransformStamped` `odom_frame` $\to O$ on `/tf_static`.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.publish_anchor_transform -->

```python
def publish_anchor_transform( self, odom_time : float ) -> None:
    # Reference: contract:se-odometry-anchor-transform-message
    # Companion: ../pseudocode/state_estimation_node.md#publish-anchor-transform-pseudocode
    # pseudo-code:
    # if enabled and the odometry frame is known: broadcast_static( convert_anchor_transform_to_message( T_WO, t_o, odom_frame, O ) )
    if self.__anchor_broadcaster is None or not self.__external_odometry_frame:
        return
    self.__anchor_broadcaster.sendTransform( convert_anchor_transform_to_message( self.__transform_world_odom, convert_seconds_to_stamp( odom_time ),
                                                                                  self.__odom_frame, self.__external_odometry_frame ) )
```

Called by `fuse_external_odometry` at every assignment of $\mathbf T_{WO}$ (first sample and re-anchor). Without it FAST-LIO's `camera_init -> body` tree had no parent, and RViz reported "No transform from [body] / [camera_init] to [odom]". `publish_odometry_anchor_tf` (default true) turns it off. `/tf_static` is latched, and a re-broadcast of the same child replaces the previous anchor.

## 7. Check that joint states have arrived

$$
\text{received} = \big(\mathbf q_j \neq \varnothing\big)
$$

- Inputs: $\mathbf q_j$, the stored joint angles, or none.
- Outputs: $\text{received} \in \{\text{true}, \text{false}\}$.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.__has_received_joint_states -->

```python
def __has_received_joint_states( self ) -> bool:
    """
    Determine whether a joint state has arrived.

    Returns
    -------
    bool
        True once the first joint state message has been stored.
    """


    # pseudo-code:
    # received = joint_positions is set


    return self.__joint_positions is not None
```

The forward kinematics cannot run without joint angles, so IMU samples before the first joint state are dropped.

## 8. Get the contact flags, applying the missing-force policy

<a id="get-contact-flags-pseudocode"></a>

[contract:se-force-freshness-gate](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#contract:se-force-freshness-gate) · [`se_corr` · proposed force freshness and fallback after `ccl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-contact-flags) · [`state_estimation.state_estimation_node.StateEstimationNode.__get_contact_flags()`](../state_estimation/state_estimation_node.py#L797) · Exact · estimator function.

The force callback records each accepted contact flag before publication throttling. For each foot, select the newest record at or before the IMU stamp and reject it if older than the force timeout. Apply the configured missing-force policy when any leg has no eligible record. Clear all histories on the existing node-clock rewind path.



$$
s_i = \mathbb 1\big[t_{f,i} \text{ unset} \ \vee\ t_k - t_{f,i} > \tau\big]
$$

$$
\mathbf c_k = \begin{cases} \mathbf c, & \text{no } s_i \\ \mathbf 1_4, & \text{some } s_i,\ \text{assume stance} \\ \varnothing, & \text{otherwise} \end{cases}
$$

- Inputs: $t_k$ (s), the IMU stamp; $t_{f,i}$ (s), the latest force stamp per foot at or before the IMU stamp; $\tau$ (s), `foot_force_timeout`; $\mathbf c \in \{0, 1\}^4$, the flags paired with those stamps; `assume_stance_without_force`.
- Outputs: $\mathbf c_k \in \{0, 1\}^4$, the flags to use, or none to skip the sample; a warning, throttled to one per 5 s, naming the stale feet.

<!-- CODE state_estimation/state_estimation_node.py StateEstimationNode.__get_contact_flags -->

```python
def __get_contact_flags( self, stamp : float ) -> np.ndarray | None:
    """
    Get the contact flags for an IMU stamp, applying the missing-force policy.

    Parameters
    ----------
    stamp : float
        IMU stamp, s.

    Returns
    -------
    ndarray of bool, shape (4,) | None
        Flags from the newest eligible samples at or before the IMU stamp;
        all True if forces are missing and assume_stance_without_force;
        otherwise None (skip the sample).
    """


    # Reference: contract:se-force-freshness-gate
    # Companion: ../pseudocode/state_estimation_node.md#get-contact-flags-pseudocode
    # pseudo-code:
    # select the newest flag for each foot with 0 <= stamp - force_stamp <= foot_force_timeout
    # all feet matched: return the selected flags; otherwise apply the missing-force policy


    contact      = np.zeros( len( FOOT_NAMES ), dtype = bool )
    missing_feet = []
    for foot_index, history in enumerate( self.__contact_history ):
        record = next( ( record for record in reversed( history ) if record[ 0 ] <= stamp ), None )
        if record is None or stamp - record[ 0 ] > self.__foot_force_timeout:
            missing_feet.append( FOOT_NAMES[ foot_index ] )
        else:
            contact[ foot_index ] = record[ 1 ]

    if not missing_feet:
        return contact


    missing  = ", ".join( missing_feet )
    fallback = "assuming all feet in stance" if self.__assume_stance_without_force else "skipping IMU samples"

    self.get_logger().warning( f"Foot forces missing or stale for {missing}; {fallback}.", throttle_duration_sec = WARN_THROTTLE_S )


    return np.ones( len( FOOT_NAMES ), dtype = bool ) if self.__assume_stance_without_force else None
```

Skipping is the default because pinning every foot while one is really in swing would corrupt the velocity estimate.

## 9. Create the node and spin it

$$
\text{init} \to \operatorname{spin}(\mathcal N) \to \text{destroy},\ \text{shutdown}
$$

- Inputs: The command-line arguments for rclpy.
- Outputs: None; the node runs until shutdown or Ctrl-C.

<!-- CODE state_estimation/state_estimation_node.py main -->

```python
def main( args : list[ str ] | None = None ) -> None:
    """
    Create the node and spin it.

    Parameters
    ----------
    args : list[ str ] | None
        Command-line arguments for rclpy; None uses sys.argv.
    """


    # pseudo-code:
    # initialize rclpy ; node = StateEstimationNode()
    # executor = SingleThreadedExecutor if parameter executor is single_threaded, else EventsExecutor
    # spin until shutdown ; destroy the node
    # single_threaded is the default: with sensor_qos_depth 1, DDS keeps only the newest sample per topic, so samples the
    # node cannot serve are dropped and memory stays bounded. The EventsExecutor queues one event per arriving message;
    # while the callbacks fall behind (~10 kHz of sensor messages, CPU-bound in simulation) the queue grows without bound
    # (42-57 MB/min on 2026-12-08) and the samples it serves grow stale.


    rclpy.init( args = args )
    node = StateEstimationNode()
    executor = SingleThreadedExecutor() if node.get_parameter( "executor" ).value == "single_threaded" else EventsExecutor()
    executor.add_node( node )


    try:
        executor.spin()
    except ( KeyboardInterrupt, ExternalShutdownException ):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

A single-threaded executor serializes the callbacks, so the stored joints and flags never change during a filter step. The default `executor: single_threaded` keeps memory bounded: it takes at most `sensor_qos_depth` (1) waiting samples per topic from DDS, so samples it cannot serve in time are overwritten, not queued. `executor: events` (rclpy `EventsExecutor`) has about a third of the per-message overhead, but it queues one event per arriving message in an unbounded native queue. When the callbacks fall behind the ~10 kHz of sensor messages (in simulation the four foot-force topics arrive twice, 2 kHz each), that queue grows (42-57 MB/min on 2026-12-08; 5.7 MB/s on an 8x bag replay) and the samples it serves grow stale. On a 1x replay both give the same odometry rate (about 310 Hz).

## 10. Choose the IMU samples to process by stamp

<a id="is-imu-sample-due-pseudocode"></a>

Reference: missing in the index (sample-handling contract; terrain waypoint handoff item A3; related: [contract:se-imu-tick](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#contract:se-imu-tick)) · [`state_estimation.state_estimation_node.is_imu_sample_due()`](../state_estimation/state_estimation_node.py) · caller `imu_callback` under `imu_decimation_mode: stamp`.

$$
\text{due} \iff t_k - t_{\mathrm{last}} \ge \left(N - \tfrac12\right) T_{\mathrm{IMU}}
$$

- Inputs: $t_k$ (s), the sample stamp; $t_{\mathrm{last}}$ (s), the stamp of the last processed sample; $N$, `imu_decimation`; $T_{\mathrm{IMU}}$ (s), `imu_period`, the nominal IMU period (0.001 s for the 1 kHz Gazebo and Go2 IMU).
- Outputs: whether to process the sample.

```python
def is_imu_sample_due( stamp : float, last_stamp : float, decimation : int, imu_period : float ) -> bool:
    """Whether an IMU sample is at least decimation periods (less half a period) after the last processed one."""


    # pseudo-code:
    # return stamp - last_stamp >= ( decimation - 0.5 ) * imu_period
```

`count` (default, the earlier behaviour) processes every $N$-th received message, so a dropped message shifts the grid and lengthens $\Delta t$ silently. `stamp` keeps the processed samples $N T_{\mathrm{IMU}}$ apart in sensor time whatever is dropped. The half period absorbs stamp jitter.

## 11. Pair the IMU sample with the joint state at or before it

<a id="select-joint-state-at-or-before-pseudocode"></a>

Reference: missing in the index (sample-association contract; terrain waypoint handoff item A3: "joint state at or before the IMU stamp") · [`state_estimation.state_estimation_node.select_joint_state_at_or_before()`](../state_estimation/state_estimation_node.py) · caller `imu_callback` under `joint_state_matching: at_or_before`.

$$
j^\star = \arg\max_{j} \{\, t_j : t_j \le t_k \,\}
$$

- Inputs: the buffered joint states $(t_j, \mathbf q_j, \dot{\mathbf q}_j)$ ordered by stamp; $t_k$ (s), the IMU stamp.
- Outputs: the selected joint positions and rates, or none when every buffered joint state is newer than the IMU sample (the sample is then skipped, as when no joint state has arrived).

```python
def select_joint_state_at_or_before( history : list, stamp : float ) -> tuple | None:
    """The newest buffered (stamp, positions, velocities) at or before the IMU stamp, or None."""


    # pseudo-code:
    # j* = the last entry whose stamp <= stamp ( history ordered by stamp ); None if there is none
```

`latest` (default, the earlier behaviour) uses the newest received joint state, which may be newer than the IMU sample or several samples old under load. The offline replay that did not drift used `at_or_before`.

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU, *Robotics: Science and Systems VIII*, 2012, https://www.roboticsproceedings.org/rss08/p03.pdf
- W. Meeussen, *REP 105: Coordinate Frames for Mobile Platforms*, ROS Enhancement Proposal, 2010, https://www.ros.org/reps/rep-0105.html
- Open Robotics, `nav_msgs/msg/Odometry` message definition, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg
- Open Robotics, `sensor_msgs/msg/Imu` and `sensor_msgs/msg/JointState` message definitions, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/tree/jazzy/sensor_msgs/msg
- Open Robotics, *Quality of Service settings*, ROS 2 Jazzy documentation, https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (Our error-state EKF)
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md (Odometry fusion and output)
- [overview.md](../docs/overview.md), the package overview: method, results and assumptions
- [team_integration.md](../docs/team_integration.md), topics, frames and options for the team integration
- [REPORT.md](../REPORT.md), the development report

## Notes

- The IMU callback runs the whole filter step inside the subscription callback instead of handing the sample to a separate core loop, a known deviation from the thin-ROS-layer rule; the step itself takes about 0.4 ms, but with six 1 kHz subscriptions one core saturates and the stamp-to-publish latency reaches a p95 of 45 to 48 ms at full rate (REPORT.md, Task D).
- About a quarter of IMU samples arrive with the same stamp as the previous one (`/clock` quantization) and are skipped by the $\Delta t_k > 0$ gate rather than reconstructed (REPORT.md, Task B, H4).
