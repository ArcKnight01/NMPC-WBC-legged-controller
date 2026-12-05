# bag_reader

[`bag_reader.py`](../state_estimation/bag_reader.py)

## 1. Convert odometry messages to a sorted log

$$
m_n \mapsto \big(t_n,\ \mathbf p_n,\ \mathbf q_n,\ \mathbf v_n,\ \boldsymbol\omega_n\big)
$$

$$
\sigma = \operatorname{argsort}_n\, t_n
$$

- Inputs: $m_n$, a list of $N$ `nav_msgs/Odometry` messages in any order.
- Outputs: The `OdometryLog`, rows ordered by $\sigma$: $t \in \mathbb R^N$ (s), header stamps; $\mathbf p \in \mathbb R^{N \times 3}$ (m); $\mathbf q \in \mathbb R^{N \times 4}$, scalar first; $\mathbf v$, $\boldsymbol\omega \in \mathbb R^{N \times 3}$ (m/s, rad/s), the twist as published; or none for an empty list.

<!-- CODE state_estimation/bag_reader.py convert_odometry_messages_to_log -->

```python
def convert_odometry_messages_to_log( messages : list ) -> OdometryLog | None:
    """
    Convert a list of nav_msgs/Odometry messages to an OdometryLog sorted by stamp.

    Parameters
    ----------
    messages : list[ nav_msgs.msg.Odometry ]
        Messages in any order.

    Returns
    -------
    OdometryLog | None
        Arrays, or None for an empty list.
    """


    # pseudo-code:
    # no messages: none
    # stack position, quaternion ( w, x, y, z ), linear and angular velocity and stamp per message ; sort all by stamp


    if not messages:
        return None


    pos   = np.array( [ [ m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z ] for m in messages ] )
    quat  = np.array( [ [ m.pose.pose.orientation.w, m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                          m.pose.pose.orientation.z ] for m in messages ] )
    lin   = np.array( [ [ m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z ] for m in messages ] )
    ang   = np.array( [ [ m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z ] for m in messages ] )
    times = np.array( [ convert_stamp_to_seconds( m ) for m in messages ] )
    order = np.argsort( times, kind = "stable" )


    return OdometryLog( times[ order ], pos[ order ], quat[ order ], lin[ order ], ang[ order ] )
```

The sort is stable, so messages with equal stamps keep their recorded order.

## 2. Load a bag into a run log

$$
\Delta = \operatorname{median}_n\big(t^{\mathrm{stamp}}_n - t^{\mathrm{rx}}_n\big)
$$

$$
t_{\mathrm{seg}} = t^{\mathrm{rx}}_{\mathrm{seg}} + \Delta
$$

$$
\text{bag} \mapsto \big(\text{IMU},\ \text{joints},\ \text{foot forces},\ \text{estimate},\ \text{ground truth},\ \text{segments}\big)
$$

- Inputs: The rosbag2 directory; the topic names (`DEFAULT_TOPICS`, with overrides); $t^{\mathrm{stamp}}_n$, $t^{\mathrm{rx}}_n$ (s), the header stamp and receive time of the first 20000 IMU messages; $t^{\mathrm{rx}}_{\mathrm{seg}}$ (s), the receive time of each segment change.
- Outputs: The `RunLog`: IMU stamps, quaternions, $\tilde{\mathbf a}$ (m/s²) and $\tilde{\boldsymbol\omega}$ (rad/s); joint stamps, names and angles (rad) with optional rates (rad/s), columns in the first message's name order; per-foot force stamps and vectors (N); the estimate and ground-truth `OdometryLog`s; the segment changes in stamp time; each stream sorted by header stamp.

<!-- CODE state_estimation/bag_reader.py load_run_log -->

```python
def load_run_log( bag_path : str, topics : dict | None = None ) -> RunLog:
    """
    Load a rosbag2 directory into a RunLog.

    Parameters
    ----------
    bag_path : str
        Bag directory (as written by ``ros2 bag record -o``).
    topics : dict, optional
        Overrides for DEFAULT_TOPICS.

    Returns
    -------
    RunLog
        Arrays sorted by header stamp.
    """


    # pseudo-code:
    # read every wanted message ; segment names keep their receive time + median( IMU stamp - receive )
    # sort each stream by header stamp and stack into arrays


    topics        = { **DEFAULT_TOPICS, **( topics or {} ) }
    reader        = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag_path, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    type_by_topic = { t.name : get_message( t.type ) for t in reader.get_all_topics_and_types() }


    wanted = { topics[ "imu" ], topics[ "joint_states" ], topics[ "estimate" ], topics[ "ground_truth" ], topics[ "segment" ],
               *topics[ "foot_force" ] }
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ t for t in wanted if t in type_by_topic ] ) )
    buckets        = { name : [] for name in wanted }
    segment_events = []
    imu_offsets    = []
    while reader.has_next():
        topic, data, receive_ns = reader.read_next()
        message                 = deserialize_message( data, type_by_topic[ topic ] )
        if topic == topics[ "segment" ]:
            if not segment_events or segment_events[ -1 ][ 1 ] != message.data:
                segment_events.append( ( receive_ns * 1e-9, message.data ) )
        else:
            buckets[ topic ].append( message )
            if topic == topics[ "imu" ] and len( imu_offsets ) < MAX_OFFSET_SAMPLES:
                imu_offsets.append( convert_stamp_to_seconds( message ) - receive_ns * 1e-9 )
    offset         = float( np.median( imu_offsets ) ) if imu_offsets else 0.0
    segment_events = [ ( t + offset, name ) for t, name in segment_events ]


    imu             = sorted( buckets[ topics[ "imu" ] ], key = convert_stamp_to_seconds )
    joints          = sorted( buckets[ topics[ "joint_states" ] ], key = convert_stamp_to_seconds )
    joint_names     = list( joints[ 0 ].name ) if joints else []
    joint_positions = np.array( [ [ dict( zip( m.name, m.position ) )[ n ] for n in joint_names ] for m in joints ] ) if joints else np.zeros( ( 0, 0 ) )

    # Joint velocities feed the rolling-foot term; a missing velocity counts as 0 rad/s
    joint_velocities = np.array( [ [ dict( zip( m.name, m.velocity ) ).get( n, 0.0 ) for n in joint_names ] for m in joints ] ) if joints and len( joints[ 0 ].velocity ) else None
    force_times, force_vectors = [], []
    for topic in topics[ "foot_force" ]:
        messages = sorted( buckets.get( topic, [] ), key = convert_stamp_to_seconds )
        force_times.append( np.array( [ convert_stamp_to_seconds( m ) for m in messages ] ) )
        force_vectors.append( np.array( [ [ m.wrench.force.x, m.wrench.force.y, m.wrench.force.z ] for m in messages ] ).reshape( -1, 3 ) )


    return RunLog( imu_times            = np.array( [ convert_stamp_to_seconds( m ) for m in imu ] ),
                   imu_quaternions_wxyz = np.array( [ [ m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z ] for m in imu ] ),
                   imu_accel            = np.array( [ [ m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z ] for m in imu ] ),
                   imu_gyro             = np.array( [ [ m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z ] for m in imu ] ),
                   joint_times          = np.array( [ convert_stamp_to_seconds( m ) for m in joints ] ),
                   joint_names          = joint_names,
                   joint_positions      = joint_positions,
                   force_times          = force_times,
                   force_vectors        = force_vectors,
                   joint_velocities     = joint_velocities,
                   estimate             = convert_odometry_messages_to_log( buckets[ topics[ "estimate" ] ] ),
                   ground_truth         = convert_odometry_messages_to_log( buckets[ topics[ "ground_truth" ] ] ),
                   segments             = segment_events )
```

A joint without a velocity entry counts as 0 rad/s, and the rates are none when the first joint state carries no velocities, which only disables the rolling-foot term in [replay](replay.md).

## 3. Load one odometry topic from a bag

$$
(\text{bag},\ \text{topic}) \mapsto \text{OdometryLog}
$$

- Inputs: The rosbag2 directory; the `nav_msgs/Odometry` topic name.
- Outputs: The `OdometryLog` of [block 1](#1-convert-odometry-messages-to-a-sorted-log), or none when the bag has no such topic.

<!-- CODE state_estimation/bag_reader.py load_odometry_log -->

```python
def load_odometry_log( bag_path : str, topic : str ) -> OdometryLog | None:
    """
    Load one nav_msgs/Odometry topic of a rosbag2 directory.

    Parameters
    ----------
    bag_path : str
        Bag directory (as written by ``ros2 bag record -o``).
    topic : str
        Odometry topic, for example /state_estimation/odom.

    Returns
    -------
    OdometryLog | None
        Arrays sorted by header stamp, or None if the bag has no such messages.
    """


    # pseudo-code:
    # read every message of the topic ; sort by header stamp and stack into arrays


    reader        = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag_path, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    type_by_topic = { t.name : get_message( t.type ) for t in reader.get_all_topics_and_types() }
    if topic not in type_by_topic:
        return None


    reader.set_filter( rosbag2_py.StorageFilter( topics = [ topic ] ) )
    messages = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        messages.append( deserialize_message( data, type_by_topic[ topic ] ) )


    return convert_odometry_messages_to_log( messages )
```

It reads one topic only, which is faster than [block 2](#2-load-a-bag-into-a-run-log) for comparing estimators recorded on other topics.

## 4. Get the driver segment intervals

$$
I_k = [t_k,\ t_{k+1})
$$

$$
I_K = [t_K,\ \infty)
$$

- Inputs: $(t_k, \text{name}_k)$, $k = 1, \dots, K$, the segment changes of the run, stamp time (s).
- Outputs: $(\text{name}_k, t_k, t_{k+1})$ per segment, the last ending at infinity.

<!-- CODE state_estimation/bag_reader.py get_segment_intervals -->

```python
def get_segment_intervals( run : RunLog ) -> list[ tuple[ str, float, float ] ]:
    """
    Get (name, start, end) per driver segment.

    Parameters
    ----------
    run : RunLog
        Recorded run.

    Returns
    -------
    list[ tuple[ str, float, float ] ]
        Segment intervals in stamp time, s; the last one ends at infinity.
    """


    # pseudo-code:
    # segment k runs from t_k to t_{k+1} ; the last runs to infinity


    out = []
    for k, ( t, name ) in enumerate( run.segments ):
        end = run.segments[ k + 1 ][ 0 ] if k + 1 < len( run.segments ) else np.inf
        out.append( ( name, t, end ) )


    return out
```

The evaluation scores each segment of a `drive_robot` schedule separately ([evaluation](evaluation.md)).

## Sources

- Open Robotics, rosbag2 (`rosbag2_py`), https://github.com/ros2/rosbag2
- Open Robotics, `nav_msgs/msg/Odometry` message definition, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg
- Open Robotics, `sensor_msgs/msg/Imu` and `sensor_msgs/msg/JointState` message definitions, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/tree/jazzy/sensor_msgs/msg
- [overview.md](../docs/overview.md), the package overview: method, results and assumptions
- [REPORT.md](../REPORT.md), the development report

## Notes

- The segment topic has no header, so segment times are receive times shifted by the median IMU offset; they inherit the transport latency jitter of each message.
