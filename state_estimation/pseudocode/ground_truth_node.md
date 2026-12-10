# ground_truth_node

[`ground_truth_node.py`](../state_estimation/ground_truth_node.py)

## 1. Convert a Gazebo pose vector to named poses

$$
\big(\text{name}_e,\ (x, y, z)_e,\ (w, x, y, z)_e\big) \mapsto \big(\text{name}_e : (\mathbf p_e,\ \mathbf q_e)\big)
$$

- Inputs: $m$, the `gz.msgs.Pose_V` message: one pose per dynamic entity $e$ (models and their links).
- Outputs: A dictionary from entity name to $\mathbf p_e \in \mathbb R^3$ (m) and $\mathbf q_e \in \mathbb R^4$, the quaternion scalar first.

<!-- CODE state_estimation/ground_truth_node.py convert_pose_v_message_to_entities -->

```python
def convert_pose_v_message_to_entities( message : Pose_V ) -> dict[ str, tuple[ np.ndarray, np.ndarray ] ]:
    """
    Convert a gz.msgs.Pose_V to a name -> (position, quaternion wxyz) dictionary.

    Parameters
    ----------
    message : gz.msgs.Pose_V
        Poses of the world's dynamic entities.

    Returns
    -------
    dict[ str, tuple[ np.ndarray, np.ndarray ] ]
        Position (3,) and quaternion (w, x, y, z) (4,) per entity name.
    """


    # pseudo-code:
    # entities[ name ] = ( position, ( w, x, y, z ) ) for every pose in the message


    return { pose.name : ( np.array( [ pose.position.x, pose.position.y, pose.position.z ] ),
                           np.array( [ pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z ] ) )
             for pose in message.pose }
```

Keeping the names is the reason for Gazebo transport: ros_gz_bridge drops them for this topic, leaving only the array index to identify the robot.

## 2. Convert a Gazebo stamp to seconds

$$
t = \text{sec} + 10^{-9}\,\text{nsec}
$$

- Inputs: $\text{sec}$ (s) and $\text{nsec}$ (ns), the `gz.msgs.Time` stamp of the `Pose_V` header, simulation time.
- Outputs: $t$ (s), the stamp in seconds.

<!-- CODE state_estimation/ground_truth_node.py convert_pose_v_message_to_seconds -->

```python
def convert_pose_v_message_to_seconds( message : Pose_V ) -> float:
    """
    Convert a gz.msgs.Pose_V header stamp to seconds.

    Parameters
    ----------
    message : gz.msgs.Pose_V
        Poses of the world's dynamic entities, stamped with Gazebo sim time.

    Returns
    -------
    float
        sec + 1e-9 nsec, s.
    """


    # pseudo-code:
    # t = sec + 1e-9 nsec


    return message.header.stamp.sec + 1e-9 * message.header.stamp.nsec
```

The Gazebo field is `nsec`, not ROS's `nanosec`, so [ros_conversions block 1](ros_conversions.md#1-convert-a-header-stamp-to-seconds) cannot be reused.

## 3. Set up the node

$$
\text{parameters} \mapsto \mathcal N = \big(\text{differentiator},\ \text{odometry publisher},\ \text{Gazebo subscription to } \texttt{/world/<world>/dynamic\_pose/info},\ \text{status timer}\big)
$$

- Inputs: The ROS parameters `world_name`, `model_name`, `link_name`, `world_frame`, `base_frame`, `output_topic` and `gz_pose_topic`.
- Outputs: $\mathcal N$, the node: an empty `GroundTruthDifferentiator`, the `nav_msgs/Odometry` publisher (reliable, depth 50), the `gz.msgs.Pose_V` subscription and a 5 s status timer; `RuntimeError` when the Gazebo subscription fails.

<!-- CODE state_estimation/ground_truth_node.py GroundTruthNode.__init__ -->

```python
def __init__( self ) -> None:
    """Declare parameters, subscribe to the Gazebo pose stream, and create the publisher."""


    # pseudo-code:
    # read the world, model, link, frames and topics from the parameters
    # differentiator = GroundTruthDifferentiator() ; create the publisher ; subscribe to the Gazebo Pose_V topic ; start the status timer


    super().__init__( "ground_truth" )


    world_name          = self.declare_parameter( "world_name", DEFAULT_WORLD_NAME, ParameterDescriptor( description = "Gazebo world name." ) ).value
    self.__model_name   = self.declare_parameter( "model_name", DEFAULT_MODEL_NAME, ParameterDescriptor( description = "Gazebo model of the robot." ) ).value
    self.__link_name    = self.declare_parameter( "link_name", DEFAULT_LINK_NAME, ParameterDescriptor( description = "Link whose pose is reported." ) ).value
    self.__world_frame  = self.declare_parameter( "world_frame", DEFAULT_WORLD_FRAME, ParameterDescriptor( description = "frame_id of the output." ) ).value
    self.__base_frame   = self.declare_parameter( "base_frame", DEFAULT_BASE_FRAME, ParameterDescriptor( description = "child_frame_id of the output." ) ).value
    output_topic        = self.declare_parameter( "output_topic", DEFAULT_OUTPUT_TOPIC, ParameterDescriptor( description = "nav_msgs/Odometry output topic." ) ).value
    gz_topic            = self.declare_parameter( "gz_pose_topic", f"/world/{world_name}/dynamic_pose/info",
                                                  ParameterDescriptor( description = "Gazebo Pose_V topic." ) ).value


    self.__differentiator     = GroundTruthDifferentiator()
    self.__received_count     = 0
    self.__odometry_publisher = self.create_publisher( Odometry, output_topic, GROUND_TRUTH_QOS )
    self.__gz_node            = GzNode()
    if not self.__gz_node.subscribe( Pose_V, gz_topic, self.pose_v_callback ):
        raise RuntimeError( f"Could not subscribe to Gazebo topic {gz_topic}" )
    self.__status_timer = self.create_timer( STATUS_PERIOD, self.status_timer_callback )


    self.get_logger().info( f"Ground truth: {gz_topic} [{self.__model_name}/{self.__link_name}] -> {output_topic}" )
```

Depth 50 holds about 1 s of the 60 Hz stream, because evaluation records every sample.

## 4. Warn while no robot pose has arrived

$$
n_{\mathrm{rx}} = 0 \ \Rightarrow\ \text{warn}
$$

- Inputs: $n_{\mathrm{rx}}$, the number of poses of the robot link received so far.
- Outputs: A warning, every 5 s, while $n_{\mathrm{rx}} = 0$.

<!-- CODE state_estimation/ground_truth_node.py GroundTruthNode.status_timer_callback -->

```python
def status_timer_callback( self ) -> None:
    """Warn while no pose for the robot model has arrived."""


    # pseudo-code:
    # warn when no pose has been received


    if self.__received_count == 0:
        self.get_logger().warning( f"No pose for model '{self.__model_name}' received yet." )
```

The count rises only when the model's pose is found, so a wrong `model_name` or `world_name` shows up as this warning.

## 5. Differentiate the base pose and publish

$$
\mathbf p_k = \mathbf p_M + \mathbf R_M\,\mathbf p_L
$$

$$
\mathbf R_{WB,k} = \mathbf R_M\,\mathbf R_L
$$

$$
(t_k,\ \mathbf p_k,\ \mathbf R_{WB,k}) \mapsto \big(t_{k-1},\ \mathbf p_{k-1},\ \mathbf R_{WB,k-1},\ {}^{W}\mathbf v_{k-1},\ {}^{B}\mathbf v_{k-1},\ {}^{B}\boldsymbol\omega_{k-1}\big)
$$

- Inputs: $m$, the `gz.msgs.Pose_V` message at $t_k$ (s); $(\mathbf p_M, \mathbf R_M)$, the robot model's world pose; $(\mathbf p_L, \mathbf R_L)$, the base link's pose relative to the model (identity for the Go2).
- Outputs: The `GroundTruthSample` of the middle pose of the last three, published by [block 6](#6-publish-a-ground-truth-sample-as-odometry); nothing until three poses have arrived or when the model is absent.

<!-- CODE state_estimation/ground_truth_node.py GroundTruthNode.pose_v_callback -->

```python
def pose_v_callback( self, message : Pose_V ) -> None:
    """
    Differentiate the robot's base pose and publish the ground-truth sample.

    Parameters
    ----------
    message : gz.msgs.Pose_V
        Poses of the world's dynamic entities, stamped with Gazebo sim time.
    """


    # pseudo-code:
    # base = the robot link's pose among the entities, or return when absent
    # sample = differentiator.update_with_pose( ( t, p, q ) ) ; publish it once there are three poses


    # Runs on a Gazebo transport thread; rclpy publishers are thread-safe
    base = get_base_pose_from_entities( convert_pose_v_message_to_entities( message ), self.__model_name, self.__link_name )
    if base is None:
        return


    stamp                 = convert_pose_v_message_to_seconds( message )
    sample                = self.__differentiator.update_with_pose( PoseSample( stamp, base[ 0 ], base[ 1 ] ) )
    self.__received_count += 1
    if sample is not None:
        self.publish_odometry( sample )
```

The central differences are in [ground_truth](ground_truth.md); this callback runs on a Gazebo transport thread, which is safe because rclpy publishers are thread-safe, and each sample is one pose period (about 17 ms) late but keeps its own stamp.

## 6. Publish a ground-truth sample as odometry

$$
\text{sample} \mapsto m
$$

- Inputs: The `GroundTruthSample`: pose in the world frame and twist in the base frame.
- Outputs: $m$, the `nav_msgs/Odometry` on `output_topic` (`world` to `base`, zero covariances).

<!-- CODE state_estimation/ground_truth_node.py GroundTruthNode.publish_odometry -->

```python
def publish_odometry( self, sample : GroundTruthSample ) -> None:
    """
    Publish one ground-truth sample as nav_msgs/Odometry.

    Parameters
    ----------
    sample : GroundTruthSample
        Pose in the world frame and central-difference twist in the base frame.
    """


    # pseudo-code:
    # publish convert_ground_truth_sample_to_odometry_message( sample, world frame, base frame )


    self.__odometry_publisher.publish( convert_ground_truth_sample_to_odometry_message( sample, self.__world_frame, self.__base_frame ) )
```

The conversion is [ros_conversions block 12](ros_conversions.md#12-convert-a-ground-truth-sample-to-odometry); the default topic is never `/odom` and no TF is broadcast, so no controller can act on ground truth.

## 7. Create the node and spin it

$$
\text{init} \to \operatorname{spin}(\mathcal N) \to \text{destroy},\ \text{shutdown}
$$

- Inputs: The command-line arguments for rclpy.
- Outputs: None; the node runs until shutdown or Ctrl-C.

<!-- CODE state_estimation/ground_truth_node.py main -->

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
    # initialize rclpy ; node = GroundTruthNode() ; spin until shutdown ; destroy the node


    rclpy.init( args = args )
    node = GroundTruthNode()


    try:
        rclpy.spin( node )
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

The rclpy executor only runs the status timer; the poses arrive on the Gazebo transport thread.

## Sources

- Open Robotics, gz-msgs 10 `Pose_V` message (`gz/msgs/pose_v.proto`), Gazebo Harmonic, https://github.com/gazebosim/gz-msgs/blob/gz-msgs10/proto/gz/msgs/pose_v.proto
- Open Robotics, gz-transport 13 Python interface, Gazebo Harmonic, https://gazebosim.org/api/transport/13/python.html
- Open Robotics, ros_gz (`ros_gz_bridge`, `ros_gz_sim`), https://github.com/gazebosim/ros_gz
- Open Robotics, `nav_msgs/msg/Odometry` message definition, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg
- W. Meeussen, *REP 105: Coordinate Frames for Mobile Platforms*, ROS Enhancement Proposal, 2010, https://www.ros.org/reps/rep-0105.html
- Go2 equation reference, 00_foundations/01_notation_and_frames.md (Notation, frames and rotations)
- [REPORT.md](../REPORT.md), the development report
- [overview.md](../docs/overview.md), the package overview: method, results and assumptions

## Notes

- The composition with the link pose assumes the `Pose_V` link entries are relative to the model; this was checked only for the Go2 in `empty.sdf` (REPORT.md, Phase 2).
