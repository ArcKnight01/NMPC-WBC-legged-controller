# ros_conversions

[`ros_conversions.py`](../state_estimation/ros_conversions.py)

![State Estimation: Odometry Fusion and Output](../../docs/diagrams/components/State_Estimation/subcomponents/Odometry_Fusion_and_Output/state_estimation_odometry_fusion_and_output.svg)

## 1. Convert a header stamp to seconds

$$
t = \text{sec} + 10^{-9}\,\text{nanosec}
$$

- Inputs: $\text{sec}$ (s, integer) and $\text{nanosec}$ (ns, integer), the `header.stamp` (`builtin_interfaces/Time`) of any stamped message.
- Outputs: $t$ (s, float), the stamp in seconds.

<!-- CODE state_estimation/ros_conversions.py convert_stamp_to_seconds -->

```python
def convert_stamp_to_seconds( message : object ) -> float:
    """
    Convert a message's header stamp to seconds.

    Parameters
    ----------
    message : object, a stamped ROS message
        Message with a std_msgs/Header.

    Returns
    -------
    float
        sec + 1e-9 nanosec, s.
    """


    # pseudo-code:
    # t = sec + 1e-9 nanosec


    return message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec
```

Every node and the offline tools compare stamps in this float form; a float64 keeps sub-microsecond resolution over simulation times.

## 2. Convert seconds to a stamp

$$
(\text{sec},\ \text{nanosec}) = \operatorname{divmod}\big(\operatorname{round}(10^{9}\,t),\ 10^{9}\big)
$$

- Inputs: $t$ (s, float), a time.
- Outputs: $(\text{sec}, \text{nanosec})$ (s, ns, integers), the `builtin_interfaces/Time`, with $\text{nanosec} \in [0, 10^9)$.

<!-- CODE state_estimation/ros_conversions.py convert_seconds_to_stamp -->

```python
def convert_seconds_to_stamp( seconds : float ) -> Time:
    """
    Convert seconds to a builtin_interfaces/Time.

    Parameters
    ----------
    seconds : float
        Time, s.

    Returns
    -------
    builtin_interfaces.msg.Time
        ( sec, nanosec ) = divmod( round( t * 1e9 ), 1e9 ).
    """


    # pseudo-code:
    # ( sec, nanosec ) = divmod( round( t 1e9 ), 1e9 )


    sec, nanosec = divmod( int( round( seconds * 1e9 ) ), NANOSECONDS_PER_SECOND )


    return Time( sec = sec, nanosec = nanosec )
```

Rounding to the nearest nanosecond makes this the inverse of [block 1](#1-convert-a-header-stamp-to-seconds) to within float precision.

## 3. Convert an IMU message to arrays

$$
(w, x, y, z) \mapsto \mathbf q
$$

$$
(a_x, a_y, a_z) \mapsto \tilde{\mathbf a}
$$

$$
(\omega_x, \omega_y, \omega_z) \mapsto \tilde{\boldsymbol\omega}
$$

- Inputs: $m$, the `sensor_msgs/Imu` message: orientation, linear acceleration and angular velocity.
- Outputs: $\mathbf q \in \mathbb R^4$, the orientation quaternion, scalar first; $\tilde{\mathbf a} \in \mathbb R^3$ (m/s²), the measured specific force; $\tilde{\boldsymbol\omega} \in \mathbb R^3$ (rad/s), the measured angular velocity; both in the base frame $B$.

<!-- CODE state_estimation/ros_conversions.py convert_imu_message_to_arrays -->

```python
def convert_imu_message_to_arrays( message : Imu ) -> tuple[ np.ndarray, np.ndarray, np.ndarray ]:
    """
    Convert an Imu message to arrays.

    Parameters
    ----------
    message : sensor_msgs.msg.Imu
        IMU sample.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray, np.ndarray ]
        Quaternion (w, x, y, z) (4,), linear acceleration (3,) m/s^2, angular velocity (3,) rad/s, body frame.
    """


    # pseudo-code:
    # q = ( w, x, y, z ) of the orientation ; a = linear acceleration ; w = angular velocity


    quat  = np.array( [ message.orientation.w, message.orientation.x, message.orientation.y, message.orientation.z ] )
    accel = np.array( [ message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z ] )
    gyro  = np.array( [ message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z ] )


    return quat, accel, gyro
```

The quaternion is reordered scalar-first for [ekf_core](ekf_core.md); an unset (near-zero) orientation is not checked here but in [state_estimation_node](state_estimation_node.md).

## 4. Convert joint states to angles by name

$$
q_{\text{name}_j} = \text{position}_j
$$

- Inputs: $m$, the `sensor_msgs/JointState` message: names and positions, $j = 1, \dots, n$.
- Outputs: $\mathbf q_j$, a dictionary of joint angles (rad) keyed by joint name.

<!-- CODE state_estimation/ros_conversions.py convert_joint_state_message_to_positions -->

```python
def convert_joint_state_message_to_positions( message : JointState ) -> dict[ str, float ]:
    """
    Convert a JointState message to a joint-name -> angle dictionary.

    Parameters
    ----------
    message : sensor_msgs.msg.JointState
        Joint states.

    Returns
    -------
    dict[ str, float ]
        Joint angles, rad.
    """


    # pseudo-code:
    # q[ name_i ] = position_i


    return dict( zip( message.name, message.position ) )
```

Keying by name makes the [forward kinematics](forward_kinematics.md) independent of the order the broadcaster publishes the joints in.

## 5. Convert joint states to rates by name

$$
\dot q_{\text{name}_j} = \text{velocity}_j
$$

- Inputs: $m$, the `sensor_msgs/JointState` message: names and velocities, $j = 1, \dots, n$.
- Outputs: $\dot{\mathbf q}_j$, a dictionary of joint rates (rad/s) keyed by joint name; empty when the message carries no velocities.

<!-- CODE state_estimation/ros_conversions.py convert_joint_state_message_to_velocities -->

```python
def convert_joint_state_message_to_velocities( message : JointState ) -> dict[ str, float ]:
    """
    Convert a JointState message to a joint-name -> angular rate dictionary.

    Parameters
    ----------
    message : sensor_msgs.msg.JointState
        Joint states.

    Returns
    -------
    dict[ str, float ]
        Joint rates, rad/s; empty if the message carries no velocities.
    """


    # pseudo-code:
    # qdot[ name_i ] = velocity_i


    return dict( zip( message.name, message.velocity ) )
```

Only the rolling-foot term reads the rates ([rolling_contact](rolling_contact.md)), so an empty dictionary is acceptable when that term is off.

## 6. Convert a foot wrench to its force

$$
(f_x, f_y, f_z) \mapsto \tilde{\mathbf f}_i
$$

- Inputs: $m$, the `geometry_msgs/WrenchStamped` message of foot $i$.
- Outputs: $\tilde{\mathbf f}_i \in \mathbb R^3$ (N), the measured contact force in the message frame (the foot link).

<!-- CODE state_estimation/ros_conversions.py convert_wrench_message_to_force -->

```python
def convert_wrench_message_to_force( message : WrenchStamped ) -> np.ndarray:
    """
    Convert a WrenchStamped message to its force vector.

    Parameters
    ----------
    message : geometry_msgs.msg.WrenchStamped
        Foot force/torque.

    Returns
    -------
    ndarray, shape (3,)
        Force, N, in the message frame.
    """


    # pseudo-code:
    # f = ( f_x, f_y, f_z )


    force = message.wrench.force


    return np.array( [ force.x, force.y, force.z ] )
```

The frame does not matter downstream because only $\lVert\tilde{\mathbf f}_i\rVert$ is used ([contact](contact.md)).

## 7. Convert odometry to a planar pose

$$
\mathbf R = \mathbf R(\mathbf q)
$$

$$
\psi = \operatorname{atan2}(R_{10},\ R_{00})
$$

$$
m \mapsto \big(t,\ (p_x, p_y),\ \psi\big)
$$

- Inputs: $m$, the `nav_msgs/Odometry` message: stamp, position $\mathbf p$ (m) and orientation $\mathbf q$ in `header.frame_id`.
- Outputs: $t$ (s), the stamp; $(p_x, p_y) \in \mathbb R^2$ (m), the horizontal position; $\psi$ (rad), the yaw in $(-\pi, \pi]$.

<!-- CODE state_estimation/ros_conversions.py convert_odometry_message_to_planar_pose -->

```python
def convert_odometry_message_to_planar_pose( message : Odometry ) -> tuple[ float, np.ndarray, float ]:
    """
    Convert an Odometry message to (stamp, position xy, yaw).

    Parameters
    ----------
    message : nav_msgs.msg.Odometry
        Odometry.

    Returns
    -------
    tuple[ float, np.ndarray, float ]
        Stamp (s), position xy (2,) m, yaw rad = atan2( R10, R00 ).
    """


    # pseudo-code:
    # R = R( q ) ; yaw = atan2( R10, R00 )


    q   = message.pose.pose.orientation
    rot = compute_rotation_from_quaternion( np.array( [ q.w, q.x, q.y, q.z ] ) )


    return ( convert_stamp_to_seconds( message ),
             np.array( [ message.pose.pose.position.x, message.pose.pose.position.y ] ),
             float( np.arctan2( rot[ 1, 0 ], rot[ 0, 0 ] ) ) )
```

This is the ZYX yaw, read from the first column of $\mathbf R$, and is undefined only at a pitch of $\pm 90°$.

## 8. Convert joint states to an angle array

$$
\mathbf q = (\text{position}_1, \dots, \text{position}_n)
$$

- Inputs: $m$, the `sensor_msgs/JointState` message.
- Outputs: $\mathbf q \in \mathbb R^n$ (rad), the joint angles in the order of `message.name`.

<!-- CODE state_estimation/ros_conversions.py convert_joint_state_message_to_position_array -->

```python
def convert_joint_state_message_to_position_array( message : JointState ) -> np.ndarray:
    """
    Convert a JointState message to its joint angles in the message's own order.

    Parameters
    ----------
    message : sensor_msgs.msg.JointState
        Joint states.

    Returns
    -------
    ndarray, shape (n,)
        Joint angles, rad, in the order of message.name.
    """


    # pseudo-code:
    # q = ( position_1, ..., position_n )


    return np.asarray( message.position, dtype = float )
```

The [drive_robot_node](drive_robot_node.md) motion check compares angles with earlier ones from the same topic, so the joint identity is not needed.

## 9. Convert sticks and a command to a control input

$$
(c,\ l_x,\ l_y,\ r_x) \mapsto m
$$

- Inputs: $l_x$, $l_y$, $r_x \in [-1, 1]$, the left-stick lateral and forward and the right-stick yaw values; $c$, the integer `unitree_guide_controller` FSM command, 0 for no transition.
- Outputs: $m$, the `control_input_msgs/Inputs` message.

<!-- CODE state_estimation/ros_conversions.py convert_sticks_to_inputs_message -->

```python
def convert_sticks_to_inputs_message( lx : float = 0.0, ly : float = 0.0, rx : float = 0.0, command : int = 0 ) -> Inputs:
    """
    Convert stick values and a state-machine command to a control_input_msgs/Inputs message.

    Parameters
    ----------
    lx : float
        Left stick x (lateral), in [-1, 1].
    ly : float
        Left stick y (forward), in [-1, 1].
    rx : float
        Right stick x (yaw; negative turns left), in [-1, 1].
    command : int
        unitree_guide_controller command; 0 sends no state-machine transition.

    Returns
    -------
    control_input_msgs.msg.Inputs
        The control input.
    """


    # pseudo-code:
    # message = ( command, lx, ly, rx )


    message                            = Inputs()
    message.command                    = int( command )
    message.lx, message.ly, message.rx = float( lx ), float( ly ), float( rx )


    return message
```

The stick-to-velocity maps and sign conventions are those of the controller, given in [gait_commands](gait_commands.md).

## 10. Convert the filter estimate to odometry

<a id="convert-state-to-odometry-message-pseudocode"></a>

[contract:se-odometry-message](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-odometry-message) · [`se_fuse` / `pub`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convert-state-to-odometry-message) · [`state_estimation.ros_conversions.convert_state_to_odometry_message()`](../state_estimation/ros_conversions.py#L268) · Exact · live estimator output.


$$
\text{pose} = \big(\hat{\mathbf p},\ \mathbf q(\hat{\mathbf R}_{WB})\big)
$$

**Twist, base frame (default).**

$$
\big({}^{B}\mathbf v,\ {}^{B}\boldsymbol\omega\big) = \big(\hat{\mathbf R}_{WB}^\top\hat{\mathbf v},\ \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g\big)
$$

**Twist, world frame.**

$$
\big({}^{W}\mathbf v,\ {}^{W}\boldsymbol\omega\big) = \big(\hat{\mathbf v},\ \hat{\mathbf R}_{WB}(\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g)\big)
$$

**Covariances.**

$$
\boldsymbol\Sigma_{\mathrm{pose}} = \operatorname{blockdiag}(\mathbf P_{pp},\ \mathbf P_{\theta\theta})
$$

$$
\boldsymbol\Sigma_{\mathrm{twist}} = \operatorname{blockdiag}(\mathbf P_{vv}\ \text{in the twist frame},\ \sigma_g^2\,\mathbf I_3)
$$

- Inputs: $(\hat{\mathbf p}, \hat{\mathbf v}, \hat{\mathbf R}_{WB}, \hat{\mathbf b}_g, \mathbf P)$, the `EkfState`: position and velocity (m, m/s, world frame), rotation (3×3), gyro bias (rad/s) and the 27×27 error-state covariance; $\tilde{\boldsymbol\omega} \in \mathbb R^3$ (rad/s), the latest gyro sample, base frame; the stamp (`builtin_interfaces/Time`); the odom and base frame names; the twist frame (`TwistFrame`); $\sigma_g$ (rad/s), the gyro white-noise standard deviation.
- Outputs: $m$, the `nav_msgs/Odometry` message: pose in `odom_frame`, twist in the twist frame, and the two 6×6 covariances (row-major, 36 entries).

<!-- CODE state_estimation/ros_conversions.py convert_state_to_odometry_message -->

```python
def convert_state_to_odometry_message( state : EkfState, gyro : np.ndarray, stamp : Time, odom_frame : str, base_frame : str,
                                       twist_frame : TwistFrame, gyro_noise : float ) -> Odometry:
    """
    Convert the filter estimate to nav_msgs/Odometry.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    gyro : ndarray, shape (3,)
        Latest gyroscope sample, body frame, rad/s.
    stamp : builtin_interfaces.msg.Time
        Stamp of the estimate (the IMU sample's).
    odom_frame : str
        header.frame_id.
    base_frame : str
        child_frame_id.
    twist_frame : TwistFrame
        BASE: twist in base_frame (REP 105); WORLD: twist in odom_frame.
    gyro_noise : float
        Gyroscope white-noise standard deviation, rad/s.

    Returns
    -------
    nav_msgs.msg.Odometry
        Pose in odom_frame, twist in the twist frame, and their covariances.
    """


    # pseudo-code:
    # pose  = ( p, quaternion( R ) ),        Sigma_pose  = compute_pose_covariance( state )
    # twist = compute_twist( state, w_m ),   Sigma_twist = compute_twist_covariance( state, twist_frame, sigma_g )


    linear, angular = compute_twist( state, gyro, twist_frame )


    odometry                 = Odometry()
    odometry.header.stamp    = stamp
    odometry.header.frame_id = odom_frame
    odometry.child_frame_id  = base_frame


    pose                                                                           = odometry.pose.pose
    pose.position.x, pose.position.y, pose.position.z                              = state.position
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = compute_quaternion_from_rotation( state.rotation )
    twist                                                                          = odometry.twist.twist
    twist.linear.x, twist.linear.y, twist.linear.z                                 = linear
    twist.angular.x, twist.angular.y, twist.angular.z                              = angular


    odometry.pose.covariance  = compute_pose_covariance( state ).reshape( -1 ).tolist()
    odometry.twist.covariance = compute_twist_covariance( state, twist_frame, gyro_noise ).reshape( -1 ).tolist()


    return odometry
```

The twist and covariance blocks are computed in [odometry_output](odometry_output.md); the base-frame default follows REP 105, and `twist_frame: world` is what OCS2's `FromOdomTopic` expects.

## 11. Convert odometry to a transform

<a id="convert-odometry-message-to-transform-pseudocode"></a>

[contract:se-odometry-transform](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-odometry-transform) · [`se_fuse` / `pub`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convert-odometry-message-to-transform) · [`state_estimation.ros_conversions.convert_odometry_message_to_transform()`](../state_estimation/ros_conversions.py#L328) · Exact · optional live TF output.


$$
\mathbf T_{\text{frame\_id} \to \text{child\_frame\_id}} = (\mathbf p,\ \mathbf q)
$$

- Inputs: $m$, the `nav_msgs/Odometry` message: header, child frame, position $\mathbf p$ (m) and orientation $\mathbf q$.
- Outputs: $\mathbf T$, the `geometry_msgs/TransformStamped` with the same stamp and frames.

<!-- CODE state_estimation/ros_conversions.py convert_odometry_message_to_transform -->

```python
def convert_odometry_message_to_transform( message : Odometry ) -> TransformStamped:
    """
    Convert an Odometry message to the header.frame_id -> child_frame_id transform.

    Parameters
    ----------
    message : nav_msgs.msg.Odometry
        Odometry.

    Returns
    -------
    geometry_msgs.msg.TransformStamped
        The pose as a transform, with the same stamp and frames.
    """


    # pseudo-code:
    # T = ( header, child_frame_id, translation = position, rotation = orientation )


    transform                = TransformStamped()
    transform.header         = message.header
    transform.child_frame_id = message.child_frame_id
    position                 = message.pose.pose.position
    transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = position.x, position.y, position.z
    transform.transform.rotation                                                                        = message.pose.pose.orientation


    return transform
```

Reusing the header keeps the TF and the odometry topic on one stamp; only [state_estimation_node](state_estimation_node.md) calls it, and only with `publish_tf` on.

## 11b. Convert the external odometry anchor to a transform (added 2026-12-15)

<a id="convert-anchor-transform-to-message-pseudocode"></a>

[contract:se-odometry-anchor-transform-message](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-odometry-anchor-transform-message) · [`se_fuse`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convert-anchor-transform-to-message) · [`state_estimation.ros_conversions.convert_anchor_transform_to_message()`](../state_estimation/ros_conversions.py#L363) · Exact · live with external odometry.


$$
\mathbf T_{W \to O} = \big(\mathbf T_{WO}[0{:}3,\,3],\ \mathbf q(\mathbf T_{WO}[0{:}3,\,0{:}3])\big)
$$

- Inputs: $\mathbf T_{WO}$ (4 x 4, m); the stamp; `odom_frame` $W$; the odometry frame $O$.
- Outputs: the `geometry_msgs/TransformStamped` $W \to O$, quaternion $(w, x, y, z)$ with $w \ge 0$ from `compute_quaternion_from_rotation`.

<!-- CODE state_estimation/ros_conversions.py convert_anchor_transform_to_message -->

```python
def convert_anchor_transform_to_message( transform_world_odom : np.ndarray, stamp : Time, odom_frame : str, odometry_frame : str ) -> TransformStamped:
    # pseudo-code:
    # T = ( stamp, parent = odom_frame, child = odometry_frame, translation = T_WO[ 0:3, 3 ], rotation = quaternion( T_WO[ 0:3, 0:3 ] ) )
    transform                 = TransformStamped()
    transform.header.stamp    = stamp
    transform.header.frame_id = odom_frame
    transform.child_frame_id  = odometry_frame
    translation               = transform.transform.translation
    rotation                  = transform.transform.rotation
    translation.x, translation.y, translation.z = transform_world_odom[ 0:3, 3 ]
    rotation.w, rotation.x, rotation.y, rotation.z = compute_quaternion_from_rotation( transform_world_odom[ 0:3, 0:3 ] )
    return transform
```

Only [state_estimation_node](state_estimation_node.md) `publish_anchor_transform` calls it.

## 12. Convert a ground-truth sample to odometry

$$
\big(t,\ \mathbf p,\ \mathbf q(\mathbf R_{WB}),\ {}^{B}\mathbf v,\ {}^{B}\boldsymbol\omega\big) \mapsto m
$$

$$
\boldsymbol\Sigma_{\mathrm{pose}} = \boldsymbol\Sigma_{\mathrm{twist}} = \mathbf 0
$$

- Inputs: The `GroundTruthSample`: $t$ (s), $\mathbf p \in \mathbb R^3$ (m) and $\mathbf R_{WB}$ (3×3) in the Gazebo world frame, ${}^{B}\mathbf v$ (m/s) and ${}^{B}\boldsymbol\omega$ (rad/s) in the base frame; the world and base frame names.
- Outputs: $m$, the `nav_msgs/Odometry` message, pose in `world_frame`, twist in `base_frame`, covariances zero.

<!-- CODE state_estimation/ros_conversions.py convert_ground_truth_sample_to_odometry_message -->

```python
def convert_ground_truth_sample_to_odometry_message( sample : GroundTruthSample, world_frame : str, base_frame : str ) -> Odometry:
    """
    Convert a ground-truth sample to nav_msgs/Odometry.

    Parameters
    ----------
    sample : GroundTruthSample
        Pose in the Gazebo world frame and twist in the base frame.
    world_frame : str
        header.frame_id.
    base_frame : str
        child_frame_id.

    Returns
    -------
    nav_msgs.msg.Odometry
        Pose in world_frame, twist in base_frame, covariances zero.
    """


    # pseudo-code:
    # pose = ( p, quaternion( R ) ) ; twist = ( v_body, w_body ) ; stamp = t


    odometry                 = Odometry()
    odometry.header.stamp    = convert_seconds_to_stamp( sample.time )
    odometry.header.frame_id = world_frame
    odometry.child_frame_id  = base_frame


    pose                                                                           = odometry.pose.pose
    pose.position.x, pose.position.y, pose.position.z                              = sample.position
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = compute_quaternion_from_rotation( sample.rotation )
    twist                                                                          = odometry.twist.twist
    twist.linear.x, twist.linear.y, twist.linear.z                                 = sample.velocity_body
    twist.angular.x, twist.angular.y, twist.angular.z                              = sample.angular_velocity_body


    return odometry
```

The twist is in the base frame like the estimator's default, so evaluation compares the two directly ([ground_truth](ground_truth.md)).

## 13. Convert the contact flags to the proposed contact message

<a id="convert-contact-flags-to-message-pseudocode"></a>

[contract:se-contact-flags-message](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#contract:se-contact-flags-message) · [`se_corr` · proposed whole-robot contact export after `ccl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convert-contact-flags-to-message) · [`state_estimation.ros_conversions.convert_contact_flags_to_message()`](../state_estimation/ros_conversions.py#L409) · Exact · proposed inactive aggregate-message (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\text{message} = \big(t,\ \mathbf c_{\mathrm{meas}},\ \mathrm{mode}_{\mathrm{meas}}\big)
$$

- Inputs: $\mathbf c_{\mathrm{meas}}$, (4,), bool, FL FR RL RR; $\mathrm{mode}_{\mathrm{meas}}$, int; $t$, `builtin_interfaces/Time`.
- Outputs: Proposed `traversability_aware_legged_interfaces/msg/ContactFlags` (`std_msgs/Header header`, `bool[4] contact`, `uint8 mode`); the type does not exist yet.

<!-- CODE state_estimation/ros_conversions.py convert_contact_flags_to_message -->

```python
def convert_contact_flags_to_message( contact_flags : np.ndarray, contact_mode : int, stamp : Time ) -> object:
    """
    Proposed, not wired. Convert the measured contact flags and mode to a contact message.

    The message type does not exist yet. Proposed:
    traversability_aware_legged_interfaces/msg/ContactFlags with
    std_msgs/Header header, bool[4] contact (FL, FR, RL, RR) and uint8 mode
    (8 c_FL + 4 c_FR + 2 c_RL + c_RR), published per processed IMU sample on
    a proposed topic state_estimation/contact_flags.

    Note (2026-12-06): measured contact is now published per foot as
    traversability_aware_legged_interfaces/msg/MeasuredFootContact on state_estimation/measured_contact
    (StateEstimationNode.foot_force_callback); this whole-robot ContactFlags proposal remains unwired.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_meas (or c_valid), order FL, FR, RL, RR.
    contact_mode : int
        mode_meas from contact.compute_contact_mode.
    stamp : builtin_interfaces.msg.Time
        Stamp of the estimate (the IMU sample's).

    Returns
    -------
    object
        The proposed ContactFlags message: until that type exists, a types.SimpleNamespace
        with its fields header (std_msgs/Header), contact (list of 4 bool) and mode (int).

    Notes
    -----
    message = ( header.stamp = t, contact = c_meas, mode = mode_meas ).
    Review: the message design (add float64[4] confidence?), measured or
    valid flags, the topic name, and adding the interfaces package to package.xml.
    """


    # pseudo-code:
    # message = ( header.stamp = stamp, contact = ( c_FL, c_FR, c_RL, c_RR ), mode = mode_meas )
    #
    # The ContactFlags type does not exist, so the message is a SimpleNamespace with its proposed fields
    # ( std_msgs/Header header, bool[4] contact, uint8 mode ) until the interface is added.


    return SimpleNamespace( header  = Header( stamp = stamp ),
                            contact = [ bool( flag ) for flag in contact_flags ],
                            mode    = int( contact_mode ) )
```

No `.msg` file was created; see [proposed_stubs.md](../docs/proposed_stubs.md). Source: `03_odometry_fusion_and_output.md`, \"Output assembly\"; `state_output_review.md` §5. Implemented choice (review): the `ContactFlags` type does not exist, so the function returns a `types.SimpleNamespace` with the proposed fields (`std_msgs/Header` header, list of four bool, int mode); replace it with the message class once the interface is added.

## 14. Convert external odometry to a pose and covariance

<a id="convert-odometry-message-to-pose-pseudocode"></a>

[contract:se-external-odometry-message](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-external-odometry-message) · [`se_fuse` · proposed external pose admission before `ts`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convert-odometry-message-to-pose) · [`state_estimation.ros_conversions.convert_odometry_message_to_pose()`](../state_estimation/ros_conversions.py#L461) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
(t,\ \mathbf p_{\mathrm{odo}},\ \mathbf R(\mathbf q_{\mathrm{odo}}),\ \boldsymbol\Sigma_{\mathrm{odo}})
$$

- Inputs: `nav_msgs/msg/Odometry` (external visual- or lidar-inertial odometry).
- Outputs: $t$, s; $\mathbf p_{\mathrm{odo}}$, (3,), m; $\mathbf R$, (3, 3); $\boldsymbol\Sigma_{\mathrm{odo}}$, (6, 6).

<!-- CODE state_estimation/ros_conversions.py convert_odometry_message_to_pose -->

```python
def convert_odometry_message_to_pose( message : Odometry ) -> tuple[ float, np.ndarray, np.ndarray, np.ndarray ]:
    """
    Proposed, not wired. Convert an external odometry message to its stamp, pose and pose covariance.

    Parameters
    ----------
    message : nav_msgs.msg.Odometry
        External (visual- or lidar-inertial) odometry.

    Returns
    -------
    tuple[ float, np.ndarray, np.ndarray, np.ndarray ]
        Stamp (s); position (3,) in header.frame_id, m; rotation (3, 3),
        header.frame_id <- child_frame_id; pose covariance (6, 6) as in the message.

    Notes
    -----
    ( t, p_odo, R( q_odo ), Sigma_odo ) with q in (w, x, y, z) order and
    Sigma_odo the row-major 36-entry pose.covariance.
    Review: the input topic and the proposed callback name (external_odometry_callback in the node).
    """


    # pseudo-code:
    # t = stamp( message ) ; p = pose.position ; R = rotation( pose.orientation ) ; Sigma = reshape( pose.covariance, 6, 6 )


    pose       = message.pose.pose
    stamp      = convert_stamp_to_seconds( message )
    position   = np.array( [ pose.position.x, pose.position.y, pose.position.z ] )
    rotation   = compute_rotation_from_quaternion( np.array( [ pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z ] ) )
    covariance = np.asarray( message.pose.covariance, dtype = float ).reshape( 6, 6 )


    return stamp, position, rotation, covariance
```

Input of [odometry_fusion](odometry_fusion.md); the subscription is not added. Source: odometry-fusion diagram data object \"External Odometry\". Implemented as written; the covariance is returned in the message's own coordinates (`compute_odometry_covariance_in_world` rotates it), and the quaternion is normalized by `compute_rotation_from_quaternion`.

## Sources

- T. Foote and M. Purvis, *REP 103: Standard Units of Measure and Coordinate Conventions*, ROS Enhancement Proposal, 2010, https://www.ros.org/reps/rep-0103.html
- W. Meeussen, *REP 105: Coordinate Frames for Mobile Platforms*, ROS Enhancement Proposal, 2010, https://www.ros.org/reps/rep-0105.html
- Open Robotics, `nav_msgs/msg/Odometry` message definition, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg
- Open Robotics, `sensor_msgs/msg/Imu` and `sensor_msgs/msg/JointState` message definitions, ROS 2 common_interfaces (Jazzy), https://github.com/ros2/common_interfaces/tree/jazzy/sensor_msgs/msg
- legubiao, quadruped_ros2_control (`unitree_guide_controller`, `control_input_msgs`, `go2_description`, Gazebo playground), https://github.com/legubiao/quadruped_ros2_control
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md (Odometry fusion and output)
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (Our error-state EKF)
- Go2 equation reference, 00_foundations/01_notation_and_frames.md (Notation, frames and rotations)
- [overview.md](../docs/overview.md), the package overview: method, results and assumptions
- [team_integration.md](../docs/team_integration.md), topics, frames and options for the team integration
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly", and [state_output_review.md](../docs/state_output_review.md) §5 (contact output, external odometry input; proposed stubs).

## Notes

- The equation reference's output assembly exports OCS2's 36-entry rigid-body state with a world-frame angular velocity; this file instead publishes `nav_msgs/Odometry`, with the twist in the base frame unless `twist_frame` is `world`.
- Blocks 13-14 are proposed functions, implemented 2026-12-06 but not wired (nothing calls them); the contact message type does not exist yet, so block 13 returns a `types.SimpleNamespace` with the proposed fields; see [proposed_stubs.md](../docs/proposed_stubs.md).
