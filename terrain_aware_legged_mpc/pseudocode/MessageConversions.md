# MessageConversions

[`MessageConversions.hpp`](../include/terrain_aware_legged_mpc/MessageConversions.hpp)

![MPC](../../docs/diagrams/components/MPC/mpc.svg)

## 1. Convert a time stamp to seconds

$$
t = t_{\mathrm{sec}} + 10^{-9}\,t_{\mathrm{nanosec}}
$$

- Inputs: `builtin_interfaces/Time`, seconds $t_{\mathrm{sec}}$ and nanoseconds $t_{\mathrm{nanosec}}$.
- Outputs: $t$ (s).

```cpp
double convertTimeToSeconds( const builtin_interfaces::msg::Time & stamp )
{


    // pseudo-code:
    // t = sec + nanosec * 1e-9
}
```

Every time in the MPC comes from message stamps, so the MPC and WBC nodes must share one clock (`use_sim_time` under Gazebo).

## 1a. Find each model joint in the message

$$
n_j = \text{index of joint name } j \text{ in } \texttt{message.name}, \qquad j = 0, \dots, 11
$$

- Inputs: the joint names of the message; the 12 model joint names.
- Outputs: $n_j$, the message index of each model joint; an error naming the first missing joint.

```cpp
std::vector<std::size_t> getMessageJointIndices( const std::vector<std::string> & messageJointNames,
                                                 const std::vector<std::string> & jointNames )
{


    // pseudo-code:
    // for each model joint j:
    //     n[ j ] = index of jointNames[ j ] in messageJointNames
    //     if jointNames[ j ] is missing: error naming the joint
}
```

Reorder only, no values read; throws `std::runtime_error`, and the node drops that message with a throttled warning.

## 2. Reorder the joint states into the model's joint order

$$
q_{j}[j] = \texttt{position}[n_j], \qquad \dot q_{j}[j] = \texttt{velocity}[n_j], \qquad n_j = \text{index of joint name } j \text{ in the message}
$$

- Inputs: `sensor_msgs/JointState`, joints in any order; the 12 model joint names.
- Outputs: $\mathbf q_j$ (rad) and $\dot{\mathbf q}_j$ (rad/s), order FL, FR, RL, RR (hip, thigh, calf).

```cpp
JointVectors convertJointStateMessageToJointVectors( const sensor_msgs::msg::JointState & message,
                                                     const std::vector<std::string> &     jointNames )
{


    // pseudo-code:
    // if message.position or message.velocity is shorter than message.name: error
    //
    // n = getMessageJointIndices( message.name, jointNames )
    // for each model joint j:
    //     q_j[ j ]    = message.position[ n[ j ] ]
    //     qdot_j[ j ] = message.velocity[ n[ j ] ]
}
```

The joint order of the message is not guaranteed, so joints are matched by name, never by position; a missing joint, position or velocity throws `std::runtime_error` instead of reading past the end.

## 3. Compute ZYX Euler angles from a quaternion

$$
\psi = \operatorname{atan2}\big(2(wz + xy),\ 1 - 2(y^2 + z^2)\big), \qquad \theta = \arcsin\big(2(wy - zx)\big), \qquad \phi = \operatorname{atan2}\big(2(wx + yz),\ 1 - 2(x^2 + y^2)\big)
$$

- Inputs: the unit quaternion $(w, x, y, z)$ of the base in W.
- Outputs: $\boldsymbol\theta_b = (\psi, \theta, \phi)$ (rad).

```cpp
Eigen::Vector3d convertQuaternionToZyxEulerAngles( const Eigen::Quaterniond & orientation )
{


    // pseudo-code:
    // psi   = atan2( 2*( w*z + x*y ), 1 - 2*( y^2 + z^2 ) )
    // theta = asin( clip( 2*( w*y - z*x ), -1, 1 ) )
    // phi   = atan2( 2*( w*x + y*z ), 1 - 2*( x^2 + y^2 ) )
}
```

**OCS2 equivalent** (not used; same angles away from $\theta = \pm\pi/2$):

```cpp
// pseudo-code:
// theta_b = quaternion.toRotationMatrix().eulerAngles( 2, 1, 0 )
// ocs2::makeEulerAnglesUnique( theta_b )        (ocs2_robotic_tools/common/RotationTransforms.h: theta in [ -pi/2, pi/2 ])
```

The $\arcsin$ argument is clipped to $[-1, 1]$ against rounding; the yaw is unwrapped later, in the observation.

## 3a. Convert ZYX Euler angles to a quaternion

$$
q = q_z(\psi)\, q_y(\theta)\, q_x(\phi), \qquad \mathbf R_{WB} = \mathbf R_z(\psi)\mathbf R_y(\theta)\mathbf R_x(\phi)
$$

- Inputs: $\boldsymbol\theta_b = (\psi, \theta, \phi)$ (rad).
- Outputs: the unit quaternion of the base in W.

```cpp
Eigen::Quaterniond convertZyxEulerAnglesToQuaternion( const Eigen::Vector3d & zyxEulerAngles )
{


    // pseudo-code:
    // q = q_z( psi ) * q_y( theta ) * q_x( phi )        (R_WB = R_z( psi ) R_y( theta ) R_x( phi ))
}
```

The inverse of block 3; OCS2's `getQuaternionFromEulerAnglesZyx` (`ocs2_robotic_tools/common/RotationTransforms.h`) computes the same quaternion.

## 3b. Compute the rotation matrix from ZYX Euler angles

$$
\mathbf R_{WB} = \mathbf R_z(\psi)\,\mathbf R_y(\theta)\,\mathbf R_x(\phi)
$$

- Inputs: $\boldsymbol\theta_b$ (rad).
- Outputs: $\mathbf R_{WB} \in SO(3)$.

```cpp
Eigen::Matrix3d computeRotationMatrixFromZyxEulerAngles( const Eigen::Vector3d & zyxEulerAngles )
{


    // pseudo-code:
    // R_WB = R_z( psi ) * R_y( theta ) * R_x( phi )
}
```

OCS2's `getRotationMatrixFromZyxEulerAngles` (same header) is the same matrix.

## 3c. Convert a rotation matrix to ZYX Euler angles

$$
\psi = \operatorname{atan2}(R_{10}, R_{00}), \qquad \theta = \arcsin(-R_{20}), \qquad \phi = \operatorname{atan2}(R_{21}, R_{22})
$$

- Inputs: $\mathbf R_{WB}$.
- Outputs: $\boldsymbol\theta_b$ (rad), $\theta \in [-\pi/2, \pi/2]$.

```cpp
Eigen::Vector3d convertRotationMatrixToZyxEulerAngles( const Eigen::Matrix3d & rotation )
{


    // pseudo-code:
    // psi   = atan2( R( 1, 0 ), R( 0, 0 ) )
    // theta = asin( clip( -R( 2, 0 ), -1, 1 ) )
    // phi   = atan2( R( 2, 1 ), R( 2, 2 ) )
}
```

The inverse of block 3b; blocks 3, 3a, 3b and 3c round-trip to 1e-12 (`TestMessageConversions`).

## 4. Express a base-frame vector in the world frame W

$$
\mathbf v_W = \mathbf R_{WB}(w, x, y, z)\,\mathbf v_B
$$

- Inputs: the base orientation quaternion; $\mathbf v_B$, a vector in the base frame.
- Outputs: $\mathbf v_W$, the same vector in W.

```cpp
Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Quaterniond & orientation,
                                         const Eigen::Vector3d &    vector )
{


    // pseudo-code:
    // v_W = R_WB( quaternion ) * v_B
}
```

`nav_msgs/Odometry` gives its twist in `child_frame_id` (the base), while the rigid-body state needs $\boldsymbol\omega_W$ and $\dot{\mathbf p}_b$ in W.

## 4a. Rotate a base-frame vector into W, rotation as a matrix

$$
\mathbf v_W = \mathbf R_{WB}\,\mathbf v_B
$$

- Inputs: $\mathbf R_{WB}$; $\mathbf v_B$.
- Outputs: $\mathbf v_W$.

```cpp
Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Matrix3d & rotation,
                                         const Eigen::Vector3d & vector )
{


    // pseudo-code:
    // v_W = R_WB * v_B
}
```

An overload of block 4 for callers that already hold $\mathbf R_{WB}$ (block 3b).

## 4b. Rotate a W vector into the base frame

$$
\mathbf v_B = \mathbf R_{WB}^\top\,\mathbf v_W
$$

- Inputs: the base orientation quaternion; $\mathbf v_W$.
- Outputs: $\mathbf v_B$.

```cpp
Eigen::Vector3d rotateWorldVectorToBase( const Eigen::Quaterniond & orientation,
                                         const Eigen::Vector3d &    vector )
{


    // pseudo-code:
    // v_B = R_WB( quaternion )^T * v_W
}
```

The reverse of block 4; no caller in the node yet (a `twist_frame: world` estimator would need it).

## 5. Build the rigid-body state from odometry and joint states

$$
\mathbf s = \big(\boldsymbol\theta_b,\ \mathbf p_b,\ \mathbf q_j,\ \mathbf R_{WB}\boldsymbol\omega_B,\ \mathbf R_{WB}\mathbf v_B,\ \dot{\mathbf q}_j\big) \in \mathbb R^{36}
$$

- Inputs: `nav_msgs/Odometry` (pose in W, twist in the base frame); the joint vectors from block 2.
- Outputs: $\mathbf s$, the rigid-body state in the OCS2 order.

```cpp
RigidBodyState buildRigidBodyState( const nav_msgs::msg::Odometry & odometryMessage,
                                    const JointVectors &            jointVectors )
{


    // pseudo-code:
    // theta_b = convertQuaternionToZyxEulerAngles( odometry.pose.orientation )
    // p_b     = odometry.pose.position
    // omega_W = rotateBaseVectorToWorld( orientation, odometry.twist.angular )        (twist is in child_frame_id)
    // pdot_b  = rotateBaseVectorToWorld( orientation, odometry.twist.linear )
    //
    // s = [ theta_b, p_b, q_j, omega_W, pdot_b, qdot_j ]
}
```

Used while `MpcNode` subscribes to `odom` and `joint_states`; it is replaced by block 6 once the estimator publishes `RigidBodyState`.

## 6. Convert a rigid-body state message

$$
\mathbf s = \texttt{message.state} \in \mathbb R^{36}
$$

- Inputs: `traversability_aware_legged_interfaces/RigidBodyState`.
- Outputs: $\mathbf s$, the rigid-body state.

```cpp
RigidBodyState convertRigidBodyStateMessageToRigidBodyState( const traversability_aware_legged_interfaces::msg::RigidBodyState & message )
{


    // pseudo-code:
    // s = message.state        (36 values, already in the OCS2 order)
}
```

The message already uses the OCS2 order, so this is a plain copy.

## 7. Convert the twist command

$$
\mathbf v_{\mathrm{cmd}} = (v_x,\ v_y), \qquad \omega_{\mathrm{cmd},z} = \omega_z
$$

- Inputs: `geometry_msgs/Twist` from `cmd_vel`.
- Outputs: $\mathbf v_{\mathrm{cmd}}$ (m/s, heading frame) and $\omega_{\mathrm{cmd},z}$ (rad/s).

```cpp
VelocityCommand convertTwistMessageToVelocityCommand( const geometry_msgs::msg::Twist & message )
{


    // pseudo-code:
    // v_cmd        = ( message.linear.x, message.linear.y )        (heading frame)
    // yaw_rate_cmd = message.angular.z
}
```

The vertical velocity and roll and pitch rates of the twist are ignored.

## 7a. Convert the twist command, all six components

$$
\mathbf v_{\mathrm{cmd}} = (v_x, v_y, v_z), \qquad \boldsymbol\omega_{\mathrm{cmd}} = (\omega_x, \omega_y, \omega_z)
$$

- Inputs: `geometry_msgs/Twist` from `cmd_vel`.
- Outputs: `SpatialVelocityCommand`, the components exactly as received.

```cpp
SpatialVelocityCommand convertTwistMessageToSpatialVelocityCommand( const geometry_msgs::msg::Twist & message )
{


    // pseudo-code:
    // v_cmd     = ( message.linear.x, message.linear.y, message.linear.z )
    // omega_cmd = ( message.angular.x, message.angular.y, message.angular.z )
}
```

The command frame is not decided yet (heading frame as in block 7, or the tilted base frame B), so no rotation is applied.

## 8. Convert the gait schedule

$$
\{t_1, \dots, t_n\} = \{\texttt{event\_times}[1], \dots, \texttt{event\_times}[n]\}, \qquad c_{i,k} = \big(\texttt{contacts}[k] \gg (3 - i)\big)\ \&\ 1
$$

- Inputs: `traversability_aware_legged_interfaces/GaitSchedule`: event times (s) and 4-bit contact masks, bit 3 FL to bit 0 RR.
- Outputs: the planned contact schedule: switch times and contact flags per phase.

```cpp
PlannedContactSchedule convertGaitScheduleMessageToPlannedContactSchedule( const traversability_aware_legged_interfaces::msg::GaitSchedule & message )
{


    // pseudo-code:
    // t_w          = message.event_times[ 0 ]          (the stamp: the window starts inside the first phase)
    // switch_times = message.event_times[ 1 : ]
    //
    // for each phase k:
    //     c_k = computeContactFlagsFromMode( message.contacts[ k ] )        (bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR)
}
```

The mask already equals the OCS2 mode number, $8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}$.

## 9. Convert the footholds

$$
\mathbf p_i = (\texttt{data}[3i],\ \texttt{data}[3i + 1],\ \texttt{data}[3i + 2]), \qquad \mathbf n_i = (0, 0, 1), \qquad i = 0, \dots, 3
$$

- Inputs: `std_msgs/Float64MultiArray` from `/foothold_planner/footholds`, 12 values in W.
- Outputs: four footholds, order FL, FR, RL, RR.

```cpp
std::vector<Foothold> convertFootholdsMessageToFootholds( const std_msgs::msg::Float64MultiArray & message )
{


    // pseudo-code:
    // for each foot i ( FL, FR, RL, RR ):
    //     p_i = ( data[ 3*i ], data[ 3*i + 1 ], data[ 3*i + 2 ] )        (W, m)
    //     n_i = ( 0, 0, 1 )        (the message carries no normal)
    //     valid_i = true           (the message carries no validity)
}
```

The normal is a flat-ground placeholder and `isValid` is true; terrain source T2 uses block 9a instead.

## 9a. Convert the foothold plan

$$
\mathbf p_i = \texttt{footholds}[i].\texttt{position}, \qquad \mathbf n_i = \frac{\texttt{footholds}[i].\texttt{normal}}{\lVert\texttt{footholds}[i].\texttt{normal}\rVert}, \qquad i = 0, \dots, 3
$$

- Inputs: `traversability_aware_legged_interfaces/FootholdPlan` from `foothold_planner/foothold_plan`, in W.
- Outputs: four footholds (position, unit normal, validity), order FL, FR, RL, RR.

```cpp
std::vector<Foothold> convertFootholdPlanMessageToFootholds( const traversability_aware_legged_interfaces::msg::FootholdPlan & message )
{


    // pseudo-code:
    // for each foot i ( FL, FR, RL, RR ):
    //     p_i     = message.footholds[ i ].position        (W, m, foot-frame height: the centre of the foot sphere)
    //     n_i     = message.footholds[ i ].normal / | normal |
    //     valid_i = message.footholds[ i ].is_valid        (false: flat-ground fallback, not from the terrain map)
//     unknown_i = message.footholds[ i ].is_unknown    (true: the map had no data there; p_i holds the nominal x, y)
    //
    // the caller checks message.header.frame_id against the odometry frame and keeps message.header.stamp
}
```

Terrain source T2 (REVIEW); one foothold per leg, for that leg's next touchdown, so a horizon spanning two swings of one leg reuses it.

## 10. Convert an OCS2 gait template message

$$
\mathcal G = \big(\{\tau_0 = 0, \tau_1, \dots, \tau_m = T\},\ \{\mathrm{mode}_0, \dots, \mathrm{mode}_{m-1}\}\big)
$$

- Inputs: `ocs2_msgs/ModeSchedule` holding a gait template, as OCS2's gait keyboard publisher sends on `<robot>_mpc_mode_schedule`: event times from 0 to the gait period $T$ (s), and OCS2 mode numbers.
- Outputs: $\mathcal G$, `ocs2::legged_robot::ModeSequenceTemplate`, with one more switching time than modes.

```cpp
ocs2::legged_robot::ModeSequenceTemplate convertModeScheduleMessageToModeSequenceTemplate( const ocs2_msgs::msg::ModeSchedule & message )
{


    // pseudo-code:
    // switchingTimes = message.event_times        (from 0 to the gait period T, s; one more than the modes)
    // modeSequence   = message.mode_sequence      (OCS2 mode numbers, 8*c_FL + 4*c_FR + 2*c_RL + c_RR)
    //
    // the same as ocs2::legged_robot::readModeSequenceTemplateMsg, without depending on ocs2_legged_robot_ros
}
```

Contact schedule option B, the alternative to block 8; [ReferenceManager block 4](ReferenceManager.md#4-build-the-mode-schedule-from-an-ocs2-gait-template) tiles it over the horizon.

## 11. Convert the solved policy to the policy message

<a id="convertmpcpolicytoflattenedcontrollermessage-pseudocode"></a>

[contract:mpc-policy-message](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-policy-message) · [`mpc_mrt` / `publish`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertmpcpolicytoflattenedcontrollermessage) · [`terrain_aware_legged_mpc::convertMpcPolicyToFlattenedControllerMessage()`](../src/MessageConversions.cpp#L396) · Exact · live policy transport.


$$
\pi = \Big(\big\{(t_k,\ \mathbf x_k^*,\ \mathbf u_k^*)\big\}_{k=0}^{N},\ \mathcal M,\ \mathcal O,\ \mathcal T\Big) \ \longrightarrow\ \texttt{MpcFlattenedController}
$$

- Inputs: the solved policy (primal solution, command data, performance indices); the reset epoch and policy sequence.
- Outputs: `ocs2_msgs/MpcFlattenedController`, published on `mpc_policy`.

```cpp
ocs2_msgs::msg::MpcFlattenedController convertMpcPolicyToFlattenedControllerMessage( const MpcPolicy & policy,
                                                                                     std::uint64_t     resetEpoch,
                                                                                     std::uint64_t     policySequence )
{


    // pseudo-code:
    // return ocs2::MPC_ROS_Interface::createMpcPolicyMsg( policy.primalSolution, policy.commandData,
    //                                                     policy.performanceIndices,
    //                                                     resetEpoch, policySequence )
}
```

The WBC node checks the reset epoch and sequence to reject stale or out-of-order policies.

## Sources

- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- ROS 2 Jazzy message definitions: `nav_msgs/Odometry`, `sensor_msgs/JointState`, `geometry_msgs/Twist`, `builtin_interfaces/Time`, https://docs.ros.org/en/jazzy/
- `traversability_aware_legged_interfaces/msg/GaitSchedule.msg` and `RigidBodyState.msg`; `locomotion_reference/src/nodes/MessageConversions.cpp` (footholds layout).
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/01_references_and_observation.md` and `09_mpc/proposed/01_mpc_reference_generator.md`.

## Notes

- No message carries the measured contacts yet.
