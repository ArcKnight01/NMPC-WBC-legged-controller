# MessageConversions

[`MessageConversions.hpp`](../include/locomotion_reference/nodes/MessageConversions.hpp)

![Locomotion Reference](../../docs/diagrams/components/Locomotion_Reference/locomotion_reference.svg)

## 1. Convert a gait schedule message

<a id="convertgaitschedulemessagetocontactschedule-pseudocode"></a>

[contract:locomotion-gait-message-decode](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#contract:locomotion-gait-message-decode) · [`gait_lookup` · proposed message decode before `mask`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertgaitschedulemessagetocontactschedule) · [`locomotion_reference::convertGaitScheduleMessageToContactSchedule()`](../src/nodes/MessageConversions.cpp#L19) · Exact · first-party message boundary.


$$
\mathcal S = (H, \mathbf t, \mathbf c) \leftarrow m
$$

- Inputs: $m$, the `GaitSchedule` message.
- Outputs: $\mathcal S$, its horizon $H$ (s), event times $\mathbf t$ (s, ROS time) and masks $\mathbf c$.

<!-- CODE src/nodes/MessageConversions.cpp convertGaitScheduleMessageToContactSchedule -->

```cpp
ContactSchedule convertGaitScheduleMessageToContactSchedule( const traversability_aware_legged_interfaces::msg::GaitSchedule & message )
{


    // pseudo-code:
    // schedule = ( horizon, event_times, contacts )


    ContactSchedule schedule;
    schedule.horizon    = message.horizon;
    schedule.eventTimes = message.event_times;
    schedule.contacts   = message.contacts;


    return schedule;
}
```

The cores read the schedule only in this ROS-free form.

## 2. Convert a contact schedule into a message

<a id="convertcontactscheduletogaitschedulemessage-pseudocode"></a>

[alg:locomotion-convert-contact-schedule-to-gait-schedule-message](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#alg:locomotion-convert-contact-schedule-to-gait-schedule-message) · [`gait_trot` / `msg`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertcontactscheduletogaitschedulemessage) · [`locomotion_reference::convertContactScheduleToGaitScheduleMessage()`](../src/nodes/MessageConversions.cpp#L39) · Exact · live gait message boundary.


$$
m \leftarrow (t_{stamp}, H, \mathbf t, \mathbf c)
$$

- Inputs: $\mathcal S$, the contact schedule; $t_{stamp}$, the header stamp, equal to $t_0$.
- Outputs: $m$, the message, with no frame.

<!-- CODE src/nodes/MessageConversions.cpp convertContactScheduleToGaitScheduleMessage -->

```cpp
traversability_aware_legged_interfaces::msg::GaitSchedule convertContactScheduleToGaitScheduleMessage( const ContactSchedule &               schedule,
                                                                                                         const builtin_interfaces::msg::Time & stamp )
{


    // pseudo-code:
    // message = ( header.stamp = stamp, horizon, eventTimes, contacts )


    traversability_aware_legged_interfaces::msg::GaitSchedule message;
    message.header.stamp = stamp;
    message.horizon      = schedule.horizon;
    message.event_times  = schedule.eventTimes;
    message.contacts     = schedule.contacts;


    return message;
}
```

A schedule is a timing, not a geometry, so it has no frame_id.

## 3. Convert odometry into the base state

<a id="convertodometrymessagetobasestate-pseudocode"></a>

[contract:locomotion-odometry-base-state](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#contract:locomotion-odometry-base-state) · [`foothold_nominal` · proposed odometry unpack before `filter`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertodometrymessagetobasestate) · [`locomotion_reference::convertOdometryMessageToBaseState()`](../src/nodes/MessageConversions.cpp#L61) · Exact · first-party message boundary.


$$
\mathbf v = R(q)\,\mathbf v_b
$$

$$
\boldsymbol\omega = R(q)\,\boldsymbol\omega_b
$$

- Inputs: $m$, the odometry: position $\mathbf p$ and orientation $q$ in the odom frame; twist $\mathbf v_b$, $\boldsymbol\omega_b$ in the base frame.
- Outputs: $(\mathbf p, q, \mathbf v, \boldsymbol\omega)$, all in the odom frame.

<!-- CODE src/nodes/MessageConversions.cpp convertOdometryMessageToBaseState -->

```cpp
BaseState convertOdometryMessageToBaseState( const nav_msgs::msg::Odometry & message )
{


    // pseudo-code:
    // p = pose position,  q = pose orientation                 odom frame
    // v = q v_body,       w = q w_body                         the twist is in the base frame


    BaseState state;
    state.p = Eigen::Vector3d( message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z );
    state.q = Eigen::Quaterniond( message.pose.pose.orientation.w,     // Eigen takes w first
                                  message.pose.pose.orientation.x,
                                  message.pose.pose.orientation.y,
                                  message.pose.pose.orientation.z );


    const Eigen::Vector3d linearVelocityBody( message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z );
    const Eigen::Vector3d angularVelocityBody( message.twist.twist.angular.x, message.twist.twist.angular.y, message.twist.twist.angular.z );
    state.v = state.q * linearVelocityBody;
    state.w = state.q * angularVelocityBody;


    return state;
}
```

The state estimator publishes its twist in the base frame (`twist_frame: base`), hence the rotation.

## 4. Convert a commanded twist

$$
(\mathbf v, \boldsymbol\omega) \leftarrow m
$$

- Inputs: $m$, the commanded twist, body frame.
- Outputs: the linear (m/s) and angular (rad/s) velocity, body frame.

<!-- CODE src/nodes/MessageConversions.cpp convertTwistMessageToTwist -->

```cpp
Twist convertTwistMessageToTwist( const geometry_msgs::msg::Twist & message )
{


    // pseudo-code:
    // twist = ( linear, angular ), body frame


    Twist twist;
    twist.v = Eigen::Vector3d( message.linear.x, message.linear.y, message.linear.z );
    twist.w = Eigen::Vector3d( message.angular.x, message.angular.y, message.angular.z );


    return twist;
}
```

No rotation: both sides are in the body frame.

## 5. Convert a grid map into a terrain map

<a id="convertgridmaptoterrainmap-pseudocode"></a>

[contract:locomotion-grid-map-coordinate-order](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#contract:locomotion-grid-map-coordinate-order) · [`foothold_terrain_queries` · proposed GridMap unpack before terrain queries](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertgridmaptoterrainmap) · [`locomotion_reference::convertGridMapToTerrainMap()`](../src/nodes/MessageConversions.cpp#L107) · Exact · first-party message boundary.


$$
\mathbf o = \mathbf c_{map} - \tfrac12\,\mathbf L + \tfrac12\,r
$$

$$
(i, j) = \operatorname{round}\!\left(\frac{\mathbf x(r_b, c_b) - \mathbf o}{r}\right)
$$

$$
z(i, j) = m_{\ell_z}(r_b, c_b),\qquad \sigma^2(i, j) = m_{\ell_{\sigma^2}}(r_b, c_b),\qquad \tau(i, j) = m_{\ell_\tau}(r_b, c_b)
$$

- Inputs: the grid map, with centre $\mathbf c_{map}$, length $\mathbf L$ and resolution $r$ (m); $\mathbf x(r_b, c_b)$, the centre of buffer cell $(r_b, c_b)$; the layer names $\ell_z$ (`elevation_layer`, default `elevation`), $\ell_{\sigma^2}$ (`variance_layer`, default `variance`) and $\ell_\tau$ (`traversability_layer`).
- Outputs: the terrain map, with $\mathbf o$ the centre of the minimum-$x$, minimum-$y$ cell; missing variance or traversability layers stay 0×0. The layer names only choose which grid map layer is copied; every cell is placed as above.

<!-- CODE src/nodes/MessageConversions.cpp convertGridMapToTerrainMap -->

```cpp
TerrainMap convertGridMapToTerrainMap( const grid_map::GridMap & gridMap, const std::string & traversabilityLayer,
                                       const std::string & elevationLayer, const std::string & varianceLayer, const std::string & inferredLayer )
{


    // pseudo-code:
    // origin = map centre - length / 2 + resolution / 2            centre of the minimum x, minimum y cell
    // for each buffer index ( r, c ) with a position ( x, y ):
    //     ( i, j ) = round( ( ( x, y ) - origin ) / resolution )
    //     copy layer elevationLayer, varianceLayer and traversabilityLayer of ( r, c ) into elevation, variance and
    //     traversability of ( i, j ); copy the optional inference mask in the same cell order


    const grid_map::Size  size       = gridMap.getSize();
    const int             rows       = size( 0 );
    const int             cols       = size( 1 );
    const double          resolution = gridMap.getResolution();
    const Eigen::Vector2d origin     = gridMap.getPosition() - 0.5 * gridMap.getLength().matrix() + 0.5 * resolution * Eigen::Vector2d::Ones();

    constexpr float nan               = std::numeric_limits<float>::quiet_NaN();
    const bool      hasVariance       = gridMap.exists( "variance" );
    const bool      hasTraversability = gridMap.exists( "traversability" );


    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( rows, cols, nan );
    Eigen::MatrixXf variance, traversability;
    if ( hasVariance )
    {
        variance.setConstant( rows, cols, nan );
    }
    if ( hasTraversability )
    {
        traversability.setConstant( rows, cols, nan );
    }

    const grid_map::Matrix & elevationData      = gridMap.get( "elevation" );
    const grid_map::Matrix * varianceData       = hasVariance ? &gridMap.get( "variance" ) : nullptr;
    const grid_map::Matrix * traversabilityData = hasTraversability ? &gridMap.get( "traversability" ) : nullptr;


    for ( int r = 0; r < rows; ++r )
    {
        for ( int c = 0; c < cols; ++c )
        {
            grid_map::Position position;
            if ( !gridMap.getPosition( grid_map::Index( r, c ), position ) )
            {
                continue;
            }

            const long i = std::lround( ( position.x() - origin.x() ) / resolution );
            const long j = std::lround( ( position.y() - origin.y() ) / resolution );
            if ( i < 0 || i >= rows || j < 0 || j >= cols )
            {
                continue;
            }

            elevation( i, j ) = elevationData( r, c );
            if ( varianceData != nullptr )
            {
                variance( i, j ) = ( *varianceData )( r, c );
            }
            if ( traversabilityData != nullptr )
            {
                traversability( i, j ) = ( *traversabilityData )( r, c );
            }
        }
    }


    return TerrainMap( origin, resolution, elevation, variance, traversability );
}
```

grid_map's index $(0, 0)$ is its maximum corner and its data is a circular buffer; placing each cell by its centre handles both.

## 6. Convert the footholds into a message

$$
m = [\mathbf f_{FL}^\top, \mathbf f_{FR}^\top, \mathbf f_{RL}^\top, \mathbf f_{RR}^\top]
$$

- Inputs: $\mathbf f_i$ (m), the chosen foothold of each leg, odom frame.
- Outputs: $m$, 12 values, with a `legs` (4) by `xyz` (3) layout.

<!-- CODE src/nodes/MessageConversions.cpp convertFootholdsToFootholdsMessage -->

```cpp
std_msgs::msg::Float64MultiArray convertFootholdsToFootholdsMessage( const std::array<FootholdResult, NUM_LEGS> & footholds )
{


    // pseudo-code:
    // data   = [ p_FL, p_FR, p_RL, p_RR ] flattened, x y z per leg
    // layout = legs ( 4, stride 12 ), xyz ( 3, stride 3 )


    std_msgs::msg::Float64MultiArray footholdsMessage;
    footholdsMessage.layout.dim.resize( 2 );
    footholdsMessage.layout.dim[ 0 ].label  = "legs";
    footholdsMessage.layout.dim[ 0 ].size   = NUM_LEGS;
    footholdsMessage.layout.dim[ 0 ].stride = NUM_LEGS * 3;
    footholdsMessage.layout.dim[ 1 ].label  = "xyz";
    footholdsMessage.layout.dim[ 1 ].size   = 3;
    footholdsMessage.layout.dim[ 1 ].stride = 3;


    footholdsMessage.data.reserve( NUM_LEGS * 3 );
    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        footholdsMessage.data.push_back( footholds[ leg ].position.x() );
        footholdsMessage.data.push_back( footholds[ leg ].position.y() );
        footholdsMessage.data.push_back( footholds[ leg ].position.z() );
    }


    return footholdsMessage;
}
```

Row by row: a 4×3 table, row = leg, column = $x\,y\,z$.

## 7. Convert the footholds into a foothold plan message

<a id="convertfootholdstofootholdplanmessage-pseudocode"></a>

[contract:locomotion-foothold-plan-message](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#contract:locomotion-foothold-plan-message) · [`foothold_sel` · proposed foothold message after `lift`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertfootholdstofootholdplanmessage) · [`locomotion_reference::convertFootholdsToFootholdPlanMessage()`](../src/nodes/MessageConversions.cpp#L213) · Exact · first-party message boundary.


$$
m = \big(\text{header}(t_{stamp}, \text{frame}),\ \{(\mathbf f_i,\ \boldsymbol\nu_i,\ \text{valid}_i)\}_{i = FL, FR, RL, RR}\big)
$$

- Inputs: $\mathbf f_i$ (m), the chosen foothold of each leg, odom frame; $\boldsymbol\nu_i$, its unit terrain normal, odom frame; $\text{valid}_i$, `isFromMap`; $t_{stamp}$, the time the plan was computed; the odom frame name.
- Outputs: $m$, a `FootholdPlan` with four `Foothold` entries in the order FL, FR, RL, RR.

<!-- CODE src/nodes/MessageConversions.cpp convertFootholdsToFootholdPlanMessage -->

```cpp
traversability_aware_legged_interfaces::msg::FootholdPlan convertFootholdsToFootholdPlanMessage( const std::array<FootholdResult, NUM_LEGS> & footholds,
                                                                                                   const builtin_interfaces::msg::Time &        stamp,
                                                                                                   const std::string &                          frameId )
{


    // pseudo-code:
    // header           = ( stamp, frameId )
    // footholds[ leg ] = ( position p_leg, normal n_leg, is_valid = isFromMap_leg, is_unknown = isUnknown_leg ),  leg = FL FR RL RR


    traversability_aware_legged_interfaces::msg::FootholdPlan footholdPlanMessage;
    footholdPlanMessage.header.stamp    = stamp;
    footholdPlanMessage.header.frame_id = frameId;


    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        traversability_aware_legged_interfaces::msg::Foothold & foothold = footholdPlanMessage.footholds[ leg ];
        foothold.position.x = footholds[ leg ].position.x();
        foothold.position.y = footholds[ leg ].position.y();
        foothold.position.z = footholds[ leg ].position.z();
        foothold.normal.x   = footholds[ leg ].normal.x();
        foothold.normal.y   = footholds[ leg ].normal.y();
        foothold.normal.z   = footholds[ leg ].normal.z();
        foothold.is_valid   = footholds[ leg ].isFromMap;
    }


    return footholdPlanMessage;
}
```

`is_valid` is false exactly when the selector used the flat-ground fallback, and the normal is then $\mathbf e_z$.

## 8. Convert a footholds message

$$
\mathbf f_i = (m_{3i}, m_{3i+1}, m_{3i+2})
$$

- Inputs: $m$, 12 values, odom frame.
- Outputs: $\mathbf f_i$ (m), FL FR RL RR.

<!-- CODE src/nodes/MessageConversions.cpp convertFootholdsMessageToFootholds -->

```cpp
std::array<Eigen::Vector3d, NUM_LEGS> convertFootholdsMessageToFootholds( const std_msgs::msg::Float64MultiArray & message )
{


    // pseudo-code:
    // p_leg = ( data[ 3 leg ], data[ 3 leg + 1 ], data[ 3 leg + 2 ] )


    std::array<Eigen::Vector3d, NUM_LEGS> positions;
    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        positions[ leg ] = Eigen::Vector3d( message.data[ 3 * leg ], message.data[ 3 * leg + 1 ], message.data[ 3 * leg + 2 ] );
    }


    return positions;
}
```

The inverse of block 6; the caller checks the size first.

## 9. Convert joint states into the joint vector

<a id="convertjointstatemessagetojointvector-pseudocode"></a>

[contract:locomotion-joint-state-admission](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#contract:locomotion-joint-state-admission) · [`swing_ik` · proposed measured joint order before `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertjointstatemessagetojointvector) · [`locomotion_reference::convertJointStateMessageToJointVector()`](../src/nodes/MessageConversions.cpp#L268) · Exact · first-party message boundary.


$$
q_k = m.\text{position}\big[\operatorname{index}(\text{jointNames}_k)\big]
$$

- Inputs: $m$, the joint states, in their own order; the 12 joint names.
- Outputs: $\mathbf q$ (rad) in the `joint_names` order, or nothing when any joint is missing.

<!-- CODE src/nodes/MessageConversions.cpp convertJointStateMessageToJointVector -->

```cpp
std::optional<JointVector> convertJointStateMessageToJointVector( const sensor_msgs::msg::JointState &        message,
                                                                  const std::array<std::string, NUM_JOINTS> & jointNames )
{


    // pseudo-code:
    // for each joint i: q_i = position of the entry named jointNames[ i ]
    // return q only when all 12 were found


    JointVector positions = JointVector::Zero();
    int         found     = 0;

    for ( int i = 0; i < NUM_JOINTS; ++i )
    {
        const auto it = std::find( message.name.begin(), message.name.end(), jointNames[ i ] );
        if ( it == message.name.end() )
        {
            continue;
        }
        const std::size_t index = static_cast<std::size_t>( std::distance( message.name.begin(), it ) );
        if ( index < message.position.size() )
        {
            positions[ i ] = message.position[ index ];
            ++found;
        }
    }


    // only a complete message counts, so a partial one can neither mix old and new angles nor refresh the age
    if ( found != NUM_JOINTS )
    {
        return std::nullopt;
    }


    return positions;
}
```

`/joint_states` is alphabetical, so every joint is matched by name.

## 10. Convert the joint vector into a message

<a id="convertjointvectortojointpositionsmessage-pseudocode"></a>

[contract:locomotion-joint-target-message](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#contract:locomotion-joint-target-message) · [`swing_ik` · proposed custom joint target output after `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertjointvectortojointpositionsmessage) · [`locomotion_reference::convertJointVectorToJointPositionsMessage()`](../src/nodes/MessageConversions.cpp#L310) · Exact · first-party message boundary.


$$
m = \mathbf q
$$

- Inputs: $\mathbf q$ (rad), 12 angles in the `joint_names` order.
- Outputs: $m$, with a one-dimensional `joints` (12) layout.

<!-- CODE src/nodes/MessageConversions.cpp convertJointVectorToJointPositionsMessage -->

```cpp
std_msgs::msg::Float64MultiArray convertJointVectorToJointPositionsMessage( const JointVector & jointPositions )
{


    // pseudo-code:
    // data   = the 12 angles in the joint_names order
    // layout = joints ( 12, stride 12 )


    std_msgs::msg::Float64MultiArray message;
    message.layout.dim.resize( 1 );
    message.layout.dim[ 0 ].label  = "joints";
    message.layout.dim[ 0 ].size   = NUM_JOINTS;
    message.layout.dim[ 0 ].stride = NUM_JOINTS;
    message.data.assign( jointPositions.data(), jointPositions.data() + NUM_JOINTS );


    return message;
}
```

The `joint_names` order is the order of `/effort_controller/commands`.

## Sources

- P. Fankhauser, R. Diethelm, "grid_map," https://github.com/ANYbotics/grid_map
- [`GaitSchedule.msg`](../../interfaces/traversability_aware_legged_interfaces/msg/GaitSchedule.msg), the schedule contract.
- [`FootholdPlan.msg`](../../interfaces/traversability_aware_legged_interfaces/msg/FootholdPlan.msg) and [`Foothold.msg`](../../interfaces/traversability_aware_legged_interfaces/msg/Foothold.msg), the foothold plan contract.

## Notes

- Only `nodes/` includes message types; these functions are where they meet the cores' plain types.
