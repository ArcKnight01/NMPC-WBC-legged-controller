# Design

Wraps the ROS-free cores in the three composable ROS 2 nodes and converts between their messages and the core types.

Each node is a component registered with `rclcpp_components`, with a standalone executable of the same name. Its subscription callbacks only convert and store; one timer does the work. The per-function walkthroughs are in [`pseudocode/`](../../../pseudocode/GaitScheduler.md), and the system view in the [companion documents](../../../docs/README.md).

## File Structure

```text
nodes/
├── design.md
├── GaitScheduler.hpp            (src/nodes/GaitScheduler.cpp)
├── FootholdPlanner.hpp          (src/nodes/FootholdPlanner.cpp)
├── SwingLegControllerNode.hpp   (src/nodes/SwingLegControllerNode.cpp)
└── MessageConversions.hpp       (src/nodes/MessageConversions.cpp)
```

## Topics

### Classes

- [`GaitScheduler`](#gaitscheduler): Publishes the trot's contact schedule.
- [`FootholdPlanner`](#footholdplanner): Publishes where each foot lands at its next touchdown.
- [`SwingLegControllerNode`](#swinglegcontrollernode): Publishes the joint angle references of the legs.

### Functions

- [`convertGaitScheduleMessageToContactSchedule()`](#locomotion_referenceconvertgaitschedulemessagetocontactschedule): Converts a `GaitSchedule` message into a contact schedule.
- [`convertContactScheduleToGaitScheduleMessage()`](#locomotion_referenceconvertcontactscheduletogaitschedulemessage): Converts a contact schedule into a `GaitSchedule` message.
- [`convertOdometryMessageToBaseState()`](#locomotion_referenceconvertodometrymessagetobasestate): Converts odometry into a base state in the odom frame.
- [`convertTwistMessageToTwist()`](#locomotion_referenceconverttwistmessagetotwist): Converts a commanded twist.
- [`convertGridMapToTerrainMap()`](#locomotion_referenceconvertgridmaptoterrainmap): Converts a grid map into a terrain map.
- [`convertFootholdsToFootholdsMessage()`](#locomotion_referenceconvertfootholdstofootholdsmessage): Converts the chosen footholds into the footholds message.
- [`convertFootholdsToFootholdPlanMessage()`](#locomotion_referenceconvertfootholdstofootholdplanmessage): Converts the chosen footholds, their terrain normals and validity into the foothold plan message.
- [`convertFootholdsMessageToFootholds()`](#locomotion_referenceconvertfootholdsmessagetofootholds): Converts a footholds message into one position per leg.
- [`convertJointStateMessageToJointVector()`](#locomotion_referenceconvertjointstatemessagetojointvector): Converts joint states into the 12 angles in the `joint_names` order.
- [`convertJointVectorToJointPositionsMessage()`](#locomotion_referenceconvertjointvectortojointpositionsmessage): Converts the 12 angles into the joint positions message.

## Classes

### GaitScheduler

Publishes the trot's contact masks over one period from now.

**Declaration:** `class GaitScheduler`

**Files:** [GaitScheduler.hpp](GaitScheduler.hpp), [GaitScheduler.cpp](../../../src/nodes/GaitScheduler.cpp)

**Inherits from:** `rclcpp::Node`

#### Constructors

- [`explicit GaitScheduler(const rclcpp::NodeOptions & options)`](#gaitschedulergaitscheduler): Loads the gait, refuses any gait but the trot and starts the timer.

#### Private Properties

- `period` (`double`): `gait.period`, $T$, s. Default 0.6.
- `dutyFactor` (`double`): `gait.duty_factor`, $\beta$. Default 0.5.
- `phi` (`std::vector<double>`): `gait.phi`, phase offsets FL FR RL RR. Default $[0, 0.5, 0.5, 0]$.
- `publishPeriod` (`double`): `publish_period`, s. Default 0.01.
- `gaitSchedulePublisher` (`rclcpp::Publisher<GaitSchedule>::SharedPtr`): `~/gait_schedule`, reliable, depth 1.
- `scheduleTimer` (`rclcpp::TimerBase::SharedPtr`): Runs `scheduleTimerCallback` every `publishPeriod` on the node clock.

#### Private Methods

- [`scheduleTimerCallback()`](#gaitschedulerscheduletimercallback) → `void`: Builds and publishes the trot schedule.

### FootholdPlanner

Plans where each foot lands at its next touchdown: the Raibert foothold in the heading frame, moved onto the terrain map.

**Declaration:** `class FootholdPlanner`

**Files:** [FootholdPlanner.hpp](FootholdPlanner.hpp), [FootholdPlanner.cpp](../../../src/nodes/FootholdPlanner.cpp)

**Inherits from:** `rclcpp::Node`

#### Constructors

- [`explicit FootholdPlanner(const rclcpp::NodeOptions & options)`](#footholdplannerfootholdplanner): Loads the parameters, builds the cores and creates the subscriptions, publishers and timer.

#### Private Properties

- `planningPeriod` (`double`): `planning_period`, s. Default 0.01.
- `velocityFilterTime` (`double`): `raibert.velocity_filter_time`, $\tau$, s. Default 0.5.
- `nominalHeight` (`double`): `raibert.nominal_height`, $h$, m. Default 0.35.
- `inputTimeout` (`double`): `input_timeout`, s: no footholds when the schedule or odometry is older. Default 0.1.
- `cmdVelTimeout` (`double`): `cmd_vel_timeout`, s: an older command means standing still. Default 0.5.
- `terrainTimeout` (`double`): `terrain_timeout`, s: an older map means flat ground. Default 2.0.
- `raibertHeuristics` (`std::unique_ptr<RaibertHeuristics>`): Nominal footholds.
- `footholdSelector` (`std::unique_ptr<FootholdSelector>`): Terrain-aware selection, from `selector.*`.
- `terrain`, `emptyTerrain` (`std::shared_ptr<const TerrainMap>`): The latest map, and the empty map used while it is stale.
- `latestGaitSchedule` (`std::optional<ContactSchedule>`), `latestOdometry` (`std::optional<BaseState>`, odom frame), `latestCmdVel` (`std::optional<Twist>`, body frame): The latest converted inputs.
- `odometryFrameId` (`std::string`): Frame of the odometry, compared with the map's and used as the foothold plan's frame.
- `gaitScheduleTime`, `odometryTime`, `cmdVelTime`, `terrainTime` (`rclcpp::Time`): Arrival times on the node clock; zero until the first message.
- `hasWarnedTerrainFrame` (`bool`): Whether the frame mismatch has been reported.
- `filteredBaseVelocity` (`Eigen::Vector3d`): $\mathbf v_f$, odom frame, horizontal.
- `previousSelections` (`std::array<std::optional<Eigen::Vector2d>, NUM_LEGS>`): Last selection per leg; reset while the leg stands.
- `latestFootholds` (`std::array<FootholdResult, NUM_LEGS>`): The latest plan, odom frame.
- `gaitScheduleSubscription`, `odometrySubscription`, `cmdVelSubscription`, `terrainSubscription`: Reliable, depth 1 (`cmd_vel` depth 10).
- `footholdsPublisher` (`rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr`): `~/footholds`, reliable, depth 1.
- `footholdPlanPublisher` (`rclcpp::Publisher<traversability_aware_legged_interfaces::msg::FootholdPlan>::SharedPtr`): `~/foothold_plan` (`foothold_plan_topic`), reliable, depth 1.
- `planningTimer` (`rclcpp::TimerBase::SharedPtr`): Runs `planningTimerCallback` every `planningPeriod` on the node clock.

#### Private Methods

- `gaitScheduleCallback(const GaitSchedule::SharedPtr message)` → `void`: Stores the converted schedule and its arrival time.
- `odometryCallback(const nav_msgs::msg::Odometry::SharedPtr message)` → `void`: Stores the converted base state, its frame and its arrival time.
- `cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr message)` → `void`: Stores the converted command and its arrival time.
- [`terrainCallback(const grid_map_msgs::msg::GridMap::SharedPtr message)`](#footholdplannerterraincallback) → `void`: Converts and stores the map.
- [`planningTimerCallback()`](#footholdplannerplanningtimercallback) → `void`: Plans and publishes the four footholds and the foothold plan.
- `computeAge(const rclcpp::Time & arrival) const` → `double`: Age of an input, s; infinite when it never arrived.

### SwingLegControllerNode

Turns the footholds into joint angle references: a swing curve for each swing leg and a held foot for each stance leg, through Pinocchio inverse kinematics.

**Declaration:** `class SwingLegControllerNode`

**Files:** [SwingLegControllerNode.hpp](SwingLegControllerNode.hpp), [SwingLegControllerNode.cpp](../../../src/nodes/SwingLegControllerNode.cpp)

**Inherits from:** `rclcpp::Node`

#### Constructors

- [`explicit SwingLegControllerNode(const rclcpp::NodeOptions & options)`](#swinglegcontrollernodeswinglegcontrollernode): Loads the parameters and the robot model and creates the publisher, subscriptions and timer.

#### Private Properties

- `controlPeriod` (`double`): `control_period`, s. Default 0.005.
- `swingTimeFraction` (`double`): `swing_time_fraction`, $\phi$. Default 0.85.
- `inputTimeout` (`double`): `input_timeout`, s: nothing is published when any input is older. Default 0.1.
- `inverseKinematicsWarnResidual` (`double`): `ik.warn_residual`, m. Default 0.01.
- `jointNames` (`std::array<std::string, NUM_JOINTS>`): `joint_names`, from `geometry.yaml`.
- `robotKinematics` (`std::unique_ptr<RobotKinematics>`): The URDF model and the inverse kinematics.
- `swingTrajectory` (`std::unique_ptr<SwingTrajectory>`): The swing curve with `swing.height`, default 0.08 m.
- `latestGaitSchedule` (`std::optional<ContactSchedule>`), `latestOdometry` (`std::optional<BaseState>`), `footholds` (`std::optional<std::array<Eigen::Vector3d, NUM_LEGS>>`), `measuredJointPositions` (`JointVector`): The latest converted inputs.
- `gaitScheduleTime`, `footholdsTime`, `odometryTime`, `jointStatesTime` (`rclcpp::Time`): Arrival times on the node clock.
- `isSwinging` (`std::array<bool, NUM_LEGS>`), `liftOffTimes` (`std::array<double, NUM_LEGS>`), `liftOffPositions`, `lastSwingTargets` (`std::array<Eigen::Vector3d, NUM_LEGS>`), `plantedPositions` (`std::array<std::optional<Eigen::Vector3d>, NUM_LEGS>`): Per-leg swing state, odom frame.
- `gaitScheduleSubscription`, `footholdsSubscription`, `odometrySubscription` (reliable, depth 1), `jointStatesSubscription` (reliable, depth 10).
- `jointPositionsPublisher` (`rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr`): `~/joint_positions`, reliable, depth 1.
- `controlTimer` (`rclcpp::TimerBase::SharedPtr`): Runs `controlTimerCallback` every `controlPeriod` on the node clock.

#### Private Methods

- `gaitScheduleCallback(const GaitSchedule::SharedPtr message)` → `void`: Stores the converted schedule and its arrival time.
- `footholdsCallback(const std_msgs::msg::Float64MultiArray::SharedPtr message)` → `void`: Stores the footholds; a message without 12 values is ignored.
- `odometryCallback(const nav_msgs::msg::Odometry::SharedPtr message)` → `void`: Stores the converted base state and its arrival time.
- `jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr message)` → `void`: Stores the 12 angles by name, only when all are present.
- [`controlTimerCallback()`](#swinglegcontrollernodecontroltimercallback) → `void`: Computes and publishes the 12 joint references.
- `computeAge(const rclcpp::Time & arrival) const` → `double`: Age of an input, s; infinite when it never arrived.

## Functions

### GaitScheduler::GaitScheduler

Loads the gait parameters, refuses any gait but the trot, and creates the publisher and the timer.

**Files:** [GaitScheduler.hpp](GaitScheduler.hpp), [GaitScheduler.cpp](../../../src/nodes/GaitScheduler.cpp)

**Declaration:**

```cpp
explicit GaitScheduler( const rclcpp::NodeOptions & options );
```

#### Parameters

- `options` (`const rclcpp::NodeOptions &`): Node options; a component container passes its own.

#### Exceptions

- `std::invalid_argument`: `gait.period` $\le 0$, or `isTrotGait( gait.duty_factor, gait.phi )` is false.

#### Algorithmic Pseudocode

```text
T, beta, phi, publishPeriod, topic = declared parameters
if T <= 0 or not isTrotGait( beta, phi )
    throw invalid_argument
create the publisher on topic and the timer every publishPeriod
```

### GaitScheduler::scheduleTimerCallback

Builds the trot schedule from the current time and publishes it.

**Files:** [GaitScheduler.hpp](GaitScheduler.hpp), [GaitScheduler.cpp](../../../src/nodes/GaitScheduler.cpp)

**Declaration:**

```cpp
void scheduleTimerCallback();
```

#### Mathematical Pseudocode

```text
t = now
publish convertContactScheduleToGaitScheduleMessage( buildTrotSchedule( t, T ), t )
```

### FootholdPlanner::FootholdPlanner

Loads the parameters, builds the Raibert heuristic and the selector, and creates the subscriptions, the publishers and the timer.

**Files:** [FootholdPlanner.hpp](FootholdPlanner.hpp), [FootholdPlanner.cpp](../../../src/nodes/FootholdPlanner.cpp)

**Declaration:**

```cpp
explicit FootholdPlanner( const rclcpp::NodeOptions & options );
```

#### Parameters

- `options` (`const rclcpp::NodeOptions &`): Node options; a component container passes its own.

#### Exceptions

- `std::invalid_argument`: A `geometry.nominal_foot_offsets` entry is not `[x, y]` (for example when `geometry.yaml` is not loaded).

#### Algorithmic Pseudocode

```text
declare and read planning_period, raibert.velocity_filter_time, the three timeouts and the six topics ( footholds.yaml )

foreach leg
    offset = geometry.nominal_foot_offsets.<leg> ( geometry.yaml )
    if offset is not [ x, y ]
        throw std::invalid_argument
    hip_leg = offset

h = raibert.nominal_height
declare and read the selector.* tuning

raibertHeuristics = RaibertHeuristics( hip, h )
footholdSelector  = FootholdSelector( selector.* )
terrain           = emptyTerrain = empty map

create the four subscriptions, the footholds and foothold plan publishers and the planning timer ( every planning_period, node clock )
```

### FootholdPlanner::terrainCallback

Converts the elevation map into a terrain map and stores it with its arrival time.

**Files:** [FootholdPlanner.hpp](FootholdPlanner.hpp), [FootholdPlanner.cpp](../../../src/nodes/FootholdPlanner.cpp)

**Declaration:**

```cpp
void terrainCallback( const grid_map_msgs::msg::GridMap::SharedPtr message );
```

#### Parameters

- `message` (`const grid_map_msgs::msg::GridMap::SharedPtr`): Grid map with an `elevation` layer and optional `variance` and `traversability` layers, odom frame.

#### Algorithmic Pseudocode

```text
gridMap = message's elevation, variance and traversability layers
if the conversion fails or there is no elevation layer
    warn ( throttled ) and return
if the map frame differs from the odometry frame and this was not reported
    warn once
terrain = convertGridMapToTerrainMap( gridMap ),  terrainTime = now
```

#### Assumptions and Limitations

- Matching frame names is necessary, not sufficient: elevation mapping's odom → base transform must come from the same source as the odometry topic.

### FootholdPlanner::planningTimerCallback

Plans and publishes the footholds of all four legs from the latest inputs, then the foothold plan with their terrain normals and validity.

**Files:** [FootholdPlanner.hpp](FootholdPlanner.hpp), [FootholdPlanner.cpp](../../../src/nodes/FootholdPlanner.cpp)

**Declaration:**

```cpp
void planningTimerCallback();
```

#### Mathematical Formulation

**Heading-frame state**

$$
\tilde{\mathbf x} = \big(\mathbf p,\ q_\psi,\ \mathbf v_f\big)
$$

**World nominal foothold**

$$
\mathbf n_i = \mathbf p + R(q_\psi)\,\mathbf p_i^{\mathrm{nom}}(\mathbf v_{cmd}, \tilde{\mathbf x}, T_{st})
$$

**Chosen foothold**

$$
\mathbf f_i = \operatorname{solveFoothold}\big(\mathbf n_{i,xy},\ \mathcal M,\ \mathbf s_i,\ p_z - h\big)
$$

$q_\psi$ from `computeHeadingOrientation`, $\mathbf v_f$ from `computeFilteredBaseVelocity`, $T_{st}$ from `computeStanceDuration`, $\mathbf p_i^{\mathrm{nom}}$ from `computeNominalFootholds`.

#### Algorithmic Pseudocode

```text
if the schedule or the odometry is missing or older than inputTimeout
    return
map   = terrain, or emptyTerrain when older than terrainTimeout
v_f   = computeFilteredBaseVelocity( v_f, v, planningPeriod, tau )
v_cmd = latestCmdVel, or zero when missing or older than cmdVelTimeout
foreach leg i
    f_i = solveFoothold( n_i.xy, map, previous_i, p_z - h )
    previous_i = nothing if leg i is in stance now, else f_i.xy
publish convertFootholdsToFootholdsMessage( f )
frame = odometryFrameId, or "odom" when it is empty
publish convertFootholdsToFootholdPlanMessage( f, now, frame )
```

### SwingLegControllerNode::SwingLegControllerNode

Loads the parameters and the robot model, and creates the publisher, the subscriptions and the timer.

**Files:** [SwingLegControllerNode.hpp](SwingLegControllerNode.hpp), [SwingLegControllerNode.cpp](../../../src/nodes/SwingLegControllerNode.cpp)

**Declaration:**

```cpp
explicit SwingLegControllerNode( const rclcpp::NodeOptions & options );
```

#### Parameters

- `options` (`const rclcpp::NodeOptions &`): Node options; a component container passes its own.

#### Exceptions

- `std::invalid_argument`: `joint_names` does not list 12 joints, `foot_frames` does not list 4 feet, or a joint or frame is not in the URDF (from `RobotKinematics`).

#### Algorithmic Pseudocode

```text
declare and read control_period, swing_time_fraction, input_timeout, ik.warn_residual, swing.height and the five topics ( swing.yaml )

urdfPath = urdf_path
if urdfPath is empty
    urdfPath = go2_description's urdf/robot.urdf

if joint_names ( geometry.yaml ) does not list 12 joints
    throw std::invalid_argument
if foot_frames does not list 4 feet
    throw std::invalid_argument

declare and read the ik.* settings

robotKinematics = RobotKinematics( urdfPath, joint names, foot frames, IK settings )      // throws when a joint or frame is not in the URDF
swingTrajectory = SwingTrajectory( swing.height )

create the joint positions publisher, the four subscriptions and the control timer ( every control_period, node clock )
```

### SwingLegControllerNode::controlTimerCallback

Computes and publishes the 12 joint angle references from the latest inputs.

**Files:** [SwingLegControllerNode.hpp](SwingLegControllerNode.hpp), [SwingLegControllerNode.cpp](../../../src/nodes/SwingLegControllerNode.cpp)

**Declaration:**

```cpp
void controlTimerCallback();
```

#### Mathematical Formulation

**Swing duration and time**

$$
T_{sw,i} = \max\big((t_{td,i} - t_{lo,i})\,\phi,\ \Delta t\big)
$$

$$
t_{sw,i} = \min(t - t_{lo,i},\ T_{sw,i})
$$

**Swing target**

$$
\mathbf x_i = \mathbf p_{\mathrm{swing}}\big(\mathbf p_{lo,i},\ \mathbf f_i,\ t_{sw,i},\ T_{sw,i}\big)
$$

**Joint reference**

$$
\mathbf q_i = \operatorname{IK}_i\Big(R(q)^{-1}(\mathbf x_i - \mathbf p),\ \mathbf q_{meas}\Big)
$$

#### Algorithmic Pseudocode

```text
if any input is missing or older than inputTimeout
    return
q = measured angles
foreach leg i
    if leg i is in stance now
        if it was swinging: planted_i = lastSwingTarget_i, isSwinging_i = false
        target = planted_i ( nothing before the first swing )
    else
        if it was standing: t_lo_i = t, p_lo_i = planted_i or the measured foot in odom, isSwinging_i = true
        T_sw = computeSwingDuration( t_lo_i, next touchdown or t, phi, controlPeriod )
        target = swing position at computeSwingTime( t, t_lo_i, T_sw ),  lastSwingTarget_i = target
    if there is a target
        q_i = solveInverseKinematics( i, computeFramePosition( p, q_base, target ), q, residual )
        warn ( throttled ) when residual > inverseKinematicsWarnResidual
publish convertJointVectorToJointPositionsMessage( q )
```

### locomotion_reference::convertGaitScheduleMessageToContactSchedule

Converts a `GaitSchedule` message into the ROS-free contact schedule.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
ContactSchedule convertGaitScheduleMessageToContactSchedule( const traversability_aware_legged_interfaces::msg::GaitSchedule & message );
```

#### Parameters

- `message` (`const GaitSchedule &`): Gait schedule from `gait_scheduler`.

#### Returns

- `ContactSchedule`: Its horizon (s), event times (s, ROS time) and masks.

### locomotion_reference::convertContactScheduleToGaitScheduleMessage

Converts a contact schedule into a `GaitSchedule` message, with no frame.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
traversability_aware_legged_interfaces::msg::GaitSchedule convertContactScheduleToGaitScheduleMessage( const ContactSchedule &               schedule,
                                                                                                         const builtin_interfaces::msg::Time & stamp );
```

#### Parameters

- `schedule` (`const ContactSchedule &`): Horizon (s), event times (s, ROS time) and masks.
- `stamp` (`const builtin_interfaces::msg::Time &`): Header stamp, `eventTimes[ 0 ]`.

#### Returns

- `GaitSchedule`: The message.

### locomotion_reference::convertOdometryMessageToBaseState

Converts odometry into a base state in the odom frame, rotating the base-frame twist into the odom frame.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
BaseState convertOdometryMessageToBaseState( const nav_msgs::msg::Odometry & message );
```

#### Parameters

- `message` (`const nav_msgs::msg::Odometry &`): Pose in the odom frame, twist in the base frame.

#### Returns

- `BaseState`: Position (m), orientation, velocity (m/s) and angular velocity (rad/s), odom frame.

#### Mathematical Formulation

**Linear velocity**

$$
\mathbf v = R(q)\,\mathbf v_b
$$

**Angular velocity**

$$
\boldsymbol\omega = R(q)\,\boldsymbol\omega_b
$$

#### Mathematical Pseudocode

```text
p = pose position,  q = pose orientation                 odom frame
v = q v_body,       w = q w_body                         the twist is in the base frame
```

### locomotion_reference::convertTwistMessageToTwist

Converts a commanded twist message into the core twist, both in the body frame.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
Twist convertTwistMessageToTwist( const geometry_msgs::msg::Twist & message );
```

#### Parameters

- `message` (`const geometry_msgs::msg::Twist &`): Commanded base twist, body frame.

#### Returns

- `Twist`: Linear (m/s) and angular (rad/s) velocity, body frame.

### locomotion_reference::convertGridMapToTerrainMap

Converts elevation mapping's grid map into the ROS-free terrain map, placing every cell by its centre.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
TerrainMap convertGridMapToTerrainMap( const grid_map::GridMap & gridMap );
```

#### Parameters

- `gridMap` (`const grid_map::GridMap &`): Grid map with an `elevation` layer and optional `variance` and `traversability` layers, odom frame.

#### Returns

- `TerrainMap`: The same cells, odom frame; missing optional layers stay 0×0.

#### Mathematical Formulation

**Origin**

$$
\mathbf o = \mathbf c_{map} - \tfrac12\,\mathbf L + \tfrac12\,r
$$

**Cell index**

$$
(i, j) = \operatorname{round}\!\left(\frac{\mathbf x(r_b, c_b) - \mathbf o}{r}\right)
$$

$\mathbf x(r_b, c_b)$ is grid_map's position of buffer cell $(r_b, c_b)$, which accounts for both its reversed index and its circular buffer.

#### Mathematical Pseudocode

```text
origin = map centre - length / 2 + resolution / 2            centre of the minimum x, minimum y cell
for each buffer index ( r, c ) with a position ( x, y ):
    ( i, j ) = round( ( ( x, y ) - origin ) / resolution )
    copy the elevation, variance and traversability of ( r, c ) into ( i, j )
```

### locomotion_reference::convertFootholdsToFootholdsMessage

Converts the chosen footholds into the footholds message, a 4 × 3 table flattened row by row.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
std_msgs::msg::Float64MultiArray convertFootholdsToFootholdsMessage( const std::array<FootholdResult, NUM_LEGS> & footholds );
```

#### Parameters

- `footholds` (`const std::array<FootholdResult, NUM_LEGS> &`): Chosen touchdown point of each leg, odom frame, m.

#### Returns

- `std_msgs::msg::Float64MultiArray`: `[ FL x, y, z, FR x, y, z, RL x, y, z, RR x, y, z ]`, layout `legs` (4, stride 12) and `xyz` (3, stride 3).

### locomotion_reference::convertFootholdsToFootholdPlanMessage

Converts the chosen footholds into the foothold plan message: per leg, the touchdown position, the terrain surface normal there and whether both came from the map.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
traversability_aware_legged_interfaces::msg::FootholdPlan convertFootholdsToFootholdPlanMessage( const std::array<FootholdResult, NUM_LEGS> & footholds,
                                                                                                   const builtin_interfaces::msg::Time &        stamp,
                                                                                                   const std::string &                          frameId );
```

#### Parameters

- `footholds` (`const std::array<FootholdResult, NUM_LEGS> &`): Chosen touchdown point (m), unit terrain normal and `isFromMap` of each leg, odom frame.
- `stamp` (`const builtin_interfaces::msg::Time &`): Header stamp, the time the plan was computed.
- `frameId` (`const std::string &`): Header `frame_id`, the odom frame of the positions and normals.

#### Returns

- `traversability_aware_legged_interfaces::msg::FootholdPlan`: `footholds[ leg ]` = (`position`, `normal`, `is_valid` = `isFromMap`), FL FR RL RR.

#### Mathematical Pseudocode

```text
header           = ( stamp, frameId )
footholds[ leg ] = ( position p_leg, normal n_leg, is_valid = isFromMap_leg ),  leg = FL FR RL RR
```

### locomotion_reference::convertFootholdsMessageToFootholds

Converts a footholds message into one position per leg.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
std::array<Eigen::Vector3d, NUM_LEGS> convertFootholdsMessageToFootholds( const std_msgs::msg::Float64MultiArray & message );
```

#### Parameters

- `message` (`const std_msgs::msg::Float64MultiArray &`): Exactly 12 values, $[x, y, z]$ per leg, FL FR RL RR, odom frame, m.

#### Returns

- `std::array<Eigen::Vector3d, NUM_LEGS>`: Foothold of each leg, odom frame, m.

#### Preconditions

- The message has 12 values; `SwingLegControllerNode::footholdsCallback` checks this first.

#### Mathematical Pseudocode

```text
p_leg = ( data[ 3 leg ], data[ 3 leg + 1 ], data[ 3 leg + 2 ] )
```

### locomotion_reference::convertJointStateMessageToJointVector

Converts joint states into the 12 joint angles in the `joint_names` order, matching each joint by name.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
std::optional<JointVector> convertJointStateMessageToJointVector( const sensor_msgs::msg::JointState &        message,
                                                                  const std::array<std::string, NUM_JOINTS> & jointNames );
```

#### Parameters

- `message` (`const sensor_msgs::msg::JointState &`): Measured joint states, in their own (alphabetical) order.
- `jointNames` (`const std::array<std::string, NUM_JOINTS> &`): The 12 joint names in the order of the result.

#### Returns

- `std::optional<JointVector>`: The 12 angles, rad, or `std::nullopt` when any joint is missing.

#### Algorithmic Pseudocode

```text
q     = 0
found = 0

for i = 0 .. 11
    index = position of jointNames[ i ] in message.name
    if there is none
        skip to the next iteration
    if index < length of message.position
        q_i   = message.position[ index ]
        found = found + 1

if found != 12        // a partial message can neither mix old and new angles nor refresh the age
    return nothing

return q
```

### locomotion_reference::convertJointVectorToJointPositionsMessage

Converts the 12 joint angles into the joint positions message.

**Files:** [MessageConversions.hpp](MessageConversions.hpp), [MessageConversions.cpp](../../../src/nodes/MessageConversions.cpp)

**Declaration:**

```cpp
std_msgs::msg::Float64MultiArray convertJointVectorToJointPositionsMessage( const JointVector & jointPositions );
```

#### Parameters

- `jointPositions` (`const JointVector &`): The 12 angles, rad, `joint_names` order.

#### Returns

- `std_msgs::msg::Float64MultiArray`: The angles with a one-dimensional `joints` (12) layout.

## Notes

- `GaitScheduler`, `FootholdPlanner` and `SwingLegControllerNode` are compiled into the shared libraries `gait_scheduler_component`, `foothold_planner_component` and `swing_leg_controller_component`, registered as `locomotion_reference::<Class>` with the executables `gait_scheduler`, `foothold_planner` and `swing_leg_controller`. `MessageConversions` is the `message_conversions` static library.
- Node names, topics and parameter names are unchanged from the earlier single-file nodes: `/gait_scheduler/gait_schedule`, `/foothold_planner/footholds`, `/swing_leg_controller/joint_positions`.
