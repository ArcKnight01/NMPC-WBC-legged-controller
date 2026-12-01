# Design

Implements the Gazebo `RobotHWSim` plugin that exposes hybrid joints, IMUs and foot contacts to `ros_control` in simulation.

## File Structure

```text
legged_gazebo/
├── design.md
├── CMakeLists.txt
├── package.xml
├── legged_hw_sim_plugins.xml
├── config/
│   └── default.yaml
├── include/legged_gazebo/
│   └── LeggedHWSim.h
├── src/
│   └── LeggedHWSim.cpp
└── worlds/
    └── empty_world.world
```

## Topics

### Classes

- [`LeggedHWSim`](#leggedhwsim): Simulates hybrid joint commands, IMUs and contacts on top of `gazebo_ros_control::DefaultRobotHWSim`.

### Structures

- [`HybridJointData`](#hybridjointdata): Stores a joint handle and its current hybrid command.
- [`HybridJointCommand`](#hybridjointcommand): Stores a time-stamped hybrid command for the delay buffer.
- [`ImuData`](#imudata): Stores a simulated IMU's link and readings.

### Configuration

- [`config/default.yaml`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/config/default.yaml): `gazebo.delay` 0.009 s, the `base_imu` IMU (frame `base_imu`, covariance diagonals) and the contact links `LF_FOOT`, `LH_FOOT`, `RF_FOOT`, `RH_FOOT`.
- [`legged_hw_sim_plugins.xml`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/legged_hw_sim_plugins.xml): Exports `legged_gazebo/LeggedHWSim` as a `gazebo_ros_control::RobotHWSim`; the URDF selects it with `robotSimType` and the plugin file `liblegged_hw_sim.so`.
- [`worlds/empty_world.world`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/worlds/empty_world.world): Empty world used by `empty_world.launch`.

## Structures

### HybridJointData

Stores a joint handle and its current hybrid command.

**Declaration:** `struct HybridJointData`

**File:** [LeggedHWSim.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/include/legged_gazebo/LeggedHWSim.h)

#### Properties

- `joint_` (`hardware_interface::JointHandle`): Effort joint handle.
- `posDes_`, `velDes_`, `kp_`, `kd_`, `ff_` (`double`): Command written by the controller.

### HybridJointCommand

Stores a time-stamped hybrid command for the delay buffer.

**Declaration:** `struct HybridJointCommand`

**File:** [LeggedHWSim.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/include/legged_gazebo/LeggedHWSim.h)

#### Properties

- `stamp_` (`ros::Time`): Time the command was buffered.
- `posDes_`, `velDes_`, `kp_`, `kd_`, `ff_` (`double`): Buffered command.

### ImuData

Stores a simulated IMU's link and readings.

**Declaration:** `struct ImuData`

**File:** [LeggedHWSim.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/include/legged_gazebo/LeggedHWSim.h)

#### Properties

- `linkPtr_` (`gazebo::physics::LinkPtr`): Link the IMU is attached to.
- `ori_` (`double[4]`): Orientation quaternion $(x, y, z, w)$, world frame.
- `oriCov_`, `angularVelCov_`, `linearAccCov_` (`double[9]`): Diagonal covariances from the configuration.
- `angularVel_` (`double[3]`): Angular velocity in the link frame, rad/s.
- `linearAcc_` (`double[3]`): Specific force in the link frame, m/s².

## Classes

### LeggedHWSim

Simulates hybrid joint commands, IMUs and contacts on top of `gazebo_ros_control::DefaultRobotHWSim`.

**Declaration:** `class LeggedHWSim : public gazebo_ros_control::DefaultRobotHWSim`

**Files:** [LeggedHWSim.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/include/legged_gazebo/LeggedHWSim.h), [LeggedHWSim.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/src/LeggedHWSim.cpp)

**Inherits from:** `gazebo_ros_control::DefaultRobotHWSim`

#### Public Methods

- [`initSim(const std::string& robot_namespace, ros::NodeHandle model_nh, gazebo::physics::ModelPtr parent_model, const urdf::Model* urdf_model, std::vector<transmission_interface::TransmissionInfo> transmissions) override`](#leggedhwsiminitsim) → `bool`: Registers the hybrid, IMU and contact interfaces.
- [`readSim(ros::Time time, ros::Duration period) override`](#leggedhwsimreadsim) → `void`: Reads joint states, IMUs and contacts and resets the commands.
- [`writeSim(ros::Time time, ros::Duration period) override`](#leggedhwsimwritesim) → `void`: Applies the delayed hybrid commands as joint efforts.

#### Private Methods

- `parseImu(XmlRpc::XmlRpcValue& imuDatas, const gazebo::physics::ModelPtr& parentModel)` → `void`: Creates an `ImuData` and IMU handle for each `gazebo/imus` entry that has `frame_id` and the three covariance arrays; entries missing a field are logged and skipped.
- `parseContacts(XmlRpc::XmlRpcValue& contactNames)` → `void`: Creates a contact flag and handle for each `gazebo/contacts` link name and registers the contact interface.

#### Private Properties

- `hybridJointInterface_` (`HybridJointInterface`): Hybrid joint handles.
- `contactSensorInterface_` (`ContactSensorInterface`): Contact handles.
- `imuSensorInterface_` (`hardware_interface::ImuSensorInterface`): IMU handles.
- `contactManager_` (`gazebo::physics::ContactManager*`): Gazebo contact manager.
- `hybridJointDatas_` (`std::list<HybridJointData>`): Joint handles and current commands.
- `imuDatas_` (`std::list<ImuData>`): Simulated IMUs.
- `cmdBuffer_` (`std::unordered_map<std::string, std::deque<HybridJointCommand>>`): Per-joint command history (newest at the front).
- `name2contact_` (`std::unordered_map<std::string, bool>`): Contact flag per foot link.
- `delay_` (`double`): Command delay, in seconds.

## Functions

### LeggedHWSim::initSim

Registers the hybrid, IMU and contact interfaces.

**Files:** [LeggedHWSim.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/include/legged_gazebo/LeggedHWSim.h), [LeggedHWSim.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/src/LeggedHWSim.cpp)

**Declaration:**

```cpp
bool initSim(const std::string& robot_namespace, ros::NodeHandle model_nh, gazebo::physics::ModelPtr parent_model,
             const urdf::Model* urdf_model, std::vector<transmission_interface::TransmissionInfo> transmissions) override;
```

#### Parameters

- `robot_namespace` (`const std::string&`): Robot namespace.
- `model_nh` (`ros::NodeHandle`): Node handle for the `gazebo/*` parameters.
- `parent_model` (`gazebo::physics::ModelPtr`): Simulated model.
- `urdf_model` (`const urdf::Model*`): Parsed URDF.
- `transmissions` (`std::vector<transmission_interface::TransmissionInfo>`): Transmissions from the URDF.

#### Returns

- `bool`: The result of `DefaultRobotHWSim::initSim()`.

#### Algorithmic Pseudocode

```text
ret = DefaultRobotHWSim::initSim(...) //creates effort joint handles from the transmissions
register hybridJointInterface_
foreach effort joint name
    add HybridJointData and register its HybridJointHandle
    add an empty command buffer

register imuSensorInterface_
if gazebo/imus exists
    parseImu
else
    warn

delay_ = gazebo/delay, or 0 if missing

if gazebo/contacts exists
    parseContacts
else
    warn

contactManager_ = world contact manager; never drop contacts
return ret
```

### LeggedHWSim::readSim

Reads joint states, IMUs and contacts and resets the commands.

**Files:** [LeggedHWSim.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/include/legged_gazebo/LeggedHWSim.h), [LeggedHWSim.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/src/LeggedHWSim.cpp)

**Declaration:**

```cpp
void readSim(ros::Time time, ros::Duration period) override;
```

#### Parameters

- `time` (`ros::Time`): Simulation time.
- `period` (`ros::Duration`): Simulation step.

#### Mathematical Formulation

**Joint velocity (finite difference)**

$$
\dot{q}_j = \frac{q_j^{\text{sim}} - q_j^{\text{prev}}}{\Delta t}
$$

**IMU specific force**

$$
\mathbf{a}_{\text{imu}} = \mathbf{a}_{\text{link}}^{L} - \mathbf{R}_{WL}^{\top}\,\mathbf{g}
$$

- $\mathbf{g} = (0, 0, -9.81)$ m/s²; $\mathbf{a}_{\text{link}}^{L}$: `RelativeLinearAccel()`; $\mathbf{R}_{WL}$: link orientation.

#### Algorithmic Pseudocode

```text
foreach simulated joint j //replaces DefaultRobotHWSim::readSim, whose velocity is biased
    joint_velocity_[j] = (position - joint_position_[j]) / period
    if time == period //first step
        joint_velocity_[j] = 0
    if prismatic
        joint_position_[j] = position
    else
        joint_position_[j] += shortest_angular_distance(joint_position_[j], position)
    joint_effort_[j] = simulated joint force

foreach IMU
    ori_ = link world orientation
    angularVel_ = link relative angular velocity
    linearAcc_ = relative linear acceleration minus gravity rotated into the link frame

set every contact flag to false
foreach contact from contactManager_
    if contact time != time - period
        skip to the next iteration
    if either collision's link is a configured foot
        set that foot's flag to true

set effort and velocity commands to 0
foreach hybrid joint
    posDes_ = current position, velDes_ = current velocity, kp_ = kd_ = ff_ = 0
```

#### Assumptions and Limitations

- The IMU has no noise (the covariances are only reported).
- Resetting the commands means an unloaded controller leaves zero joint torque.

### LeggedHWSim::writeSim

Applies the delayed hybrid commands as joint efforts.

**Files:** [LeggedHWSim.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/include/legged_gazebo/LeggedHWSim.h), [LeggedHWSim.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_gazebo/src/LeggedHWSim.cpp)

**Declaration:**

```cpp
void writeSim(ros::Time time, ros::Duration period) override;
```

#### Parameters

- `time` (`ros::Time`): Simulation time.
- `period` (`ros::Duration`): Simulation step.

#### Mathematical Formulation

**Applied joint effort (oldest buffered command within the delay)**

$$
\tau_j = k_p\,(q_{\text{des}} - q_j) + k_d\,(\dot{q}_{\text{des}} - \dot{q}_j) + \tau_{\text{ff}}
$$

#### Algorithmic Pseudocode

```text
foreach hybrid joint
    buffer = cmdBuffer_ of the joint
    if time == period //simulation reset
        clear buffer
    while buffer is not empty and oldest stamp + delay_ < time
        remove the oldest command
    add the current command (time, posDes_, velDes_, kp_, kd_, ff_) at the front
    cmd = oldest command in buffer
    set the joint effort command to the PD + feedforward law with the current q, q_dot

DefaultRobotHWSim::writeSim(time, period) //sends the efforts to Gazebo
```

## Notes

- The URDF also loads `libgazebo_ros_p3d.so`, publishing `ground_truth/state` at 1 kHz for `LeggedCheaterController` (see [legged_unitree_description](../legged_examples/legged_unitree/legged_unitree_description/design.md)).
