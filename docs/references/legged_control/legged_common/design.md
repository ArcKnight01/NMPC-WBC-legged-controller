# Design

Defines the custom `ros_control` hardware interfaces shared by the controller, the simulator and the real-robot driver, and the URDF generation script.

## File Structure

```text
legged_common/
├── design.md
├── CMakeLists.txt
├── package.xml
├── include/legged_common/hardware_interface/
│   ├── HybridJointInterface.h
│   └── ContactSensorInterface.h
└── scripts/
    └── generate_urdf.sh
```

## Topics

### Classes

- [`HybridJointHandle`](#hybridjointhandle): Exposes a joint's state and its position, velocity, gain and feedforward command.
- [`HybridJointInterface`](#hybridjointinterface): Manages hybrid joint handles with resource claiming.
- [`ContactSensorHandle`](#contactsensorhandle): Exposes a Boolean foot contact.
- [`ContactSensorInterface`](#contactsensorinterface): Manages contact handles without resource claiming.

### Scripts

- [`scripts/generate_urdf.sh`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_common/scripts/generate_urdf.sh): Runs `xacro <file> robot_type:=<type>` into `/tmp/legged_control/<type>.urdf`, the path that `load_controller.launch` gives the controller as `urdfFile`.

## Classes

### HybridJointHandle

Exposes a joint's state and its position, velocity, gain and feedforward command; the hardware or simulator applies the command.

**Declaration:** `class HybridJointHandle : public hardware_interface::JointStateHandle`

**File:** [HybridJointInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_common/include/legged_common/hardware_interface/HybridJointInterface.h)

**Inherits from:** `hardware_interface::JointStateHandle`

#### Constructors

- `HybridJointHandle() = default`: Initializes an empty handle.
- `HybridJointHandle(const JointStateHandle& js, double* posDes, double* velDes, double* kp, double* kd, double* ff)`: Binds the state handle and the five command buffers; throws `hardware_interface::HardwareInterfaceException` when any command pointer is null.

#### Public Methods

- `setPositionDesired(double cmd)` → `void`: Sets the desired position, in rad.
- `setVelocityDesired(double cmd)` → `void`: Sets the desired velocity, in rad/s.
- `setKp(double cmd)` → `void`: Sets the position gain.
- `setKd(double cmd)` → `void`: Sets the velocity gain.
- `setFeedforward(double cmd)` → `void`: Sets the feedforward torque, in N·m.
- `setCommand(double pos_des, double vel_des, double kp, double kd, double ff)` → `void`: Sets all five command values.
- `getPositionDesired()` → `double`: Returns the desired position.
- `getVelocityDesired()` → `double`: Returns the desired velocity.
- `getKp()` → `double`: Returns the position gain.
- `getKd()` → `double`: Returns the velocity gain.
- `getFeedforward()` → `double`: Returns the feedforward torque.

#### Private Properties

- `posDes_`, `velDes_`, `kp_`, `kd_`, `ff_` (`double*`): Command buffers owned by the hardware class.

#### Mathematical Formulation

**Joint torque implied by a hybrid command (applied by `LeggedHWSim::writeSim` or the motor firmware)**

$$
\tau = k_p\,(q_{\text{des}} - q) + k_d\,(\dot{q}_{\text{des}} - \dot{q}) + \tau_{\text{ff}}
$$

### HybridJointInterface

Manages hybrid joint handles; claiming a handle marks the joint as owned by one controller.

**Declaration:** `class HybridJointInterface : public hardware_interface::HardwareResourceManager<HybridJointHandle, hardware_interface::ClaimResources>`

**File:** [HybridJointInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_common/include/legged_common/hardware_interface/HybridJointInterface.h)

### ContactSensorHandle

Exposes a Boolean foot contact.

**Declaration:** `class ContactSensorHandle`

**File:** [ContactSensorInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_common/include/legged_common/hardware_interface/ContactSensorInterface.h)

#### Constructors

- `ContactSensorHandle() = default`: Initializes an empty handle.
- `ContactSensorHandle(const std::string& name, const bool* isContact)`: Binds the name and the contact buffer; throws `hardware_interface::HardwareInterfaceException` when `isContact` is null.

#### Public Methods

- `getName() const` → `std::string`: Returns the contact (foot link) name.
- `isContact() const` → `bool`: Determines whether the foot is in contact.

#### Private Properties

- `name_` (`std::string`): Foot link name.
- `isContact_` (`const bool*`): Contact buffer owned by the hardware class.

### ContactSensorInterface

Manages contact handles; reading contacts does not claim them.

**Declaration:** `class ContactSensorInterface : public hardware_interface::HardwareResourceManager<ContactSensorHandle, hardware_interface::DontClaimResources>`

**File:** [ContactSensorInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_common/include/legged_common/hardware_interface/ContactSensorInterface.h)

## Notes

- The contact interface carries only a Boolean; the force threshold lives in the hardware class (`contact_threshold` in [UnitreeHW](../legged_examples/legged_unitree/legged_unitree_hw/design.md)) or in Gazebo's contact manager ([LeggedHWSim](../legged_gazebo/design.md)).
