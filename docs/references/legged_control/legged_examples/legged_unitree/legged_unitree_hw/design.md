# Design

Implements the real-robot hardware interface for Unitree A1, Aliengo and Go1 over the Unitree legged SDK low-level UDP protocol.

## File Structure

```text
legged_unitree_hw/
├── design.md
├── CMakeLists.txt
├── package.xml
├── config/
│   ├── a1.yaml
│   ├── aliengo.yaml
│   └── go1.yaml
├── include/
│   ├── legged_unitree_hw/
│   │   └── UnitreeHW.h
│   ├── unitree_legged_sdk_3_3_1/   (vendored SDK headers)
│   └── unitree_legged_sdk_3_8_0/   (vendored SDK headers)
├── launch/
│   ├── legged_unitree_hw.launch
│   ├── a1.launch
│   ├── aliengo.launch
│   └── go1.launch
├── lib/
│   ├── libunitree_legged_sdk_amd64_3_3_1.so
│   └── libunitree_legged_sdk_amd64_3_8_0.a
└── src/
    ├── UnitreeHW.cpp
    └── legged_unitree_hw.cpp
```

Build targets ([CMakeLists.txt](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/CMakeLists.txt)): `legged_unitree_hw_3_3_1` (defines `UNITREE_SDK_3_3_1`, used by A1 and Aliengo) and `legged_unitree_hw_3_8_0` (defines `UNITREE_SDK_3_8_0`, used by Go1). The vendored SDK headers and libraries are not documented symbol by symbol.

## Topics

### Classes

- [`UnitreeHW`](#unitreehw): Converts Unitree `LowState`/`LowCmd` to the `LeggedHW` interfaces.

### Structures

- [`UnitreeMotorData`](#unitreemotordata): Stores one motor's state and hybrid command.
- [`UnitreeImuData`](#unitreeimudata): Stores the IMU readings and covariances.

### Functions

- [`main()`](#main): Runs the `legged_unitree_hw` node and its control loop.

### Constants

- `CONTACT_SENSOR_NAMES` (`const std::vector<std::string>`): `{"RF_FOOT", "LF_FOOT", "RH_FOOT", "LH_FOOT"}`, in SDK foot order (FR, FL, RR, RL).

### Configuration and Launch

- `config/<robot>.yaml`: Private parameters of the `legged_unitree_hw` node: `loop_frequency` 500, `cycle_time_error_threshold` 0.002, `thread_priority` 95, `power_limit` 4, `contact_threshold` 40.
- [`launch/legged_unitree_hw.launch`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/launch/legged_unitree_hw.launch): Sets `legged_robot_description` from `robot.xacro`, runs `generate_urdf.sh`, loads `config/<robot_type>.yaml`, sets `robot_type` and includes `launch/<robot_type>.launch`, which starts the SDK-specific executable.

## Structures

### UnitreeMotorData

Stores one motor's state and hybrid command.

**Declaration:** `struct UnitreeMotorData`

**File:** [UnitreeHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/include/legged_unitree_hw/UnitreeHW.h)

#### Properties

- `pos_`, `vel_`, `tau_` (`double`): Measured position (rad), velocity (rad/s) and estimated torque (N·m).
- `posDes_`, `velDes_`, `kp_`, `kd_`, `ff_` (`double`): Hybrid command.

### UnitreeImuData

Stores the IMU readings and covariances.

**Declaration:** `struct UnitreeImuData`

**File:** [UnitreeHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/include/legged_unitree_hw/UnitreeHW.h)

#### Properties

- `ori_` (`double[4]`): Orientation quaternion $(x, y, z, w)$.
- `oriCov_`, `angularVelCov_`, `linearAccCov_` (`double[9]`): Covariances.
- `angularVel_` (`double[3]`): Gyroscope reading, rad/s.
- `linearAcc_` (`double[3]`): Accelerometer reading, m/s².

## Classes

### UnitreeHW

Converts Unitree `LowState`/`LowCmd` to the `LeggedHW` interfaces.

**Declaration:** `class UnitreeHW : public LeggedHW`

**Files:** [UnitreeHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/include/legged_unitree_hw/UnitreeHW.h), [UnitreeHW.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/src/UnitreeHW.cpp)

**Inherits from:** [`LeggedHW`](../../../legged_hw/design.md#leggedhw)

#### Constructors

- `UnitreeHW() = default`: Initializes zeroed buffers.

#### Public Methods

- [`init(ros::NodeHandle& root_nh, ros::NodeHandle& robot_hw_nh) override`](#unitreehwinit) → `bool`: Sets up the interfaces, the UDP link and the SDK safety object.
- [`read(const ros::Time& time, const ros::Duration& period) override`](#unitreehwread) → `void`: Receives `LowState` and fills the joint, IMU and contact buffers.
- [`write(const ros::Time& time, const ros::Duration& period) override`](#unitreehwwrite) → `void`: Packs the hybrid commands into `LowCmd`, applies the SDK limits and sends it.
- `updateJoystick(const ros::Time& time)` → `void`: Publishes the wireless remote as `sensor_msgs/Joy` on `/joy` (Logitech F710 layout) at most every 1/50 s.
- `updateContact(const ros::Time& time)` → `void`: Publishes the raw foot forces as `std_msgs/Int16MultiArray` on `/contact` at most every 1/50 s.

#### Private Methods

- [`setupJoints()`](#unitreehwsetupjoints) → `bool`: Registers a joint-state and hybrid handle for each URDF leg joint at its SDK index.
- `setupImu()` → `bool`: Registers the `base_imu` handle and sets the orientation (0.0012) and angular-velocity (0.0004) covariance diagonals; always returns `true`.
- `setupContactSensor(ros::NodeHandle& nh)` → `bool`: Reads `contact_threshold` and registers one contact handle per `CONTACT_SENSOR_NAMES` entry; always returns `true`.

#### Private Properties

- `udp_` (`std::shared_ptr<UNITREE_LEGGED_SDK::UDP>`): Low-level UDP link.
- `safety_` (`std::shared_ptr<UNITREE_LEGGED_SDK::Safety>`): SDK position-limit and power protection.
- `lowState_` (`UNITREE_LEGGED_SDK::LowState`): Last received state.
- `lowCmd_` (`UNITREE_LEGGED_SDK::LowCmd`): Command to send.
- `jointData_` (`UnitreeMotorData[12]`): Motor buffers in SDK order.
- `imuData_` (`UnitreeImuData`): IMU buffer.
- `contactState_` (`bool[4]`): Contact flags in SDK foot order.
- `powerLimit_` (`int`): `power_limit` parameter for `PowerProtect`.
- `contactThreshold_` (`int`): Foot-force threshold for contact.
- `joyPublisher_`, `contactPublisher_` (`ros::Publisher`): `/joy` and `/contact` publishers.
- `lastJoyPub_`, `lastContactPub_` (`ros::Time`): Last publish times.

## Functions

### UnitreeHW::init

Sets up the interfaces, the UDP link and the SDK safety object.

**Files:** [UnitreeHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/include/legged_unitree_hw/UnitreeHW.h), [UnitreeHW.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/src/UnitreeHW.cpp)

**Declaration:**

```cpp
bool init(ros::NodeHandle& root_nh, ros::NodeHandle& robot_hw_nh) override;
```

#### Parameters

- `root_nh` (`ros::NodeHandle&`): Root node handle (`legged_robot_description`, `robot_type`).
- `robot_hw_nh` (`ros::NodeHandle&`): Private node handle (`power_limit`, `contact_threshold`).

#### Returns

- `bool`: `false` when `LeggedHW::init()` fails or the robot type is unknown for the compiled SDK; `true` otherwise.

#### Algorithmic Pseudocode

```text
if not LeggedHW::init(root_nh, robot_hw_nh)
    return false
read power_limit
setupJoints(); setupImu(); setupContactSensor(robot_hw_nh)

SDK 3.3.1: udp_ = UDP(LOWLEVEL)
SDK 3.8.0: udp_ = UDP(LOWLEVEL, 8090, "192.168.123.10", 8007)
udp_->InitCmdData(lowCmd_)

read robot_type
SDK 3.3.1: a1 -> Safety(A1), aliengo -> Safety(Aliengo)
SDK 3.8.0: go1 -> Safety(Go1)
otherwise
    log fatal and return false

advertise /joy and /contact
return true
```

### UnitreeHW::read

Receives `LowState` and fills the joint, IMU and contact buffers.

**Files:** [UnitreeHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/include/legged_unitree_hw/UnitreeHW.h), [UnitreeHW.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/src/UnitreeHW.cpp)

**Declaration:**

```cpp
void read(const ros::Time& time, const ros::Duration& period) override;
```

#### Parameters

- `time` (`const ros::Time&`): Current time.
- `period` (`const ros::Duration&`): Unused.

#### Mathematical Formulation

**Contact detection for foot $i$**

$$
c_i = \big[\,F_i > F_{\text{threshold}}\,\big]
$$

- $F_i$: `lowState_.footForce[i]` (raw sensor units); $F_{\text{threshold}}$: `contactThreshold_`.

#### Algorithmic Pseudocode

```text
udp_->Recv(); udp_->GetRecv(lowState_)
foreach motor i in 0..11
    pos_ = q, vel_ = dq, tau_ = tauEst
ori_ = (quaternion[1], quaternion[2], quaternion[3], quaternion[0]) //SDK w-first -> x, y, z, w
angularVel_ = gyroscope; linearAcc_ = accelerometer
foreach foot i
    contactState_[i] = footForce[i] > contactThreshold_

foreach hybrid joint handle //safe default if no controller writes this cycle
    set feedforward 0, desired velocity 0, kd 3

updateJoystick(time); updateContact(time)
```

#### Assumptions and Limitations

- The reset does not touch `posDes_` or `kp_`; they keep their last values.

### UnitreeHW::write

Packs the hybrid commands into `LowCmd`, applies the SDK limits and sends it.

**Files:** [UnitreeHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/include/legged_unitree_hw/UnitreeHW.h), [UnitreeHW.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/src/UnitreeHW.cpp)

**Declaration:**

```cpp
void write(const ros::Time& time, const ros::Duration& period) override;
```

#### Parameters

- `time` (`const ros::Time&`): Unused.
- `period` (`const ros::Duration&`): Unused.

#### Algorithmic Pseudocode

```text
foreach motor i in 0..11
    motorCmd[i] = (q = posDes_, dq = velDes_, Kp = kp_, Kd = kd_, tau = ff_) as float
safety_->PositionLimit(lowCmd_)
safety_->PowerProtect(lowCmd_, lowState_, powerLimit_)
udp_->SetSend(lowCmd_); udp_->Send()
```

#### Assumptions and Limitations

- The joint PD law runs in the motor firmware: $\tau = K_p(q_{\text{des}} - q) + K_d(\dot{q}_{\text{des}} - \dot{q}) + \tau_{\text{ff}}$.

### UnitreeHW::setupJoints

Registers a joint-state and hybrid handle for each URDF leg joint at its SDK index.

**Files:** [UnitreeHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/include/legged_unitree_hw/UnitreeHW.h), [UnitreeHW.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/src/UnitreeHW.cpp)

**Declaration:**

```cpp
bool setupJoints();
```

#### Returns

- `bool`: Always `true`.

#### Mathematical Formulation

**SDK motor index**

$$
k = 3\,\ell + j
$$

- $\ell$: leg index, `RF`→`FR_` (0), `LF`→`FL_` (1), `RH`→`RR_` (2), `LH`→`RL_` (3).
- $j$: joint index, `HAA` 0, `HFE` 1, `KFE` 2.

#### Algorithmic Pseudocode

```text
foreach joint in urdfModel_
    if the name contains none of RF, LF, RH, LH
        skip to the next iteration
    if the name contains none of HAA, HFE, KFE
        skip to the next iteration
    k = 3 * leg index + joint index
    register JointStateHandle(name, pos_, vel_, tau_ of jointData_[k])
    register HybridJointHandle(state handle, posDes_, velDes_, kp_, kd_, ff_ of jointData_[k])
```

### main

Runs the `legged_unitree_hw` node and its control loop.

**File:** [legged_unitree_hw.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/src/legged_unitree_hw.cpp)

**Declaration:**

```cpp
int main(int argc, char** argv);
```

#### Parameters

- `argc` (`int`): Argument count.
- `argv` (`char**`): Arguments.

#### Returns

- `int`: 0 on shutdown; 1 when a `ros::Exception` is caught.

#### Algorithmic Pseudocode

```text
init ROS node legged_unitree_hw
start an AsyncSpinner with 3 threads //service calls must not block the control loop
unitreeHw = UnitreeHW()
unitreeHw->init(nh, private nh) //return value is not checked
controlLoop = LeggedHWLoop(nh, unitreeHw)
wait for shutdown
```

## Notes

- `main()` ignores a `false` from `init()`, so an unknown `robot_type` still starts the loop with a null `safety_`.
- Joint names must follow the `<LF|LH|RF|RH>_<HAA|HFE|KFE>` convention of [legged_unitree_description](../legged_unitree_description/design.md).
