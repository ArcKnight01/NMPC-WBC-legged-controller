# Design

Provides the robot-independent `ros_control` hardware base class and the real-time read–update–write loop for real robots.

## File Structure

```text
legged_hw/
├── design.md
├── CMakeLists.txt
├── package.xml
├── include/legged_hw/
│   ├── LeggedHW.h
│   └── LeggedHWLoop.h
└── src/
    ├── LeggedHW.cpp
    └── LeggedHWLoop.cpp
```

## Topics

### Classes

- [`LeggedHW`](#leggedhw): Registers the joint-state, hybrid-joint, IMU and contact interfaces and loads the URDF.
- [`LeggedHWLoop`](#leggedhwloop): Runs `read()`, the controller manager and `write()` at a fixed rate in a real-time thread.

## Classes

### LeggedHW

Registers the joint-state, hybrid-joint, IMU and contact interfaces and loads the URDF; robot classes such as `UnitreeHW` fill the interfaces and implement `read()` and `write()`.

**Declaration:** `class LeggedHW : public hardware_interface::RobotHW`

**Files:** [LeggedHW.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/include/legged_hw/LeggedHW.h), [LeggedHW.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/src/LeggedHW.cpp)

**Inherits from:** `hardware_interface::RobotHW`

#### Constructors

- `LeggedHW() = default`: Initializes empty interfaces.

#### Public Methods

- `init(ros::NodeHandle& root_nh, ros::NodeHandle& robot_hw_nh) override` → `bool`: Loads the URDF and registers `jointStateInterface_`, `hybridJointInterface_`, `imuSensorInterface_` and `contactSensorInterface_`; returns `false` (with an error log) when the URDF cannot be loaded. `robot_hw_nh` is unused.

#### Protected Properties

- `jointStateInterface_` (`hardware_interface::JointStateInterface`): Joint position, velocity and effort states.
- `imuSensorInterface_` (`hardware_interface::ImuSensorInterface`): IMU orientation, rates and accelerations.
- `hybridJointInterface_` (`HybridJointInterface`): Per-joint position, velocity, gains and feedforward commands (see [legged_common](../legged_common/design.md)).
- `contactSensorInterface_` (`ContactSensorInterface`): Boolean foot contacts.
- `urdfModel_` (`std::shared_ptr<urdf::Model>`): Parsed robot model.

#### Private Methods

- `loadUrdf(ros::NodeHandle& rootNh)` → `bool`: Reads the `legged_robot_description` parameter and parses it; returns `false` when the string is empty or invalid.

### LeggedHWLoop

Runs `read()`, the controller manager and `write()` at a fixed rate in a `SCHED_FIFO` thread.

**Declaration:** `class LeggedHWLoop`

**Files:** [LeggedHWLoop.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/include/legged_hw/LeggedHWLoop.h), [LeggedHWLoop.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/src/LeggedHWLoop.cpp)

#### Type Aliases

- `Clock` (`std::chrono::high_resolution_clock`): Loop clock.
- `Duration` (`std::chrono::duration<double>`): Duration in seconds.

#### Constructors

- [`LeggedHWLoop(ros::NodeHandle& nh, std::shared_ptr<LeggedHW> hardware_interface)`](#leggedhwloopleggedhwloop): Creates the controller manager, reads the loop parameters and starts the loop thread.

#### Destructor

- `~LeggedHWLoop()`: Clears `loopRunning_` and joins the loop thread.

#### Public Methods

- [`update()`](#leggedhwloopupdate) → `void`: Runs one timed read–update–write cycle.

#### Private Properties

- `nh_` (`ros::NodeHandle`): Node handle for the controller manager.
- `cycleTimeErrorThreshold_` (`double`): Allowed cycle overrun before a warning, in seconds.
- `loopHz_` (`double`): Loop frequency, in Hz.
- `loopThread_` (`std::thread`): Loop thread.
- `loopRunning_` (`std::atomic_bool`): Keeps the loop thread alive.
- `elapsedTime_` (`ros::Duration`): Measured duration of the last cycle.
- `lastTime_` (`Clock::time_point`): Start time of the last cycle.
- `controllerManager_` (`std::shared_ptr<controller_manager::ControllerManager>`): Loads, switches and updates the controllers.
- `hardwareInterface_` (`std::shared_ptr<LeggedHW>`): Robot hardware.

## Functions

### LeggedHWLoop::LeggedHWLoop

Creates the controller manager, reads the loop parameters and starts the loop thread.

**Files:** [LeggedHWLoop.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/include/legged_hw/LeggedHWLoop.h), [LeggedHWLoop.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/src/LeggedHWLoop.cpp)

**Declaration:**

```cpp
LeggedHWLoop(ros::NodeHandle& nh, std::shared_ptr<LeggedHW> hardware_interface);
```

#### Parameters

- `nh` (`ros::NodeHandle&`): Node handle for the controller manager.
- `hardware_interface` (`std::shared_ptr<LeggedHW>`): Initialized robot hardware.

#### Exceptions

- `std::runtime_error`: One of the private parameters `loop_frequency`, `cycle_time_error_threshold` or `thread_priority` is missing.

#### Algorithmic Pseudocode

```text
create controllerManager_ for hardwareInterface_
read ~loop_frequency, ~cycle_time_error_threshold, ~thread_priority
if any is missing
    log and throw std::runtime_error

lastTime_ = now
start loopThread_: while loopRunning_, update()
set loopThread_ to SCHED_FIFO with thread_priority
if that fails
    warn (permissions)
```

### LeggedHWLoop::update

Runs one timed read–update–write cycle.

**Files:** [LeggedHWLoop.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/include/legged_hw/LeggedHWLoop.h), [LeggedHWLoop.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_hw/src/LeggedHWLoop.cpp)

**Declaration:**

```cpp
void update();
```

#### Mathematical Formulation

**Cycle overrun**

$$
e = \Delta t_{\text{measured}} - \frac{1}{f_{\text{loop}}}
$$

#### Algorithmic Pseudocode

```text
currentTime = now
elapsedTime_ = currentTime - lastTime_
lastTime_ = currentTime

if elapsedTime_ - 1 / loopHz_ > cycleTimeErrorThreshold_
    warn with the overrun

hardwareInterface_->read(now, elapsedTime_)
controllerManager_->update(now, elapsedTime_)
hardwareInterface_->write(now, elapsedTime_)

sleep until currentTime + 1 / loopHz_
```

```mermaid
flowchart LR
    A[read] --> B[ControllerManager update]
    B --> C[write]
    C --> D[sleep_until next period]
```

## Notes

- The loop is used only on the real robot; in simulation `gazebo_ros_control` drives [`LeggedHWSim`](../legged_gazebo/design.md) instead.
- The Unitree example sets 500 Hz, 2 ms overrun threshold and priority 95 ([go1.yaml](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_hw/config/go1.yaml)).
