# Design

Hosts the NMPC–WBC locomotion controller as a `ros_control` plugin and the node that converts goals and velocity commands into OCS2 target trajectories.

## File Structure

```text
legged_controllers/
├── design.md
├── CMakeLists.txt
├── package.xml
├── legged_controllers_plugins.xml
├── config/
│   ├── controllers.yaml
│   ├── joy.yaml
│   ├── a1/        (task.info, reference.info, gait.info)
│   ├── aliengo/   (task.info, reference.info, gait.info)
│   └── go1/       (task.info, reference.info, gait.info)
├── include/legged_controllers/
│   ├── LeggedController.h
│   ├── SafetyChecker.h
│   ├── TargetTrajectoriesPublisher.h
│   └── visualization/
│       └── LeggedSelfCollisionVisualization.h
├── launch/
│   ├── load_controller.launch
│   └── joy_teleop.launch
└── src/
    ├── LeggedController.cpp
    └── TargetTrajectoriesPublisher.cpp
```

Build targets ([CMakeLists.txt](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/CMakeLists.txt)): the library `liblegged_controllers` (both controller plugins) and the executable `legged_target_trajectories_publisher`.

## Topics

### Classes

- [`LeggedController`](#leggedcontroller): Runs state estimation, the NMPC policy and the whole-body controller inside one `ros_control` update.
- [`LeggedCheaterController`](#leggedcheatercontroller): Runs `LeggedController` with ground-truth state from a topic instead of the Kalman filter.
- [`SafetyChecker`](#safetychecker): Determines whether the measured base orientation is safe to keep controlling.
- [`TargetTrajectoriesPublisher`](#targettrajectoriespublisher): Converts `/move_base_simple/goal` and `/cmd_vel` messages into OCS2 target trajectories.
- [`LeggedSelfCollisionVisualization`](#leggedselfcollisionvisualization): Publishes self-collision distance markers at a limited rate.

### Functions

- [`estimateTimeToTarget()`](#estimatetimetotarget): Computes the time needed to reach a base displacement at the configured speeds.
- [`targetPoseToTargetTrajectories()`](#targetposetotargettrajectories): Builds a two-point state trajectory from the current to a target base pose.
- [`goalToTargetTrajectories()`](#goaltotargettrajectories): Converts a pose goal into target trajectories.
- [`cmdVelToTargetTrajectories()`](#cmdveltotargettrajectories): Converts a velocity command into target trajectories over one MPC horizon.
- [`main()`](#main): Runs the `legged_robot_target` node.

### Configuration

- [`config/controllers.yaml`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/config/controllers.yaml): Declares `controllers/joint_state_controller`, `controllers/legged_controller` (`legged/LeggedController`) and `controllers/legged_cheater_controller` (`legged/LeggedCheaterController`).
- `config/<robot>/task.info`: OCS2 model, SQP/DDP/IPM, rollout and MPC settings (`mpc.timeHorizon` 1.0 s, `mpc.mpcDesiredFrequency` 100 Hz), `initialState`, cost weights `Q` and `R`, friction-cone and self-collision settings, and the WBC (`torqueLimitsTask`, `frictionConeTask`, `swingLegTask`, `weight`) and Kalman filter (`kalmanFilter`) parameters.
- `config/<robot>/reference.info`: `targetDisplacementVelocity`, `targetRotationVelocity`, `comHeight`, `defaultJointState`, `initialModeSchedule` and `defaultModeSequenceTemplate`.
- `config/<robot>/gait.info`: Named gaits (`stance`, `trot`, `standing_trot`, `flying_trot`, `pace`, …) read by the OCS2 `legged_robot_gait_command` node.
- [`config/joy.yaml`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/config/joy.yaml): `joy_teleop` mapping from joystick axes to `cmd_vel` with deadman button 4.
- [`legged_controllers_plugins.xml`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/legged_controllers_plugins.xml): Exports both controllers as `controller_interface::ControllerBase` plugins.

### Launch Files

- [`launch/load_controller.launch`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/launch/load_controller.launch): Sets the global parameters `urdfFile` (`/tmp/legged_control/<robot_type>.urdf`), `taskFile`, `referenceFile` and `gaitCommandFile`, loads `controllers.yaml`, loads (does not start) the controllers through `controller_manager` (the cheater controller only with `cheater:=true`), and starts `legged_robot_gait_command` (OCS2) and `legged_target_trajectories_publisher` (node name `legged_robot_target`).
- [`launch/joy_teleop.launch`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/launch/joy_teleop.launch): Starts `joy_node` and `joy_teleop.py` with `joy.yaml`.

### ROS Interfaces

- Subscribed by `LeggedController`: `legged_robot_mpc_target` (`ocs2_msgs/mpc_target_trajectories`) and `legged_robot_mode_schedule` through `RosReferenceManager`; `legged_robot_mpc_mode_schedule` through `GaitReceiver`.
- Published by `LeggedController`: `legged_robot_mpc_observation` (`ocs2_msgs/mpc_observation`), the `LeggedRobotVisualizer` markers and TF, and the self-collision markers. The estimators it owns publish `odom` and `pose` (see [legged_estimation](../legged_estimation/design.md)).
- Subscribed by `legged_robot_target`: `legged_robot_mpc_observation`, `/move_base_simple/goal` (`geometry_msgs/PoseStamped`), `/cmd_vel` (`geometry_msgs/Twist`). Published: `legged_robot_mpc_target`.

## Classes

### LeggedController

Runs state estimation, the NMPC policy and the whole-body controller inside one `ros_control` update, while a separate thread re-solves the MPC.

**Declaration:** `class LeggedController : public controller_interface::MultiInterfaceController<HybridJointInterface, hardware_interface::ImuSensorInterface, ContactSensorInterface>`

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Inherits from:** `controller_interface::MultiInterfaceController<HybridJointInterface, hardware_interface::ImuSensorInterface, ContactSensorInterface>`

#### Constructors

- `LeggedController() = default`: Initializes an unconfigured controller.

#### Destructor

- `~LeggedController() override`: Stops and joins the MPC thread and prints the MPC and WBC timing benchmarks.

#### Public Methods

- [`init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& controller_nh) override`](#leggedcontrollerinit) → `bool`: Builds the optimal control problem, MPC, estimator, WBC and hardware handles.
- [`update(const ros::Time& time, const ros::Duration& period) override`](#leggedcontrollerupdate) → `void`: Runs one estimation, policy evaluation, WBC and command cycle.
- [`starting(const ros::Time& time) override`](#leggedcontrollerstarting) → `void`: Seeds the MPC with the current state and waits for the first policy.
- `stopping(const ros::Time& /*time*/) override` → `void`: Stops MPC iterations by clearing `mpcRunning_`.

#### Protected Methods

- [`updateStateEstimation(const ros::Time& time, const ros::Duration& period)`](#leggedcontrollerupdatestateestimation) (`virtual`) → `void`: Reads the hardware handles, runs the estimator and refreshes `currentObservation_`.
- `setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile, bool verbose)` (`virtual`) → `void`: Creates the `LeggedInterface` and calls its `setupOptimalControlProblem()`.
- [`setupMpc()`](#leggedcontrollersetupmpc) (`virtual`) → `void`: Creates the SQP MPC, the RBD conversions and the ROS reference and gait modules.
- [`setupMrt()`](#leggedcontrollersetupmrt) (`virtual`) → `void`: Creates the MPC–MRT interface and starts the MPC thread.
- `setupStateEstimate(const std::string& taskFile, bool verbose)` (`virtual`) → `void`: Creates a `KalmanFilterEstimate`, loads its `kalmanFilter` settings and sets `currentObservation_.time` to 0.

#### Protected Properties

- `leggedInterface_` (`std::shared_ptr<LeggedInterface>`): OCS2 robot interface (model, problem, settings).
- `eeKinematicsPtr_` (`std::shared_ptr<PinocchioEndEffectorKinematics>`): Foot kinematics for the `contactNames3DoF` frames.
- `hybridJointHandles_` (`std::vector<HybridJointHandle>`): Handles for the 12 actuated joints in OCS2 order.
- `contactHandles_` (`std::vector<ContactSensorHandle>`): Foot contact handles in `contactNames3DoF` order.
- `imuSensorHandle_` (`hardware_interface::ImuSensorHandle`): Handle of the `base_imu` sensor.
- `currentObservation_` (`SystemObservation`): Time, centroidal state, last input and mode given to the MPC.
- `measuredRbdState_` (`vector_t`): Estimated rigid-body state, $[\theta_{zyx}, p, q_j, \omega, v, \dot{q}_j]$, length 36.
- `stateEstimate_` (`std::shared_ptr<StateEstimateBase>`): State estimator.
- `rbdConversions_` (`std::shared_ptr<CentroidalModelRbdConversions>`): Converts the RBD state to the centroidal state.
- `wbc_` (`std::shared_ptr<WbcBase>`): Whole-body controller (a `WeightedWbc`).
- `safetyChecker_` (`std::shared_ptr<SafetyChecker>`): Orientation safety check.
- `mpc_` (`std::shared_ptr<MPC_BASE>`): MPC solver (an `SqpMpc`).
- `mpcMrtInterface_` (`std::shared_ptr<MPC_MRT_Interface>`): Thread-safe exchange of observations and policies with the MPC.
- `robotVisualizer_` (`std::shared_ptr<LeggedRobotVisualizer>`): RViz visualizer of the observation and the optimized policy.
- `selfCollisionVisualization_` (`std::shared_ptr<LeggedSelfCollisionVisualization>`): Self-collision marker publisher.
- `observationPublisher_` (`ros::Publisher`): Publisher of `legged_robot_mpc_observation`.

#### Private Properties

- `mpcThread_` (`std::thread`): Thread that calls `advanceMpc()`.
- `controllerRunning_` (`std::atomic_bool`): Keeps the MPC thread alive; cleared by the destructor or an MPC exception.
- `mpcRunning_` (`std::atomic_bool`): Enables MPC iterations; set by `starting()`, cleared by `stopping()`.
- `mpcTimer_` (`benchmark::RepeatedTimer`): Timing of `advanceMpc()`.
- `wbcTimer_` (`benchmark::RepeatedTimer`): Timing of `wbc_->update()`.

### LeggedCheaterController

Runs `LeggedController` with the ground-truth base state from `/ground_truth/state`; simulation only.

**Declaration:** `class LeggedCheaterController : public LeggedController`

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Inherits from:** `LeggedController`

#### Protected Methods

- `setupStateEstimate(const std::string& taskFile, bool verbose) override` → `void`: Creates a `FromTopicStateEstimate`; both parameters are unused.

### SafetyChecker

Determines whether the measured base roll is within $\pm\pi/2$.

**Declaration:** `class SafetyChecker`

**File:** [SafetyChecker.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/SafetyChecker.h)

#### Constructors

- `explicit SafetyChecker(const CentroidalModelInfo& info)`: Stores a reference to the model information.

#### Public Methods

- [`check(const SystemObservation& observation, const vector_t& /*optimized_state*/, const vector_t& /*optimized_input*/)`](#safetycheckercheck) → `bool`: Returns the result of `checkOrientation()`; the optimized state and input are unused.

#### Protected Methods

- [`checkOrientation(const SystemObservation& observation)`](#safetycheckercheckorientation) → `bool`: Determines whether the base roll lies in $[-\pi/2, \pi/2]$.

#### Protected Properties

- `info_` (`const CentroidalModelInfo&`): Model information used to index the base pose.

### TargetTrajectoriesPublisher

Converts `/move_base_simple/goal` and `/cmd_vel` messages into OCS2 target trajectories using the latest MPC observation.

**Declaration:** `class TargetTrajectoriesPublisher final`

**File:** [TargetTrajectoriesPublisher.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/TargetTrajectoriesPublisher.h)

#### Type Aliases

- `CmdToTargetTrajectories` (`std::function<TargetTrajectories(const vector_t& cmd, const SystemObservation& observation)>`): Conversion from a command vector to target trajectories.

#### Constructors

- [`TargetTrajectoriesPublisher(::ros::NodeHandle& nh, const std::string& topicPrefix, CmdToTargetTrajectories goalToTargetTrajectories, CmdToTargetTrajectories cmdVelToTargetTrajectories)`](#targettrajectoriespublishertargettrajectoriespublisher): Creates the target publisher and the observation, goal and velocity subscribers.

#### Private Properties

- `goalToTargetTrajectories_` (`CmdToTargetTrajectories`): Goal conversion.
- `cmdVelToTargetTrajectories_` (`CmdToTargetTrajectories`): Velocity-command conversion.
- `targetTrajectoriesPublisher_` (`std::unique_ptr<TargetTrajectoriesRosPublisher>`): Publisher of `<topicPrefix>_mpc_target`.
- `observationSub_`, `goalSub_`, `cmdVelSub_` (`::ros::Subscriber`): Subscribers of `<topicPrefix>_mpc_observation`, `/move_base_simple/goal` and `/cmd_vel`.
- `buffer_` (`tf2_ros::Buffer`): TF buffer used to transform goals into `odom`.
- `tf2_` (`tf2_ros::TransformListener`): TF listener feeding `buffer_`.
- `latestObservationMutex_` (`mutable std::mutex`): Guards `latestObservation_` in the observation callback.
- `latestObservation_` (`SystemObservation`): Most recent MPC observation.

### LeggedSelfCollisionVisualization

Publishes self-collision distance markers at most `maxUpdateFrequency` times per second.

**Declaration:** `class LeggedSelfCollisionVisualization : public GeometryInterfaceVisualization`

**File:** [LeggedSelfCollisionVisualization.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/visualization/LeggedSelfCollisionVisualization.h)

**Inherits from:** `GeometryInterfaceVisualization` (OCS2, frame `odom`)

#### Constructors

- `LeggedSelfCollisionVisualization(PinocchioInterface pinocchioInterface, PinocchioGeometryInterface geometryInterface, const CentroidalModelPinocchioMapping& mapping, ros::NodeHandle& nh, scalar_t maxUpdateFrequency = 50.0)`: Initializes the visualizer with a cloned mapping and a minimum publish interval $1/f_{\max}$.

#### Public Methods

- `update(const SystemObservation& observation)` → `void`: Publishes the collision distances for the Pinocchio joint positions of `observation.state` when more than the minimum interval has passed since the last publish.

#### Private Properties

- `mappingPtr_` (`std::unique_ptr<CentroidalModelPinocchioMapping>`): Centroidal-to-Pinocchio state mapping.
- `lastTime_` (`scalar_t`): Observation time of the last publish.
- `minPublishTimeDifference_` (`scalar_t`): Minimum interval between publishes, in seconds.

## Functions

### LeggedController::init

Builds the optimal control problem, MPC, estimator, WBC and hardware handles.

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Declaration:**

```cpp
bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& controller_nh) override;
```

#### Parameters

- `robot_hw` (`hardware_interface::RobotHW*`): Hardware exposing `HybridJointInterface`, `ContactSensorInterface` and `ImuSensorInterface`.
- `controller_nh` (`ros::NodeHandle&`): Node handle used to read the global parameters `/urdfFile`, `/taskFile` and `/referenceFile`.

#### Returns

- `bool`: Always `true`.

#### Exceptions

- `std::invalid_argument`: Propagated from `LeggedInterface` when the task, URDF or reference file does not exist.
- `hardware_interface::HardwareInterfaceException`: Propagated from `getHandle()` when a joint, contact or `base_imu` handle is missing.

#### Algorithmic Pseudocode

```text
read urdfFile, taskFile, referenceFile from the parameter server
read legged_robot_interface.verbose from taskFile

setupLeggedInterface(taskFile, urdfFile, referenceFile, verbose)
setupMpc()
setupMrt() //starts the MPC thread, idle until mpcRunning_

create eeKinematicsPtr_ for contactNames3DoF
create robotVisualizer_ and selfCollisionVisualization_

foreach name in [LF_HAA, LF_HFE, LF_KFE, LH_HAA, LH_HFE, LH_KFE, RF_HAA, RF_HFE, RF_KFE, RH_HAA, RH_HFE, RH_KFE]
    add hybrid joint handle of name to hybridJointHandles_
foreach name in contactNames3DoF
    add contact handle of name to contactHandles_
set imuSensorHandle_ to the handle "base_imu"

setupStateEstimate(taskFile, verbose)
create wbc_ as WeightedWbc and load its task settings from taskFile
create safetyChecker_
return true
```

#### Assumptions and Limitations

- Joint names are hard-coded in OCS2 leg order (LF, LH, RF, RH); the URDF must use these names.

### LeggedController::starting

Seeds the MPC with the current state and waits until the first policy is available.

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Declaration:**

```cpp
void starting(const ros::Time& time) override;
```

#### Parameters

- `time` (`const ros::Time&`): Controller start time.

#### Algorithmic Pseudocode

```text
set currentObservation_.state to zero (stateDim)
updateStateEstimation(time, 0.002 s)
set currentObservation_.input to zero (inputDim)
set currentObservation_.mode to STANCE

target = one-point TargetTrajectories at (time, state, input) of currentObservation_
give currentObservation_ to mpcMrtInterface_
set target as the reference manager's target trajectories

while no initial policy received and ros::ok()
    mpcMrtInterface_->advanceMpc()
    sleep for 1 / mrtDesiredFrequency_

set mpcRunning_ to true
```

#### Side Effects

- Blocks the controller manager until the first MPC solution exists.

### LeggedController::update

Runs one estimation, policy evaluation, WBC and command cycle.

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Declaration:**

```cpp
void update(const ros::Time& time, const ros::Duration& period) override;
```

#### Parameters

- `time` (`const ros::Time&`): Current time.
- `period` (`const ros::Duration&`): Time since the last update, in seconds.

#### Mathematical Formulation

**Optimized state and input at the current time**

$$
(\mathbf{x}^{*}, \mathbf{u}^{*}, m) = \pi(t, \hat{\mathbf{x}})
$$

**WBC solution and joint torque**

$$
\boldsymbol{\tau} = \text{tail}_{12}\big(\text{WBC}(\mathbf{x}^{*}, \mathbf{u}^{*}, \hat{\mathbf{x}}_{\text{rbd}}, m, \Delta t)\big)
$$

**Joint references**

$$
\mathbf{q}_{j,\text{des}} = \mathbf{x}^{*}_{12:24}
$$

$$
\dot{\mathbf{q}}_{j,\text{des}} = \mathbf{u}^{*}_{12:24}
$$

**Command sent per joint $j$ (applied downstream by the hardware or simulator)**

$$
\tau_{j,\text{motor}} = 0\,(q_{j,\text{des}} - q_j) + 3\,(\dot{q}_{j,\text{des}} - \dot{q}_j) + \tau_j
$$

- $\pi$: Current MPC policy (`evaluatePolicy`), $m$: planned mode (`plannedMode`).
- $\hat{\mathbf{x}}$: Estimated centroidal state; $\hat{\mathbf{x}}_{\text{rbd}}$: `measuredRbdState_`.
- $\mathbf{x}^{*}_{12:24}$ and $\mathbf{u}^{*}_{12:24}$: joint angles of the centroidal state and joint velocities of the input (`getJointAngles`, `getJointVelocities`).

#### Algorithmic Pseudocode

```text
updateStateEstimation(time, period)
give currentObservation_ to mpcMrtInterface_
mpcMrtInterface_->updatePolicy() //swap in the newest MPC solution if one is ready

evaluate the policy at (currentObservation_.time, currentObservation_.state)
    -> optimizedState, optimizedInput, plannedMode
set currentObservation_.input = optimizedInput

x = wbc_->update(optimizedState, optimizedInput, measuredRbdState_, plannedMode, period)
torque = last 12 entries of x
posDes = joint angles of optimizedState
velDes = joint velocities of optimizedInput

if not safetyChecker_->check(currentObservation_, optimizedState, optimizedInput)
    stopRequest(time) //commands below are still written this tick

foreach actuated joint j
    hybridJointHandles_[j].setCommand(posDes(j), velDes(j), kp = 0, kd = 3, torque(j))

update robotVisualizer_ and selfCollisionVisualization_
publish currentObservation_ on legged_robot_mpc_observation
```

```mermaid
flowchart LR
    A[Hardware handles] --> B[updateStateEstimation]
    B --> C[setCurrentObservation / updatePolicy]
    C --> D[evaluatePolicy]
    D --> E[WeightedWbc update]
    E --> F{Safety check}
    F -->|fail| G[stopRequest]
    F --> H[setCommand pos, vel, kp 0, kd 3, torque]
    G --> H
```

#### Assumptions and Limitations

- The position gain is 0, so only joint damping and the WBC torque act; the README describes "low-gain joint-space position and velocity PD".
- The commands are written even in the tick in which the safety check fails.

### LeggedController::updateStateEstimation

Reads the hardware handles, runs the estimator and refreshes `currentObservation_`.

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Declaration:**

```cpp
virtual void updateStateEstimation(const ros::Time& time, const ros::Duration& period);
```

#### Parameters

- `time` (`const ros::Time&`): Current time.
- `period` (`const ros::Duration&`): Time since the last update.

#### Mathematical Formulation

**Yaw unwrapping**

$$
\psi_k = \psi_{k-1} + \operatorname{wrap}_{(-\pi,\pi]}(\psi_k^{\text{raw}} - \psi_{k-1})
$$

- $\psi$: `currentObservation_.state(9)`, base yaw; $\operatorname{wrap}$: `angles::shortest_angular_distance`.

#### Algorithmic Pseudocode

```text
read joint positions and velocities from hybridJointHandles_
read contact flags from contactHandles_
read quaternion, angular velocity, linear acceleration and their covariances from imuSensorHandle_

stateEstimate_->updateJointStates(jointPos, jointVel)
stateEstimate_->updateContact(contactFlag)
stateEstimate_->updateImu(quat, angularVel, linearAccel, covariances)
measuredRbdState_ = stateEstimate_->update(time, period)

currentObservation_.time += period
yawLast = currentObservation_.state(9)
currentObservation_.state = centroidal state from measuredRbdState_
set currentObservation_.state(9) to the unwrapped yaw
currentObservation_.mode = mode number of the measured contact flags
```

#### Assumptions and Limitations

- The observation mode comes from measured contact, while the WBC uses the planned mode from the policy.

### LeggedController::setupMpc

Creates the SQP MPC, the RBD conversions and the ROS reference and gait modules.

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Declaration:**

```cpp
virtual void setupMpc();
```

#### Algorithmic Pseudocode

```text
mpc_ = SqpMpc(mpcSettings, sqpSettings, optimal control problem, initializer)
rbdConversions_ = CentroidalModelRbdConversions(pinocchio interface, model info)

gaitReceiver = GaitReceiver(gait schedule, "legged_robot") //subscribes legged_robot_mpc_mode_schedule
rosReferenceManager = RosReferenceManager("legged_robot", reference manager)
rosReferenceManager subscribes //legged_robot_mode_schedule, legged_robot_mpc_target
add gaitReceiver as a synchronized module of the solver
set rosReferenceManager as the solver's reference manager
advertise legged_robot_mpc_observation
```

### LeggedController::setupMrt

Creates the MPC–MRT interface and starts the MPC thread.

**Files:** [LeggedController.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/LeggedController.h), [LeggedController.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/LeggedController.cpp)

**Declaration:**

```cpp
virtual void setupMrt();
```

#### Algorithmic Pseudocode

```text
mpcMrtInterface_ = MPC_MRT_Interface(mpc_)
initialize its rollout with the LeggedInterface rollout
reset mpcTimer_
set controllerRunning_ to true

start mpcThread_:
    while controllerRunning_
        try
            executeAndSleep at mpcDesiredFrequency_:
                if mpcRunning_
                    time and run mpcMrtInterface_->advanceMpc()
        on std::exception
            set controllerRunning_ to false
            log the error
            stopRequest()

set the thread priority to sqpSettings.threadPriority
```

#### Side Effects

- Spawns `mpcThread_`; an exception in the solver stops the controller.

### SafetyChecker::check

Returns the result of `checkOrientation()`.

**File:** [SafetyChecker.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/SafetyChecker.h)

**Declaration:**

```cpp
bool check(const SystemObservation& observation, const vector_t& /*optimized_state*/, const vector_t& /*optimized_input*/);
```

#### Parameters

- `observation` (`const SystemObservation&`): Current observation.
- unnamed (`const vector_t&`): Optimized state; unused.
- unnamed (`const vector_t&`): Optimized input; unused.

#### Returns

- `bool`: `true` when the orientation check passes.

### SafetyChecker::checkOrientation

Determines whether the base roll lies in $[-\pi/2, \pi/2]$.

**File:** [SafetyChecker.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/SafetyChecker.h)

**Declaration:**

```cpp
bool checkOrientation(const SystemObservation& observation);
```

#### Parameters

- `observation` (`const SystemObservation&`): Current observation.

#### Returns

- `bool`: `false`, after printing an error, when the roll is outside the range; `true` otherwise.

#### Mathematical Formulation

**Safety condition**

$$
|\phi| \le \frac{\pi}{2}
$$

- $\phi$: `getBasePose(observation.state, info_)(5)`, the roll angle of the base pose $[x, y, z, \psi, \theta, \phi]$.

### TargetTrajectoriesPublisher::TargetTrajectoriesPublisher

Creates the target publisher and the observation, goal and velocity subscribers.

**File:** [TargetTrajectoriesPublisher.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/include/legged_controllers/TargetTrajectoriesPublisher.h)

**Declaration:**

```cpp
TargetTrajectoriesPublisher(::ros::NodeHandle& nh, const std::string& topicPrefix, CmdToTargetTrajectories goalToTargetTrajectories,
                            CmdToTargetTrajectories cmdVelToTargetTrajectories);
```

#### Parameters

- `nh` (`::ros::NodeHandle&`): Node handle.
- `topicPrefix` (`const std::string&`): Prefix of the OCS2 topics (`legged_robot`).
- `goalToTargetTrajectories` (`CmdToTargetTrajectories`): Goal conversion.
- `cmdVelToTargetTrajectories` (`CmdToTargetTrajectories`): Velocity-command conversion.

#### Algorithmic Pseudocode

```text
create the publisher of <topicPrefix>_mpc_target

on <topicPrefix>_mpc_observation
    lock latestObservationMutex_
    latestObservation_ = observation

on /move_base_simple/goal
    if latestObservation_.time == 0
        return
    transform the pose into odom (0.2 s timeout)
    if the transform fails
        warn and return
    euler = rotation matrix of the goal orientation, eulerAngles(0, 1, 2)
    cmdGoal = [x, y, z, euler.z, euler.y, euler.x]
    publish goalToTargetTrajectories_(cmdGoal, latestObservation_)

on /cmd_vel
    if latestObservation_.time == 0
        return
    cmdVel = [linear.x, linear.y, linear.z, angular.z]
    publish cmdVelToTargetTrajectories_(cmdVel, latestObservation_)
```

#### Assumptions and Limitations

- The goal and velocity callbacks read `latestObservation_` without locking the mutex.
- `eulerAngles(0, 1, 2)` is an XYZ decomposition; its `z()` equals the yaw only for small roll and pitch.

### estimateTimeToTarget

Computes the time needed to reach a base displacement at the configured speeds.

**File:** [TargetTrajectoriesPublisher.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/TargetTrajectoriesPublisher.cpp)

**Declaration:**

```cpp
scalar_t estimateTimeToTarget(const vector_t& desiredBaseDisplacement);
```

#### Parameters

- `desiredBaseDisplacement` (`const vector_t&`): Base pose difference $[\Delta x, \Delta y, \Delta z, \Delta\psi, \Delta\theta, \Delta\phi]$.

#### Returns

- `scalar_t`: Time to target, in seconds.

#### Mathematical Formulation

**Rotation time**

$$
t_{\text{rot}} = \frac{|\Delta\psi|}{\omega_{\text{target}}}
$$

**Translation time**

$$
t_{\text{disp}} = \frac{\sqrt{\Delta x^2 + \Delta y^2}}{v_{\text{target}}}
$$

**Time to target**

$$
t = \max(t_{\text{rot}}, t_{\text{disp}})
$$

- $\omega_{\text{target}}$, $v_{\text{target}}$: `TARGET_ROTATION_VELOCITY`, `TARGET_DISPLACEMENT_VELOCITY` from `reference.info`.

#### Assumptions and Limitations

- $\Delta\psi$ is not wrapped, so a goal across $\pm\pi$ can give a long rotation time.

### targetPoseToTargetTrajectories

Builds a two-point state trajectory from the current to a target base pose.

**File:** [TargetTrajectoriesPublisher.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/TargetTrajectoriesPublisher.cpp)

**Declaration:**

```cpp
TargetTrajectories targetPoseToTargetTrajectories(const vector_t& targetPose, const SystemObservation& observation,
                                                  const scalar_t& targetReachingTime);
```

#### Parameters

- `targetPose` (`const vector_t&`): Target base pose $[x, y, z, \psi, \theta, \phi]$.
- `observation` (`const SystemObservation&`): Current observation.
- `targetReachingTime` (`const scalar_t&`): Absolute time of the second point, in seconds.

#### Returns

- `TargetTrajectories`: Times $\{t_{\text{obs}}, t_{\text{target}}\}$; states $[\mathbf{0}_6, \text{pose}, \mathbf{q}_{j,\text{default}}]$ with the current pose's height set to `COM_HEIGHT` and pitch and roll set to 0; two zero inputs.

### goalToTargetTrajectories

Converts a pose goal into target trajectories.

**File:** [TargetTrajectoriesPublisher.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/TargetTrajectoriesPublisher.cpp)

**Declaration:**

```cpp
TargetTrajectories goalToTargetTrajectories(const vector_t& goal, const SystemObservation& observation);
```

#### Parameters

- `goal` (`const vector_t&`): Goal $[x, y, z, \psi, \theta, \phi]$ in `odom`.
- `observation` (`const SystemObservation&`): Current observation.

#### Returns

- `TargetTrajectories`: Trajectory to the target pose $[x, y, z_{\text{com}}, \psi, 0, 0]$, reached at $t_{\text{obs}} + $ `estimateTimeToTarget(targetPose - currentPose)`. The goal height, pitch and roll are ignored.

### cmdVelToTargetTrajectories

Converts a velocity command into target trajectories over one MPC horizon.

**File:** [TargetTrajectoriesPublisher.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/TargetTrajectoriesPublisher.cpp)

**Declaration:**

```cpp
TargetTrajectories cmdVelToTargetTrajectories(const vector_t& cmdVel, const SystemObservation& observation);
```

#### Parameters

- `cmdVel` (`const vector_t&`): Command $[v_x, v_y, v_z, \omega_z]$ in the base frame.
- `observation` (`const SystemObservation&`): Current observation.

#### Returns

- `TargetTrajectories`: Trajectory reaching the integrated pose after $T$, with both points' first three state entries (normalized linear momentum) set to the world-frame velocity.

#### Mathematical Formulation

**World-frame linear velocity**

$$
\mathbf{v}_W = \mathbf{R}_{zyx}(\psi, \theta, \phi)\,\mathbf{v}_{\text{cmd}}
$$

**Target planar position**

$$
\mathbf{p}_{xy,\text{target}} = \mathbf{p}_{xy} + \mathbf{v}_{W,xy}\,T
$$

**Target yaw**

$$
\psi_{\text{target}} = \psi + \omega_z T
$$

- $T$: `TIME_TO_TARGET`, equal to `mpc.timeHorizon`; the target height is `COM_HEIGHT` and the target pitch and roll are 0.

#### Mathematical Pseudocode

```text
cmdVelRot = R_zyx(currentPose[3:6]) * cmdVel[0:3]

target = [x + cmdVelRot.x * T, y + cmdVelRot.y * T, COM_HEIGHT, yaw + cmdVel[3] * T, 0, 0]
trajectories = targetPoseToTargetTrajectories(target, observation, t_obs + T)

stateTrajectory[0][0:3] = cmdVelRot
stateTrajectory[1][0:3] = cmdVelRot
return trajectories
```

### main

Runs the `legged_robot_target` node.

**File:** [TargetTrajectoriesPublisher.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/src/TargetTrajectoriesPublisher.cpp)

**Declaration:**

```cpp
int main(int argc, char** argv);
```

#### Parameters

- `argc` (`int`): Argument count.
- `argv` (`char**`): Arguments.

#### Returns

- `int`: 0 after `ros::spin()` returns.

#### Algorithmic Pseudocode

```text
init ROS node legged_robot_target
read /referenceFile and /taskFile
load comHeight, defaultJointState, targetRotationVelocity, targetDisplacementVelocity from referenceFile
load mpc.timeHorizon from taskFile as TIME_TO_TARGET
create TargetTrajectoriesPublisher(nh, "legged_robot", goalToTargetTrajectories, cmdVelToTargetTrajectories)
ros::spin()
```

## Notes

- The OCS2 topic names above follow the OCS2 `RosReferenceManager`, `GaitReceiver` and `TargetTrajectoriesRosPublisher` conventions (checked against the ROS 2 port in `src/ocs2`; the ROS 1 version used here was not inspected).
- `stopping()` only clears `mpcRunning_`; the MPC thread keeps running until the controller is destroyed.
- The WBC is hard-wired to `WeightedWbc`; `HierarchicalWbc` exists in [legged_wbc](../legged_wbc/design.md) but is not selectable by parameter.
