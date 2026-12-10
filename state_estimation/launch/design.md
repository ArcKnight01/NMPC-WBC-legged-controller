# Design

Launch files for state_estimation and its headless simulations.

## File Structure

```text
launch/
├── design.md
├── go2_ocs2_headless.launch.py
├── sim_headless.launch.py
└── state_estimation.launch.py
```

ROS 2 launch files: the estimator with its bridges, and two headless Go2 Gazebo Harmonic simulations (the basic controller and the OCS2 controller). Launch arguments are documented in the package [README](../README.md#launch-files).

- [`go2_ocs2_headless.launch.py`](go2_ocs2_headless.launch.py): Start the Go2 Gazebo Harmonic simulation with ocs2_quadruped_controller, server-only (no GUI, no RViz).
- [`sim_headless.launch.py`](sim_headless.launch.py): Start the Go2 Gazebo Harmonic simulation server-only (no GUI, no RViz).
- [`state_estimation.launch.py`](state_estimation.launch.py): Launch the state_estimation node with the Go2 URDF from go2_description.

## Topics

### Functions

**[go2_ocs2_headless.launch.py](go2_ocs2_headless.launch.py)**

- [`build_launch_actions(context: LaunchContext, *args: object, **kwargs: object)`](#go2_ocs2_headlesslaunchbuild_launch_actions) → `list`: Build the simulation actions once the launch arguments are resolved.
- [`generate_launch_description()`](#go2_ocs2_headlesslaunchgenerate_launch_description) → `LaunchDescription`: Declare the arguments and defer the actions to build_launch_actions.

**[sim_headless.launch.py](sim_headless.launch.py)**

- [`build_launch_actions(context: LaunchContext, *args: object, **kwargs: object)`](#sim_headlesslaunchbuild_launch_actions) → `list`: Build the simulation actions once the launch arguments are resolved.
- [`generate_launch_description()`](#sim_headlesslaunchgenerate_launch_description) → `LaunchDescription`: Declare the arguments and defer the actions to build_launch_actions.

**[state_estimation.launch.py](state_estimation.launch.py)**

- [`generate_launch_description()`](#state_estimationlaunchgenerate_launch_description) → `LaunchDescription`: Declare the arguments and the ground-truth, foot-force bridge and EKF nodes.

## Functions

### go2_ocs2_headless.launch.build_launch_actions

Build the simulation actions once the launch arguments are resolved.

**File:** [go2_ocs2_headless.launch.py](go2_ocs2_headless.launch.py)

**Declaration:**

```python
def build_launch_actions( context : LaunchContext, *args : object, **kwargs : object ) -> list:
```

#### Parameters

- `context` (`LaunchContext`): Holds the resolved launch configurations.
- `*args` (`object`): Unused; passed by OpaqueFunction.
- `**kwargs` (`object`): Unused; passed by OpaqueFunction.

#### Returns

- `list`: The launch actions.

#### Algorithmic Pseudocode

```text
read the launch configurations; world_path = gz_quadruped_playground/worlds/<world>.sdf
robot_description = xacro( <pkg_description>/xacro/robot.xacro, GAZEBO = true, EXTERNAL_SENSORS )
return clock bridge, Gazebo server ( -r -s ), robot_state_publisher, spawn, joint_state_broadcaster,
       then on its exit: imu_sensor_broadcaster,
       then on that exit: ocs2_quadruped_controller (spawner timeout, optional --param-file)
```

### go2_ocs2_headless.launch.generate_launch_description

Declare the arguments and defer the actions to build_launch_actions.

**File:** [go2_ocs2_headless.launch.py](go2_ocs2_headless.launch.py)

**Declaration:**

```python
def generate_launch_description() -> LaunchDescription:
```

#### Returns

- `LaunchDescription`: The launch arguments and an OpaqueFunction that runs build_launch_actions.

#### Algorithmic Pseudocode

```text
declare pkg_description, height, world, gz_verbosity, external_sensors,
        controller_params_file, spawner_timeout
build the simulation actions once they are resolved
```

### sim_headless.launch.build_launch_actions

Build the simulation actions once the launch arguments are resolved.

**File:** [sim_headless.launch.py](sim_headless.launch.py)

**Declaration:**

```python
def build_launch_actions( context : LaunchContext, *args : object, **kwargs : object ) -> list:
```

#### Parameters

- `context` (`LaunchContext`): Holds the resolved launch configurations.
- `*args` (`object`): Unused; passed by OpaqueFunction.
- `**kwargs` (`object`): Unused; passed by OpaqueFunction.

#### Returns

- `list`: The launch actions.

#### Algorithmic Pseudocode

```text
read pkg_description, height, world and gz_verbosity from the launch configurations
robot_description = xacro( <pkg_description>/xacro/robot.xacro, GAZEBO = true )
return clock bridge, Gazebo server ( -r -s ), robot_state_publisher, spawn,
       then on spawn exit: imu_sensor_broadcaster and joint_state_broadcaster,
       then on joint_state_broadcaster exit: unitree_guide_controller
```

### sim_headless.launch.generate_launch_description

Declare the arguments and defer the actions to build_launch_actions.

**File:** [sim_headless.launch.py](sim_headless.launch.py)

**Declaration:**

```python
def generate_launch_description() -> LaunchDescription:
```

#### Returns

- `LaunchDescription`: The launch arguments and an OpaqueFunction that runs build_launch_actions.

#### Algorithmic Pseudocode

```text
declare pkg_description, height, world, gz_verbosity
build the simulation actions once they are resolved
```

### state_estimation.launch.generate_launch_description

Declare the arguments and the ground-truth, foot-force bridge and EKF nodes.

**File:** [state_estimation.launch.py](state_estimation.launch.py)

**Declaration:**

```python
def generate_launch_description() -> LaunchDescription:
```

#### Returns

- `LaunchDescription`: The launch arguments, the ground_truth node (if publish_ground_truth), the foot-force ros_gz_bridge (if bridge_foot_forces) and the state_estimation EKF node (if run_estimator).

#### Algorithmic Pseudocode

```text
config, bridge config = files in this package's share/config
default URDF          = go2_description URDF, or "" if the package is not installed
declare the launch arguments
start ground_truth, foot_force_bridge and state_estimation, each under its condition,
with the EKF parameters from config_file overridden by the launch arguments
```
