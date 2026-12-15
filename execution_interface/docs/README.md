# Execution interface documentation

The execution interface connects the controller's joint effort commands to the robot command
interface. The controller stack starts the node and selects the configuration layers.

- [Node implementation](../src/execution_interface.cpp) and [pseudocode](../pseudocode/execution_interface.md)
- [Design parameters](../config/design_config.yaml) and [tuning parameters](../config/tuning_config.yaml)
- [Controller stack launch](../../legged_controller_bringup/launch/controller_stack.launch.py)
- [Joint effort message](../../interfaces/traversability_aware_legged_interfaces/msg/JointEffortCommand.msg)
