# Controller bringup documentation

The controller bringup starts the packages that make up our MPC-WBC controller implementation.
The controller stack selects the startup profile and supplies run-specific settings, including
the odometry frame, terrain mode, and whether the foothold planner runs.

- [Launch and profile usage](../README.md)
- [Controller stack launch](../launch/controller_stack.launch.py) and [launch pseudocode](../pseudocode/controller_stack.md)
- [Default controller profile](../config/presets/default/profile.yaml)
- [Run overlays](../config/run_overlays/) and [Go2 launch defaults](../config/setups/go2/go2_launch_defaults.yaml)
