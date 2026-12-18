# Controller bringup documentation

The controller bringup starts the packages that make up our MPC-WBC controller implementation.
The controller stack selects the startup profile and supplies run-specific settings, including
the odometry frame, terrain mode, and whether the foothold planner runs.

- [Launch and profile usage](../README.md)
- [Controller stack launch](../launch/controller_stack.launch.py) and [launch pseudocode](../pseudocode/controller_stack.md)
- [Default controller profile: robust](../config/presets/robust/profile.yaml) (the name `default` loads it, [default/profile.yaml](../config/presets/default/profile.yaml))
- [legacy_default](archive/legacy_default/README.md): the old default profile, archived 2026-12-17
- [Run overlays](../config/run_overlays/) and [Go2 launch defaults](../config/setups/go2/go2_launch_defaults.yaml)
