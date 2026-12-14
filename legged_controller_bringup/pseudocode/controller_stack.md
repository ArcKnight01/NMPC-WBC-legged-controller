

## `controller_stack.get_profile_chain()`

<a id="get-profile-chain-pseudocode"></a>

[contract:controller-profile-selection](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:controller-profile-selection) · [`system` · proposed profile selection before controller startup](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-profile-chain) · [`controller_stack.get_profile_chain()`](../launch/controller_stack.launch.py#L46) · Exact · launch-time contract.

Append the selected profile folder, then follow each declared base until the name is empty. Reject a missing folder.

## `controller_stack.get_profile_file()`

<a id="get-profile-file-pseudocode"></a>

[contract:controller-profile-selection](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:controller-profile-selection) · [`system` · proposed profile selection before controller startup](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-profile-file) · [`controller_stack.get_profile_file()`](../launch/controller_stack.launch.py#L87) · Exact · launch-time contract.

Search most-specific first and return the first existing file. Return the caller’s default when none exists.

## `controller_stack.build_controller_stack()`

<a id="build-controller-stack-pseudocode"></a>

[contract:controller-profile-selection](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:controller-profile-selection) · [`system` · proposed profile selection before controller startup](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-build-controller-stack) · [`controller_stack.build_controller_stack()`](../launch/controller_stack.launch.py#L116) · Exact · launch-time contract.

Resolve the profile chain and select each package overlay. Add the run settings: `odom_frame` set last on the MPC and WBC (odom for our estimator, world for ground-truth odometry), the flat-ground run overlays after the profile's MPC and WBC files when `terrain` is `flat_ground`, and the foothold planner only when `foothold_planner` allows it and the profile has `footholds.yaml`. Select a single commissioning file. Include the estimator, gait scheduler, MPC and WBC launch descriptions in separate launch-configuration scopes. Create the execution relay with the package parameters, optional overlay and launch time override.

## `controller_stack.generate_launch_description()`

<a id="generate-launch-description-pseudocode"></a>

[contract:controller-launch-entry](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:controller-launch-entry) · [`high level/go2_highlevel_grouped` · proposed profile selection before controller startup](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-generate-launch-description) · [`controller_stack.generate_launch_description()`](../launch/controller_stack.launch.py#L216) · Exact · launch-time entry.

Declare profile, simulation time, world name and transform settings. Defer construction of the launch actions to build_controller_stack.
