"""
Starts mpc_node, which solves the Go2 MPC on a timer and publishes the policy on mpc_policy, in its own component container.

Usage: ros2 launch terrain_aware_legged_mpc mpc.launch.py

Arguments (parameter files load in this order; a later file overrides an earlier one):
- use_sim_time (default true): follow the simulation clock.
- namespace (default empty): namespace of the container, the node and its relative topics.
- parameters_file (default config/core/core_param.yaml): core parameters.
- setup_file (default legged_controller_bringup config/setups/go2/go2.yaml): robot setup, after parameters_file.
- design_file (default config/design_config.yaml): design selectors, after setup_file.
- tuning_file (default config/tuning_config.yaml): tuning values, after design_file.
- preset (default empty): folder of config/presets/ (for example touchdown_xy) whose core_param.yaml,
  design_config.yaml and tuning_config.yaml, where present, load after tuning_file; an unknown preset is an error.
- task_file (default empty: the files' value): OCS2 task file (a bringup profile's task.info), set after the preset and
  before overlay_parameters_file, so a task_file in the profile's mpc.yaml still wins.
- overlay_parameters_file (default empty: none): a bringup preset's mpc.yaml, after the preset.
- extra_overlay_parameters_file (default empty: none): a run overlay, after overlay_parameters_file.
- odom_frame (default empty: the files' value): odom_frame set after every file.
- gait_file (default empty: the files' value or go2_description gait.info): OCS2 gait templates of contact schedule
  option C.
- odometry_topic (default state_estimation/odom): remapped onto the node's relative odom topic.
- stand_up (default false): true sets stand_up.enabled; the MPC holds the pose and stands up on a stand_up message.

@author: Aidan Carrier
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def build_mpc_container( context : LaunchContext ) -> list:
    """
    Build the component container that loads mpc_node with the parameter files and overrides in load order.

    Parameters
    ----------
    context : LaunchContext
        Launch context, used to resolve preset, task_file, overlay_parameters_file, extra_overlay_parameters_file, odom_frame,
        gait_file and stand_up.

    Returns
    -------
    list
        One ComposableNodeContainer.
    """


    # pseudo-code:
    # parameters = [ parameters_file, setup_file, design_file, tuning_file ] + ( presets/<preset>/ core_param.yaml, design_config.yaml, tuning_config.yaml if preset )
    #              + ( [ task_file ] if not empty ) + ( [ overlay_parameters_file ] if it is not empty ) + ( [ extra_overlay_parameters_file ] if not empty )
    #              + ( [ odom_frame ] if not empty ) + [ stand_up.enabled if stand_up ] + [ use_sim_time ]
    # container mpc_container ( rclcpp_components ) loading mpc_node with those parameters, odom remapped to odometry_topic


    overlay_parameters_file = LaunchConfiguration( "overlay_parameters_file" ).perform( context )
    parameters              = [ LaunchConfiguration( "parameters_file" ), LaunchConfiguration( "setup_file" ), LaunchConfiguration( "design_file" ), LaunchConfiguration( "tuning_file" ) ]
    preset                  = LaunchConfiguration( "preset" ).perform( context )
    if preset:
        preset_directory = os.path.join( get_package_share_directory( "terrain_aware_legged_mpc" ), "config", "presets", preset )
        if not os.path.isdir( preset_directory ):
            raise RuntimeError( f"Unknown mpc preset '{preset}': no {preset_directory}" )
        parameters += [ os.path.join( preset_directory, name ) for name in ( "core_param.yaml", "design_config.yaml", "tuning_config.yaml" )
                        if os.path.isfile( os.path.join( preset_directory, name ) ) ]
    task_file = LaunchConfiguration( "task_file" ).perform( context )
    if task_file:                       # a bringup profile's task.info (MPC horizon, solver settings)
        parameters.append( { "task_file" : task_file } )
    if overlay_parameters_file:
        parameters.append( overlay_parameters_file )
    extra_overlay_parameters_file = LaunchConfiguration( "extra_overlay_parameters_file" ).perform( context )
    if extra_overlay_parameters_file:   # a run overlay after the profile's file (bringup config/run_overlays/)
        parameters.append( extra_overlay_parameters_file )
    odom_frame = LaunchConfiguration( "odom_frame" ).perform( context )
    if odom_frame:                      # the run's odometry frame: odom (our estimator) or world (ground truth)
        parameters.append( { "odom_frame" : odom_frame } )
    gait_file = LaunchConfiguration( "gait_file" ).perform( context )
    if gait_file:   # OCS2 gait templates (option C) in place of go2_description gait.info
        parameters.append( { "gait_file" : gait_file } )
    if LaunchConfiguration( "stand_up" ).perform( context ).strip().lower() == "true":   # 09.01 MPC stand-up: hold, then stand on /stand_up
        parameters.append( { "stand_up.enabled" : True } )
    parameters.append( { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) } )


    # The node is a composable component, loaded into its own container; the standalone executable
    # ( ros2 run terrain_aware_legged_mpc mpc_node ) runs the same class
    return [ ComposableNodeContainer(
        name                         = "mpc_container",
        namespace                    = LaunchConfiguration( "namespace" ),
        package                      = "rclcpp_components",
        executable                   = "component_container",
        output                       = "screen",
        composable_node_descriptions = [
            ComposableNode(
                package    = "terrain_aware_legged_mpc",
                plugin     = "terrain_aware_legged_mpc::MpcNode",
                name       = "mpc_node",
                namespace  = LaunchConfiguration( "namespace" ),
                parameters = parameters,
                remappings = [ ( "odom", LaunchConfiguration( "odometry_topic" ) ) ],
            ),
        ],
    ) ]


def generate_launch_description() -> LaunchDescription:
    """
    Build the launch description: the launch arguments and mpc_node in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments listed in the module docstring, and the OpaqueFunction that builds the container loading
        terrain_aware_legged_mpc::MpcNode (build_mpc_container).
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/core/core_param.yaml ), design_file
    #            ( default config/design_config.yaml ), preset, overlay_parameters_file, odometry_topic
    # container = build_mpc_container( context )        (when the launch runs)


    config_directory = os.path.join( get_package_share_directory( "terrain_aware_legged_mpc" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                       description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                           description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "core", "core_param.yaml" ), description = "Core parameters of mpc_node." ),
        DeclareLaunchArgument( "setup_file", default_value = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "setups", "go2", "go2.yaml" ), description = "Robot setup (legged_controller_bringup config/setups/go2/go2.yaml), loaded after the core file." ),
        DeclareLaunchArgument( "design_file",     default_value = os.path.join( config_directory, "design_config.yaml" ), description = "Design selectors of mpc_node, loaded after parameters_file." ),
        DeclareLaunchArgument( "tuning_file",     default_value = os.path.join( config_directory, "tuning_config.yaml" ), description = "Tuning values of mpc_node (Q, R diagonals, barrier weights), loaded after design_file; read at startup." ),
        DeclareLaunchArgument( "preset",          default_value = "",                                           description = "Package preset, a folder of config/presets (touchdown_xy); empty: none." ),
        DeclareLaunchArgument( "gait_file",       default_value = "",                                           description = "OCS2 gait templates for option C; empty: the parameter files / the node default (go2_description gait.info)." ),
        DeclareLaunchArgument( "task_file",       default_value = "",                                           description = "OCS2 task file set before overlay_parameters_file (a bringup profile's task.info); empty: the parameter files'." ),
        DeclareLaunchArgument( "overlay_parameters_file", default_value = "",                                   description = "Optional parameter file loaded last (a bringup preset's mpc.yaml)." ),
        DeclareLaunchArgument( "extra_overlay_parameters_file", default_value = "", description = "Optional run overlay loaded after overlay_parameters_file (bringup config/run_overlays/flat_ground_*.yaml); empty: none." ),
        DeclareLaunchArgument( "odom_frame", default_value = "", description = "odom_frame set last (odom: our estimator, world: ground truth); empty: the parameter files'." ),
        DeclareLaunchArgument( "odometry_topic",  default_value = "state_estimation/odom",                      description = "Odometry the node reads as odom." ),
        DeclareLaunchArgument( "stand_up",        default_value = "false",                                      description = "true: MPC stand-up ( stand_up.enabled ): hold the pose, stand up on a stand_up message." ),


        OpaqueFunction( function = build_mpc_container ),
    ] )
