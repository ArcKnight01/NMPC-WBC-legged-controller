"""
Starts wbc_node, which samples the MPC policy, solves the weighted QP and publishes the accepted joint torques on
ctrl_msgs/joint_effort_command, in its own component container. legged_controller_bringup's controller_stack.launch.py
includes it with a profile's files.

Usage: ros2 launch terrain_aware_legged_wbc wbc.launch.py commissioning_file:=<filled copy of wbc_commissioning.yaml>

Arguments: use_sim_time (default true), namespace (default empty), odometry_topic (default state_estimation/odom,
remapped onto the node's relative odom), and the parameter sources, listed in load order (a later source overrides an
earlier one):
  parameters_file (default config/core/core_param.yaml),
  setup_file (default legged_controller_bringup config/setups/go2/go2.yaml),
  design_file (default config/design_config.yaml),
  tuning_file (default config/tuning_config.yaml),
  overlay_parameters_file (default empty: none),
  extra_overlay_parameters_file (default empty: none; a run overlay),
  odom_frame (default empty: the files' value),
  commissioning_file (default config/core/wbc_commissioning.yaml, whose .nan entries the node rejects until filled).

The torque output is the only effort writer this file starts. Do not start it alongside another node that commands
the same joints (the swing-leg joint-position output, a hybrid or legacy controller).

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


def build_wbc_container( context : LaunchContext ) -> list:
    """
    Build the component container that loads wbc_node, with the overlay parameter file inserted when one is given.

    Parameters
    ----------
    context : LaunchContext
        Launch context, used to resolve overlay_parameters_file, extra_overlay_parameters_file and odom_frame, which
        are added only when not empty.

    Returns
    -------
    list
        One ComposableNodeContainer.
    """


    # pseudo-code:
    # parameters = [ parameters_file, setup_file, design_file, tuning_file ] + ( [ overlay_parameters_file ] if it is not empty )
    #              + ( [ extra_overlay_parameters_file ] if not empty ) + ( [ odom_frame ] if not empty ) + [ commissioning_file, use_sim_time ]
    # ( later files override earlier ones )
    # container wbc_container ( rclcpp_components ) loading wbc_node with those parameters, odom remapped to odometry_topic


    overlay_parameters_file = LaunchConfiguration( "overlay_parameters_file" ).perform( context )
    parameters              = [ LaunchConfiguration( "parameters_file" ), LaunchConfiguration( "setup_file" ), LaunchConfiguration( "design_file" ), LaunchConfiguration( "tuning_file" ) ]
    if overlay_parameters_file:
        parameters.append( overlay_parameters_file )
    extra_overlay_parameters_file = LaunchConfiguration( "extra_overlay_parameters_file" ).perform( context )
    if extra_overlay_parameters_file:   # a run overlay after the profile's file (bringup config/run_overlays/)
        parameters.append( extra_overlay_parameters_file )
    odom_frame = LaunchConfiguration( "odom_frame" ).perform( context )
    if odom_frame:                      # the run's odometry frame: odom (our estimator) or world (ground truth)
        parameters.append( { "odom_frame" : odom_frame } )
    parameters.append( LaunchConfiguration( "commissioning_file" ) )
    parameters.append( { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) } )


    # The node is a composable component, loaded into its own container; the standalone executable is not built
    return [ ComposableNodeContainer(
        name                         = "wbc_container",
        namespace                    = LaunchConfiguration( "namespace" ),
        package                      = "rclcpp_components",
        executable                   = "component_container",
        output                       = "screen",
        composable_node_descriptions = [
            ComposableNode(
                package    = "terrain_aware_legged_wbc",
                plugin     = "terrain_aware_legged_wbc::WbcNode",
                name       = "wbc_node",
                namespace  = LaunchConfiguration( "namespace" ),
                parameters = parameters,
                remappings = [ ( "odom", LaunchConfiguration( "odometry_topic" ) ) ],
            ),
        ],
    ) ]


def generate_launch_description() -> LaunchDescription:
    """
    Build the launch description: the launch arguments and wbc_node in its component container.

    Returns
    -------
    LaunchDescription
        The eleven launch arguments (use_sim_time, namespace, parameters_file, setup_file, design_file, tuning_file,
        overlay_parameters_file, commissioning_file, extra_overlay_parameters_file, odom_frame, odometry_topic) and
        the container that loads terrain_aware_legged_wbc::WbcNode with the parameter sources in the order of
        build_wbc_container.
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/core/core_param.yaml ), design_file, overlay_parameters_file,
    #            tuning_file, commissioning_file, odometry_topic
    # container = build_wbc_container( context )        (when the launch runs)


    config_directory = os.path.join( get_package_share_directory( "terrain_aware_legged_wbc" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",            default_value = "true",                                                    description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",               default_value = "",                                                        description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file",         default_value = os.path.join( config_directory, "core", "core_param.yaml" ), description = "Core parameters of wbc_node with a verified source." ),
        DeclareLaunchArgument( "setup_file", default_value = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "setups", "go2", "go2.yaml" ), description = "Robot setup (legged_controller_bringup config/setups/go2/go2.yaml), loaded after the core file." ),
        DeclareLaunchArgument( "design_file",             default_value = os.path.join( config_directory, "design_config.yaml" ),    description = "Design selectors of wbc_node, loaded after parameters_file." ),
        DeclareLaunchArgument( "tuning_file",             default_value = os.path.join( config_directory, "tuning_config.yaml" ),    description = "Tuning values of wbc_node (task weights, swing gains), loaded after design_file; live-tunable." ),
        DeclareLaunchArgument( "overlay_parameters_file", default_value = "",                                                        description = "Optional parameter file loaded after parameters_file (for example a bringup profile's wbc.yaml)." ),
        DeclareLaunchArgument( "commissioning_file",      default_value = os.path.join( config_directory, "core", "wbc_commissioning.yaml" ), description = "Commissioning values of wbc_node (ages, tolerances)." ),
        DeclareLaunchArgument( "extra_overlay_parameters_file", default_value = "", description = "Optional run overlay loaded after overlay_parameters_file (bringup config/run_overlays/flat_ground_*.yaml); empty: none." ),
        DeclareLaunchArgument( "odom_frame", default_value = "", description = "odom_frame set last (odom: our estimator, world: ground truth); empty: the parameter files'." ),
        DeclareLaunchArgument( "odometry_topic",          default_value = "state_estimation/odom",                                   description = "Odometry the node reads as odom." ),


        OpaqueFunction( function = build_wbc_container ),
    ] )
