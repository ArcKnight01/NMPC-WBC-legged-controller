"""
Starts mpc_node, which solves the Go2 MPC on a timer and publishes the policy on mpc_policy, in its own component container.

Usage: ros2 launch terrain_aware_legged_mpc mpc.launch.py

Arguments: use_sim_time (default true), namespace (default empty), parameters_file (default config/mpc.yaml),
overlay_parameters_file (default empty: none; for example config/mpc_touchdown_xy.yaml, loaded after parameters_file),
odometry_topic (default state_estimation/odom, remapped onto the node's relative odom), stand_up (default false; true sets
stand_up.enabled: the MPC holds the pose and stands up on a /stand_up message).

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
    Build the component container that loads mpc_node, with the overlay parameter file appended when one is given.

    Parameters
    ----------
    context : LaunchContext
        Launch context, used to read overlay_parameters_file.

    Returns
    -------
    list
        One ComposableNodeContainer.
    """


    # pseudo-code:
    # parameters = [ parameters_file ] + ( [ overlay_parameters_file ] if it is not empty ) + [ stand_up.enabled if stand_up ] + [ use_sim_time ]
    # container mpc_container ( rclcpp_components ) loading mpc_node with those parameters, odom remapped to odometry_topic


    overlay_parameters_file = LaunchConfiguration( "overlay_parameters_file" ).perform( context )
    parameters              = [ LaunchConfiguration( "parameters_file" ) ]
    if overlay_parameters_file:
        parameters.append( overlay_parameters_file )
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
        The launch arguments use_sim_time, namespace, parameters_file, overlay_parameters_file and odometry_topic,
        and the container that loads terrain_aware_legged_mpc::MpcNode with mpc.yaml (and the overlay, if any).
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/mpc.yaml ), overlay_parameters_file, odometry_topic
    # container = build_mpc_container( context )        (when the launch runs)


    config_directory = os.path.join( get_package_share_directory( "terrain_aware_legged_mpc" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                       description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                           description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "mpc.yaml" ), description = "Parameters of mpc_node." ),
        DeclareLaunchArgument( "gait_file",       default_value = "",                                           description = "OCS2 gait templates for option C; empty: mpc.yaml / the node default (go2_description gait.info)." ),
        DeclareLaunchArgument( "overlay_parameters_file", default_value = "",                                   description = "Optional parameter file loaded after parameters_file (for example mpc_touchdown_xy.yaml)." ),
        DeclareLaunchArgument( "odometry_topic",  default_value = "state_estimation/odom",                      description = "Odometry the node reads as odom." ),
        DeclareLaunchArgument( "stand_up",        default_value = "false",                                      description = "true: MPC stand-up ( stand_up.enabled ): hold the pose, stand up on a stand_up message." ),


        OpaqueFunction( function = build_mpc_container ),
    ] )
