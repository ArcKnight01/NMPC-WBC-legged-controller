"""
Starts mpc_node, which solves the Go2 MPC on a timer and publishes the policy on mpc_policy, in its own component container.

Usage: ros2 launch terrain_aware_legged_mpc mpc.launch.py

Arguments: use_sim_time (default true), namespace (default empty), parameters_file (default config/mpc.yaml),
odometry_topic (default state_estimation/odom, remapped onto the node's relative odom).

@author: Aidan Carrier
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """
    Build the launch description: the launch arguments and mpc_node in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments use_sim_time, namespace, parameters_file and odometry_topic, and the container
        that loads terrain_aware_legged_mpc::MpcNode with mpc.yaml.
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/mpc.yaml ), odometry_topic
    # container mpc_container ( rclcpp_components ) loading mpc_node with those parameters, odom remapped to odometry_topic


    config_directory = os.path.join( get_package_share_directory( "terrain_aware_legged_mpc" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                       description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                           description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "mpc.yaml" ), description = "Parameters of mpc_node." ),
        DeclareLaunchArgument( "odometry_topic",  default_value = "state_estimation/odom",                      description = "Odometry the node reads as odom." ),


        # The node is a composable component, loaded into its own container; the standalone executable
        # ( ros2 run terrain_aware_legged_mpc mpc_node ) runs the same class
        ComposableNodeContainer(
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
                    parameters = [
                        LaunchConfiguration( "parameters_file" ),
                        { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) },
                    ],
                    remappings = [ ( "odom", LaunchConfiguration( "odometry_topic" ) ) ],
                ),
            ],
        ),
    ] )
