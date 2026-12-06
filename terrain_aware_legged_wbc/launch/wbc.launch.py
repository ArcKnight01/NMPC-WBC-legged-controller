"""
Starts wbc_node, which samples the MPC policy, solves the weighted QP and publishes the accepted joint torques on
ctrl_msgs/torque_output, in its own component container. No other launch file or script starts it.

Usage: ros2 launch terrain_aware_legged_wbc wbc.launch.py commissioning_file:=<filled copy of wbc_commissioning.yaml>

Arguments: use_sim_time (default true), namespace (default empty), parameters_file (default config/wbc.yaml),
commissioning_file (default config/wbc_commissioning.yaml, whose .nan entries the node rejects until they are filled),
odometry_topic (default state_estimation/odom, remapped onto the node's relative odom).

The torque output is the only effort writer this file starts. Do not start it alongside another node that commands
the same joints (the swing-leg joint-position output, a hybrid or legacy controller).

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
    Build the launch description: the launch arguments and wbc_node in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments use_sim_time, namespace, parameters_file, commissioning_file and odometry_topic, and
        the container that loads terrain_aware_legged_wbc::WbcNode with wbc.yaml then the commissioning file.
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/wbc.yaml ), commissioning_file, odometry_topic
    # container wbc_container ( rclcpp_components ) loading wbc_node with parameters_file, then commissioning_file
    # ( later files override earlier ones ), odom remapped to odometry_topic


    config_directory = os.path.join( get_package_share_directory( "terrain_aware_legged_wbc" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",       default_value = "true",                                                    description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",          default_value = "",                                                        description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file",    default_value = os.path.join( config_directory, "wbc.yaml" ),              description = "Parameters of wbc_node with a verified source." ),
        DeclareLaunchArgument( "commissioning_file", default_value = os.path.join( config_directory, "wbc_commissioning.yaml" ), description = "Commissioning values of wbc_node (ages, tolerances, weights)." ),
        DeclareLaunchArgument( "odometry_topic",     default_value = "state_estimation/odom",                                   description = "Odometry the node reads as odom." ),


        # The node is a composable component, loaded into its own container; the standalone executable is not built
        ComposableNodeContainer(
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
                    parameters = [
                        LaunchConfiguration( "parameters_file" ),
                        LaunchConfiguration( "commissioning_file" ),
                        { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) },
                    ],
                    remappings = [ ( "odom", LaunchConfiguration( "odometry_topic" ) ) ],
                ),
            ],
        ),
    ] )
