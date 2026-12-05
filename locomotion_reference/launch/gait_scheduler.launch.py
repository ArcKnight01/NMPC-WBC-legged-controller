"""
Created on Fri Dec 04 19:31:23 2026

Starts gait_scheduler, which publishes the trot's contact schedule, in its own component container.

Usage: ros2 launch locomotion_reference gait_scheduler.launch.py

Arguments: use_sim_time (default true), namespace (default empty), parameters_file (default config/gait.yaml).

@author: Matt Geisel, Aidan Carrier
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
    Build the launch description: the launch arguments and gait_scheduler in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments use_sim_time, namespace and parameters_file, and the container
        that loads locomotion_reference::GaitScheduler with gait.yaml.
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/gait.yaml )
    # container gait_scheduler_container ( rclcpp_components ) loading gait_scheduler with those parameter files and use_sim_time


    config_directory = os.path.join( get_package_share_directory( "locomotion_reference" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                        description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                            description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "gait.yaml" ), description = "Parameters of gait_scheduler." ),


        # The node is a composable component, loaded into its own container; the standalone executable
        # ( ros2 run locomotion_reference gait_scheduler ) runs the same class
        ComposableNodeContainer(
            name                         = "gait_scheduler_container",
            namespace                    = LaunchConfiguration( "namespace" ),
            package                      = "rclcpp_components",
            executable                   = "component_container",
            output                       = "screen",
            composable_node_descriptions = [
                ComposableNode(
                    package    = "locomotion_reference",
                    plugin     = "locomotion_reference::GaitScheduler",
                    name       = "gait_scheduler",
                    namespace  = LaunchConfiguration( "namespace" ),
                    parameters = [
                        LaunchConfiguration( "parameters_file" ),
                        { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) },
                    ],
                ),
            ],
        ),
    ] )
