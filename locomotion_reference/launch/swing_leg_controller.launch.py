"""
Created on Fri Dec 04 19:31:23 2026

Starts swing_leg_controller, which turns the footholds into joint angle references, in its own component container.

Usage: ros2 launch locomotion_reference swing_leg_controller.launch.py

Arguments: use_sim_time (default true), namespace (default empty), geometry_file (default config/geometry.yaml) and parameters_file (default config/swing.yaml).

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
    Build the launch description: the launch arguments and swing_leg_controller in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments use_sim_time, namespace, geometry_file and parameters_file, and the container
        that loads locomotion_reference::SwingLegControllerNode with geometry.yaml and swing.yaml.
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, geometry_file, parameters_file ( default config/swing.yaml )
    # container swing_leg_controller_container ( rclcpp_components ) loading swing_leg_controller with those parameter files and use_sim_time


    config_directory = os.path.join( get_package_share_directory( "locomotion_reference" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                            description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                                description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "geometry_file",   default_value = os.path.join( config_directory, "geometry.yaml" ), description = "Robot geometry shared by every node (/** key)." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "swing.yaml" ),    description = "Parameters of swing_leg_controller." ),


        # The node is a composable component, loaded into its own container; the standalone executable
        # ( ros2 run locomotion_reference swing_leg_controller ) runs the same class
        ComposableNodeContainer(
            name                         = "swing_leg_controller_container",
            namespace                    = LaunchConfiguration( "namespace" ),
            package                      = "rclcpp_components",
            executable                   = "component_container",
            output                       = "screen",
            composable_node_descriptions = [
                ComposableNode(
                    package    = "locomotion_reference",
                    plugin     = "locomotion_reference::SwingLegControllerNode",
                    name       = "swing_leg_controller",
                    namespace  = LaunchConfiguration( "namespace" ),
                    parameters = [
                        LaunchConfiguration( "geometry_file" ),
                        LaunchConfiguration( "parameters_file" ),
                        { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) },
                    ],
                ),
            ],
        ),
    ] )
