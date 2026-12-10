"""
Created on Fri Dec 04 19:31:23 2026

Starts foothold_planner, which plans each leg's next touchdown point on the elevation map, in its own component container.

Usage: ros2 launch locomotion_reference foothold_planner.launch.py

Arguments: use_sim_time (default true), namespace (default empty), geometry_file (default config/geometry.yaml) and parameters_file (default config/footholds.yaml).

@author: Matt Geisel, Aidan Carrier
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """
    Build the launch description: the launch arguments and foothold_planner in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments use_sim_time, namespace, geometry_file and parameters_file, and the container
        that loads locomotion_reference::FootholdPlanner with geometry.yaml and footholds.yaml.
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, geometry_file, parameters_file ( default config/footholds.yaml ), overlay_parameters_file, extra_overlay_parameters_file
    # container foothold_planner_container ( rclcpp_components ) loading foothold_planner with those parameter files and use_sim_time


    config_directory = os.path.join( get_package_share_directory( "locomotion_reference" ), "config" )


    def build_container( context ):
        overlay       = LaunchConfiguration( "overlay_parameters_file" ).perform( context )
        extra_overlay = LaunchConfiguration( "extra_overlay_parameters_file" ).perform( context )
        overlays = [ f for f in ( overlay, extra_overlay ) if f ]   # profile overlay, then the launch's ( e.g. a ground truth terrain topic )
        return [
            ComposableNodeContainer(
                name                         = "foothold_planner_container",
                namespace                    = LaunchConfiguration( "namespace" ),
                package                      = "rclcpp_components",
                executable                   = "component_container",
                output                       = "screen",
                composable_node_descriptions = [
                    ComposableNode(
                        package    = "locomotion_reference",
                        plugin     = "locomotion_reference::FootholdPlanner",
                        name       = "foothold_planner",
                        namespace  = LaunchConfiguration( "namespace" ),
                        parameters = [
                            LaunchConfiguration( "geometry_file" ),
                            LaunchConfiguration( "parameters_file" ),
                            *overlays,
                            { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) },
                        ],
                    ),
                ],
            ),
        ]

    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                             description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                                 description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "geometry_file",   default_value = os.path.join( config_directory, "geometry.yaml" ),  description = "Robot geometry shared by every node (/** key)." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "footholds.yaml" ), description = "Parameters of foothold_planner." ),
        DeclareLaunchArgument( "overlay_parameters_file", default_value = "", description = "Optional foothold planner profile overlay." ),
        DeclareLaunchArgument( "extra_overlay_parameters_file", default_value = "", description = "Optional second overlay, loaded after overlay_parameters_file (sim: ground truth terrain topic)." ),
        OpaqueFunction( function = build_container ),
    ] )
