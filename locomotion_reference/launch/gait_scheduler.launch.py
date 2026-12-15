"""
Created on Fri Dec 04 19:31:23 2026

Starts gait_scheduler, which publishes the configured gait's contact schedule, in its own component container.

Usage: ros2 launch locomotion_reference gait_scheduler.launch.py

Arguments: use_sim_time (default true), namespace (default empty), parameters_file (default config/core/core_param.yaml),
setup_file (default legged_controller_bringup config/setups/go2/go2.yaml), design_file (default
config/design_config.yaml) and overlay_parameters_file (default empty: none; for example a gait period or preset
written by the fixed-route test).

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
    Build the launch description: the launch arguments and gait_scheduler in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments use_sim_time, namespace, parameters_file, setup_file, design_file and
        overlay_parameters_file, and the container that loads locomotion_reference::GaitScheduler with those files in
        that order (an empty overlay skipped).
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/core/core_param.yaml ), design_file, overlay_parameters_file
    # container gait_scheduler_container ( rclcpp_components ) loading gait_scheduler with those parameter files and use_sim_time


    config_directory = os.path.join( get_package_share_directory( "locomotion_reference" ), "config" )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                        description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                            description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "core", "core_param.yaml" ), description = "Core parameters of gait_scheduler." ),
        DeclareLaunchArgument( "setup_file", default_value = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "setups", "go2", "go2.yaml" ), description = "Robot setup (legged_controller_bringup config/setups/go2/go2.yaml), loaded after the core file." ),
        DeclareLaunchArgument( "design_file",     default_value = os.path.join( config_directory, "design_config.yaml" ),    description = "Design selectors (gait.preset), loaded after parameters_file." ),
        DeclareLaunchArgument( "overlay_parameters_file", default_value = "", description = "Optional overlay loaded last (gait.period, gait.preset); empty: none." ),
        OpaqueFunction( function = lambda context : [ build_container( context ) ] ),
    ] )


def build_container( context ):
    """Build the gait_scheduler container, with the overlay appended when overlay_parameters_file is not empty."""
    overlay = LaunchConfiguration( "overlay_parameters_file" ).perform( context )
    return (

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
                        LaunchConfiguration( "setup_file" ),
                        LaunchConfiguration( "design_file" ),
                        *( [ overlay ] if overlay else [] ),
                        { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) },
                    ],
                ),
            ],
        )
    )
