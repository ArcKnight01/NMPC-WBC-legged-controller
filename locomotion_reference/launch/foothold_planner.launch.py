"""
Created on Fri Dec 04 19:31:23 2026

Starts foothold_planner, which plans each leg's next touchdown point on the elevation map, in its own component container.

Usage: ros2 launch locomotion_reference foothold_planner.launch.py

Arguments: use_sim_time (default true), namespace (default empty), parameters_file (default config/core/core_param.yaml),
geometry_file (default config/setups/go2/go2.yaml), setup_file (default legged_controller_bringup
config/setups/go2/go2.yaml), design_file (default config/design_config.yaml), tuning_file (default
config/tuning_config.yaml), overlay_parameters_file and extra_overlay_parameters_file (default empty).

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
        The launch arguments use_sim_time, namespace, parameters_file, geometry_file, setup_file, design_file,
        tuning_file, overlay_parameters_file and extra_overlay_parameters_file, and the container that loads
        locomotion_reference::FootholdPlanner with those files in that order (empty overlays skipped).
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/core/core_param.yaml ), geometry_file, design_file, overlay_parameters_file, extra_overlay_parameters_file
    # container foothold_planner_container ( rclcpp_components ) loading foothold_planner with those parameter files and use_sim_time


    config_directory = os.path.join( get_package_share_directory( "locomotion_reference" ), "config" )


    def build_container( context ):
        """Build the foothold_planner container, with the non-empty overlays appended after the tuning file."""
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
                            LaunchConfiguration( "parameters_file" ),
                            LaunchConfiguration( "geometry_file" ),
                            LaunchConfiguration( "setup_file" ),
                            LaunchConfiguration( "design_file" ),
                            LaunchConfiguration( "tuning_file" ),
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
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "core", "core_param.yaml" ),     description = "Core parameters of foothold_planner." ),
        DeclareLaunchArgument( "geometry_file",   default_value = os.path.join( config_directory, "setups", "go2", "go2.yaml" ), description = "Robot geometry shared by every node (/** key)." ),
        DeclareLaunchArgument( "setup_file", default_value = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "setups", "go2", "go2.yaml" ), description = "Robot setup (legged_controller_bringup config/setups/go2/go2.yaml), loaded after the core file." ),
        DeclareLaunchArgument( "design_file",     default_value = os.path.join( config_directory, "design_config.yaml" ),        description = "Design selectors, loaded after the setup." ),
        DeclareLaunchArgument( "tuning_file", default_value = os.path.join( config_directory, "tuning_config.yaml" ), description = "Tuning values of foothold_planner (selector weights), loaded after design_file; live-tunable." ),
        DeclareLaunchArgument( "overlay_parameters_file", default_value = "", description = "Optional foothold planner profile overlay." ),
        DeclareLaunchArgument( "extra_overlay_parameters_file", default_value = "", description = "Optional second overlay, loaded after overlay_parameters_file (sim: ground truth terrain topic)." ),
        OpaqueFunction( function = build_container ),
    ] )
