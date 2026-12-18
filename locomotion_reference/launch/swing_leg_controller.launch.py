"""
Created on Fri Dec 04 19:31:23 2026

Starts swing_leg_controller, which turns the footholds into joint angle references, in its own component container.

Usage: ros2 launch locomotion_reference swing_leg_controller.launch.py

Arguments: use_sim_time (default true), namespace (default empty), parameters_file (default config/core/core_param.yaml),
geometry_file (default config/setups/go2/go2.yaml), setup_file (default legged_controller_bringup
config/setups/go2/go2.yaml), design_file (default config/design_config.yaml) and overlay_parameters_file (default empty;
loaded last, e.g. the hybrid run's odometry topic).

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
    Build the launch description: the launch arguments and swing_leg_controller in its component container.

    Returns
    -------
    LaunchDescription
        The launch arguments use_sim_time, namespace, parameters_file, geometry_file, setup_file and design_file, and
        the container that loads locomotion_reference::SwingLegControllerNode with those files in that order.
    """


    # pseudo-code:
    # arguments: use_sim_time, namespace, parameters_file ( default config/core/core_param.yaml ), geometry_file, design_file
    # container swing_leg_controller_container ( rclcpp_components ) loading swing_leg_controller with those parameter files, then the
    # overlay when it is not empty, and use_sim_time


    config_directory = os.path.join( get_package_share_directory( "locomotion_reference" ), "config" )


    def build_container( context ):
        """Build the swing_leg_controller container, with the overlay appended after the design file when it is not empty."""
        overlay  = LaunchConfiguration( "overlay_parameters_file" ).perform( context )
        overlays = [ overlay ] if overlay else []
        return [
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
                            LaunchConfiguration( "parameters_file" ),
                            LaunchConfiguration( "geometry_file" ),
                            LaunchConfiguration( "setup_file" ),
                            LaunchConfiguration( "design_file" ),
                            *overlays,
                            { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) },
                        ],
                    ),
                ],
            ),
        ]


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time",    default_value = "true",                                            description = "Follow the simulation clock." ),
        DeclareLaunchArgument( "namespace",       default_value = "",                                                description = "Namespace of the node and its relative topics." ),
        DeclareLaunchArgument( "parameters_file", default_value = os.path.join( config_directory, "core", "core_param.yaml" ),     description = "Core parameters of swing_leg_controller." ),
        DeclareLaunchArgument( "geometry_file",   default_value = os.path.join( config_directory, "setups", "go2", "go2.yaml" ), description = "Robot geometry shared by every node (/** key)." ),
        DeclareLaunchArgument( "setup_file", default_value = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "setups", "go2", "go2.yaml" ), description = "Robot setup (legged_controller_bringup config/setups/go2/go2.yaml), loaded after the core file." ),
        DeclareLaunchArgument( "design_file",     default_value = os.path.join( config_directory, "design_config.yaml" ),        description = "Design selectors, loaded after the setup." ),
        DeclareLaunchArgument( "overlay_parameters_file", default_value = "",                                        description = "Parameter file loaded last (empty: none), e.g. the odometry topic of a hybrid run." ),


        # The node is a composable component, loaded into its own container; the standalone executable
        # ( ros2 run locomotion_reference swing_leg_controller ) runs the same class
        OpaqueFunction( function = build_container ),
    ] )
