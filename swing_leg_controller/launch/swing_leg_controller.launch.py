"""Start the swing leg node in a component container, with the gait, geometry and swing settings from config/.

The gait file is chosen with the launch argument gait_file, a file name in config/ (default gait_trot.yaml, the trot
that the OCS2 controller's MPC follows).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    config_directory = os.path.join( get_package_share_directory( "swing_leg_controller" ), "config" )
    use_sim_time     = LaunchConfiguration( "use_sim_time" )
    gait_file        = LaunchConfiguration( "gait_file" )


    swing_leg_node = ComposableNode(
        package    = "swing_leg_controller",
        plugin     = "swing_leg_controller::SwingLegNode",
        name       = "swing_leg_controller",
        parameters = [
            PathJoinSubstitution( [ config_directory, gait_file ] ),
            os.path.join( config_directory, "geometry.yaml" ),
            os.path.join( config_directory, "swing.yaml" ),
            { "use_sim_time" : use_sim_time },
        ],
    )


    container = ComposableNodeContainer(
        name                       = "swing_leg_container",
        namespace                  = "",
        package                    = "rclcpp_components",
        executable                 = "component_container",
        composable_node_descriptions = [ swing_leg_node ],
        output                     = "screen",
    )


    return LaunchDescription( [
        DeclareLaunchArgument( "use_sim_time", default_value = "true", description = "Use the simulation clock." ),
        DeclareLaunchArgument( "gait_file", default_value = "gait_trot.yaml", description = "Gait parameter file in the package's config directory." ),
        container,
    ] )
