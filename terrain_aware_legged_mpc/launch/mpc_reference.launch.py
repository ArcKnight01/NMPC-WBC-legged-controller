"""Start the MPC reference node in a component container, with its settings from config/mpc_reference.yaml."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_config_file     = os.path.join( get_package_share_directory( "terrain_aware_legged_mpc" ), "config", "mpc_reference.yaml" )
    config_file             = LaunchConfiguration( "config_file" )
    use_sim_time            = LaunchConfiguration( "use_sim_time" )
    odometry_topic          = LaunchConfiguration( "odometry_topic" )
    cmd_vel_topic           = LaunchConfiguration( "cmd_vel_topic" )
    contact_schedule_source = LaunchConfiguration( "contact_schedule_source" )


    mpc_reference_node = ComposableNode(
        package    = "terrain_aware_legged_mpc",
        plugin     = "terrain_aware_legged_mpc::MpcReferenceNode",
        name       = "mpc_reference",
        parameters = [
            config_file,
            {
                "use_sim_time"            : ParameterValue( use_sim_time, value_type = bool ),
                "contact_schedule_source" : contact_schedule_source,
            },
        ],
        remappings = [
            ( "odometry", odometry_topic ),
            ( "cmd_vel", cmd_vel_topic ),
            ( "mpc_target_trajectories", "/mpc_reference/target_trajectories" ),
            ( "mpc_mode_schedule", "/mpc_reference/mode_schedule" ),
            ( "mpc_reference_path", "/mpc_reference/path" ),
        ],
    )


    container = ComposableNodeContainer(
        name                         = "mpc_reference_container",
        namespace                    = "",
        package                      = "rclcpp_components",
        executable                   = "component_container",
        composable_node_descriptions = [ mpc_reference_node ],
        output                       = "screen",
    )


    return LaunchDescription( [
        DeclareLaunchArgument( "config_file", default_value = default_config_file, description = "Parameter file of the node." ),
        DeclareLaunchArgument( "use_sim_time", default_value = "true", description = "Use the /clock of Gazebo or of a bag replayed with --clock." ),
        DeclareLaunchArgument( "odometry_topic", default_value = "/state_estimation/odom",
                               description = "Base estimate (nav_msgs/Odometry): /state_estimation/odom from state_estimation, or /odom from the OCS2 controller's estimator." ),
        DeclareLaunchArgument( "cmd_vel_topic", default_value = "/cmd_vel", description = "Commanded twist (geometry_msgs/Twist)." ),
        DeclareLaunchArgument( "contact_schedule_source", default_value = "stance", description = "'stance' or 'gait_scheduler'." ),
        container,
    ] )
