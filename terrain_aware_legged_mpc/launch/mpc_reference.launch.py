"""Start the MPC reference node in a component container, with its settings from config/core/core_param.yaml and
config/design_config.yaml (block mpc_reference). The contact_schedule_source argument overrides the design file."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from typing_extensions import deprecated


@deprecated( "Not wired in (code audit 2026-12-14): no launch includes this file, and the MpcReferenceNode plugin it loads is never built; use mpc.launch.py. See CODE_REVIEW.md" )
def generate_launch_description():
    """
    Build the launch description: the launch arguments and mpc_reference in its own component container.

    Returns
    -------
    LaunchDescription
        The launch arguments config_file, design_file, use_sim_time, odometry_topic, cmd_vel_topic and
        contact_schedule_source, and the container that loads terrain_aware_legged_mpc::MpcReferenceNode with the
        reference topics remapped under /mpc_reference.
    """


    config_directory        = os.path.join( get_package_share_directory( "terrain_aware_legged_mpc" ), "config" )
    default_config_file     = os.path.join( config_directory, "core", "core_param.yaml" )
    default_design_file     = os.path.join( config_directory, "design_config.yaml" )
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
            LaunchConfiguration( "design_file" ),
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
        DeclareLaunchArgument( "config_file", default_value = default_config_file, description = "Core parameter file of the node." ),
        DeclareLaunchArgument( "design_file", default_value = default_design_file, description = "Design selector file, loaded after config_file." ),
        DeclareLaunchArgument( "use_sim_time", default_value = "true", description = "Use the /clock of Gazebo or of a bag replayed with --clock." ),
        DeclareLaunchArgument( "odometry_topic", default_value = "/state_estimation/odom",
                               description = "Base estimate (nav_msgs/Odometry): /state_estimation/odom from state_estimation, or /odom from the OCS2 controller's estimator." ),
        DeclareLaunchArgument( "cmd_vel_topic", default_value = "/cmd_vel", description = "Commanded twist (geometry_msgs/Twist)." ),
        DeclareLaunchArgument( "contact_schedule_source", default_value = "stance", description = "Chooses the contact schedule of the reference, overriding the design file: stance (all feet down) | gait_scheduler (swing_leg_controller's GaitScheduler)." ),
        container,
    ] )
