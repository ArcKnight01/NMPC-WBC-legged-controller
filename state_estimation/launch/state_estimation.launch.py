"""
Created on Tue Dec 01 05:49:15 2026

Launch the state_estimation node with the Go2 URDF from go2_description.

Also starts a one-way ros_gz_bridge for the four Gazebo foot force/torque
sensors (``bridge_foot_forces``, default true), publishing
``/foot_force/{FL,FR,RL,RR}`` as ``geometry_msgs/msg/WrenchStamped``, and
the simulator ground truth on ``/ground_truth/odom`` (``publish_ground_truth``,
default true). Ground truth is never published as TF.

@author: Andrew Schwebel
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from state_estimation.robot_model.go2_constants import DESCRIPTION_PACKAGE, URDF_RELATIVE_PATH


def generate_launch_description() -> LaunchDescription:
    """
    Declare the arguments and the ground-truth, foot-force bridge and EKF nodes.

    Returns
    -------
    LaunchDescription
        The launch arguments, the ground_truth node (if publish_ground_truth),
        the foot-force ros_gz_bridge (if bridge_foot_forces) and the
        state_estimation EKF node (if run_estimator).
    """


    # pseudo-code:
    # config, bridge config = files in this package's share/config
    # default URDF          = go2_description URDF, or "" if the package is not installed
    # declare the launch arguments
    # start ground_truth, foot_force_bridge and state_estimation, each under its condition,
    # with the EKF parameters from config_file, design_file, tuning_file, then overlay_config_file ( default: config_file again, so no change ),
    # overridden by the launch arguments


    share                    = get_package_share_directory( "state_estimation" )
    config                   = os.path.join( share, "config", "core", "core_param.yaml" )
    design                   = os.path.join( share, "config", "design_config.yaml" )
    tuning                   = os.path.join( share, "config", "tuning_config.yaml" )
    foot_force_bridge_config = os.path.join( share, "config", "bridges", "foot_force_bridge.yaml" )
    try:
        default_urdf = os.path.join( get_package_share_directory( DESCRIPTION_PACKAGE ), URDF_RELATIVE_PATH )
    except PackageNotFoundError:
        default_urdf = ""


    use_sim_time = ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool )


    return LaunchDescription(
        [
            DeclareLaunchArgument( "urdf_path", default_value = default_urdf, description = "Go2 URDF the leg kinematics are built from" ),
            DeclareLaunchArgument( "output_topic", default_value = "/state_estimation/odom", description = "Topic the EKF publishes nav_msgs/Odometry on" ),
            DeclareLaunchArgument( "use_sim_time", default_value = "true", description = "Use the Gazebo /clock (false on hardware)" ),
            DeclareLaunchArgument( "publish_tf",
                                   default_value = "false",
                                   description   = "Broadcast odom -> base from the estimate" ),
            DeclareLaunchArgument( "twist_frame",
                                   default_value = "base",
                                   description   = "Odometry twist frame: base (REP 105) or world (OCS2 FromOdomTopic)" ),
            DeclareLaunchArgument( "bridge_foot_forces",
                                   default_value = "true",
                                   description   = "Bridge the Gazebo foot force sensors to /foot_force/{FL,FR,RL,RR}" ),
            DeclareLaunchArgument( "publish_ground_truth",
                                   default_value = "true",
                                   description   = "Republish the Gazebo base pose/velocity as nav_msgs/Odometry on /ground_truth/odom" ),
            DeclareLaunchArgument( "world_name", default_value = "empty", description = "Gazebo world name (the SDF <world name>) whose pose topic the ground truth node reads" ),
            DeclareLaunchArgument( "config_file",
                                   default_value = config,
                                   description   = "Core parameter file for the EKF node" ),
            DeclareLaunchArgument( "setup_file", default_value = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "setups", "go2", "go2.yaml" ),
                                   description = "Robot setup (legged_controller_bringup config/setups/go2/go2.yaml), loaded after config_file" ),
            DeclareLaunchArgument( "tuning_file", default_value = tuning, description = "EKF noise values (live-tunable), loaded after design_file" ),
            DeclareLaunchArgument( "design_file",
                                   default_value = design,
                                   description   = "Design selector file for the EKF node, loaded after config_file" ),
            DeclareLaunchArgument( "overlay_config_file",
                                   default_value = LaunchConfiguration( "config_file" ),
                                   description   = "Parameter file loaded after config_file (for example a bringup profile's state_estimation.yaml); default config_file, no change" ),
            DeclareLaunchArgument( "imu_decimation",
                                   default_value = "2",
                                   description   = "Process every Nth IMU message (same default as config/state_estimation.yaml)" ),
            DeclareLaunchArgument( "rolling_foot_radius",
                                   default_value = "0.02",
                                   description   = "Foot sphere radius for the rolling-foot term, m; 0 turns it off (same default as config/state_estimation.yaml)" ),
            DeclareLaunchArgument( "orientation_source",
                                   default_value = "imu_tilt",
                                   description   = "filter, imu_tilt or imu_full: whether the IMU orientation output corrects the attitude (same default as config/state_estimation.yaml)" ),
            DeclareLaunchArgument( "sensor_qos_depth",
                                   default_value = "1",
                                   description   = "Queue depth of the sensor subscriptions; smaller drops stale samples (lower latency) (same default as config/state_estimation.yaml)" ),
            DeclareLaunchArgument( "external_odometry_topic", default_value = "",
                                   description = "nav_msgs/Odometry fused at the correction tick (FAST-LIO /Odometry, a VIO or a localizer); empty = off" ),
            DeclareLaunchArgument( "external_odometry_covariance_layout", default_value = "nav_msgs",
                                   description = "nav_msgs ((position, rotation), fixed-axis rotation) or fast_lio ((rotation, position), body-axis rotation)" ),
            DeclareLaunchArgument( "run_estimator",
                                   default_value = "true",
                                   description   = "Start the EKF node (false: bridges and ground truth only, e.g. to record for offline replay)" ),
            Node(
                package    = "state_estimation",
                executable = "ground_truth_node",
                name       = "ground_truth",
                output     = "screen",
                condition  = IfCondition( LaunchConfiguration( "publish_ground_truth" ) ),
                parameters = [ { "world_name" : LaunchConfiguration( "world_name" ), "use_sim_time" : use_sim_time } ],
            ),
            Node(
                package    = "ros_gz_bridge",
                executable = "parameter_bridge",
                name       = "foot_force_bridge",
                output     = "screen",
                condition  = IfCondition( LaunchConfiguration( "bridge_foot_forces" ) ),
                parameters = [ { "config_file" : foot_force_bridge_config, "use_sim_time" : use_sim_time } ],
            ),
            Node(
                package    = "state_estimation",
                executable = "state_estimation_node",
                name       = "state_estimation",
                output     = "screen",
                condition  = IfCondition( LaunchConfiguration( "run_estimator" ) ),
                parameters = [
                    LaunchConfiguration( "config_file" ),
                    LaunchConfiguration( "setup_file" ),
                    LaunchConfiguration( "design_file" ),
                    LaunchConfiguration( "tuning_file" ),
                    LaunchConfiguration( "overlay_config_file" ),
                    {
                        "urdf_path"           : LaunchConfiguration( "urdf_path" ),
                        "publishers.odometry.topic_name" : LaunchConfiguration( "output_topic" ),
                        "use_sim_time"        : use_sim_time,
                        "publish_tf"          : ParameterValue( LaunchConfiguration( "publish_tf" ), value_type = bool ),
                        "twist_frame"         : LaunchConfiguration( "twist_frame" ),
                        "imu_decimation"      : ParameterValue( LaunchConfiguration( "imu_decimation" ), value_type = int ),
                        "rolling_foot_radius" : ParameterValue( LaunchConfiguration( "rolling_foot_radius" ), value_type = float ),
                        "orientation_source"  : LaunchConfiguration( "orientation_source" ),
                        "sensor_qos_depth"    : ParameterValue( LaunchConfiguration( "sensor_qos_depth" ), value_type = int ),
                        "subscribers.external_odometry.topic_name" : ParameterValue( LaunchConfiguration( "external_odometry_topic" ), value_type = str ),
                        "external_odometry_covariance_layout" : LaunchConfiguration( "external_odometry_covariance_layout" ),
                    },
                ],
            ),
        ]
    )
