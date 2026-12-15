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
            DeclareLaunchArgument( "urdf_path", default_value = default_urdf, description = "Selects the URDF the leg kinematics are built from; empty: the go2_description URDF, or no path if that "
                                   "package is not installed (the node then stops at start-up)" ),
            DeclareLaunchArgument( "output_topic", default_value = "/state_estimation/odom", description = "Sets the topic of the published nav_msgs/Odometry estimate (publishers.odometry.topic_name); /odom "
                                   "with twist_frame world feeds the OCS2 controller's FromOdomTopic" ),
            DeclareLaunchArgument( "use_sim_time", default_value = "true", description = "Selects the clock of all three nodes: true (Gazebo /clock) | false (wall clock, on hardware)" ),
            DeclareLaunchArgument( "publish_tf",
                                   default_value = "false",
                                   description   = "Selects whether the estimator broadcasts odom -> base on TF: true (broadcast from the estimate) | "
                                                   "false (no broadcast; another node provides it)" ),
            DeclareLaunchArgument( "twist_frame",
                                   default_value = "base",
                                   description   = "Selects the frame of the published odometry twist: base (the child frame, REP 105) | world (the "
                                                   "odom/world frame, for the OCS2 controller's FromOdomTopic)" ),
            DeclareLaunchArgument( "bridge_foot_forces",
                                   default_value = "true",
                                   description   = "Selects whether the Gazebo foot force sensors are bridged: true (ros_gz_bridge publishes "
                                                   "/foot_force/{FL,FR,RL,RR} as WrenchStamped) | false (no bridge; contacts need another force source)" ),
            DeclareLaunchArgument( "publish_ground_truth",
                                   default_value = "true",
                                   description   = "Selects whether the ground_truth node runs: true (Gazebo base pose and finite-difference twist on "
                                                   "/ground_truth/odom, never on TF) | false (no ground truth)" ),
            DeclareLaunchArgument( "world_name", default_value = "empty", description = "Sets the Gazebo world name (the SDF <world name>) whose /world/<name>/dynamic_pose/info topic the "
                                   "ground_truth node reads" ),
            DeclareLaunchArgument( "config_file",
                                   default_value = config,
                                   description   = "Selects the core parameter file of the EKF node, loaded first" ),
            DeclareLaunchArgument( "setup_file", default_value = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "setups", "go2", "go2.yaml" ),
                                   description = "Selects the robot setup file, loaded after config_file (default legged_controller_bringup "
                                                 "config/setups/go2/go2.yaml)" ),
            DeclareLaunchArgument( "tuning_file", default_value = tuning, description = "Selects the EKF noise file (live-tunable values), loaded after design_file" ),
            DeclareLaunchArgument( "design_file",
                                   default_value = design,
                                   description   = "Selects the design selector file of the EKF node, loaded after setup_file" ),
            DeclareLaunchArgument( "overlay_config_file",
                                   default_value = LaunchConfiguration( "config_file" ),
                                   description   = "Selects a parameter file loaded after tuning_file, for example a bringup profile's "
                                                   "state_estimation.yaml; the launch arguments below still override it; default: config_file again (no change)" ),
            DeclareLaunchArgument( "imu_decimation",
                                   default_value = "2",
                                   description   = "Sets the correction tick to every Nth IMU period (stamp) or message (count), 1; overrides "
                                                   "config/core/core_param.yaml (same default)" ),
            DeclareLaunchArgument( "rolling_foot_radius",
                                   default_value = "0.02",
                                   description   = "Sets the foot sphere radius of the rolling-foot term, m; 0 turns the term off; overrides "
                                                   "config/core/core_param.yaml (same default)" ),
            DeclareLaunchArgument( "orientation_source",
                                   default_value = "imu_tilt",
                                   description   = "Selects the source of the base orientation after start-up: filter (gyro and leg kinematics; IMU "
                                                   "orientation only at start-up and in the no-contact hold) | imu_tilt (also the IMU roll and pitch as a measurement) | "
                                                   "imu_full (also the full IMU orientation, heading included); overrides config/design_config.yaml (same default)" ),
            DeclareLaunchArgument( "sensor_qos_depth",
                                   default_value = "1",
                                   description   = "Sets the queue depth of the sensor subscriptions; 1 keeps only the newest sample (lowest latency); "
                                                   "overrides config/core/core_param.yaml (same default)" ),
            DeclareLaunchArgument( "external_odometry_topic", default_value = "",
                                   description = "Sets the nav_msgs/Odometry topic fused at the correction tick (FAST-LIO /Odometry, a VIO or "
                                                 "a localizer); empty: no external odometry is fused" ),
            DeclareLaunchArgument( "external_odometry_covariance_layout", default_value = "nav_msgs",
                                   description = "Selects the order and rotation convention of the external odometry pose covariance: "
                                                 "nav_msgs ((position, rotation), fixed-axis rotation) | fast_lio ((rotation, position), body-axis rotation)" ),
            DeclareLaunchArgument( "run_estimator",
                                   default_value = "true",
                                   description   = "Selects whether the EKF node starts: true (estimator, bridges and ground truth) | false (bridges and "
                                                   "ground truth only, e.g. to record for offline replay)" ),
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
