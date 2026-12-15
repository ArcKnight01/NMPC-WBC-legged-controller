"""
Created on Tue Dec 01 10:50:10 2026

Start the Go2 Gazebo Harmonic simulation server-only (no GUI, no RViz).

Mirrors ``unitree_guide_controller/launch/gazebo.launch.py`` from
quadruped_ros2_control, minus the RViz node that launch starts
unconditionally. Gazebo itself already runs with ``-s`` (server only) there;
RViz is the only GUI process, so this file leaves it out.

Usage
-----
ros2 launch state_estimation sim_headless.launch.py
ros2 launch state_estimation state_estimation.launch.py   # in a second shell

@author: Andrew Schwebel
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def build_launch_actions( context : LaunchContext, *args : object, **kwargs : object ) -> list:
    """
    Build the simulation actions once the launch arguments are resolved.

    Parameters
    ----------
    context : LaunchContext
        Holds the resolved launch configurations.
    *args, **kwargs
        Unused; passed by OpaqueFunction.

    Returns
    -------
    list
        The launch actions.
    """


    # pseudo-code:
    # read pkg_description, height, world and gz_verbosity from the launch configurations
    # robot_description = xacro( <pkg_description>/xacro/robot.xacro, GAZEBO = true )
    # return clock bridge, Gazebo server ( -r -s ), robot_state_publisher, spawn,
    #        then on spawn exit: imu_sensor_broadcaster and joint_state_broadcaster,
    #        then on joint_state_broadcaster exit: unitree_guide_controller


    package_description = context.launch_configurations[ "pkg_description" ]
    init_height         = context.launch_configurations[ "height" ]
    world               = context.launch_configurations[ "world" ]
    verbosity           = context.launch_configurations[ "gz_verbosity" ]


    xacro_file        = os.path.join( get_package_share_directory( package_description ), "xacro", "robot.xacro" )
    robot_description = xacro.process_file( xacro_file, mappings = { "GAZEBO" : "true" } ).toxml()


    gz_spawn_entity = Node(
        package    = "ros_gz_sim",
        executable = "create",
        output     = "screen",
        arguments  = [ "-topic", "robot_description", "-name", "robot", "-allow_renaming", "true", "-z", init_height ],
    )
    robot_state_publisher = Node(
        package    = "robot_state_publisher",
        executable = "robot_state_publisher",
        name       = "robot_state_publisher",
        parameters = [
            {
                "publish_frequency" : 20.0,
                "use_tf_static"     : True,
                "robot_description" : robot_description,
                "ignore_timestamp"  : True,
            }
        ],
    )
    joint_state_broadcaster = Node(
        package    = "controller_manager",
        executable = "spawner",
        arguments  = [ "joint_state_broadcaster", "--controller-manager", "/controller_manager" ],
    )
    imu_sensor_broadcaster = Node(
        package    = "controller_manager",
        executable = "spawner",
        arguments  = [ "imu_sensor_broadcaster", "--controller-manager", "/controller_manager" ],
    )
    unitree_guide_controller = Node(
        package    = "controller_manager",
        executable = "spawner",
        arguments  = [ "unitree_guide_controller", "--controller-manager", "/controller_manager" ],
    )


    return [
        Node(
            package    = "ros_gz_bridge",
            executable = "parameter_bridge",
            name       = "clock_bridge",
            arguments  = [ "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" ],
            output     = "screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ PathJoinSubstitution( [ FindPackageShare( "ros_gz_sim" ), "launch", "gz_sim.launch.py" ] ) ]
            ),

            # -r: run immediately, -s: server only (no GUI)
            launch_arguments = [ ( "gz_args", [ f" -r -s -v {verbosity} {world}" ] ), ( "on_exit_shutdown", "true" ) ],
        ),
        robot_state_publisher,
        gz_spawn_entity,
        RegisterEventHandler(
            event_handler = OnProcessExit(
                target_action = gz_spawn_entity, on_exit = [ imu_sensor_broadcaster, joint_state_broadcaster ]
            )
        ),
        RegisterEventHandler(
            event_handler = OnProcessExit( target_action = joint_state_broadcaster, on_exit = [ unitree_guide_controller ] )
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    """
    Declare the arguments and defer the actions to build_launch_actions.

    Returns
    -------
    LaunchDescription
        The launch arguments and an OpaqueFunction that runs build_launch_actions.
    """


    # pseudo-code:
    # declare pkg_description, height, world, gz_verbosity
    # build the simulation actions once they are resolved


    return LaunchDescription(
        [
            DeclareLaunchArgument( "pkg_description", default_value = "go2_description", description = "Selects the package whose xacro/robot.xacro is expanded (with GAZEBO true) into the robot description" ),
            DeclareLaunchArgument( "height", default_value = "0.5", description = "Sets the height at which the robot is spawned, m" ),
            DeclareLaunchArgument( "world", default_value = "empty.sdf", description = "Selects the Gazebo world file passed to gz sim (a file name on the Gazebo resource path, or a path)" ),
            DeclareLaunchArgument( "gz_verbosity", default_value = "2", description = "Sets the Gazebo server log level (gz sim -v), 0 to 4; higher is more verbose" ),
            OpaqueFunction( function = build_launch_actions ),
        ]
    )
