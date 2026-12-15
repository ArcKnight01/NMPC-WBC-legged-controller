"""
Created on Tue Dec 01 18:05:13 2026

Start the Go2 Gazebo Harmonic simulation with ocs2_quadruped_controller, server-only (no GUI, no RViz).

Mirrors the traversability workspace's ``launch/go2_sim.launch.py``, which
includes ``gz_quadruped_playground``'s ``gazebo.launch.py`` with
``controller:=ocs2``: the same xacro, spawn, robot_state_publisher, clock
bridge and spawner chain (joint_state_broadcaster -> imu_sensor_broadcaster
-> ocs2_quadruped_controller) in the playground's default world. Four
differences: two for running without a display or GPU, one to override
controller parameters, and one for slow machines:

* Gazebo runs with ``-s`` (server only) and RViz is not started;
* the external sensors (lidar, cameras, D435) and their bridges are off by
  default (``external_sensors``), since nothing here uses them and software
  rendering would load the CPU the controller needs;
* ``controller_params_file`` passes an extra parameter file to the
  ocs2_quadruped_controller spawner (``--param-file``), loaded before the
  controller is configured. It overrides the controller's parameters, for
  example ``estimator_type``, without editing go2_description's config;
* the ocs2_quadruped_controller spawner waits ``spawner_timeout`` seconds
  (default 1800) for ``load_controller``: on the first start the controller
  compiles its CppAD libraries inside that call, which takes longer than the
  spawner's default 10 s x 3 attempts.

Usage
-----
ros2 launch state_estimation go2_ocs2_headless.launch.py
ros2 launch state_estimation go2_ocs2_headless.launch.py controller_params_file:=$(ros2 pkg prefix state_estimation)/share/state_estimation/config/third_party/ocs2_from_odom.yaml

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
    # read the launch configurations; world_path = gz_quadruped_playground/worlds/<world>.sdf
    # robot_description = xacro( <pkg_description>/xacro/robot.xacro, GAZEBO = true, EXTERNAL_SENSORS )
    # return clock bridge, Gazebo server ( -r -s ), robot_state_publisher, spawn, joint_state_broadcaster,
    #        then on its exit: imu_sensor_broadcaster,
    #        then on that exit: ocs2_quadruped_controller (spawner timeout, optional --param-file)


    package_description = context.launch_configurations[ "pkg_description" ]
    init_height         = context.launch_configurations[ "height" ]
    world               = context.launch_configurations[ "world" ]
    verbosity           = context.launch_configurations[ "gz_verbosity" ]
    external_sensors    = context.launch_configurations[ "external_sensors" ]
    params_file         = context.launch_configurations[ "controller_params_file" ]
    spawner_timeout     = context.launch_configurations[ "spawner_timeout" ]
    world_path          = os.path.join( get_package_share_directory( "gz_quadruped_playground" ), "worlds", world + ".sdf" )


    xacro_file        = os.path.join( get_package_share_directory( package_description ), "xacro", "robot.xacro" )
    robot_description = xacro.process_file( xacro_file, mappings = { "GAZEBO" : "true", "EXTERNAL_SENSORS" : external_sensors } ).toxml()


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

    # load_controller blocks while OCS2 compiles its CppAD model libraries on the first start (about 3.5 min on a
    # 4-core aarch64 VM; cached in ~/ocs2_cpp_ad afterwards), so the spawner waits up to spawner_timeout seconds
    ocs2_controller = Node(
        package    = "controller_manager",
        executable = "spawner",
        arguments  = [ "ocs2_quadruped_controller", "--controller-manager", "/controller_manager",
                       "--service-call-timeout", spawner_timeout ]
                     + ( [ "--param-file", params_file ] if params_file else [] ),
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
            launch_arguments = [ ( "gz_args", [ f" -r -s -v {verbosity} {world_path}" ] ), ( "on_exit_shutdown", "true" ) ],
        ),
        robot_state_publisher,
        gz_spawn_entity,

        # same chain as gz_quadruped_playground's ocs2.launch.py
        joint_state_broadcaster,
        RegisterEventHandler( event_handler = OnProcessExit( target_action = joint_state_broadcaster, on_exit = [ imu_sensor_broadcaster ] ) ),
        RegisterEventHandler( event_handler = OnProcessExit( target_action = imu_sensor_broadcaster, on_exit = [ ocs2_controller ] ) ),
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
    # declare pkg_description, height, world, gz_verbosity, external_sensors,
    #         controller_params_file, spawner_timeout
    # build the simulation actions once they are resolved


    return LaunchDescription(
        [
            DeclareLaunchArgument( "pkg_description", default_value = "go2_description", description = "Selects the package whose xacro/robot.xacro is expanded (with GAZEBO true) into the robot description" ),
            DeclareLaunchArgument( "height", default_value = "0.5", description = "Sets the height at which the robot is spawned, m" ),
            DeclareLaunchArgument( "world", default_value = "default", description = "Selects the gz_quadruped_playground world, worlds/<world>.sdf; default.sdf names its world 'empty', which the "
                                   "ground_truth node's world_name must match" ),
            DeclareLaunchArgument( "gz_verbosity", default_value = "2", description = "Sets the Gazebo server log level (gz sim -v), 0 to 4; higher is more verbose" ),
            DeclareLaunchArgument( "external_sensors", default_value = "false", description = "Selects whether the Go2 description includes the lidar and cameras: true (as go2_sim.launch.py) | false "
                                   "(no external sensors)" ),
            DeclareLaunchArgument( "controller_params_file", default_value = "", description = "Selects an extra parameter file passed to the ocs2_quadruped_controller spawner (--param-file); empty: "
                                   "no extra file" ),
            DeclareLaunchArgument( "spawner_timeout", default_value = "1800", description = "Sets how long the ocs2_quadruped_controller spawner waits for load_controller, s; the first start compiles "
                                   "the CppAD libraries (about 3.5 min on a 4-core VM)" ),
            OpaqueFunction( function = build_launch_actions ),
        ]
    )
