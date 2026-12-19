"""
Created on Sun Dec 06 14:00:00 2026

Starts our MPC-WBC controller implementation with one named parameter profile: state_estimation, gait_scheduler, mpc_node,
wbc_node and execution_interface. It does not start Gazebo, the robot, ros2_control or the controller switch.

Usage: ros2 launch legged_controller_bringup controller_stack.launch.py [profile:=experimental] [odom_frame:=world] [terrain:=flat_ground]

A profile is a preset folder config/presets/<profile>/ holding any of mpc.yaml (overlay on terrain_aware_legged_mpc
config/core/core_param.yaml and design_config.yaml), wbc.yaml (overlay on terrain_aware_legged_wbc's core and design
files), wbc_commissioning.yaml (replaces config/core/wbc_commissioning.yaml), wbc_tuning.yaml (replaces config/tuning_config.yaml), footholds.yaml (starts foothold_planner
with this overlay), task.info (the OCS2 task file of mpc_node: horizon, solver settings; replaces go2_description's), execution_interface.yaml (overlay on execution_interface's core, design and tuning files) and
state_estimation.yaml (overlay on state_estimation's core and design files, below the estimator's launch arguments), plus
profile.yaml naming an optional base profile. A file the profile lacks comes from its base profile, then from the
package's own config. An empty profile uses the package configs only, so wbc_node refuses to start on the .nan
commissioning values until a filled file is given.

Arguments (each is described in full by its DeclareLaunchArgument below):
- profile (default experimental since 2026-12-18, the profile of the goal-pose finals; default: the tuned settings, sim_terrain_robust of 2026-12-06 plus the 2026-12-17 tuning, named robust until
  2026-12-17; see config/presets/default/profile.yaml). The other profiles are experimental, blind, baseline_legubiao and
  baseline_hybrid; retired ones, legacy_default among them, are archived in docs/archive/, which no launch file reads.
- Run settings that used to be separate profiles: odom_frame (default empty: the profile's; odom for our estimator,
  world for ground-truth odometry; set on mpc_node and wbc_node), foothold_planner (default auto: start it when the
  profile has footholds.yaml; false: never, for runs that start their own or have no map; true: required) and terrain
  (default empty: the profile's; flat_ground: config/run_overlays/flat_ground_mpc.yaml and flat_ground_wbc.yaml after
  the profile's mpc.yaml and wbc.yaml).
- Clock and estimator: use_sim_time (default true), world_name (default "empty", the Gazebo world name whose pose
  topic the ground truth node reads), publish_tf (default false), odometry_topic (default state_estimation/odom, read by the MPC
  and WBC), external_odometry_topic (default empty: off) and external_odometry_covariance_layout (default nav_msgs).
- Extra files and options: gait_parameters_file (gait_scheduler overlay), footholds_extra_parameters_file
  (foothold_planner overlay after footholds.yaml), mpc_gait_file (OCS2 gait templates for mpc_node) and mpc_stand_up
  (default false); the files default to empty (none).

@author: Aidan Carrier
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_context import LaunchContext
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


#: Folder of the parameter profiles (config/presets), one subfolder per profile.
PROFILES_DIRECTORY = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "presets" )

#: Folder of the run overlays (config/run_overlays) added by terrain:=flat_ground.
RUN_OVERLAYS_DIRECTORY = os.path.join( get_package_share_directory( "legged_controller_bringup" ), "config", "run_overlays" )


def get_profile_chain( profile : str ) -> list:
    """
    Get the profile folders to search, the named profile first, then its base profiles in order.

    Parameters
    ----------
    profile : str
        Profile name, a folder of config/presets; empty for none.

    Returns
    -------
    list
        Absolute folder paths, most specific first; empty for an empty profile.

    Raises
    ------
    RuntimeError
        When a profile folder does not exist or the base chain is cyclic.
    """


    # Reference: contract:controller-profile-selection
    # Companion: ../pseudocode/controller_stack.md#get-profile-chain-pseudocode
    # pseudo-code:
    # chain = []
    # while profile is not empty:
    #     folder = PROFILES_DIRECTORY / profile, which must exist
    #     chain += [ folder ];  profile = base in folder/profile.yaml ( empty when absent )


    chain = []
    visited = set()
    while profile:
        folder = os.path.realpath( os.path.join( PROFILES_DIRECTORY, profile ) )
        if folder in visited:
            raise RuntimeError( f"Cyclic controller profile inheritance: {profile}" )
        visited.add( folder )
        if not os.path.isdir( folder ):
            raise RuntimeError( f"Unknown profile '{profile}'; available: {', '.join( sorted( os.listdir( PROFILES_DIRECTORY ) ) )}" )
        chain.append( folder )
        description_file = os.path.join( folder, "profile.yaml" )
        description      = yaml.safe_load( open( description_file ) ) if os.path.isfile( description_file ) else None
        profile          = ( description or {} ).get( "base", "" ) or ""
    return chain


def get_profile_file( chain : list, file_name : str, default_file : str ) -> str:
    """
    Get a profile's file: the first folder of the chain that holds it, else the default.

    Parameters
    ----------
    chain : list
        Profile folders, most specific first (get_profile_chain).
    file_name : str
        File name inside a profile folder, for example mpc.yaml.
    default_file : str
        Path returned when no profile holds the file; empty for none.

    Returns
    -------
    str
        Path of the file to load, or default_file.
    """


    # Reference: contract:controller-profile-selection
    # Companion: ../pseudocode/controller_stack.md#get-profile-file-pseudocode
    # pseudo-code:
    # return the first folder/file_name that exists, else default_file


    return next( ( os.path.join( folder, file_name ) for folder in chain if os.path.isfile( os.path.join( folder, file_name ) ) ), default_file )


def build_controller_stack( context : LaunchContext ) -> list:
    """
    Build the stack's launch actions with the selected profile's files.

    Parameters
    ----------
    context : LaunchContext
        Launch context, used to read every launch argument declared by generate_launch_description.

    Returns
    -------
    list
        The estimator, gait scheduler, foothold planner (when started), MPC and WBC includes, each scoped in its own
        GroupAction, followed by the execution_interface node.

    Raises
    ------
    RuntimeError
        When terrain or foothold_planner has a value outside its choices, foothold_planner:=true has no footholds.yaml
        in the profile chain, or get_profile_chain fails (unknown or cyclic profile).
    """


    # Reference: contract:controller-profile-selection
    # Companion: ../pseudocode/controller_stack.md#build-controller-stack-pseudocode
    # pseudo-code:
    # chain = get_profile_chain( profile )
    # estimator: state_estimation.launch.py with overlay_config_file = profile state_estimation.yaml ( or its own design file, a no-op reload )
    # gait scheduler: its own launch file and config, with gait_parameters_file as its overlay ( if any )
    # mpc: mpc.launch.py with odometry_topic, odom_frame and overlay_parameters_file = profile mpc.yaml ( or none ),
    #      extra_overlay_parameters_file = run_overlays/flat_ground_mpc.yaml if terrain is flat_ground ( else none )
    # wbc: wbc.launch.py with odometry_topic, odom_frame, overlay_parameters_file = profile wbc.yaml ( or none ),
    #      extra_overlay_parameters_file = run_overlays/flat_ground_wbc.yaml if terrain is flat_ground ( else none ),
    #      tuning_file = profile wbc_tuning.yaml ( or the package's tuning_config.yaml )
    #      commissioning_file = profile wbc_commissioning.yaml ( or the package's .nan file )
    # foothold planner: started with profile footholds.yaml if foothold_planner is true, or auto and the profile has it
    #                   ( true without footholds.yaml is an error )
    # scope each include so its launch arguments cannot become defaults for sibling includes
    # execution_interface: its core, design and tuning files, then profile execution_interface.yaml ( if any ), then use_sim_time


    chain         = get_profile_chain( LaunchConfiguration( "profile" ).perform( context ) )
    use_sim_time  = LaunchConfiguration( "use_sim_time" ).perform( context )
    odometry_topic = LaunchConfiguration( "odometry_topic" ).perform( context )
    odom_frame    = LaunchConfiguration( "odom_frame" ).perform( context )
    terrain       = LaunchConfiguration( "terrain" ).perform( context )
    if terrain not in ( "", "flat_ground" ):
        raise RuntimeError( f"terrain must be empty or flat_ground, not {terrain!r}" )
    run_overlay   = lambda node : os.path.join( RUN_OVERLAYS_DIRECTORY, f"flat_ground_{node}.yaml" ) if terrain == "flat_ground" else ""
    share         = lambda package : get_package_share_directory( package )
    launch_file   = lambda package, name : PythonLaunchDescriptionSource( os.path.join( share( package ), "launch", name ) )
    wbc_config    = os.path.join( share( "terrain_aware_legged_wbc" ), "config" )
    relay_config  = [ os.path.join( share( "execution_interface" ), "config", "core", "core_param.yaml" ),
                      os.path.join( share( "execution_interface" ), "config", "design_config.yaml" ),
                      os.path.join( share( "execution_interface" ), "config", "tuning_config.yaml" ) ]
    relay_overlay = get_profile_file( chain, "execution_interface.yaml", "" )
    estimation_overlay = get_profile_file( chain, "state_estimation.yaml", os.path.join( share( "state_estimation" ), "config", "design_config.yaml" ) )
    # REVIEW(2026-12-15): state_estimation.launch.py sets these from launch arguments after the overlay file, so a
    # profile value never applied (default's (then robust's) orientation_source filter ran as imu_tilt); pass the profile's value
    estimation_settings = ( ( yaml.safe_load( open( estimation_overlay ) ) or {} ).get( "state_estimation", {} ).get( "ros__parameters", {} ) )
    estimation_arguments = { key : str( estimation_settings[ key ] ) for key in ( "orientation_source", "imu_decimation", "rolling_foot_radius", "sensor_qos_depth", "twist_frame" )
                             if key in estimation_settings }

    estimation = IncludeLaunchDescription( launch_file( "state_estimation", "state_estimation.launch.py" ),
                                           launch_arguments = { "use_sim_time"        : use_sim_time,
                                                                "world_name"          : LaunchConfiguration( "world_name" ).perform( context ),
                                                                "publish_tf"          : LaunchConfiguration( "publish_tf" ).perform( context ),
                                                                "overlay_config_file" : estimation_overlay,
                                                                **estimation_arguments,
                                                                "external_odometry_topic" : LaunchConfiguration( "external_odometry_topic" ).perform( context ),
                                                                "external_odometry_covariance_layout" : LaunchConfiguration( "external_odometry_covariance_layout" ).perform( context ) }.items() )
    gait_parameters_file = LaunchConfiguration( "gait_parameters_file" ).perform( context )
    gait       = IncludeLaunchDescription( launch_file( "locomotion_reference", "gait_scheduler.launch.py" ),
                                           launch_arguments = { "use_sim_time" : use_sim_time,
                                                                **( { "overlay_parameters_file" : gait_parameters_file } if gait_parameters_file else {} ) }.items() )
    mpc        = IncludeLaunchDescription( launch_file( "terrain_aware_legged_mpc", "mpc.launch.py" ),
                                           launch_arguments = { "use_sim_time"            : use_sim_time,
                                                                "odometry_topic"          : odometry_topic,
                                                                "task_file"               : get_profile_file( chain, "task.info", "" ),
                                                                "overlay_parameters_file" : get_profile_file( chain, "mpc.yaml", "" ),
                                                                "extra_overlay_parameters_file" : run_overlay( "mpc" ),
                                                                "odom_frame"              : odom_frame,
                                                                "gait_file"               : LaunchConfiguration( "mpc_gait_file" ).perform( context ),
                                                                "stand_up"                : LaunchConfiguration( "mpc_stand_up" ).perform( context ) }.items() )
    wbc        = IncludeLaunchDescription( launch_file( "terrain_aware_legged_wbc", "wbc.launch.py" ),
                                           launch_arguments = { "use_sim_time"            : use_sim_time,
                                                                "odometry_topic"          : odometry_topic,
                                                                "overlay_parameters_file" : get_profile_file( chain, "wbc.yaml", "" ),
                                                                "extra_overlay_parameters_file" : run_overlay( "wbc" ),
                                                                "odom_frame"              : odom_frame,
                                                                "tuning_file"             : get_profile_file( chain, "wbc_tuning.yaml",
                                                                                                              os.path.join( wbc_config, "tuning_config.yaml" ) ),
                                                                "commissioning_file"      : get_profile_file( chain, "wbc_commissioning.yaml",
                                                                                                              os.path.join( wbc_config, "core", "wbc_commissioning.yaml" ) ) }.items() )
    relay      = Node( package    = "execution_interface",
                       executable = "execution_interface",
                       output     = "screen",
                       parameters = relay_config + ( [ relay_overlay ] if relay_overlay else [] )
                                    + [ { "use_sim_time" : ParameterValue( LaunchConfiguration( "use_sim_time" ), value_type = bool ) } ] )
    includes = [ estimation, gait ]
    foothold_overlay = get_profile_file( chain, "footholds.yaml", "" )
    foothold_planner = LaunchConfiguration( "foothold_planner" ).perform( context )
    if foothold_planner not in ( "auto", "true", "false" ):
        raise RuntimeError( f"foothold_planner must be auto, true or false, not {foothold_planner!r}" )
    if foothold_planner == "true" and not foothold_overlay:
        raise RuntimeError( "foothold_planner:=true needs a profile with footholds.yaml" )
    if foothold_overlay and foothold_planner != "false":
        includes.append( IncludeLaunchDescription( launch_file( "locomotion_reference", "foothold_planner.launch.py" ),
            launch_arguments = { "use_sim_time" : use_sim_time, "overlay_parameters_file" : foothold_overlay,
                                 "extra_overlay_parameters_file" : LaunchConfiguration( "footholds_extra_parameters_file" ).perform( context ) }.items() ) )
    includes.extend( [ mpc, wbc ] )
    return [ GroupAction( actions = [ include ] ) for include in includes ] + [ relay ]


def generate_launch_description() -> LaunchDescription:
    """
    Build the launch description: the launch arguments and the stack, built when the launch runs.

    Returns
    -------
    LaunchDescription
        Every launch argument of this file, then build_controller_stack as an OpaqueFunction so the profile files are
        resolved when the launch runs.
    """


    # Reference: contract:controller-launch-entry
    # Companion: ../pseudocode/controller_stack.md#generate-launch-description-pseudocode
    # pseudo-code:
    # arguments: profile ( default default ), odom_frame, foothold_planner, terrain, use_sim_time, world_name, publish_tf
    # actions = build_controller_stack( context )        (when the launch runs)


    return LaunchDescription( [
        DeclareLaunchArgument( "profile",      default_value = "experimental", description = "Parameter profile, a preset folder of config/presets (default experimental, the profile of the goal-pose finals, owner 2026-12-18): default (the tuned settings) | experimental | blind | baseline_legubiao | baseline_hybrid; empty: package configs only." ),
        DeclareLaunchArgument( "odom_frame",   default_value = "",      description = "Sets odom_frame of mpc_node and wbc_node: odom (our estimator) | world (ground truth); empty: the profile's." ),
        DeclareLaunchArgument( "foothold_planner", default_value = "auto", description = "Chooses whether foothold_planner starts: auto (when the profile has footholds.yaml) | false (never: the run starts its own, or has no map) | true (required: an error without footholds.yaml)." ),
        DeclareLaunchArgument( "terrain",      default_value = "",      description = "Selects the MPC and WBC terrain settings: flat_ground (add config/run_overlays/flat_ground_{mpc,wbc}.yaml: no map, no foothold plan); empty: the profile's." ),
        DeclareLaunchArgument( "use_sim_time", default_value = "true",  description = "Follows the simulation clock (/clock) in every node of the stack when true." ),
        DeclareLaunchArgument( "gait_parameters_file", default_value = "", description = "gait_scheduler overlay loaded after locomotion_reference's core and design files (gait.period, gait.preset); empty: none." ),
        DeclareLaunchArgument( "footholds_extra_parameters_file", default_value = "", description = "foothold_planner overlay loaded after the profile's footholds.yaml (sim: ground truth terrain topic); empty: none." ),
        DeclareLaunchArgument( "mpc_stand_up", default_value = "false", description = "true: the MPC stands the robot up from the lying pose on a /stand_up message ( mpc_node stand_up.enabled )." ),
        DeclareLaunchArgument( "mpc_gait_file", default_value = "", description = "OCS2 gait templates for mpc_node option C in place of go2_description gait.info; empty: that file." ),
        DeclareLaunchArgument( "world_name",   default_value = "empty", description = "Gazebo world name whose pose topic the ground truth node reads." ),
        DeclareLaunchArgument( "odometry_topic", default_value = "state_estimation/odom", description = "Odometry the MPC and WBC read (our estimator's by default)." ),
        DeclareLaunchArgument( "publish_tf",   default_value = "false", description = "Broadcast odom -> base from the estimate." ),
        DeclareLaunchArgument( "external_odometry_topic", default_value = "", description = "Odometry the estimator fuses (FAST-LIO /Odometry, a VIO or a localizer); empty: off." ),
        DeclareLaunchArgument( "external_odometry_covariance_layout", default_value = "nav_msgs",
                               description = "Selects the covariance order of the external odometry: nav_msgs | fast_lio (FAST-LIO /Odometry)." ),


        OpaqueFunction( function = build_controller_stack ),
    ] )
