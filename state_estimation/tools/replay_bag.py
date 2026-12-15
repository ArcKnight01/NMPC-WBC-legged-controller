#!/usr/bin/env python3
"""
Created on Tue Dec 01 12:59:19 2026

Replay a recorded run through the ROS-independent filter and evaluate it.

Usage
-----
python3 tools/replay_bag.py <bag_dir> <run_name> [--config config/core/core_param.yaml config/design_config.yaml]
                            [--set noise.accel_noise=0.2 ...] [--out results]

Parameters come from the node's YAML config (the same file the launch file
loads), optionally overridden with --set. Writes <out>/<run_name>_metrics.csv
and <out>/<run_name>.png like tools/evaluate_run.py.

@author: Andrew Schwebel
"""

from __future__ import annotations

import argparse
import os
import sys

import yaml  # noqa: E402
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from evaluate_run import run_evaluation  # noqa: E402
from state_estimation.bag_reader import load_run_log  # noqa: E402
from state_estimation.ekf_core import EkfNoise, OrientationSource  # noqa: E402
from state_estimation.replay import build_replay_inputs, run_replay  # noqa: E402
from state_estimation.robot_model.go2_constants import DESCRIPTION_PACKAGE, URDF_RELATIVE_PATH  # noqa: E402
from state_estimation.robot_model.urdf_model import load_leg_kinematics_model  # noqa: E402

#: Package root directory (the parent of tools/).
PKG_DIR        = os.path.join( os.path.dirname( __file__ ), ".." )

#: Parameter files loaded by default, in load order: core, design, tuning.
DEFAULT_CONFIG = [ os.path.join( PKG_DIR, "config", "core", "core_param.yaml" ), os.path.join( PKG_DIR, "config", "design_config.yaml" ),
                   os.path.join( PKG_DIR, "config", "tuning_config.yaml" ) ]
try:
    DEFAULT_URDF = os.path.join( get_package_share_directory( DESCRIPTION_PACKAGE ), URDF_RELATIVE_PATH )   # the sourced workspace's Go2 URDF
except PackageNotFoundError:
    DEFAULT_URDF = ""   # go2_description not sourced: pass --urdf


def get_node_parameters( config_path : str | list[ str ], overrides : list[ str ] | None = None ) -> dict:
    """
    Read the node's ros__parameters (flattened, 'noise.x' keys) and apply key=value overrides.

    Parameters
    ----------
    config_path : str | list[ str ]
        Path of the node's YAML config (state_estimation: ros__parameters: ...), or several paths loaded in order,
        later files overriding earlier ones key by key (core_param.yaml, then design_config.yaml).
    overrides : list[ str ], optional
        "key=value" strings; each value is parsed as YAML and replaces or adds the flattened key.

    Returns
    -------
    dict
        Flattened parameters: top-level keys as they are, the noise block as "noise.<name>" keys.
    """


    # pseudo-code:
    # params = yaml( config )[ state_estimation ][ ros__parameters ], each config in order, later keys replacing earlier ones
    # flat = params without "noise" + { "noise.k" : v for k, v in params[ noise ] }
    # for each "key=value" override:  flat[ key ] = yaml( value )


    params = {}
    for path in ( [ config_path ] if isinstance( config_path, str ) else config_path ):
        with open( path ) as f:
            file_params = ( yaml.safe_load( f ).get( "state_estimation" ) or {} ).get( "ros__parameters", {} )
        noise = { **params.get( "noise", {} ), **file_params.get( "noise", {} ) }
        params.update( file_params )
        if noise:
            params[ "noise" ] = noise
    flat = { k : v for k, v in params.items() if k != "noise" }
    flat.update( { f"noise.{k}" : v for k, v in params.get( "noise", {} ).items() } )


    for item in overrides or []:
        key, value  = item.split( "=", 1 )
        flat[ key ] = yaml.safe_load( value )


    return flat


def get_noise( params : dict ) -> EkfNoise:
    """
    Build EkfNoise from flattened parameters (missing keys keep dataclass defaults).

    Parameters
    ----------
    params : dict
        Flattened parameters from get_node_parameters ("noise.<name>" keys).

    Returns
    -------
    ekf_core.EkfNoise
        Noise settings, each field float( params[ "noise.<field>" ] ) or its default.
    """


    # pseudo-code:
    # for each field n of EkfNoise:  n = float( params[ "noise.n" ] ) if present else the default


    defaults = EkfNoise()


    return EkfNoise( **{ name : float( params.get( f"noise.{name}", getattr( defaults, name ) ) )
                         for name in defaults.__dataclass_fields__ } )


def get_replay_options( params : dict ) -> dict:
    """
    Return the non-noise keyword arguments for replay.run_replay.

    Parameters
    ----------
    params : dict
        Flattened parameters from get_node_parameters.

    Returns
    -------
    dict
        foot_force_threshold (N), foot_force_timeout (s), assume_stance_without_force, imu_decimation,
        rolling_foot_radius (m), no_contact_hold_time (s), orientation_source, imu_propagation, kinematic_update,
        imu_decimation_mode, imu_period (s) and the slip-test and joint noise parameters, with the node's defaults.
    """


    # pseudo-code:
    # each option = params[ key ] if present else the node's default, cast to its type


    return {
        "foot_force_threshold"        : float( params.get( "feet_force_threshold", params.get( "foot_force_threshold", 15.0 ) ) ),
        "foot_force_timeout"          : float( params.get( "foot_force_timeout", 0.05 ) ),
        "assume_stance_without_force" : bool( params.get( "assume_stance_without_force", False ) ),
        "imu_decimation"              : int( params.get( "imu_decimation", 1 ) ),
        "rolling_foot_radius"         : float( params.get( "rolling_foot_radius", 0.0 ) ),
        "no_contact_hold_time"        : float( params.get( "no_contact_hold_time", 0.5 ) ),   # the node's default
        "orientation_source"          : OrientationSource( params.get( "orientation_source", "filter" ) ),
        "imu_propagation"             : str( params.get( "imu_propagation", "every_sample" ) ),     # the node's defaults since 2026-12-09
        "kinematic_update"            : str( params.get( "kinematic_update", "all" ) ),
        "imu_decimation_mode"         : str( params.get( "imu_decimation_mode", "stamp" ) ),
        "imu_period"                  : float( params.get( "imu_period", 0.001 ) ),
        "joint_position_noise"        : float( params.get( "joint_position_noise", 0.01 ) ),
        "joint_velocity_noise"        : float( params.get( "joint_velocity_noise", 0.05 ) ),
        "slip_velocity_noise"         : float( params.get( "slip_velocity_noise", 0.15 ) ),
        "slip_gate"                   : float( params.get( "slip_gate", 7.81 ) ),
    }


def main() -> None:
    """Parse the command line, replay the bag through the filter, evaluate the replay and print the metrics."""


    # pseudo-code:
    # arguments = bag, run_name, --config, --set, --out, --urdf
    # params = get_node_parameters( config, overrides )
    # estimate = run_replay( build_replay_inputs( run, kinematics ), get_noise( params ), get_replay_options( params ) )
    # row = run_evaluation( run, estimate ) ;  print every key: value


    parser = argparse.ArgumentParser( description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter )
    parser.add_argument( "bag" )
    parser.add_argument( "run_name" )
    parser.add_argument( "--config", nargs = "+", default = DEFAULT_CONFIG )
    parser.add_argument( "--set", nargs = "*", default = [] )
    parser.add_argument( "--out", default = os.path.join( PKG_DIR, "results" ) )
    parser.add_argument( "--urdf", default = DEFAULT_URDF )
    args = parser.parse_args()


    params   = get_node_parameters( args.config, args.set )
    run      = load_run_log( args.bag )
    inputs   = build_replay_inputs( run, load_leg_kinematics_model( args.urdf ) )
    estimate = run_replay( inputs, get_noise( params ), **get_replay_options( params ) )
    row      = run_evaluation( run, estimate, args.run_name, args.out, f"{args.run_name}: offline replay vs ground truth",
                               { "estimate" : "replay", "config" : " + ".join( os.path.basename( path ) for path in args.config ) } )
    for key, value in row.items():

        print( f"{key}: {value}" )


if __name__ == "__main__":
    main()
