#!/usr/bin/env python3
"""
Created on Tue Dec 01 14:36:39 2026

Run the distance-bias experiments on recorded bags (REPORT.md, Task B).

Usage
-----
python3 tools/investigate_distance_bias.py [--jobs 4] [--out results/taskB_experiments.csv] bag [bag ...]

Every variant is replayed with the current config (tuned noise values) on
every bag and scored in the same windows as the main evaluation.

@author: Andrew Schwebel
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from evaluate_run import get_odometry_trajectory, get_run_window  # noqa: E402
from replay_bag import DEFAULT_CONFIG, DEFAULT_URDF, get_node_parameters, get_noise  # noqa: E402
from state_estimation import bias_experiments as bx  # noqa: E402
from state_estimation.bag_reader import load_run_log  # noqa: E402
from state_estimation.evaluation import compute_error_series, compute_metrics  # noqa: E402
from state_estimation.replay import build_replay_inputs  # noqa: E402
from state_estimation.robot_model.urdf_model import load_leg_kinematics_model  # noqa: E402


#: Default variants of the replay compared against the baseline.
VARIANTS = (
    "baseline",
    "threshold_5", "threshold_10", "threshold_25", "threshold_40",
    "hysteresis_30_10", "hysteresis_20_5",
    "trim_10ms", "trim_20ms",
    "contacts_shift_-5ms", "contacts_shift_+5ms",
    "imu_time_rebuilt",
    "rolling_r0.02", "rolling_r0.01", "rolling_r0.03",
    "rolling_r0.02_time_rebuilt",
    "rolling_pitch_only_r0.02",
)

#: Metrics reported per bag and variant.
KEYS = ( "speed_error_pct", "dist_error_pct", "final_xy_err_m", "final_z_err_m", "vel_rmse_mps", "yaw_rms_deg",
         "roll_rms_deg", "pitch_rms_deg" )


#: Worker cache of the last loaded bag only, keyed by bag path: (ReplayInputs, foot angular velocities, truth Trajectory,
#: (t_start, t_end) in s); cleared when another bag is loaded.
_CASES = {}


def load_case( bag : str, urdf : str ) -> tuple:
    """
    Load a bag and precompute inputs, foot angular velocities and window (cached per process).

    Parameters
    ----------
    bag : str
        Bag directory.
    urdf : str
        Go2 URDF path.

    Returns
    -------
    tuple
        (ReplayInputs, foot angular velocities (N, 4, 3), truth Trajectory, (t_start, t_end)).
    """


    # pseudo-code:
    # tasks arrive grouped by bag: keep one bag in memory
    # if bag is not cached:  clear the cache
    #     run = load_run_log( bag ) ;  truth = ground truth ;  [ t_start, t_end ] = get_run_window( run, truth )
    #     inputs = build_replay_inputs( run, kinematics, up to t_end + 0.5 s )
    #     cache[ bag ] = ( inputs, w_foot,body, truth, [ t_start, t_end ] )
    # return cache[ bag ]


    if bag not in _CASES:
        _CASES.clear()
        run               = load_run_log( bag )
        truth             = get_odometry_trajectory( run.ground_truth )
        t_start, t_end, _ = get_run_window( run, truth )
        inputs            = build_replay_inputs( run, load_leg_kinematics_model( urdf ), t_end = t_end + 0.5 )
        _CASES[ bag ]     = ( inputs, inputs.foot_angular_velocities_body, truth, ( t_start, t_end ) )


    return _CASES[ bag ]


def run_variant( args : tuple[ str, str, str ] ) -> dict:
    """
    Replay one bag with one variant and score it.

    Parameters
    ----------
    args : tuple[ str, str, str ]
        (bag, variant name, urdf).

    Returns
    -------
    dict
        Bag, variant and the metrics in KEYS.
    """


    # pseudo-code:
    # parse the variant name into run_replay_variant overrides ; replay ; metrics in the evaluation window
    #   threshold_F:         stance threshold F, N
    #   hysteresis_ON_OFF:   hysteresis contact flags on | f |
    #   trim_Tms:            | f | > 15 N flags with T ms trimmed at both ends of each stance
    #   contacts_shift_Sms:  | f | > 15 N flags shifted by S samples
    #   *time_rebuilt:       reconstructed IMU times
    #   rolling_rR:          rolling foot with w_foot and radius R ;  rolling_pitch_only: w_foot about base y only


    bag, variant, urdf               = args
    inputs, omega, truth, ( t0, t1 ) = load_case( bag, urdf )
    noise                            = get_noise( get_node_parameters( DEFAULT_CONFIG ) )
    kw                               = {}
    mags                             = inputs.force_magnitudes
    if variant.startswith( "threshold_" ):
        kw[ "foot_force_threshold" ] = float( variant.split( "_" )[ 1 ] )
    elif variant.startswith( "hysteresis_" ):
        on, off = ( float( x ) for x in variant.split( "_" )[ 1: ] )
        kw[ "contact_flags" ] = bx.compute_hysteresis_contact_flags( mags, on, off )
    elif variant.startswith( "trim_" ):
        trim = float( variant[ 5:-2 ] ) / 1000.0
        kw[ "contact_flags" ] = bx.compute_trimmed_contact_flags( mags > 15.0, inputs.times, trim, trim )
    elif variant.startswith( "contacts_shift_" ):
        shift = int( variant.split( "_" )[ 2 ][ :-2 ] )   # ms ~ samples at 1 kHz; + = contacts later
        kw[ "contact_flags" ] = np.roll( mags > 15.0, shift, axis = 0 )
    if "time_rebuilt" in variant:
        kw[ "times" ] = bx.compute_reconstructed_times( inputs.times )
    if variant.startswith( "rolling_r" ):
        kw[ "foot_omega_rel_body" ] = omega
        kw[ "foot_radius" ]         = float( variant.split( "_" )[ 1 ][ 1: ] )
    if variant.startswith( "rolling_pitch_only" ):

        # keep only rotation about the base y axis: v_c = r w_y x (forward rolling)
        kw[ "foot_omega_rel_body" ] = omega * bx.PITCH_AXIS
        kw[ "pitch_only" ]          = True


    estimate = bx.run_replay_variant( inputs, noise, **kw )
    metrics  = compute_metrics( compute_error_series( estimate, truth, t0, t1 ) )


    return { "bag" : os.path.basename( bag.rstrip( "/" ) ), "variant" : variant, **{ k : metrics[ k ] for k in KEYS } }


def main() -> None:
    """Run every variant on every bag in parallel, write the CSV and print per-variant means."""


    # pseudo-code:
    # tasks = every ( bag, variant ) ;  rows = run_variant( task ) in a process pool, chunked by bag
    # write rows to --out
    # for each variant:  print mean_k( metric ) over the walking bags (names not starting with "stand") for each of KEYS


    parser = argparse.ArgumentParser()
    parser.add_argument( "bags", nargs = "+" )
    parser.add_argument( "--jobs", type = int, default = 4 )
    parser.add_argument( "--variants", nargs = "*", default = list( VARIANTS ) )
    parser.add_argument( "--out", default = "results/taskB_experiments.csv" )
    parser.add_argument( "--urdf", default = DEFAULT_URDF )
    args  = parser.parse_args()
    tasks = [ ( b, v, args.urdf ) for b in args.bags for v in args.variants ]


    with ProcessPoolExecutor( max_workers = args.jobs ) as pool:
        rows = list( pool.map( run_variant, tasks, chunksize = len( args.variants ) ) )
    with open( args.out, "w", newline = "" ) as f:
        writer = csv.DictWriter( f, fieldnames = list( rows[ 0 ] ) )
        writer.writeheader()
        writer.writerows( rows )


    # per-variant summary over walking bags
    print( f"{'variant':28s} {' '.join( f'{k[ :14 ]:>14s}' for k in KEYS )}" )

    for v in args.variants:
        sel = [ r for r in rows if r[ "variant" ] == v and not r[ "bag" ].startswith( "stand" ) ]

        print( f"{v:28s} {' '.join( f'{np.nanmean( [ r[ k ] for r in sel ] ):14.4f}' for k in KEYS )}" )


if __name__ == "__main__":
    main()
