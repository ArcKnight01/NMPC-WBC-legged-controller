#!/usr/bin/env python3
"""
Created on Tue Dec 01 12:59:19 2026

Tune EKF noise parameters offline against ground truth.

Usage
-----
python3 tools/tune_noise.py --train results/bags/stand_1 results/bags/straight_1 ...
                            --check results/bags/stand_2 ... [--passes 2] [--jobs 4]

Coordinate descent in log space: for each parameter in turn, try the current
value times each factor in FACTORS, keep the best by the mean training cost,
and repeat for --passes passes. Only parameter values change, never the
filter. Writes results/tuning_log.csv (every evaluation), and prints the best
parameter set plus train/check metrics for the initial and tuned values.

@author: Andrew Schwebel
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from evaluate_run import get_odometry_trajectory, get_run_window  # noqa: E402
from replay_bag import DEFAULT_CONFIG, DEFAULT_URDF, get_node_parameters, get_noise, get_replay_options  # noqa: E402
from state_estimation.bag_reader import load_run_log  # noqa: E402
from state_estimation.ekf_core import EkfNoise  # noqa: E402
from state_estimation.evaluation import compute_error_series, compute_metrics  # noqa: E402
from state_estimation.replay import build_replay_inputs, run_replay  # noqa: E402
from state_estimation.robot_model.urdf_model import load_leg_kinematics_model  # noqa: E402

#: EKF noise parameters tuned by the coordinate search.
TUNED_NAMES = (
    "accel_noise",
    "gyro_noise",
    "foot_stance_walk",
    "kinematics_noise",
    "accel_bias_walk",
    "gyro_bias_walk",
    "init_gyro_bias",
)

#: Factors applied to each tuned value in a search pass.
FACTORS = ( 0.25, 0.5, 2.0, 4.0 )

#: Worker-process cache of loaded replay cases, keyed by bag path: (ReplayInputs, truth Trajectory, (t_start, t_end) in s,
#: standing flag); every bag a worker sees stays cached.
_CASES = {}


def compute_run_cost( metrics : dict, standing : bool ) -> float:
    """
    Scalar cost for one run; each term is normalized by a 'good enough' scale.

    Walking:  v_rmse/0.05 + e_xy,final/0.10 + |speed err %|/5 + yaw_rms/2deg + (roll+pitch rms)/0.5deg
    Standing: v_rmse/0.01 + e_xy,final/0.01 + yaw_rms/0.5deg + (roll+pitch rms)/0.5deg

    Yaw uses the RMS over the window, not the single final sample, and
    distance uses the mean-speed error, not path length (sway-sensitive):
    a first tuning round on those noisier terms overfit (see REPORT.md).

    Parameters
    ----------
    metrics : dict
        Metrics from evaluation.compute_metrics (vel_rmse_mps, final_xy_err_m, speed_error_pct, yaw_rms_deg,
        roll_rms_deg, pitch_rms_deg).
    standing : bool
        True for a standing run, which uses the standing scales.

    Returns
    -------
    float
        Dimensionless cost, lower is better.
    """


    # pseudo-code:
    # rp = roll_rms + pitch_rms
    # standing:  J = v_rmse / 0.01 + e_xy / 0.01 + yaw_rms / 0.5 + rp / 0.5
    # walking:   J = v_rmse / 0.05 + e_xy / 0.10 + | speed err | / 5 + yaw_rms / 2 + rp / 0.5


    rp = metrics[ "roll_rms_deg" ] + metrics[ "pitch_rms_deg" ]
    if standing:
        return ( metrics[ "vel_rmse_mps" ] / 0.01 + metrics[ "final_xy_err_m" ] / 0.01
                 + metrics[ "yaw_rms_deg" ] / 0.5 + rp / 0.5 )


    return ( metrics[ "vel_rmse_mps" ] / 0.05 + metrics[ "final_xy_err_m" ] / 0.10
             + abs( metrics[ "speed_error_pct" ] ) / 5.0 + metrics[ "yaw_rms_deg" ] / 2.0 + rp / 0.5 )


def get_case( bag : str, urdf : str ) -> tuple:
    """
    Load and cache one run's replay inputs, truth and window (per process).

    Parameters
    ----------
    bag : str
        Bag directory.
    urdf : str
        Go2 URDF path.

    Returns
    -------
    tuple
        (ReplayInputs, truth Trajectory, (t_start, t_end), standing), standing being True when the bag name contains "stand".
    """


    # pseudo-code:
    # if bag is not cached:
    #     run = load_run_log( bag ) ;  truth = ground truth ;  [ t_start, t_end ] = get_run_window( run, truth )
    #     inputs = build_replay_inputs( run, kinematics, up to t_end + 0.5 s )
    #     cache[ bag ] = ( inputs, truth, [ t_start, t_end ], "stand" in the bag name )
    # return cache[ bag ]


    if bag not in _CASES:

        run               = load_run_log( bag )
        truth             = get_odometry_trajectory( run.ground_truth )
        t_start, t_end, _ = get_run_window( run, truth )
        inputs            = build_replay_inputs( run, load_leg_kinematics_model( urdf ), t_end = t_end + 0.5 )
        _CASES[ bag ]     = ( inputs, truth, ( t_start, t_end ), "stand" in os.path.basename( bag.rstrip( "/" ) ) )


    return _CASES[ bag ]


def run_case( args : tuple ) -> tuple[ str, dict, float ]:
    """
    Replay one bag with one noise setting; return (bag, metrics, cost).

    Parameters
    ----------
    args : tuple
        (bag, ekf_core.EkfNoise, replay options dict, urdf), packed for ProcessPoolExecutor.map.

    Returns
    -------
    tuple[ str, dict, float ]
        The bag, its metrics over the evaluation window and compute_run_cost of them.
    """


    # pseudo-code:
    # estimate = run_replay( inputs, noise, options ) ;  metrics = compute_metrics( errors in [ t_start, t_end ] )
    # cost = compute_run_cost( metrics, standing )


    bag, noise, options, urdf                   = args
    inputs, truth, ( t_start, t_end ), standing = get_case( bag, urdf )
    estimate                                    = run_replay( inputs, noise, **options )
    metrics                                     = compute_metrics( compute_error_series( estimate, truth, t_start, t_end ) )


    return bag, metrics, compute_run_cost( metrics, standing )


def run_cases( pool : ProcessPoolExecutor, bags : list[ str ], noise : EkfNoise, options : dict, urdf : str ) -> tuple[ float, list ]:
    """
    Replay every bag with one noise setting in the process pool.

    Parameters
    ----------
    pool : concurrent.futures.ProcessPoolExecutor
        Worker pool.
    bags : list[ str ]
        Bag directories.
    noise : ekf_core.EkfNoise
        Noise setting to evaluate.
    options : dict
        Non-noise replay options (replay_bag.get_replay_options).
    urdf : str
        Go2 URDF path.

    Returns
    -------
    tuple[ float, list ]
        Mean cost over the bags, and the per-bag (bag, metrics, cost) results.
    """


    # pseudo-code:
    # results = run_case( bag, noise, options, urdf ) for every bag ;  J = mean of their costs


    results = list( pool.map( run_case, [ ( b, noise, options, urdf ) for b in bags ] ) )


    return float( np.mean( [ r[ 2 ] for r in results ] ) ), results


def main() -> None:
    """Tune the noise parameters by coordinate descent on the training bags, log every evaluation and print the results."""


    # pseudo-code:
    # Q = noise from the config with --set ;  J* = mean training cost of Q
    # repeat --passes times:  for each tuned parameter n and each factor f in FACTORS:
    #     Q' = Q with n scaled by f ;  if J( Q' ) < J*:  Q, J* = Q', J( Q' )
    # write every evaluation to --log ;  print initial -> tuned values
    # for the train and check bags:  print the cost and metrics of the initial and tuned Q


    parser = argparse.ArgumentParser( description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter )
    parser.add_argument( "--train", nargs = "+", required = True )
    parser.add_argument( "--check", nargs = "*", default = [] )
    parser.add_argument( "--config", nargs = "+", default = DEFAULT_CONFIG )
    parser.add_argument( "--set", nargs = "*", default = [], help = "parameter overrides, e.g. noise.gyro_noise=0.02" )
    parser.add_argument( "--passes", type = int, default = 2, help = "0 = only score the given parameters" )
    parser.add_argument( "--jobs", type = int, default = 4 )
    parser.add_argument( "--log", default = "results/tuning_log.csv" )
    parser.add_argument( "--urdf", default = DEFAULT_URDF )
    args = parser.parse_args()


    params   = get_node_parameters( args.config, args.set )
    options  = get_replay_options( params )
    initial  = get_noise( params )
    best     = initial
    log_rows = []
    with ProcessPoolExecutor( max_workers = args.jobs ) as pool:
        best_cost, _ = run_cases( pool, args.train, best, options, args.urdf )

        print( f"initial train cost {best_cost:.3f}", flush = True )

        log_rows.append( { "pass" : 0, "param" : "initial", "value" : "", "cost" : best_cost, **best.__dict__ } )
        for pass_index in range( 1, args.passes + 1 ):
            for name in TUNED_NAMES:
                for factor in FACTORS:
                    trial   = replace( best, **{ name : getattr( best, name ) * factor } )
                    cost, _ = run_cases( pool, args.train, trial, options, args.urdf )
                    log_rows.append( { "pass" : pass_index, "param" : name, "value" : getattr( trial, name ), "cost" : cost,
                                       **trial.__dict__ } )
                    if cost < best_cost:
                        best, best_cost = trial, cost

                        print( f"pass {pass_index}: {name} -> {getattr( best, name ):.4g}, cost {cost:.3f}", flush = True )

            print( f"end of pass {pass_index}: cost {best_cost:.3f}", flush = True )


        os.makedirs( os.path.dirname( args.log ) or ".", exist_ok = True )
        with open( args.log, "w", newline = "" ) as f:
            writer = csv.DictWriter( f, fieldnames = list( log_rows[ 0 ] ) )
            writer.writeheader()
            writer.writerows( log_rows )


        print( "\nbest parameters:" )

        for name in TUNED_NAMES:

            print( f"  {name}: {getattr( initial, name ):.4g} -> {getattr( best, name ):.4g}" )

        keys = ( "speed_error_pct", "dist_error_pct", "yaw_rms_deg", "final_xy_err_m", "vel_rmse_mps", "roll_rms_deg", "pitch_rms_deg",
                 "yaw_final_deg" )
        for label, bags in ( ( "train", args.train ), ( "check", args.check ) ):
            if not bags:
                continue
            for tag, noise in ( ( "initial", initial ), ( "tuned", best ) ):
                cost, results = run_cases( pool, bags, noise, options, args.urdf )

                print( f"\n{label} / {tag}: mean cost {cost:.3f}" )

                for bag, metrics, run_cost in results:
                    vals = " ".join( f"{k}={metrics[ k ]:.4g}" for k in keys )

                    print( f"  {os.path.basename( bag.rstrip( '/' ) )}: cost {run_cost:.2f} {vals}" )


if __name__ == "__main__":
    main()
