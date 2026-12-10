#!/usr/bin/env python3
"""
Created on Tue Dec 01 14:36:39 2026

How the evaluation's distance numbers depend on the metric (REPORT.md, Task B, hypothesis 7).

Usage
-----
python3 tools/analyze_distance_metric.py <bag_dir> [...]

For the baseline replay and the rolling-foot replay, prints the distance error
for path length sampled every 0.1 / 0.25 / 0.5 / 1 / 2 s, net displacement
along the main direction (straight runs), and mean speed.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from investigate_distance_bias import load_case  # noqa: E402
from replay_bag import DEFAULT_CONFIG, DEFAULT_URDF, get_node_parameters, get_noise  # noqa: E402
from state_estimation import bias_experiments as bx  # noqa: E402
from state_estimation.evaluation import Trajectory, compute_error_series, compute_path_length  # noqa: E402


PERIODS = ( 0.1, 0.25, 0.5, 1.0, 2.0 )   # s: path-length sampling periods to compare


def compute_mean_along_track_velocity( trajectory : Trajectory, direction : np.ndarray ) -> float:
    """
    Compute the mean world-frame horizontal velocity component along a direction.

    Parameters
    ----------
    trajectory : evaluation.Trajectory
        Trajectory with base-frame velocities.
    direction : array_like, shape (2,)
        Unit direction in the world xy plane.

    Returns
    -------
    float
        mean_k( ( R_k v_body,k )_xy . u ), m/s; estimate noise does not inflate it.
    """


    # pseudo-code:
    # mean_k( ( R_k v_k )_xy . u )


    return float( np.mean( np.einsum( "nij,nj->ni", trajectory.rotations, trajectory.velocity_body )[ :, :2 ] @ direction ) )


def main() -> None:
    """
    Print the metric comparison for every bag on the command line.

    For each bag in sys.argv[ 1: ] and each replay variant (baseline, rolling foot), print the error of the estimated
    mean speed, of the mean along-track velocity, of the net displacement along the main direction, and of the path
    length sampled at every period in PERIODS.
    """


    # pseudo-code:
    # Q = noise parameters from the default node config
    # for each bag:  inputs, w_foot, truth, [ t0, t1 ] = load_case( bag )
    #     for each variant in ( baseline, rolling with w_foot ):
    #         e = compute_error_series( replay( inputs, Q, variant ), truth, t0, t1 )
    #         for each period h in PERIODS:  L_gt = L( truth, h ),  L_est = L( est, h ),  path error = L_est / L_gt - 1
    #         d = p_gt,xy( end ) - p_gt,xy( start ),  u = d / |d|
    #         net error      = ( ( p_est,xy( end ) - p_est,xy( start ) ) . u ) / |d| - 1
    #         speed error    = mean | v_est,xy | / mean | v_gt,xy | - 1
    #         along error    = mean v_est,along( u ) / mean v_gt,along( u ) - 1
    #         print every error in %


    noise = get_noise( get_node_parameters( DEFAULT_CONFIG ) )


    for bag in sys.argv[ 1: ]:
        inputs, omega, truth, ( t0, t1 ) = load_case( bag, DEFAULT_URDF )
        for label, kw in ( ( "baseline", {} ), ( "rolling", { "foot_omega_rel_body" : omega } ) ):
            e       = compute_error_series( bx.run_replay_variant( inputs, noise, **kw ), truth, t0, t1 )
            gt, est = e.truth, e.estimate
            cells   = []
            for p in PERIODS:
                g, s = compute_path_length( gt.times, gt.positions, p ), compute_path_length( est.times, est.positions, p )
                cells.append( f"path@{p:g}s {100 * ( s / g - 1 ):+.1f}% (truth {g:.2f} m)" )


            d        = gt.positions[ -1, :2 ] - gt.positions[ 0, :2 ]
            u        = d / np.linalg.norm( d )
            net      = ( ( est.positions[ -1, :2 ] - est.positions[ 0, :2 ] ) @ u ) / np.linalg.norm( d ) - 1
            sp       = np.mean( np.linalg.norm( est.velocity_body[ :, :2 ], axis = 1 ) ) / np.mean( np.linalg.norm( gt.velocity_body[ :, :2 ], axis = 1 ) ) - 1
            sp_along = compute_mean_along_track_velocity( est, u ) / compute_mean_along_track_velocity( gt, u ) - 1

            print( f"{os.path.basename( bag.rstrip( '/' ) )} {label:8s} mean|v| {100 * sp:+.1f}% | mean v_along {100 * sp_along:+.1f}% | "
                   f"net along {100 * net:+.1f}% | {' | '.join( cells )}" )


if __name__ == "__main__":
    main()
