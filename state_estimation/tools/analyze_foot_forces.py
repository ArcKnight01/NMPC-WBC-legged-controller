#!/usr/bin/env python3
"""
Created on Tue Dec 01 10:50:10 2026

Summarize foot-force magnitudes per driver segment and check the trot contact pattern.

Usage: python3 tools/analyze_foot_forces.py <bag_dir> [threshold_N] [output_prefix]

Writes <output_prefix>_stats.csv (percentiles per foot and segment),
<output_prefix>_thresholds.csv (pattern checks for candidate thresholds) and
<output_prefix>.png.

@author: Andrew Schwebel
"""

from __future__ import annotations

import csv
import os
import sys

import matplotlib

matplotlib.use( "Agg" )
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.bag_reader import RunLog, get_segment_intervals, load_run_log  # noqa: E402
from state_estimation.contact import is_foot_in_stance  # noqa: E402
from state_estimation.robot_model.go2_constants import FOOT_NAMES  # noqa: E402

#: Percentiles of the force magnitude written per segment and foot, %.
PERCENTILES          = ( 0, 5, 25, 50, 75, 95, 100 )

#: Stance thresholds whose contact patterns are compared, N.
CANDIDATE_THRESHOLDS = ( 3.0, 5.0, 10.0, 15.0, 20.0, 30.0 )

#: Time skipped at the start of each segment, s.
SETTLE_S             = 1.0


def get_force_magnitudes_on_grid( run : RunLog, times : np.ndarray ) -> np.ndarray:
    """
    Interpolate each foot's |f| onto a common time grid, (N, 4).

    Parameters
    ----------
    run : bag_reader.RunLog
        Recorded run with per-foot force samples (force_times, force_vectors), s and N.
    times : array_like, shape (N,)
        Common time grid, s.

    Returns
    -------
    ndarray, shape (N, 4)
        |f_i|( t ) for FL, FR, RL, RR, N, linearly interpolated.
    """


    # pseudo-code:
    # for each foot i:  m_i( t ) = interp( t, t_i,k, | f_i,k | )
    # stack the four columns


    return np.stack(
        [ np.interp( times, run.force_times[ i ], np.linalg.norm( run.force_vectors[ i ], axis = 1 ) ) for i in range( 4 ) ], 1
    )


def compute_pattern_metrics( contact : np.ndarray, duration : float ) -> dict:
    """
    Return diagonal-pair agreement, pattern shares and transition rate.

    Parameters
    ----------
    contact : np.ndarray
        Stance flags FL, FR, RL, RR, (N, 4).
    duration : float
        Time span, s.

    Returns
    -------
    dict
        FL==RR and FR==RL agreement, share of 1001 / 0110 / 1111 samples, and
        mean flag transitions per foot per second (ideal trot at 0.45 s period:
        4.4 /s).
    """


    # pseudo-code:
    # pattern_k = the four flags of sample k as a "0"/"1" string
    # fl_eq_rr = mean_k( c_FL,k == c_RR,k ),  fr_eq_rl = mean_k( c_FR,k == c_RL,k )
    # share_p  = mean_k( pattern_k == p )  for p in 1001, 0110, 1111
    # transitions_per_s = mean_i( sum_k | c_i,k+1 != c_i,k | ) / duration


    patterns = np.array( [ "".join( "1" if x else "0" for x in row ) for row in contact ] )


    return {
        "fl_eq_rr"          : float( np.mean( contact[ :, 0 ] == contact[ :, 3 ] ) ),
        "fr_eq_rl"          : float( np.mean( contact[ :, 1 ] == contact[ :, 2 ] ) ),
        "share_1001"        : float( np.mean( patterns == "1001" ) ),
        "share_0110"        : float( np.mean( patterns == "0110" ) ),
        "share_1111"        : float( np.mean( patterns == "1111" ) ),
        "transitions_per_s" : float( np.mean( ( np.diff( contact.astype( int ), axis = 0 ) != 0 ).sum( 0 ) ) / duration ),
    }


def run_analysis( bag_dir : str, threshold : float, prefix : str ) -> None:
    """
    Summarize foot-force magnitudes per driver segment, check the trot pattern for candidate thresholds and plot it.

    Writes <prefix>_stats.csv (force percentiles per foot and segment), <prefix>_thresholds.csv (pattern metrics
    per candidate threshold and walking segment) and <prefix>.png (2 s of walking: magnitudes and stance flags).

    Parameters
    ----------
    bag_dir : str
        rosbag2 directory of the run.
    threshold : float
        Stance threshold used for the plot, N.
    prefix : str
        Output path prefix.
    """


    # pseudo-code:
    # segments = driver segments with a finite end
    # for each segment, skipping the first SETTLE_S:  write percentiles of | f_i | per foot
    # for each candidate threshold and each "forward" segment:
    #     contact = | f_i | > threshold ;  write compute_pattern_metrics( contact, duration )
    # plot 2 s of the first walking segment (from 2 s in): | f_i |( t ) and contact_i( t )


    run      = load_run_log( bag_dir )
    segments = [ s for s in get_segment_intervals( run ) if np.isfinite( s[ 2 ] ) ]
    grid_all = run.force_times[ 0 ]


    with open( prefix + "_stats.csv", "w", newline = "" ) as f:
        writer = csv.writer( f )
        writer.writerow( [ "segment", "foot", "samples" ] + [ f"p{p}" for p in PERCENTILES ] )
        for name, t0, t1 in segments:
            grid = grid_all[ ( grid_all >= t0 + SETTLE_S ) & ( grid_all < t1 ) ]
            if len( grid ) < 10:
                continue
            mags = get_force_magnitudes_on_grid( run, grid )
            for i, foot in enumerate( FOOT_NAMES ):
                writer.writerow( [ name, foot, len( grid ) ] + [ f"{v:.2f}" for v in np.percentile( mags[ :, i ], PERCENTILES ) ] )


    walking = [ s for s in segments if s[ 0 ].startswith( "forward" ) ]
    with open( prefix + "_thresholds.csv", "w", newline = "" ) as f:
        writer = None
        for th in CANDIDATE_THRESHOLDS:
            for name, t0, t1 in walking:
                grid    = grid_all[ ( grid_all >= t0 + SETTLE_S ) & ( grid_all < t1 ) ]
                contact = compute_contact_flags_rows( get_force_magnitudes_on_grid( run, grid ), th )
                row     = { "threshold_N" : th, "segment" : name, **compute_pattern_metrics( contact, grid[ -1 ] - grid[ 0 ] ) }
                if writer is None:
                    writer = csv.DictWriter( f, fieldnames = list( row ) )
                    writer.writeheader()
                writer.writerow( { k : ( f"{v:.3f}" if isinstance( v, float ) else v ) for k, v in row.items() } )


    # Plot: 3 s of walking, magnitudes and resulting flags
    if walking:
        t0        = walking[ 0 ][ 1 ] + 2.0
        grid      = grid_all[ ( grid_all >= t0 ) & ( grid_all < t0 + 2.0 ) ]
        mags      = get_force_magnitudes_on_grid( run, grid )
        contact   = compute_contact_flags_rows( mags, threshold )
        fig, axes = plt.subplots( 2, 1, figsize = ( 11, 6 ), sharex = True )
        for i, foot in enumerate( FOOT_NAMES ):
            axes[ 0 ].plot( grid - t0, mags[ :, i ], lw = 1, label = foot )
            axes[ 1 ].step( grid - t0, contact[ :, i ] * 0.8 + ( 3 - i ), where = "post", lw = 1.2 )
        axes[ 0 ].axhline( threshold, color = "k", ls = "--", lw = 1, label = f"threshold {threshold:g} N" )
        axes[ 0 ].set( ylabel = "|force| (N)", title = "Foot force magnitude while trotting forward (sim)" )
        axes[ 0 ].legend( ncol = 5 )
        axes[ 1 ].set( yticks      = [ 3.4, 2.4, 1.4, 0.4 ],
                       yticklabels = FOOT_NAMES,
                       xlabel      = "time (s)",
                       title       = "Stance flags (high = stance); diagonal pairs FL+RR and FR+RL should match" )
        fig.tight_layout()
        fig.savefig( prefix + ".png", dpi = 120 )


def compute_contact_flags_rows( magnitudes : np.ndarray, threshold : float ) -> np.ndarray:
    """
    Apply is_foot_in_stance to every row of an (N, 4) array.

    Parameters
    ----------
    magnitudes : array_like, shape (N, 4)
        |f_i| for FL, FR, RL, RR per sample, N.
    threshold : float
        Stance threshold, N.

    Returns
    -------
    ndarray of bool, shape (N, 4)
        contact_k,i = |f_k,i| > threshold.
    """


    # pseudo-code:
    # contact_k = is_foot_in_stance( | f_k |, threshold )  for every row k


    return np.array( [ is_foot_in_stance( row, threshold ) for row in magnitudes ] )


if __name__ == "__main__":
    bag = sys.argv[ 1 ]
    th  = float( sys.argv[ 2 ] ) if len( sys.argv ) > 2 else 15.0
    out = sys.argv[ 3 ] if len( sys.argv ) > 3 else "results/phase1_foot_forces"
    run_analysis( bag, th, out )

    print( f"wrote {out}_stats.csv {out}_thresholds.csv {out}.png" )
