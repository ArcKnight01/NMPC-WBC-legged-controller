#!/usr/bin/env python3
"""
Created on Sun Dec  6 2026

Compare waypoint-following runs (e.g. our hybrid stack vs the Legubiao baseline) from their rosbags: overlay the
trajectories and plot tracking, odometry drift, velocity tracking and body attitude, plus a summary table.

    python3 trajectory_analysis.py <bag> [<bag> ...] [--labels ours legubiao] [--output-dir ../figures/<name>] [--show]

A bag is a folder in analysis/data/ (or a path), recorded with record_bag (traversability launch/bag_recording.py).
Per bag, in the odometry frame (spawn at the origin facing +x):

    waypoints    /path (last message), from the spawn ( 0, 0 ): the commanded path
    commanded    /trajectory/commanded, cmd_vel integrated open loop (--show-commanded only: it diverges with any speed or
                 heading error, so velocity tracking is compared in velocity_tracking instead)
    estimate     the odometry the follower steered by: feedback_odometry from the bag's <bag>.run.yaml (fixed-route
                 tests: /state_estimation/odom for our estimator, /ground_truth/odom for gt odometry), else /odom
    ground truth /ground_truth/odom minus its first sample (the spawn): EVALUATION ONLY

Metrics (ground truth based): cross-track error to the waypoint polyline (RMS, max), odometry drift |estimate - truth|
(final, max), path length, run duration (first nonzero cmd_vel -> last nonzero cmd_vel), and velocity tracking RMS
(cmd_vel vx and wz vs the ground-truth twist). Figures: trajectory_xy, tracking_error, velocity_tracking, attitude_height (png, dpi 180);
summary.csv.

@author: Aidan Carrier
"""

import argparse
import pathlib

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

from plotting import get_plot_subplots, plot_time_series, plot_xy
from read_bags import ANALYSIS_ROOT, read_bag


#: Topics read from each bag in addition to the estimate topics.
TOPICS = [ "/ground_truth/odom", "/cmd_vel", "/path", "/trajectory/commanded" ]   # deserialized, plus the estimate topic

#: Odometry topic used as the estimate when the bag has no <bag>.run.yaml feedback_odometry.
DEFAULT_ESTIMATE_TOPIC = "/odom"   # Legubiao's odometry; with our controller it stops at the hand-off, so the run's own is used


def get_estimate_topic( bag : pathlib.Path ) -> str:
    """Return the odometry the follower steered by: feedback_odometry in the bag's sibling <bag>.run.yaml, else /odom."""


    # pseudo-code:
    # return run.yaml[ feedback_odometry ] if <bag>.run.yaml exists and has it, else /odom


    run_file = bag.parent / f"{bag.name}.run.yaml"
    if run_file.is_file():
        topic = ( yaml.safe_load( run_file.read_text() ) or {} ).get( "feedback_odometry" )
        if topic:
            return topic
    return DEFAULT_ESTIMATE_TOPIC


def get_polyline_distance( points : np.ndarray, polyline : np.ndarray ) -> np.ndarray:
    """
    Compute the distance of each point to the nearest segment of a polyline.

    Parameters
    ----------
    points : ndarray, shape (N, 2)
        Query points x, y, m.
    polyline : ndarray, shape (M, 2), M >= 2
        Vertices x, y, m, in order; a zero-length segment acts as its vertex.

    Returns
    -------
    ndarray, shape (N,)
        Distance to the nearest point of any segment, m.
    """


    # pseudo-code:
    # d_k = min_j | p_k - ( a_j + clip( ( p_k - a_j ) . ( b_j - a_j ) / | b_j - a_j |^2, 0, 1 ) ( b_j - a_j ) ) |


    a, b = polyline[ :-1 ], polyline[ 1: ]
    ab = b - a
    length2 = np.maximum( ( ab * ab ).sum( axis = 1 ), 1e-12 )
    ap = points[ :, None, : ] - a[ None, :, : ]
    u = np.clip( ( ap * ab[ None ] ).sum( axis = 2 ) / length2[ None ], 0.0, 1.0 )
    nearest = a[ None ] + u[ ..., None ] * ab[ None ]
    return np.linalg.norm( points[ :, None, : ] - nearest, axis = 2 ).min( axis = 1 )


def get_run( bag : str, label : str ) -> dict:
    """
    Read the series of one run and compute its metrics.

    Ground truth is shifted by its first sample into the odometry frame (no rotation: the robot spawns facing +x). The
    active window runs from the first to the last nonzero cmd_vel (the whole truth span without one); drift is
    evaluated over the whole truth span, cross-track error and velocity RMS over the active window.

    Parameters
    ----------
    bag : str
        Bag folder, or a name in analysis/data/.
    label : str
        Legend label and the run column of the summary.

    Returns
    -------
    dict
        label, bag, estimate_topic, truth (with drift and, with waypoints, cross_track columns), estimate, command,
        commanded, waypoints (spawn prepended), start and end (s) and metrics (one summary.csv row).
    """


    data           = read_bag( bag, topics = TOPICS + [ DEFAULT_ESTIMATE_TOPIC, "/state_estimation/odom" ] )
    estimate_topic = get_estimate_topic( data.uri )
    run = { "label" : label, "bag" : data.uri.name, "estimate_topic" : estimate_topic }
    truth, estimate, command = data.get( "/ground_truth/odom" ), data.get( estimate_topic ), data.get( "/cmd_vel" )
    waypoints = data.paths.get( "/path" )
    if truth is None or estimate is None:
        raise SystemExit( f"{data.uri}: needs /ground_truth/odom and {estimate_topic}" )

    truth = truth.copy()
    truth[ "x" ] -= truth[ "x" ].iloc[ 0 ]                     # ground truth into the odom frame (spawned facing +x)
    truth[ "y" ] -= truth[ "y" ].iloc[ 0 ]
    run.update( truth = truth, estimate = estimate, command = command, commanded = data.paths.get( "/trajectory/commanded" ) )
    run[ "waypoints" ] = None if waypoints is None else np.vstack( [ [ 0.0, 0.0 ], waypoints ] )

    # the run: from the first nonzero cmd_vel to the last one
    start, end = truth[ "t" ].iloc[ 0 ], truth[ "t" ].iloc[ -1 ]
    if command is not None:
        moving = command[ ( command[ "vx" ].abs() + command[ "vy" ].abs() + command[ "wz" ].abs() ) > 1e-6 ]
        if len( moving ):
            start, end = moving[ "t" ].iloc[ 0 ], moving[ "t" ].iloc[ -1 ]
    run[ "start" ], run[ "end" ] = start, end
    active = truth[ ( truth[ "t" ] >= start ) & ( truth[ "t" ] <= end ) ]

    # odometry drift: estimate interpolated onto the ground-truth times
    ex = np.interp( truth[ "t" ], estimate[ "t" ], estimate[ "x" ] )
    ey = np.interp( truth[ "t" ], estimate[ "t" ], estimate[ "y" ] )
    truth[ "drift" ] = np.hypot( ex - truth[ "x" ], ey - truth[ "y" ] )

    xy = active[ [ "x", "y" ] ].to_numpy()
    run[ "metrics" ] = { "run": label, "bag": data.uri.name, "duration_s": end - start,
                         "path_length_m": float( np.linalg.norm( np.diff( xy, axis = 0 ), axis = 1 ).sum() ) if len( xy ) > 1 else 0.0,
                         "final_drift_m": float( truth[ "drift" ].iloc[ -1 ] ), "max_drift_m": float( truth[ "drift" ].max() ) }
    if run[ "waypoints" ] is not None and len( xy ):
        truth[ "cross_track" ] = get_polyline_distance( truth[ [ "x", "y" ] ].to_numpy(), run[ "waypoints" ] )
        error = truth.loc[ active.index, "cross_track" ]
        run[ "metrics" ].update( cross_track_rms_m = float( np.sqrt( ( error ** 2 ).mean() ) ), cross_track_max_m = float( error.max() ) )
    if command is not None and len( active ):
        cvx = np.interp( active[ "t" ], command[ "t" ], command[ "vx" ] )
        cwz = np.interp( active[ "t" ], command[ "t" ], command[ "wz" ] )
        run[ "metrics" ].update( vx_rms_error = float( np.sqrt( ( ( active[ "vx" ] - cvx ) ** 2 ).mean() ) ),
                                 wz_rms_error = float( np.sqrt( ( ( active[ "wz" ] - cwz ) ** 2 ).mean() ) ) )
    return run


def plot_runs( runs : list[ dict ], show_commanded : bool = False ) -> dict:
    """
    Plot the trajectory, tracking error, velocity tracking and attitude figures, overlaying every run.

    Parameters
    ----------
    runs : list of dict
        Runs from get_run, one colour each; the waypoints are drawn from the first run only.
    show_commanded : bool
        Also draw each run's open-loop integrated cmd_vel.

    Returns
    -------
    dict
        Figure name ( the file name without .png ) -> figure.
    """


    figures = {}
    colours = plt.rcParams[ "axes.prop_cycle" ].by_key()[ "color" ]

    figure, axes = get_plot_subplots( "Trajectories (odometry frame; ground truth shifted by the spawn)", figure_size = ( 9.0, 9.0 ) )
    ax = axes[ 0, 0 ]
    for k, run in enumerate( runs ):
        c, label = colours[ k % len( colours ) ], run[ "label" ]
        if k == 0 and run[ "waypoints" ] is not None:
            plot_xy( run[ "waypoints" ][ :, 0 ], run[ "waypoints" ][ :, 1 ], "Trajectories", "x", "y", "m", "m",
                     legend_label = "commanded path (waypoints)", axes = ax, color = "k", marker = "o", linestyle = ":" )
        if show_commanded and run[ "commanded" ] is not None and len( run[ "commanded" ] ):
            plot_xy( run[ "commanded" ][ :, 0 ], run[ "commanded" ][ :, 1 ], "Trajectories", "x", "y", "m", "m",
                     legend_label = f"{label} commanded (cmd_vel integrated)", axes = ax, color = c, linestyle = "--", alpha = 0.6 )
        plot_xy( run[ "estimate" ][ "x" ], run[ "estimate" ][ "y" ], "Trajectories", "x", "y", "m", "m",
                 legend_label = f"{label} estimate ({run[ 'estimate_topic' ]})", axes = ax, color = c, linestyle = "-.", alpha = 0.8 )
        plot_xy( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], "Trajectories", "x", "y", "m", "m",
                 legend_label = f"{label} ground truth", axes = ax, color = c, linewidth = 2.0 )
    figures[ "trajectory_xy" ] = figure

    figure, axes = get_plot_subplots( "Tracking (ground truth)", number_rows = 2, figure_size = ( 10.0, 7.0 ), share_x_axis = True )
    for k, run in enumerate( runs ):
        c, t = colours[ k % len( colours ) ], run[ "truth" ][ "t" ] - run[ "start" ]
        if "cross_track" in run[ "truth" ]:
            plot_time_series( t, run[ "truth" ][ "cross_track" ], "Cross-track error to the waypoint path", "time since start", "error", "s", "m",
                              legend_label = run[ "label" ], axes = axes[ 0, 0 ], color = c )
        plot_time_series( t, run[ "truth" ][ "drift" ], "Odometry drift |estimate - ground truth|", "time since start", "drift", "s", "m",
                          legend_label = run[ "label" ], axes = axes[ 1, 0 ], color = c )
    figures[ "tracking_error" ] = figure

    figure, axes = get_plot_subplots( "Velocity tracking (body frame)", number_rows = 2, figure_size = ( 10.0, 7.0 ), share_x_axis = True )
    for k, run in enumerate( runs ):
        c = colours[ k % len( colours ) ]
        t = run[ "truth" ][ "t" ] - run[ "start" ]
        for row, ( column, name, units ) in enumerate( ( ( "vx", "forward speed", "m/s" ), ( "wz", "yaw rate", "rad/s" ) ) ):
            plot_time_series( t, run[ "truth" ][ column ], name, "time since start", name, "s", units,
                              legend_label = f"{run[ 'label' ]} actual", axes = axes[ row, 0 ], color = c, alpha = 0.7 )
            if run[ "command" ] is not None:
                plot_time_series( run[ "command" ][ "t" ] - run[ "start" ], run[ "command" ][ column ], name, "time since start", name, "s", units,
                                  legend_label = f"{run[ 'label' ]} commanded", axes = axes[ row, 0 ], color = c, linestyle = "--" )
    figures[ "velocity_tracking" ] = figure

    figure, axes = get_plot_subplots( "Body attitude and height (ground truth)", number_rows = 3, figure_size = ( 10.0, 9.0 ), share_x_axis = True )
    for k, run in enumerate( runs ):
        c, t = colours[ k % len( colours ) ], run[ "truth" ][ "t" ] - run[ "start" ]
        plot_time_series( t, np.degrees( run[ "truth" ][ "roll" ] ), "roll", "time since start", "roll", "s", "deg",
                          legend_label = run[ "label" ], axes = axes[ 0, 0 ], color = c )
        plot_time_series( t, np.degrees( run[ "truth" ][ "pitch" ] ), "pitch", "time since start", "pitch", "s", "deg",
                          legend_label = run[ "label" ], axes = axes[ 1, 0 ], color = c )
        plot_time_series( t, run[ "truth" ][ "z" ], "base height (world z)", "time since start", "z", "s", "m",
                          legend_label = run[ "label" ], axes = axes[ 2, 0 ], color = c )
    figures[ "attitude_height" ] = figure
    return figures


def main() -> None:
    """Compare the runs given on the command line: write the metrics summary and one figure per plot."""


    parser = argparse.ArgumentParser( description = __doc__.split( "\n\n" )[ 1 ], formatter_class = argparse.RawDescriptionHelpFormatter )
    parser.add_argument( "bags", nargs = "+", help = "bag folders, or names in analysis/data/" )
    parser.add_argument( "--labels", nargs = "+", help = "one legend label per bag (default: the bag names)" )
    parser.add_argument( "--output-dir", type = pathlib.Path, help = "default: analysis/figures/<first bag name>" )
    parser.add_argument( "--show-commanded", action = "store_true",
                         help = "also draw /trajectory/commanded (cmd_vel integrated open loop: diverges with any speed or heading error)" )
    parser.add_argument( "--show", action = "store_true" )
    args = parser.parse_args()
    labels = args.labels or [ pathlib.Path( b ).name for b in args.bags ]
    if len( labels ) != len( args.bags ):
        raise SystemExit( "give one label per bag" )

    runs = [ get_run( bag, label ) for bag, label in zip( args.bags, labels ) ]
    output_dir = args.output_dir or ANALYSIS_ROOT / "figures" / runs[ 0 ][ "bag" ]
    output_dir.mkdir( parents = True, exist_ok = True )
    summary = pd.DataFrame( [ run[ "metrics" ] for run in runs ] )
    summary.to_csv( output_dir / "summary.csv", index = False )
    print( summary.to_string( index = False, float_format = lambda v : f"{v:.3f}" ) )
    for name, figure in plot_runs( runs, args.show_commanded ).items():
        figure.savefig( output_dir / f"{name}.png", dpi = 180 )
        print( f"wrote {output_dir / name}.png" )
    if args.show:
        plt.show()
    plt.close( "all" )


if __name__ == "__main__":
    main()
