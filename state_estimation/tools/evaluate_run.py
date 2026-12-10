#!/usr/bin/env python3
"""
Created on Tue Dec 01 11:41:39 2026

Evaluate a recorded run: estimate vs ground truth, CSV metrics and a PNG.

Usage
-----
python3 tools/evaluate_run.py <bag_dir> <run_name> [out_dir] [--estimate-topic TOPIC] [--twist-frame base|world]

Writes <out_dir>/<run_name>_metrics.csv (one row) and <out_dir>/<run_name>.png.
The estimate is the live /state_estimation/odom recorded in the bag, or any
other nav_msgs/Odometry topic with ``--estimate-topic`` (for example /odom from
the OCS2 controller's own estimator). ``--twist-frame world`` reads the twist
as world-frame velocity (this node with ``twist_frame:=world``). For offline
replays see tools/replay_bag.py, which reuses run_evaluation().

@author: Andrew Schwebel
"""

from __future__ import annotations

import argparse
import csv
import os
import sys

import matplotlib

matplotlib.use( "Agg" )
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.bag_reader import OdometryLog, RunLog, get_segment_intervals, load_run_log  # noqa: E402
from state_estimation.evaluation import (  # noqa: E402
    build_trajectory,
    compute_error_series,
    compute_euler_zyx,
    compute_metrics,
    ErrorSeries,
    Trajectory,
    get_evaluation_window,
)

FALL_HEIGHT_M    = 0.2    # m: a run whose truth height drops below this is marked invalid (the robot fell)
STUMBLE_HEIGHT_M = 0.25   # m: the window ends before the first drop below this (nominal trotting height 0.32-0.36 m)
FALL_MARGIN_S    = 1.0    # s: how long before the stumble the window ends
MIN_WINDOW_S     = 1.0    # s: shortest window kept when a stumble comes early


def get_odometry_trajectory( odom : OdometryLog, twist_frame : str = "base" ) -> Trajectory:
    """
    Trajectory from a bag_reader.OdometryLog.

    Parameters
    ----------
    odom : bag_reader.OdometryLog
        Recorded odometry.
    twist_frame : str
        "base" (REP 105) or "world": the frame the recorded linear twist is in.

    Returns
    -------
    evaluation.Trajectory
        With base-frame velocity.
    """


    # pseudo-code:
    # trajectory = odometry with its twist as base-frame velocity
    # if the twist is world-frame:  v_base = R^T v_world  per sample


    trajectory = build_trajectory( odom.times, odom.positions, odom.quaternions_wxyz, odom.linear_twist )
    if twist_frame == "world":
        trajectory.velocity_body[ : ] = np.einsum( "nji,nj->ni", trajectory.rotations, odom.linear_twist )


    return trajectory


def get_run_window( run : RunLog, truth : Trajectory ) -> tuple[ float, float, float ]:
    """
    Get the evaluation window for a run: (t_start, t_end, fall_time or NaN).

    Parameters
    ----------
    run : bag_reader.RunLog
        Recorded run (its driver segments give the nominal window).
    truth : evaluation.Trajectory
        Ground truth, world frame (its height cuts the window short if the robot stumbles).

    Returns
    -------
    tuple[ float, float, float ]
        Window start and end, s (stamp time), and the fall time, s, or NaN if the robot stayed up.
    """


    # pseudo-code:
    # [ t_start, t_end ] = evaluation window of the driver segments
    # t_end, t_fall = get_fall_truncated_end( truth, t_start, t_end )


    t_start, t_end   = get_evaluation_window( get_segment_intervals( run ) )
    t_end, fall_time = get_fall_truncated_end( truth, t_start, t_end )


    return t_start, t_end, fall_time


def get_fall_truncated_end( truth : Trajectory, t_start : float, t_end : float ) -> tuple[ float, float ]:
    """
    End the window FALL_MARGIN_S before the truth height first drops below STUMBLE_HEIGHT_M.

    Parameters
    ----------
    truth : evaluation.Trajectory
        Ground truth, world frame.
    t_start : float
        Window start, s.
    t_end : float
        Nominal window end, s.

    Returns
    -------
    tuple[float, float]
        (window end, fall time or NaN if the robot stayed up).
    """


    # pseudo-code:
    # t_fall = first t in ( t_start, t_end ) with z_gt( t ) < STUMBLE_HEIGHT_M ;  if none: return t_end, NaN
    # t_end' = max( t_start + MIN_WINDOW_S, t_fall - FALL_MARGIN_S )


    mask = ( truth.times > t_start ) & ( truth.times < t_end ) & ( truth.positions[ :, 2 ] < STUMBLE_HEIGHT_M )
    if not np.any( mask ):
        return t_end, float( "nan" )
    fall_time = float( truth.times[ mask ][ 0 ] )


    return max( t_start + MIN_WINDOW_S, fall_time - FALL_MARGIN_S ), fall_time


def compute_total_yaw_change( traj : Trajectory ) -> float:
    """
    Net heading change of a trajectory over its span, deg (unwrapped).

    Parameters
    ----------
    traj : evaluation.Trajectory
        Trajectory with rotations R_k, shape (N, 3, 3).

    Returns
    -------
    float
        psi_N-1 - psi_0 with psi unwrapped, deg.
    """


    # pseudo-code:
    # psi_k = unwrap( yaw( R_k ) ) ;  return degrees( psi_N-1 - psi_0 )


    yaw = np.unwrap( [ compute_euler_zyx( r )[ 2 ] for r in traj.rotations ] )


    return float( np.degrees( yaw[ -1 ] - yaw[ 0 ] ) )


def write_metrics_csv( path : str, row : dict ) -> None:
    """
    Write one metrics row with a header.

    Parameters
    ----------
    path : str
        Output CSV path.
    row : dict
        Column name -> value; floats are written with 5 significant digits.
    """


    # pseudo-code:
    # header = keys of row ;  write the values ( "%.5g" for floats )


    with open( path, "w", newline = "" ) as f:
        writer = csv.DictWriter( f, fieldnames = list( row ) )
        writer.writeheader()
        writer.writerow( { k : ( f"{v:.5g}" if isinstance( v, float ) else v ) for k, v in row.items() } )


def run_plot( errors : ErrorSeries, metrics : dict, title : str, path : str ) -> None:
    """
    Four-panel figure: path, position error, velocity, attitude error.

    Parameters
    ----------
    errors : evaluation.ErrorSeries
        Truth and aligned estimate over the window.
    metrics : dict
        Metrics from evaluation.compute_metrics (used in the titles).
    title : str
        First line of the figure title.
    path : str
        Output image path.
    """


    # pseudo-code:
    # top-left: top-down path ( x, y ) of truth and estimate
    # top-right: | e_xy |( t ) and e_z( t )
    # bottom-left: v_x, v_y in the base frame, truth and estimate
    # bottom-right: roll, pitch and yaw errors, deg
    # title with the distance, final xy and yaw errors ;  save and close


    gt, est, t = errors.truth, errors.estimate, errors.times
    fig, axes  = plt.subplots( 2, 2, figsize = ( 12, 8 ) )
    ax         = axes[ 0, 0 ]
    ax.plot( gt.positions[ :, 0 ], gt.positions[ :, 1 ], "k", lw = 2, label = "ground truth" )
    ax.plot( est.positions[ :, 0 ], est.positions[ :, 1 ], "C0", lw = 1, label = "EKF" )
    ax.plot( gt.positions[ 0, 0 ], gt.positions[ 0, 1 ], "ko", ms = 5 )
    ax.set( title = "Top-down path (aligned at window start)", xlabel = "x (m)", ylabel = "y (m)" )
    ax.axis( "equal" )
    ax.legend()


    ax = axes[ 0, 1 ]
    ax.plot( t, np.linalg.norm( errors.position_error[ :, :2 ], axis = 1 ), label = "horizontal |e_xy|" )
    ax.plot( t, errors.position_error[ :, 2 ], label = "vertical e_z" )
    ax.set( title = "Position error", xlabel = "time in window (s)", ylabel = "m" )
    ax.legend()


    ax = axes[ 1, 0 ]
    ax.plot( t, gt.velocity_body[ :, 0 ], "k", lw = 1.5, label = "truth vx (base)" )
    ax.plot( t, est.velocity_body[ :, 0 ], "C0", lw = 0.8, label = "EKF vx" )
    ax.plot( t, gt.velocity_body[ :, 1 ], "0.5", lw = 1.5, label = "truth vy" )
    ax.plot( t, est.velocity_body[ :, 1 ], "C1", lw = 0.8, label = "EKF vy" )
    ax.set( title  = f"Base-frame velocity (RMSE {metrics['vel_rmse_mps']:.3f} m/s)",
            xlabel = "time in window (s)",
            ylabel = "m/s" )
    ax.legend( ncol = 2, fontsize = 8 )


    ax = axes[ 1, 1 ]
    for k, name in enumerate( ( "roll", "pitch", "yaw" ) ):
        ax.plot( t, np.degrees( errors.euler_error[ :, k ] ), label = name )
    ax.set( title = "Orientation error (est - truth)", xlabel = "time in window (s)", ylabel = "deg" )
    ax.legend()


    fig.suptitle(
        f"{title}\ndistance walked: truth {metrics['dist_gt_m']:.2f} m, EKF {metrics['dist_est_m']:.2f} m "
        f"({metrics['dist_error_pct']:+.1f} %), final xy error {metrics['final_xy_err_m']:.3f} m, "
        f"yaw error {metrics['yaw_final_deg']:+.1f}°"
    )
    fig.tight_layout()
    fig.savefig( path, dpi = 110 )
    plt.close( fig )


def run_evaluation( run : RunLog, estimate_traj : Trajectory, run_name : str, out_dir : str, title : str, extra : dict | None = None ) -> dict:
    """
    Compute, save and return metrics for one estimate of one run.

    Parameters
    ----------
    run : bag_reader.RunLog
        Recorded run (needs ground truth and driver segments).
    estimate_traj : evaluation.Trajectory
        Estimate to score (live or replayed).
    run_name, out_dir, title : str
        Output naming.
    extra : dict, optional
        Additional columns placed first in the CSV row.

    Returns
    -------
    dict
        The CSV row.

    Raises
    ------
    RuntimeError
        If the bag has no /ground_truth/odom.
    """


    # pseudo-code:
    # truth = ground-truth trajectory ;  [ t_start, t_end ], t_fall = get_run_window( run, truth )
    # metrics = compute_metrics( compute_error_series( estimate, truth, t_start, t_end ) )
    # metrics += truth yaw turned, valid = ( min z_gt > FALL_HEIGHT_M )
    # row = run name, extra, window, metrics ;  save the CSV and the figure


    if run.ground_truth is None:
        raise RuntimeError( "Bag has no /ground_truth/odom" )
    truth                     = get_odometry_trajectory( run.ground_truth )
    t_start, t_end, fall_time = get_run_window( run, truth )
    errors                    = compute_error_series( estimate_traj, truth, t_start, t_end )
    metrics                   = compute_metrics( errors )


    metrics[ "gt_yaw_turned_deg" ] = compute_total_yaw_change( errors.truth )
    metrics[ "valid" ]             = bool( metrics[ "min_gt_height_m" ] > FALL_HEIGHT_M )
    row                            = { "run" : run_name, **( extra or {} ), "t_start" : t_start, "t_end" : t_end,
                                       "fall_time" : fall_time, **metrics }


    os.makedirs( out_dir, exist_ok = True )
    write_metrics_csv( os.path.join( out_dir, f"{run_name}_metrics.csv" ), row )
    run_plot( errors, metrics, title, os.path.join( out_dir, f"{run_name}.png" ) )


    return row


def get_arguments() -> argparse.Namespace:
    """
    Parse the command line.

    Returns
    -------
    argparse.Namespace
        bag_dir, run_name, out_dir, estimate_topic and twist_frame.
    """


    # pseudo-code:
    # positional: bag_dir, run_name, [ out_dir = results ] ;  options: --estimate-topic, --twist-frame


    parser = argparse.ArgumentParser( description = "Score a recorded odometry estimate against Gazebo ground truth." )
    parser.add_argument( "bag_dir" )
    parser.add_argument( "run_name" )
    parser.add_argument( "out_dir", nargs = "?", default = "results" )
    parser.add_argument( "--estimate-topic", default = "/state_estimation/odom", help = "nav_msgs/Odometry topic to score" )
    parser.add_argument( "--twist-frame", choices = ( "base", "world" ), default = "base", help = "frame of the estimate's linear twist" )


    return parser.parse_args()


def main() -> None:
    """Score the bag's estimate topic and print the metrics."""


    # pseudo-code:
    # run = load_run_log( bag, estimate = --estimate-topic ) ;  exit if the topic is absent
    # row = run_evaluation( run, estimate trajectory in --twist-frame ) ;  print every key: value


    arguments = get_arguments()
    run_log   = load_run_log( arguments.bag_dir, { "estimate" : arguments.estimate_topic } )
    if run_log.estimate is None:
        sys.exit( f"No {arguments.estimate_topic} messages in {arguments.bag_dir}" )


    result = run_evaluation( run_log, get_odometry_trajectory( run_log.estimate, arguments.twist_frame ), arguments.run_name,
                             arguments.out_dir, f"{arguments.run_name}: {arguments.estimate_topic} vs Gazebo ground truth",
                             { "estimate" : arguments.estimate_topic, "twist_frame" : arguments.twist_frame } )
    for key, value in result.items():

        print( f"{key}: {value}" )


if __name__ == "__main__":
    main()
