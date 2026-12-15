#!/usr/bin/env python3
"""
Created on Tue Dec 01 23:10:00 2026

Score a shadow-mode run: the controller's own estimate and this EKF against ground truth, on the same run.

Usage
-----
python3 tools/evaluate_shadow_run.py <bag_dir> <run_name> [out_dir] [--tolerance 0.2]
                                     [--replay-config config/core/core_param.yaml config/design_config.yaml --set key=value ... --replay-label replay]

In shadow mode (``ESTIMATOR=shadow scripts/run_ocs2_experiment.sh``) the
controller drives with its built-in estimator, which publishes /odom (twist in
the base frame), and this EKF runs alongside on /state_estimation/odom (twist
in the base frame, no TF). Both are scored over the same window and with the
same alignment as tools/evaluate_run.py (once, at the window start, by
translation and yaw). ``--replay-config`` adds a third estimate: this EKF
replayed offline over the recorded sensors with that config.

For waypoint runs, each corner's row says where the robot really was when the
follower (on the built-in /odom) declared the corner reached, as
tools/evaluate_ocs2_waypoints.py does, and how far each estimate was from the
truth at that instant (odom tied to the world at the start of "walk").

Writes <out_dir>/<run_name>_shadow_metrics.csv (one row per estimate),
<out_dir>/<run_name>_shadow_corners.csv (waypoint runs) and
<out_dir>/<run_name>_shadow.png (paths, distance error over time, position
and attitude errors).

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
import rosbag2_py  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from evaluate_ocs2_waypoints import apply_world_from_odom_transform, compute_reach_rows, load_path_waypoints  # noqa: E402
from evaluate_run import FALL_HEIGHT_M, compute_total_yaw_change, get_odometry_trajectory, get_run_window  # noqa: E402
from replay_bag import DEFAULT_URDF, get_node_parameters, get_noise, get_replay_options  # noqa: E402
from state_estimation.bag_reader import RunLog, get_segment_intervals, load_odometry_log, load_run_log  # noqa: E402
from state_estimation.evaluation import (  # noqa: E402
    MIN_DISTANCE,
    PATH_SAMPLE_PERIOD,
    ErrorSeries,
    Trajectory,
    compute_error_series,
    compute_euler_zyx,
    compute_metrics,
    compute_trajectory_at,
)
from state_estimation.replay import build_replay_inputs, run_replay  # noqa: E402
from state_estimation.robot_model.urdf_model import load_leg_kinematics_model  # noqa: E402

#: Topic of the controller's built-in estimate.
BUILTIN_TOPIC     = "/odom"

#: Topic of the driver's active segment name.
SEGMENT_TOPIC     = "/drive_robot/segment"

#: Topic of the velocity commands.
COMMAND_TOPIC     = "/cmd_vel"

#: Topic of this EKF running live as a shadow.
SHADOW_TOPIC      = "/state_estimation/odom"

#: Waypoint tolerance, as trajectory_follower config/go2.yaml distance_tolerance, m.
DEFAULT_TOLERANCE = 0.2

#: Columns of the per-estimator metrics CSV.
METRIC_COLUMNS    = [ "run", "scenario", "estimator", "t_start", "t_end", "fall_time", "valid", "duration_s", "dist_gt_m", "dist_est_m",
                      "dist_error_pct", "proj_speed_error_pct", "final_pos_err_m", "final_xy_err_m", "final_z_err_m", "rms_xy_err_m",
                      "max_xy_err_m", "vel_rmse_mps", "vel_rmse_x_mps", "vel_rmse_y_mps", "vel_rmse_z_mps", "roll_rms_deg",
                      "pitch_rms_deg", "roll_max_deg", "pitch_max_deg", "yaw_final_deg", "yaw_rms_deg", "yaw_max_deg",
                      "gt_yaw_turned_deg", "min_gt_height_m", "samples_per_s" ]

#: Estimator label -> (matplotlib colour, legend text).
STYLE             = { "builtin" : ( "C3", "built-in (linear_kalman, /odom)" ), "mine" : ( "C0", "this EKF (/state_estimation/odom)" ),
                      "replay" : ( "C2", "this EKF, offline replay" ) }


def compute_cumulative_path_length( times : np.ndarray, positions : np.ndarray, period : float = PATH_SAMPLE_PERIOD ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the horizontal path length walked up to each point of a regular time grid.

    Parameters
    ----------
    times : array_like, shape (N,)
        Stamps, s.
    positions : array_like, shape (N, 3)
        Positions, m.
    period : float
        Grid spacing, s (the same sampling as evaluation.compute_path_length).

    Returns
    -------
    tuple[ ndarray, ndarray ]
        Grid times t_k = t_0 + k * period, s, and L( t_k ) = sum_{j<k} | p_xy( t_j+1 ) - p_xy( t_j ) |, m.
    """


    # pseudo-code:
    # grid = t_0, t_0 + h, ... ;  L_0 = 0 ;  L_k = L_k-1 + | p_xy( t_k ) - p_xy( t_k-1 ) |


    grid = np.arange( times[ 0 ], times[ -1 ] + 1e-9, period )
    xy   = np.stack( [ np.interp( grid, times, positions[ :, k ] ) for k in range( 2 ) ], 1 )


    return grid, np.concatenate( [ [ 0.0 ], np.cumsum( np.linalg.norm( np.diff( xy, axis = 0 ), axis = 1 ) ) ] )


def compute_distance_error_series( errors : ErrorSeries ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the distance error over time, ( L_est( t ) - L_gt( t ) ) / L_gt( t ) * 100, %.

    Parameters
    ----------
    errors : evaluation.ErrorSeries
        Truth and aligned estimate over the window.

    Returns
    -------
    tuple[ ndarray, ndarray ]
        Times from the window start, s, and the error, % (NaN while the truth has walked less than MIN_DISTANCE).
    """


    # pseudo-code:
    # L_gt( t ), L_est( t ) on the same grid ;  e( t ) = ( L_est - L_gt ) / L_gt  where L_gt > MIN_DISTANCE


    grid, truth_length = compute_cumulative_path_length( errors.times, errors.truth.positions )
    _, estimate_length = compute_cumulative_path_length( errors.times, errors.estimate.positions )
    with np.errstate( divide = "ignore", invalid = "ignore" ):
        percent = np.where( truth_length > MIN_DISTANCE, ( estimate_length - truth_length ) / truth_length * 100.0, np.nan )


    return grid, percent


def build_metrics_row( run_name : str, scenario : str, label : str, estimate : Trajectory, truth : Trajectory, window : tuple ) -> tuple[ dict, ErrorSeries ]:
    """
    Score one estimate over the run window; return the metrics row and the error series.

    Parameters
    ----------
    run_name, scenario, label : str
        Row identification.
    estimate, truth : evaluation.Trajectory
        Estimate (odom frame) and ground truth (world frame).
    window : tuple[ float, float, float ]
        (t_start, t_end, fall_time) from evaluate_run.get_run_window.

    Returns
    -------
    tuple[ dict, ErrorSeries ]
        The row (METRIC_COLUMNS) and the errors it was computed from.
    """


    # pseudo-code:
    # errors = compute_error_series( estimate, truth, window ) ;  row = compute_metrics( errors ) + run fields


    t_start, t_end, fall_time = window
    errors                    = compute_error_series( estimate, truth, t_start, t_end )
    metrics                   = compute_metrics( errors )
    in_window                 = ( estimate.times >= t_start ) & ( estimate.times <= t_end )
    row                       = { "run" : run_name, "scenario" : scenario, "estimator" : label, "t_start" : t_start, "t_end" : t_end,
                                  "fall_time" : fall_time, "valid" : bool( metrics[ "min_gt_height_m" ] > FALL_HEIGHT_M ), **metrics,
                                  "gt_yaw_turned_deg" : compute_total_yaw_change( errors.truth ),
                                  "samples_per_s" : float( np.sum( in_window ) / max( t_end - t_start, 1e-9 ) ) }


    return { column : row[ column ] for column in METRIC_COLUMNS }, errors


def load_first_command_time( bag : str, run : RunLog ) -> float:
    """
    Load the stamp-time of the first /cmd_vel after "trot_in_place": the start of the walk when the "walk" segment was not recorded.

    The follower starts commanding as soon as it receives /path, which the harness publishes right after "walk".

    Parameters
    ----------
    bag : str
        rosbag2 directory.
    run : bag_reader.RunLog
        Recorded run (its segment times give the receive-to-stamp offset).

    Returns
    -------
    float
        Stamp time, s.
    """


    # pseudo-code:
    # offset = stamp time - receive time of the first recorded segment ;  t0 = first /cmd_vel receive after trot_in_place + offset


    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ SEGMENT_TOPIC, COMMAND_TOPIC ] ) )
    first_segment, first_command = None, None
    while reader.has_next() and first_command is None:
        topic, _, receive_ns = reader.read_next()
        if topic == SEGMENT_TOPIC and first_segment is None:
            first_segment = receive_ns * 1e-9
        elif topic == COMMAND_TOPIC and first_segment is not None:
            first_command = receive_ns * 1e-9


    return first_command + ( run.segments[ 0 ][ 0 ] - first_segment )


def build_corner_rows( run_name : str, run : RunLog, truth : Trajectory, estimates : dict, bag : str, tolerance : float ) -> list[ dict ]:
    """
    Score the waypoint corners: true distance when the follower reached each, and every estimate's error there.

    Parameters
    ----------
    run_name : str
        Row identification.
    run : bag_reader.RunLog
        Recorded run (segments).
    truth : evaluation.Trajectory
        Ground truth, world frame.
    estimates : dict[ str, evaluation.Trajectory ]
        "builtin" (the follower's feedback) and the other estimates, odom frame.
    bag : str
        rosbag2 directory (the waypoints).
    tolerance : float
        The follower's distance_tolerance, m.

    Returns
    -------
    list[ dict ]
        One row per waypoint (and the end of the run): event, time from the walk start, true distance to the
        corner (``corner_dist_m``) and ``<estimator>_err_m`` for every estimate.
    """


    # pseudo-code:
    # t0 = start of "walk" ;  for each estimate: tie its odom frame to the world at t0
    # rows = compute_reach_rows( builtin after t0 )  (the follower's decision)
    # per row: corner_dist = | truth( t ) - world( w ) | ;  err_e = | world_e( est_e( t ) ) - truth( t ) |


    segments                = { label : ( start, end ) for label, start, end in get_segment_intervals( run ) }
    t0                      = segments[ "walk" ][ 0 ] if "walk" in segments else load_first_command_time( bag, run )
    t_end                   = segments[ "trot_stop" ][ 0 ] if "trot_stop" in segments else float( truth.times[ -1 ] )
    truth_start             = compute_trajectory_at( truth, np.array( [ t0 ] ) )
    world_origin, world_yaw = truth_start.positions[ 0, :2 ], compute_euler_zyx( truth_start.rotations[ 0 ] )[ 2 ]
    ties                    = {}
    for label, estimate in estimates.items():
        start          = compute_trajectory_at( estimate, np.array( [ t0 ] ) )
        ties[ label ]  = ( start.positions[ 0, :2 ], compute_euler_zyx( start.rotations[ 0 ] )[ 2 ] )


    waypoints       = load_path_waypoints( bag )
    builtin         = estimates[ "builtin" ]
    waypoints_world = apply_world_from_odom_transform( waypoints, *ties[ "builtin" ], world_origin, world_yaw )
    mask            = ( builtin.times >= t0 ) & ( builtin.times <= t_end )
    rows            = compute_reach_rows( builtin.times[ mask ], builtin.positions[ mask, :2 ], waypoints, tolerance, t_end )
    out             = []
    for row in rows:
        true_xy = compute_trajectory_at( truth, np.array( [ row[ "time" ] ] ) ).positions[ 0, :2 ]
        entry   = { "run" : run_name, "waypoint" : row[ "waypoint" ], "event" : row[ "event" ], "wp_x" : waypoints[ row[ "index" ], 0 ],
                    "wp_y" : waypoints[ row[ "index" ], 1 ], "time_s" : row[ "time" ] - t0,
                    "corner_dist_m" : float( np.linalg.norm( true_xy - waypoints_world[ row[ "index" ] ] ) ) }
        for label, estimate in estimates.items():
            estimate_xy                = compute_trajectory_at( estimate, np.array( [ row[ "time" ] ] ) ).positions[ 0, :2 ]
            estimate_world_xy          = apply_world_from_odom_transform( estimate_xy, *ties[ label ], world_origin, world_yaw )[ 0 ]
            entry[ f"{label}_err_m" ]  = float( np.linalg.norm( estimate_world_xy - true_xy ) )
        out.append( entry )


    return out


def save_rows( path : str, rows : list[ dict ] ) -> None:
    """
    Save rows (same keys) as CSV, floats with 5 significant digits.

    Parameters
    ----------
    path : str
        Output CSV path.
    rows : list[ dict ]
        Rows that share the keys of the first one, which give the header.
    """


    # pseudo-code:
    # header = keys of rows[ 0 ] ;  for each row: write its values ( "%.5g" for floats )


    with open( path, "w", newline = "" ) as csv_file:
        writer = csv.DictWriter( csv_file, fieldnames = list( rows[ 0 ] ) )
        writer.writeheader()
        writer.writerows( { key : ( f"{value:.5g}" if isinstance( value, float ) else value ) for key, value in row.items() } for row in rows )


def visualize_shadow_run( path : str, title : str, errors_by_label : dict ) -> None:
    """
    Four panels: top-down paths, distance error over time, horizontal position error, attitude error; save the figure.

    Parameters
    ----------
    path : str
        Output image path.
    title : str
        Figure title.
    errors_by_label : dict[ str, evaluation.ErrorSeries ]
        Estimator label (a key of STYLE) -> its errors over the run window; all share the same truth.
    """


    # pseudo-code:
    # top-left: top-down path of the truth and of every estimate
    # top-right: distance error %( t ) of every estimate (compute_distance_error_series)
    # bottom-left: | e_xy |( t ) ;  bottom-right: roll, pitch, yaw errors, deg ;  save and close


    figure, axes = plt.subplots( 2, 2, figsize = ( 13, 9 ) )
    first        = next( iter( errors_by_label.values() ) )
    axis         = axes[ 0, 0 ]
    axis.plot( first.truth.positions[ :, 0 ], first.truth.positions[ :, 1 ], "k", lw = 2, label = "ground truth" )
    for label, errors in errors_by_label.items():
        axis.plot( errors.estimate.positions[ :, 0 ], errors.estimate.positions[ :, 1 ], STYLE[ label ][ 0 ], lw = 1, label = STYLE[ label ][ 1 ] )
    axis.plot( first.truth.positions[ 0, 0 ], first.truth.positions[ 0, 1 ], "ko", ms = 5 )
    axis.set( title = "Top-down path (aligned at window start)", xlabel = "x (m)", ylabel = "y (m)" )
    axis.axis( "equal" )
    axis.legend( fontsize = 8 )

    axis = axes[ 0, 1 ]
    for label, errors in errors_by_label.items():
        grid, percent = compute_distance_error_series( errors )
        axis.plot( grid - grid[ 0 ], percent, STYLE[ label ][ 0 ], label = STYLE[ label ][ 1 ] )
    axis.axhline( 0.0, color = "k", lw = 0.5 )
    axis.set( title = "Distance error over time, (L_est - L_gt) / L_gt", xlabel = "time in window (s)", ylabel = "%" )
    axis.legend( fontsize = 8 )

    axis = axes[ 1, 0 ]
    for label, errors in errors_by_label.items():
        axis.plot( errors.times, np.linalg.norm( errors.position_error[ :, :2 ], axis = 1 ), STYLE[ label ][ 0 ], label = STYLE[ label ][ 1 ] )
    axis.set( title = "Horizontal position error |e_xy|", xlabel = "time in window (s)", ylabel = "m" )
    axis.legend( fontsize = 8 )

    axis = axes[ 1, 1 ]
    for label, errors in errors_by_label.items():
        for k, ( name, style ) in enumerate( ( ( "roll", ":" ), ( "pitch", "--" ), ( "yaw", "-" ) ) ):
            axis.plot( errors.times, np.degrees( errors.euler_error[ :, k ] ), STYLE[ label ][ 0 ], ls = style, lw = 0.9, label = f"{label} {name}" )
    axis.set( title = "Orientation error (estimate - truth)", xlabel = "time in window (s)", ylabel = "deg" )
    axis.legend( fontsize = 7, ncol = 2 )

    figure.suptitle( title )
    figure.tight_layout()
    figure.savefig( path, dpi = 110 )
    plt.close( figure )


def run_shadow_evaluation( bag : str, name : str, out_dir : str, tolerance : float, replay_estimate : Trajectory | None = None ) -> tuple[ list, list ]:
    """
    Score a shadow-mode run; save the metrics CSV, the corner CSV (waypoint runs) and the figure.

    Parameters
    ----------
    bag : str
        rosbag2 directory (/odom, /state_estimation/odom, /ground_truth/odom and the driver segments).
    name, out_dir : str
        Output naming.
    tolerance : float
        The follower's distance_tolerance, m.
    replay_estimate : evaluation.Trajectory, optional
        A third estimate (offline replay over the same bag).

    Returns
    -------
    tuple[ list[ dict ], list[ dict ] ]
        Metrics rows (one per estimate) and corner rows (empty unless the run had waypoints).
    """


    # pseudo-code:
    # truth, builtin (/odom), mine (/state_estimation/odom), [replay]
    # window = evaluate_run.get_run_window ;  one metrics row per estimate
    # waypoint runs: build_corner_rows ;  save CSVs and the figure


    run        = load_run_log( bag, { "estimate" : BUILTIN_TOPIC } )
    truth      = get_odometry_trajectory( run.ground_truth )
    shadow     = load_odometry_log( bag, SHADOW_TOPIC )   # None for runs recorded without the live shadow node
    estimates  = { "builtin" : get_odometry_trajectory( run.estimate, "base" ) }
    if shadow is not None:
        estimates[ "mine" ] = get_odometry_trajectory( shadow, "base" )
    if replay_estimate is not None:
        estimates[ "replay" ] = replay_estimate
    segments   = [ label for label, _, _ in get_segment_intervals( run ) ]
    scenario   = "stand" if "stand" in segments else ( "waypoints" if os.path.exists( bag.rstrip( "/" ) + "_logs/waypoints.txt" ) else "straight" )
    window     = get_run_window( run, truth )


    metric_rows, errors_by_label = [], {}
    for label, estimate in estimates.items():
        row, errors                = build_metrics_row( name, scenario, label, estimate, truth, window )
        metric_rows.append( row )
        errors_by_label[ label ]   = errors
    corner_rows = build_corner_rows( name, run, truth, estimates, bag, tolerance ) if scenario == "waypoints" else []


    os.makedirs( out_dir, exist_ok = True )
    save_rows( os.path.join( out_dir, f"{name}_shadow_metrics.csv" ), metric_rows )
    if corner_rows:
        save_rows( os.path.join( out_dir, f"{name}_shadow_corners.csv" ), corner_rows )
    visualize_shadow_run( os.path.join( out_dir, f"{name}_shadow.png" ), f"{name}: built-in estimator in control, this EKF in shadow mode",
                          errors_by_label )


    return metric_rows, corner_rows


def main() -> None:
    """Parse the command line, score the run and print the metrics."""


    # pseudo-code:
    # arguments = bag_dir, run_name, [ out_dir ], --tolerance, [ --replay-config, --set ]
    # if --replay-config:  replay_estimate = run_replay( bag inputs, noise and options from that config with --set )
    # metric_rows, corner_rows = run_shadow_evaluation( ... ) ;  print one line per estimate and per corner


    parser = argparse.ArgumentParser( description = "Score a shadow-mode run (built-in /odom and /state_estimation/odom) against ground truth." )
    parser.add_argument( "bag_dir" )
    parser.add_argument( "run_name" )
    parser.add_argument( "out_dir", nargs = "?", default = "results/level2" )
    parser.add_argument( "--tolerance", type = float, default = DEFAULT_TOLERANCE )
    parser.add_argument( "--replay-config", nargs = "+", default = None, help = "also replay this EKF offline with this node config (core_param.yaml, then design_config.yaml)" )
    parser.add_argument( "--set", nargs = "*", default = [], help = "key=value overrides for the replay config" )
    arguments = parser.parse_args()


    replay_estimate = None
    if arguments.replay_config:
        params          = get_node_parameters( arguments.replay_config, arguments.set )
        replay_estimate = run_replay( build_replay_inputs( load_run_log( arguments.bag_dir ), load_leg_kinematics_model( DEFAULT_URDF ) ),
                                      get_noise( params ), **get_replay_options( params ) )


    metric_rows, corner_rows = run_shadow_evaluation( arguments.bag_dir, arguments.run_name, arguments.out_dir, arguments.tolerance, replay_estimate )
    for row in metric_rows:

        print( f"{row['estimator']:8s} dist {row['dist_error_pct']:+6.1f} %  final xy {row['final_xy_err_m']:.3f} m  vel RMSE {row['vel_rmse_mps']:.3f} m/s  "
               f"roll/pitch RMS {row['roll_rms_deg']:.2f}/{row['pitch_rms_deg']:.2f} deg  yaw final {row['yaw_final_deg']:+.1f} deg  "
               f"rate {row['samples_per_s']:.0f}/s  valid {row['valid']}" )
    for row in corner_rows:

        print( f"corner {row['waypoint']} {row['event']:11s} t={row['time_s']:6.1f}s corner dist {row['corner_dist_m']:.3f} m  "
               f"{'  '.join( f'{key} {value:.3f}' for key, value in row.items() if key.endswith( '_err_m' ) )}" )


if __name__ == "__main__":
    main()
