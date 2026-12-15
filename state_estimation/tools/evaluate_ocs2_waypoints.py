#!/usr/bin/env python3
"""
Created on Tue Dec 01 18:10:20 2026

Score a waypoint run of the team's trajectory_follower (scripts/run_ocs2_experiment.sh waypoints).

Usage
-----
python3 tools/evaluate_ocs2_waypoints.py <bag_dir> <run_name> [out_dir] [--twist-frame base|world] [--tolerance 0.2]

The follower drives the controller's /odom to each waypoint of /path (odom
frame) and calls a waypoint reached within ``distance_tolerance`` (0.2 m in
go2.yaml). This tool replays that decision from the recorded /odom and asks
where the robot really was at each moment:

* the odom frame is tied to the world once, at the start of the "walk"
  segment, by translation and yaw (the robot's true pose and the estimate at
  that instant), so every later difference is estimator drift;
* each waypoint, mapped into the world, is compared with the true position
  when /odom first came within the tolerance of it (``err_m``), and the
  estimate with the truth at the same instant (``estimator_err_m``);
* the last row is the end of the run (start of "trot_stop").

Writes <out_dir>/<run_name>_ocs2_waypoints.csv and a PNG of both paths.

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
from nav_msgs.msg import Path  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from evaluate_run import get_odometry_trajectory  # noqa: E402
from state_estimation.bag_reader import get_segment_intervals, load_run_log  # noqa: E402
from state_estimation.evaluation import compute_euler_zyx, compute_trajectory_at  # noqa: E402
from state_estimation.waypoint_follower import compute_yaw_rotation  # noqa: E402

#: Waypoint tolerance, as trajectory_follower config/go2.yaml distance_tolerance, m.
DEFAULT_TOLERANCE = 0.2

#: Topic of the waypoint path recorded in the bag.
PATH_TOPIC        = "/path"

#: Odometry topic that the trajectory follower uses as feedback.
ODOM_TOPIC        = "/odom"

#: Columns of the per-waypoint CSV.
CSV_COLUMNS       = [ "run", "waypoint", "event", "wp_x", "wp_y", "time_s", "err_m", "estimator_err_m", "min_gt_height_m" ]


def load_path_waypoints( bag_path : str ) -> np.ndarray:
    """
    Load the waypoints of a run, odom frame: the last /path in the bag, else <bag>_logs/waypoints.txt.

    The harness publishes /path once, and the recorder can discover it too
    late to record it, so run_ocs2_experiment.sh also writes the waypoints,
    one "x,y" per line, to <bag>_logs/waypoints.txt.

    Parameters
    ----------
    bag_path : str
        rosbag2 directory of the run.

    Returns
    -------
    ndarray, shape (K, 2)
        Waypoints, odom frame, m.

    Raises
    ------
    RuntimeError
        If neither the bag nor the waypoint file has them.
    """


    # pseudo-code:
    # path = last /path message in the bag
    # if found: return its (x, y) ;  else: return the rows of <bag>_logs/waypoints.txt


    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag_path, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ PATH_TOPIC ] ) )
    path = None
    while reader.has_next():
        _, data, _ = reader.read_next()
        path       = deserialize_message( data, Path )
    if path is not None:
        return np.array( [ [ pose.pose.position.x, pose.pose.position.y ] for pose in path.poses ] )


    waypoint_file = bag_path.rstrip( "/" ) + "_logs/waypoints.txt"
    if not os.path.exists( waypoint_file ):
        raise RuntimeError( f"No {PATH_TOPIC} in {bag_path} and no {waypoint_file}" )


    return np.loadtxt( waypoint_file, delimiter = ",", ndmin = 2 )


def apply_world_from_odom_transform( xy           : np.ndarray,
                                     odom_origin  : np.ndarray,
                                     odom_yaw     : float,
                                     world_origin : np.ndarray,
                                     world_yaw    : float ) -> np.ndarray:
    """
    Apply the planar transform that ties the odom frame to the world at one instant.

    Parameters
    ----------
    xy : array_like, shape (2,) or (N, 2)
        Positions, odom frame, m.
    odom_origin, world_origin : array_like, shape (2,)
        p_o0 and p_w0: the estimate's and the truth's position at the tie instant, m.
    odom_yaw, world_yaw : float
        psi_o0 and psi_w0: their headings at that instant, rad.

    Returns
    -------
    ndarray, shape (N, 2)
        p_w = p_w0 + R( psi_w0 ) R( psi_o0 )^T ( p_o - p_o0 ), world frame, m.
    """


    # pseudo-code:
    # p_w = p_w0 + R( psi_w0 ) R( psi_o0 )^T ( p_o - p_o0 )      (row vectors: ( p_o - p_o0 ) R( psi_o0 ) R( psi_w0 )^T)


    return world_origin + ( np.atleast_2d( xy ) - odom_origin ) @ compute_yaw_rotation( odom_yaw ) @ compute_yaw_rotation( world_yaw ).T


def compute_reach_rows( estimate_times : np.ndarray, estimate_xy : np.ndarray, waypoints : np.ndarray, tolerance : float, end_time : float ) -> list[ dict ]:
    """
    Compute when the estimate reached each waypoint, as the follower decides it.

    Parameters
    ----------
    estimate_times : array_like, shape (N,)
        Estimate stamps from the start of the walk, s.
    estimate_xy : array_like, shape (N, 2)
        Estimated positions, odom frame, m.
    waypoints : array_like, shape (K, 2)
        Waypoints, odom frame, m.
    tolerance : float
        The follower's distance_tolerance, m.
    end_time : float
        Stamp of the end row (start of "trot_stop"), s.

    Returns
    -------
    list[ dict ]
        One row per waypoint up to the first one not reached ("reached" or
        "not_reached", with "time" and the waypoint index), then an "end" row.
    """


    # pseudo-code:
    # k0 = 0
    # for each waypoint w_k in order:  t_k = first time at or after k0 with | p - w_k | <= tolerance  (else not reached: stop)
    # append an "end" row at end_time for the last waypoint


    rows, start = [], 0
    for waypoint_index, waypoint in enumerate( waypoints ):
        inside     = np.nonzero( np.linalg.norm( estimate_xy[ start: ] - waypoint, axis = 1 ) <= tolerance )[ 0 ]
        is_reached = inside.size > 0
        index      = start + inside[ 0 ] if is_reached else len( estimate_times ) - 1
        rows.append( { "waypoint" : waypoint_index + 1, "index" : waypoint_index, "event" : "reached" if is_reached else "not_reached",
                       "time" : float( estimate_times[ index ] ) } )
        if not is_reached:
            break
        start = index


    rows.append( { "waypoint" : len( waypoints ), "index" : len( waypoints ) - 1, "event" : "end", "time" : end_time } )


    return rows


def save_waypoint_rows( path : str, rows : list[ dict ] ) -> None:
    """
    Save the per-waypoint rows as CSV.

    Parameters
    ----------
    path : str
        Output CSV path.
    rows : list[ dict ]
        Rows with every key in CSV_COLUMNS; floats are written with 4 decimals.
    """


    # pseudo-code:
    # header = CSV_COLUMNS ;  for each row: write row[ c ] for c in CSV_COLUMNS ( "%.4f" for floats )


    with open( path, "w", newline = "" ) as csv_file:
        writer = csv.DictWriter( csv_file, fieldnames = CSV_COLUMNS )
        writer.writeheader()
        writer.writerows( { column : ( f"{row[ column ]:.4f}" if isinstance( row[ column ], float ) else row[ column ] ) for column in CSV_COLUMNS }
                          for row in rows )


def visualize_waypoint_run( path : str, title : str, truth_xy : np.ndarray, estimate_world_xy : np.ndarray, waypoints_world : np.ndarray,
                            start_xy : np.ndarray ) -> None:
    """
    Plot the commanded waypoints, the true path and the estimate (feedback) in the world frame and save the figure.

    Parameters
    ----------
    path : str
        Output image path.
    title : str
        Figure title.
    truth_xy : array_like, shape (N, 2)
        True positions, world frame, m.
    estimate_world_xy : array_like, shape (M, 2)
        Estimated positions mapped into the world frame, m.
    waypoints_world : array_like, shape (K, 2)
        Waypoints mapped into the world frame, m.
    start_xy : array_like, shape (2,)
        True position at the walk start, world frame, m (the first point of the commanded polyline).
    """


    # pseudo-code:
    # plot [ start, w_1 ... w_K ] dashed, the true path and the estimate, equal axes ;  save and close


    figure, axis = plt.subplots( figsize = ( 6.5, 6.5 ) )
    axis.plot( *np.vstack( [ start_xy, waypoints_world ] ).T, "k--", lw = 1, label = "waypoints (odom frame tied at walk start)" )
    axis.plot( truth_xy[ :, 0 ], truth_xy[ :, 1 ], "k", lw = 1.5, label = "true path" )
    axis.plot( estimate_world_xy[ :, 0 ], estimate_world_xy[ :, 1 ], "C0", lw = 0.8, label = f"{ODOM_TOPIC} (feedback)" )
    axis.set( title = title, xlabel = "x, world (m)", ylabel = "y, world (m)" )
    axis.axis( "equal" )
    axis.legend( fontsize = 8 )
    figure.tight_layout()
    figure.savefig( path, dpi = 110 )
    plt.close( figure )


def run_ocs2_waypoint_evaluation( bag : str, name : str, out_dir : str, twist_frame : str, tolerance : float ) -> list[ dict ]:
    """
    Score one waypoint run: save the per-waypoint CSV and the figure, and return the rows.

    Parameters
    ----------
    bag : str
        rosbag2 directory (needs /odom, /ground_truth/odom and the driver segments).
    name, out_dir : str
        Output naming: <out_dir>/<name>_ocs2_waypoints.csv and .png.
    twist_frame : str
        Frame of the /odom twist ("base" or "world").
    tolerance : float
        The follower's distance_tolerance, m.

    Returns
    -------
    list[ dict ]
        The CSV rows (CSV_COLUMNS).
    """


    # pseudo-code:
    # t0 = start of "walk";  tie odom to world with the estimate and truth poses at t0
    # rows = compute_reach_rows( estimate after t0, waypoints, tolerance )
    # for each row:  err = | truth( t ) - world( w ) |,  estimator_err = | world( odom( t ) ) - truth( t ) |
    # save the CSV and the figure


    run       = load_run_log( bag, { "estimate" : ODOM_TOPIC } )
    truth     = get_odometry_trajectory( run.ground_truth )
    estimate  = get_odometry_trajectory( run.estimate, twist_frame )
    waypoints = load_path_waypoints( bag )
    segments  = { label : ( start, end ) for label, start, end in get_segment_intervals( run ) }
    t0        = segments[ "walk" ][ 0 ]
    t_end     = segments[ "trot_stop" ][ 0 ] if "trot_stop" in segments else float( estimate.times[ -1 ] )


    truth_start             = compute_trajectory_at( truth, np.array( [ t0 ] ) )
    estimate_start          = compute_trajectory_at( estimate, np.array( [ t0 ] ) )
    world_origin, world_yaw = truth_start.positions[ 0, :2 ], compute_euler_zyx( truth_start.rotations[ 0 ] )[ 2 ]
    odom_origin, odom_yaw   = estimate_start.positions[ 0, :2 ], compute_euler_zyx( estimate_start.rotations[ 0 ] )[ 2 ]
    waypoints_world         = apply_world_from_odom_transform( waypoints, odom_origin, odom_yaw, world_origin, world_yaw )


    mask = ( estimate.times >= t0 ) & ( estimate.times <= t_end )
    rows = compute_reach_rows( estimate.times[ mask ], estimate.positions[ mask, :2 ], waypoints, tolerance, t_end )
    for row in rows:
        true_xy           = compute_trajectory_at( truth, np.array( [ row[ "time" ] ] ) ).positions[ 0, :2 ]
        estimate_xy       = compute_trajectory_at( estimate, np.array( [ row[ "time" ] ] ) ).positions[ 0, :2 ]
        estimate_world_xy = apply_world_from_odom_transform( estimate_xy, odom_origin, odom_yaw, world_origin, world_yaw )[ 0 ]
        window            = ( truth.times >= t0 ) & ( truth.times <= row[ "time" ] )
        waypoint          = waypoints[ row[ "index" ] ]
        row.update( { "run" : name, "wp_x" : waypoint[ 0 ], "wp_y" : waypoint[ 1 ], "time_s" : row[ "time" ] - t0,
                      "err_m" : float( np.linalg.norm( true_xy - waypoints_world[ row[ "index" ] ] ) ),
                      "estimator_err_m" : float( np.linalg.norm( estimate_world_xy - true_xy ) ),
                      "min_gt_height_m" : float( np.min( truth.positions[ window, 2 ] ) ) if np.any( window ) else float( "nan" ) } )


    os.makedirs( out_dir, exist_ok = True )
    save_waypoint_rows( os.path.join( out_dir, f"{name}_ocs2_waypoints.csv" ), rows )
    truth_mask = ( truth.times >= t0 ) & ( truth.times <= t_end )
    visualize_waypoint_run( os.path.join( out_dir, f"{name}_ocs2_waypoints.png" ), f"{name}: trajectory_follower on {ODOM_TOPIC}",
                            truth.positions[ truth_mask, :2 ],
                            apply_world_from_odom_transform( estimate.positions[ mask, :2 ], odom_origin, odom_yaw, world_origin, world_yaw ),
                            waypoints_world, world_origin )


    return rows


def main() -> None:
    """Parse the command line, score the run and print one line per waypoint."""


    # pseudo-code:
    # arguments = bag_dir, run_name, [ out_dir ], --twist-frame, --tolerance
    # rows = run_ocs2_waypoint_evaluation( arguments ) ;  print each row


    parser = argparse.ArgumentParser( description = "Score a trajectory_follower waypoint run against ground truth." )
    parser.add_argument( "bag_dir" )
    parser.add_argument( "run_name" )
    parser.add_argument( "out_dir", nargs = "?", default = "results" )
    parser.add_argument( "--twist-frame", choices = ( "base", "world" ), default = "base" )
    parser.add_argument( "--tolerance", type = float, default = DEFAULT_TOLERANCE )
    arguments = parser.parse_args()


    rows = run_ocs2_waypoint_evaluation( arguments.bag_dir, arguments.run_name, arguments.out_dir, arguments.twist_frame, arguments.tolerance )
    for row in rows:

        print( f"waypoint {row['waypoint']} {row['event']:11s} t={row['time_s']:6.1f}s |e|={row['err_m']:.3f} m "
               f"estimator_err={row['estimator_err_m']:.3f} m min_z={row['min_gt_height_m']:.2f}" )


if __name__ == "__main__":
    main()
