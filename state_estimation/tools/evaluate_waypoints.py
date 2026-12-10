#!/usr/bin/env python3
"""
Created on Tue Dec 01 13:54:06 2026

Score a closed-loop waypoint run (scripts/run_waypoint_test.sh) against ground truth.

Usage: python3 tools/evaluate_waypoints.py <bag_dir> <run_name> [out_dir]

For each corner, at the moment the follower declared it reached and at the
end of the dwell, the true base position is expressed in the start frame and
compared with the commanded waypoint:
* |e|: distance from the waypoint;
* along: error along the side just walked (negative = stopped short);
* cross: error perpendicular to it.
Also reports the estimator's own position error at the corner (feedback vs
truth), which is what the follower cannot see.

Writes <out_dir>/<run_name>_waypoints.csv and <out_dir>/<run_name>_waypoints.png.

@author: Andrew Schwebel
"""

from __future__ import annotations

import csv
import json
import os
import sys

import matplotlib

matplotlib.use( "Agg" )
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from std_msgs.msg import String  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from evaluate_run import get_odometry_trajectory  # noqa: E402
from state_estimation.bag_reader import load_run_log  # noqa: E402
from state_estimation.evaluation import compute_euler_zyx, compute_trajectory_at  # noqa: E402
from state_estimation.waypoint_follower import compute_waypoint_errors, compute_yaw_rotation  # noqa: E402


def get_events( bag_path : str ) -> list[ dict ]:
    """
    Read the follower's JSON events from the bag.

    Parameters
    ----------
    bag_path : str
        rosbag2 directory.

    Returns
    -------
    list[ dict ]
        Decoded events from /waypoint_follower/events, in recording order.
    """


    # pseudo-code:
    # for each /waypoint_follower/events message:  events.append( json( message.data ) )


    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag_path, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ "/waypoint_follower/events" ] ) )
    events = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        events.append( json.loads( deserialize_message( data, String ).data ) )


    return events


def get_events_from_log( log_path : str ) -> list[ dict ]:
    """
    Fallback: parse the JSON events the follower also writes to its log.

    Parameters
    ----------
    log_path : str
        Path of the follower's log file.

    Returns
    -------
    list[ dict ]
        Decoded events, in log order.
    """


    # pseudo-code:
    # for each log line containing "[waypoint_follower]: {":  events.append( json( text after "[waypoint_follower]: " ) )


    events = []
    with open( log_path ) as f:
        for line in f:
            if "[waypoint_follower]: {" in line:
                events.append( json.loads( line.split( "[waypoint_follower]: ", 1 )[ 1 ] ) )


    return events


def run_waypoint_evaluation( bag : str, name : str, out_dir : str ) -> list[ dict ]:
    """
    Score a closed-loop waypoint run: write the per-corner CSV and the figure, and return the rows.

    Parameters
    ----------
    bag : str
        rosbag2 directory (needs /ground_truth/odom and /waypoint_follower/events, or the follower log beside it).
    name : str
        Run name, used in the rows and the output file names.
    out_dir : str
        Output directory: <out_dir>/<name>_waypoints.csv and <out_dir>/<name>_waypoints.png.

    Returns
    -------
    list[ dict ]
        One row per corner and event ("reached", "dwell_done", "timeout"): waypoint, time from the start, |e|,
        along and cross errors (m), the estimator's own error (m) and the lowest truth height so far (m).
    """


    # pseudo-code:
    # events = follower events from the bag (else from its log) ;  start = the "start" event at t0
    # p0, psi0 = true position and heading at t0 (the start frame)
    # for each waypoint w_k (side s = w_k - w_k-1, u = s / | s |, n = u rotated by +90 deg) and each event at it:
    #     e = R( psi0 )^T ( p_gt( t ) - p0 ) - w_k ;  along = e . u ,  cross = e . n
    #     belief = R( psi_fb0 )^T ( p_fb( t ) - p_fb0 ) ;  estimator error = | belief - ( e + w_k ) |
    # write the CSV ;  plot the commanded square, the true path, the estimate and the true stops in the start frame


    run      = load_run_log( bag )
    truth    = get_odometry_trajectory( run.ground_truth )
    events   = get_events( bag )
    log_path = bag.rstrip( "/" ) + "_logs/follower.log"
    if not any( e[ "event" ] == "start" for e in events ) and os.path.exists( log_path ):
        # the recorder can miss the first event if it discovers the publisher late
        events = get_events_from_log( log_path )

        print( f"note: events read from {log_path} (start event missing from the bag)" )

    start     = next( e for e in events if e[ "event" ] == "start" )
    waypoints = np.array( start[ "waypoints" ] )
    t0        = start[ "stamp" ]
    gt0       = compute_trajectory_at( truth, np.array( [ t0 ] ) )
    p0, yaw0  = gt0.positions[ 0, :2 ], compute_euler_zyx( gt0.rotations[ 0 ] )[ 2 ]


    rows     = []
    previous = np.zeros( 2 )
    for k, wp in enumerate( waypoints ):
        side      = wp - previous
        direction = side / max( np.linalg.norm( side ), 1e-9 )
        normal    = np.array( [ -direction[ 1 ], direction[ 0 ] ] )
        for kind in ( "reached", "dwell_done", "timeout" ):
            ev = next( ( e for e in events if e[ "event" ] == kind and e[ "index" ] == k ), None )
            if ev is None:
                continue
            gt  = compute_trajectory_at( truth, np.array( [ ev[ "stamp" ] ] ) )
            err = compute_waypoint_errors( gt.positions[ :, :2 ], p0, yaw0, wp[ None ] )[ 0 ]

            # feedback frame -> start frame for the estimator's belief
            fb0, fb_yaw0 = np.array( start[ "feedback_xy" ] ), start[ "feedback_yaw" ]
            belief       = ( np.array( ev[ "feedback_xy" ] ) - fb0 ) @ compute_yaw_rotation( fb_yaw0 )
            truth_rel    = err + wp
            rows.append( {
                "run" : name, "feedback" : start[ "feedback_topic" ], "corner" : k + 1, "event" : kind,
                "wp_x" : wp[ 0 ], "wp_y" : wp[ 1 ], "time_s" : ev[ "stamp" ] - t0,
                "err_m" : float( np.linalg.norm( err ) ), "along_m" : float( err @ direction ),
                "cross_m" : float( err @ normal ), "estimator_err_m" : float( np.linalg.norm( belief - truth_rel ) ),
                "min_gt_height_m" : float( np.min( truth.positions[ ( truth.times >= t0 ) & ( truth.times <= ev[ "stamp" ] ), 2 ] ) ),
            } )
        previous = wp


    os.makedirs( out_dir, exist_ok = True )
    with open( os.path.join( out_dir, f"{name}_waypoints.csv" ), "w", newline = "" ) as f:
        writer = csv.DictWriter( f, fieldnames = list( rows[ 0 ] ) )
        writer.writeheader()
        writer.writerows( { k : ( f"{v:.4f}" if isinstance( v, float ) else v ) for k, v in r.items() } for r in rows )


    # plot: true path and the estimate (feedback) in the start frame
    end     = max( e[ "stamp" ] for e in events )
    mask    = ( truth.times >= t0 ) & ( truth.times <= end )
    rel_gt  = ( truth.positions[ mask, :2 ] - p0 ) @ compute_yaw_rotation( yaw0 )
    fig, ax = plt.subplots( figsize = ( 6.5, 6.5 ) )
    ax.plot( *np.vstack( [ [ 0, 0 ], waypoints ] ).T, "k--", lw = 1, label = "commanded square" )
    ax.plot( rel_gt[ :, 0 ], rel_gt[ :, 1 ], "k", lw = 1.5, label = "true path" )
    if run.estimate is not None and "state_estimation" in start[ "feedback_topic" ]:
        est     = get_odometry_trajectory( run.estimate )
        em      = ( est.times >= t0 ) & ( est.times <= end )
        fb0     = np.array( start[ "feedback_xy" ] )
        rel_est = ( est.positions[ em, :2 ] - fb0 ) @ compute_yaw_rotation( start[ "feedback_yaw" ] )
        ax.plot( rel_est[ :, 0 ], rel_est[ :, 1 ], "C0", lw = 0.8, label = "EKF (feedback)" )


    stops = [ r for r in rows if r[ "event" ] == "dwell_done" ]
    for r in stops:
        ax.plot( r[ "wp_x" ], r[ "wp_y" ], "k+", ms = 10 )
    stop_xy   = np.array( [ [ r[ "wp_x" ], r[ "wp_y" ] ] for r in stops ] )
    true_stop = []
    for r in stops:
        ev = next( e for e in events if e[ "event" ] == "dwell_done" and e[ "index" ] == r[ "corner" ] - 1 )
        gt = compute_trajectory_at( truth, np.array( [ ev[ "stamp" ] ] ) )
        true_stop.append( ( gt.positions[ 0, :2 ] - p0 ) @ compute_yaw_rotation( yaw0 ) )
    if true_stop:
        ts = np.array( true_stop )
        ax.plot( ts[ :, 0 ], ts[ :, 1 ], "C3o", ms = 6, label = "true stop (end of dwell)" )
        for a, b in zip( stop_xy, ts ):
            ax.plot( [ a[ 0 ], b[ 0 ] ], [ a[ 1 ], b[ 1 ] ], "C3", lw = 1 )


    ax.set( title  = f"{name}: closed-loop 2 m square\nfeedback {start['feedback_topic']}",
            xlabel = "x, start frame (m)",
            ylabel = "y, start frame (m)" )
    ax.axis( "equal" )
    ax.legend( fontsize = 8 )
    fig.tight_layout()
    fig.savefig( os.path.join( out_dir, f"{name}_waypoints.png" ), dpi = 110 )
    plt.close( fig )


    return rows


if __name__ == "__main__":
    result = run_waypoint_evaluation( sys.argv[ 1 ], sys.argv[ 2 ], sys.argv[ 3 ] if len( sys.argv ) > 3 else "results" )
    for r in result:

        print( f"corner {r['corner']} {r['event']:10s} t={r['time_s']:6.1f}s |e|={r['err_m']:.3f} m "
               f"along={r['along_m']:+.3f} cross={r['cross_m']:+.3f} estimator_err={r['estimator_err_m']:.3f} "
               f"min_z={r['min_gt_height_m']:.2f}" )
