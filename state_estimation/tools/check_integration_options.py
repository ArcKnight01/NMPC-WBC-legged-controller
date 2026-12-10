#!/usr/bin/env python3
"""
Created on Tue Dec 01 13:03:26 2026

Check a bag from scripts/test_integration_options.sh.

Usage: python3 tools/check_integration_options.py <bag_dir>

Reports:
* /tf: number of odom -> base transforms, and their largest difference from
  the odometry pose at the same stamp (should be 0);
* twist: RMSE of the published linear twist against the ground-truth velocity
  expressed in the world frame and in the base frame. With twist_frame=world
  the world comparison should be small; with base, the base comparison.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.bag_reader import load_run_log  # noqa: E402
from state_estimation.ekf_core import compute_rotation_from_quaternion  # noqa: E402


def get_tf_samples( bag_path : str, parent : str = "odom", child : str = "base" ) -> dict[ float, np.ndarray ]:
    """
    Return stamp -> translation (3,) for parent -> child transforms on /tf.

    Parameters
    ----------
    bag_path : str
        rosbag2 directory.
    parent : str
        Parent frame id of the transforms to keep.
    child : str
        Child frame id of the transforms to keep.

    Returns
    -------
    dict[ float, ndarray ]
        Header stamp (s, rounded to 1 us) -> translation ( x, y, z ) of the parent -> child transform, m.
    """


    # pseudo-code:
    # for each /tf message and each transform in it with frame_id == parent and child_frame_id == child:
    #     out[ round( sec + 1e-9 nanosec, 6 ) ] = ( t_x, t_y, t_z )


    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag_path, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ "/tf" ] ) )
    out = {}


    while reader.has_next():
        _, data, _ = reader.read_next()
        for tf in deserialize_message( data, TFMessage ).transforms:
            if tf.header.frame_id == parent and tf.child_frame_id == child:
                t = tf.transform.translation
                out[ round( tf.header.stamp.sec + 1e-9 * tf.header.stamp.nanosec, 6 ) ] = np.array( [ t.x, t.y, t.z ] )


    return out


def main( bag : str ) -> None:
    """
    Print the /tf consistency check and the twist RMSE in the world and base frames for one bag.

    Parameters
    ----------
    bag : str
        rosbag2 directory recorded by scripts/test_integration_options.sh.
    """


    # pseudo-code:
    # tf = odom -> base translations on /tf ;  max_k | tf( t_k ) - p_est,k |  over stamps present in both
    # t_fall = 1 s before the truth height first drops below 0.25 m after first being above it (inf if never)
    # walking = | v_gt,xy | > 0.05 m/s and t < t_fall
    # v_world,gt = R_gt v_body,gt ;  v_pub = published linear twist interpolated at the truth stamps
    # RMSE_frame = sqrt( mean | v_pub - v_frame,gt |^2 )  for frame in ( world, base )
    # yaw span = range of unwrapped atan2( R_10, R_00 ) while walking


    run     = load_run_log( bag )
    est, gt = run.estimate, run.ground_truth
    tf      = get_tf_samples( bag )
    diffs   = [ np.linalg.norm( tf[ round( t, 6 ) ] - p ) for t, p in zip( est.times, est.positions ) if round( t, 6 ) in tf ]

    print( f"odom->base transforms on /tf: {len( tf )}; matched to odometry stamps: {len( diffs )}; "
           f"max |tf - odom pose| = {max( diffs ) if diffs else float( 'nan' ):.2e} m" )


    # ground truth velocity in both frames, at the estimate stamps (walking part only)
    # walking samples before the robot first stumbles (truth height < 0.25 m), if it does
    low      = np.flatnonzero( gt.positions[ :, 2 ] < 0.25 )
    up       = gt.positions[ :, 2 ] > 0.25
    first_up = np.flatnonzero( up )[ 0 ] if np.any( up ) else 0
    fall     = low[ low > first_up ]
    t_fall   = gt.times[ fall[ 0 ] ] - 1.0 if len( fall ) else np.inf

    print( f"robot stumbled/fell at t = {t_fall + 1.0:.1f} s; using samples before {t_fall:.1f} s" if len( fall )
           else "robot stayed up" )


    walking    = ( np.linalg.norm( gt.linear_twist[ :, :2 ], axis = 1 ) > 0.05 ) & ( gt.times < t_fall )
    t_gt       = gt.times[ walking ]
    rot_gt     = np.array( [ compute_rotation_from_quaternion( q ) for q in gt.quaternions_wxyz[ walking ] ] )
    v_body_gt  = gt.linear_twist[ walking ]
    v_world_gt = np.einsum( "nij,nj->ni", rot_gt, v_body_gt )
    v_pub      = np.stack( [ np.interp( t_gt, est.times, est.linear_twist[ :, k ] ) for k in range( 3 ) ], 1 )
    for name, ref in ( ( "world", v_world_gt ), ( "base", v_body_gt ) ):
        rmse = np.sqrt( np.mean( np.sum( ( v_pub - ref ) ** 2, axis = 1 ) ) )

        print( f"published linear twist vs truth in {name:5s} frame: RMSE {rmse:.3f} m/s ({walking.sum()} samples)" )


    yaw_span = np.degrees( np.ptp( np.unwrap( np.arctan2( rot_gt[ :, 1, 0 ], rot_gt[ :, 0, 0 ] ) ) ) ) if len( rot_gt ) else 0.0

    print( f"truth heading range while walking: {yaw_span:.1f} deg (frames only differ when heading != 0)" )


if __name__ == "__main__":
    main( sys.argv[ 1 ] )
