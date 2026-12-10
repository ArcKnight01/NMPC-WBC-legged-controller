#!/usr/bin/env python3
"""
Created on Tue Dec 01 11:41:39 2026

Tests for the evaluation core (no ROS needed).

Run with ``pytest`` or directly with ``python3 test/test_evaluation.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.evaluation import (  # noqa: E402
    Trajectory,
    compute_error_series,
    compute_metrics,
    compute_path_length,
    get_evaluation_window,
)
from state_estimation.synthetic_data import compute_rotation_from_euler_zyx  # noqa: E402


def get_straight_walk( times : np.ndarray, speed : float, yaw : float, origin : np.ndarray ) -> Trajectory:
    """
    Get a trajectory walking straight ahead at a constant speed and heading.

    Parameters
    ----------
    times : array_like, shape (N,)
        Sample stamps, s.
    speed : float
        Forward speed along the body x axis, m/s.
    yaw : float
        Constant heading, rad.
    origin : array_like, shape (3,)
        Position at t = 0, m.

    Returns
    -------
    Trajectory
        p_k = origin + speed t_k R[ :, 0 ], constant rotation R = R_zyx( yaw, 0, 0 ),
        body velocity ( speed, 0, 0 ).
    """


    # pseudo-code:
    # R   = R_zyx( yaw, 0, 0 )
    # p_k = origin + speed t_k R[ :, 0 ]
    # return Trajectory( t, p, R for every k, ( speed, 0, 0 ) for every k )


    rot = compute_rotation_from_euler_zyx( yaw, 0.0, 0.0 )
    pos = origin + np.outer( speed * times, rot[ :, 0 ] )


    return Trajectory( times, pos, np.repeat( rot[ None ], len( times ), 0 ), np.tile( [ speed, 0.0, 0.0 ], ( len( times ), 1 ) ) )


def test_alignment_removes_offset_and_yaw() -> None:
    """
    Aligning the estimate to the truth at the window start removes a constant offset and yaw.
    """


    # pseudo-code:
    # truth    = straight walk at 0.3 m/s, yaw 0.4 rad, from ( 1, 2, 0.3 )
    # estimate = straight walk at 0.3 m/s, yaw -0.2 rad, from ( 0, 0, 0.3 )
    # metrics  = errors after alignment over [ 1, 9 ] s
    # expect final position error, final yaw error and distance error all zero


    t        = np.arange( 0.0, 10.0, 0.01 )
    truth    = get_straight_walk( t, 0.3, 0.4, np.array( [ 1.0, 2.0, 0.3 ] ) )
    estimate = get_straight_walk( t, 0.3, -0.2, np.array( [ 0.0, 0.0, 0.3 ] ) )  # other origin and heading


    metrics = compute_metrics( compute_error_series( estimate, truth, 1.0, 9.0 ) )


    assert metrics[ "final_pos_err_m" ] < 1e-9
    assert abs( metrics[ "yaw_final_deg" ] ) < 1e-9
    assert abs( metrics[ "dist_error_pct" ] ) < 1e-6


def test_distance_under_read_is_negative_percent() -> None:
    """
    A path that is short of the truth gives a negative distance error in percent.

    The estimate walks at 0.24 m/s against 0.3 m/s, so it covers
    0.24 / 0.3 = 80 % of the distance (-20 %) with a constant velocity error
    of 0.3 - 0.24 = 0.06 m/s.
    """


    # pseudo-code:
    # truth    = straight walk at 0.3 m/s
    # estimate = straight walk at 0.24 m/s
    # metrics  = errors over [ 0, 10 ] s
    # expect distance error = ( 0.24 / 0.3 - 1 ) 100 = -20 %, velocity RMSE = 0.06 m/s


    t        = np.arange( 0.0, 10.0, 0.01 )
    truth    = get_straight_walk( t, 0.3, 0.0, np.zeros( 3 ) )
    estimate = get_straight_walk( t, 0.24, 0.0, np.zeros( 3 ) )


    metrics = compute_metrics( compute_error_series( estimate, truth, 0.0, 10.0 ) )


    assert np.isclose( metrics[ "dist_error_pct" ], -20.0, atol = 0.1 )
    assert np.isclose( metrics[ "vel_rmse_mps" ], 0.06 )


def test_path_length_ignores_fast_sway() -> None:
    """
    Small fast sideways sway does not lengthen the measured path.

    Walking at 0.2 m/s for 10 s covers 2.0 m; the 2 mm, 50 Hz sideways sway
    must not add to it.
    """


    # pseudo-code:
    # p( t ) = ( 0.2 t, 0.002 sin( 2 pi 50 t ), 0 ), t in [ 0, 10 ) s
    # expect path length = 0.2 * 10 = 2.0 m


    t   = np.arange( 0.0, 10.0, 1e-3 )
    pos = np.stack( [ 0.2 * t, 0.002 * np.sin( 2 * np.pi * 50 * t ), np.zeros_like( t ) ], 1 )


    assert np.isclose( compute_path_length( t, pos ), 2.0, atol = 0.02 )


def test_evaluation_window() -> None:
    """
    The evaluation window starts 1 s into trot_in_place and ends at trot_stop, or at the end of a stand.

    Walking run: trot_in_place starts at 7 s, so the window is ( 7 + 1, 20 ),
    trot_stop starting at 20 s. Standing run: the stand from 7 s to 37 s
    gives ( 7 + 1, 37 ).
    """


    # pseudo-code:
    # walking segments: expect window = ( trot_in_place.start + 1, trot_stop.start ) = ( 8, 20 )
    # standing segments: expect window = ( stand.start + 1, stand.end ) = ( 8, 37 )


    segments = [ ( "fixed_down", 0, 3 ), ( "fixed_stand", 3, 7 ), ( "trot_in_place", 7, 11 ), ( "forward", 11, 20 ),
                 ( "trot_stop", 20, 23 ), ( "stand_end", 23, np.inf ) ]


    assert get_evaluation_window( segments ) == ( 8.0, 20 )
    assert get_evaluation_window( [ ( "fixed_stand", 3, 7 ), ( "stand", 7, 37 ) ] ) == ( 8.0, 37 )


if __name__ == "__main__":
    test_alignment_removes_offset_and_yaw()
    test_distance_under_read_is_negative_percent()
    test_path_length_ignores_fast_sway()
    test_evaluation_window()

    print( "All tests passed." )
