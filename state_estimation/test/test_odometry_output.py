#!/usr/bin/env python3
"""
Created on Tue Dec 01 13:03:26 2026

Tests for the odometry output conventions (no ROS needed).

Run with ``pytest`` or directly with ``python3 test/test_odometry_output.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.ekf_core import IDX_V, EkfNoise, compute_so3_exp, get_initial_state  # noqa: E402
from state_estimation.odometry_output import compute_linear_velocity_covariance, compute_twist  # noqa: E402


def get_yawed_state():
    # Base yawed +90 deg, moving along world +y at 0.3 m/s
    rotation = compute_so3_exp( np.array( [ 0.0, 0.0, np.pi / 2 ] ) )
    feet = np.array( [ [ 0.19, 0.14, -0.3 ], [ 0.19, -0.14, -0.3 ], [ -0.19, 0.14, -0.3 ], [ -0.19, -0.14, -0.3 ] ] )
    state = get_initial_state( rotation, feet, EkfNoise() )
    covariance = state.covariance.copy()
    covariance[ IDX_V, IDX_V ] = np.diag( [ 1.0, 4.0, 9.0 ] )


    return state.__class__( **{ **state.__dict__, "velocity" : np.array( [ 0.0, 0.3, 0.0 ] ), "covariance" : covariance } )


def test_base_twist_is_body_frame():
    """
    With twist_frame base the published linear velocity is in base axes.
    """


    linear, angular = compute_twist( get_yawed_state(), np.array( [ 0.0, 0.0, 0.5 ] ), "base" )
    assert np.allclose( linear, [ 0.3, 0.0, 0.0 ] )  # forward in the body
    assert np.allclose( angular, [ 0.0, 0.0, 0.5 ] )


def test_world_twist_is_world_frame():
    """
    With twist_frame world the published linear velocity is in world axes.
    """


    state = get_yawed_state()
    linear, angular = compute_twist( state, np.array( [ 0.1, 0.0, 0.5 ] ), "world" )
    assert np.allclose( linear, [ 0.0, 0.3, 0.0 ] )
    assert np.allclose( angular, [ 0.0, 0.1, 0.5 ] )  # body x (roll rate) points along world y
    cov_world = compute_linear_velocity_covariance( state, "world" )
    cov_base = compute_linear_velocity_covariance( state, "base" )
    assert np.allclose( np.diag( cov_world ), [ 1.0, 4.0, 9.0 ] )
    assert np.allclose( np.diag( cov_base ), [ 4.0, 1.0, 9.0 ] )


def test_unknown_frame_rejected():
    """
    An unknown twist_frame raises ValueError.
    """


    try:
        compute_twist( get_yawed_state(), np.zeros( 3 ), "odom" )
    except ValueError:
        return
    raise AssertionError( "expected ValueError" )


if __name__ == "__main__":
    test_base_twist_is_body_frame()
    test_world_twist_is_world_frame()
    test_unknown_frame_rejected()
    print( "All tests passed." )
