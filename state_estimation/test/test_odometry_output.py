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

from state_estimation.ekf_core import IDX_P, IDX_TH, IDX_V, EkfNoise, EkfState, compute_so3_exp, get_initial_state  # noqa: E402
from state_estimation.odometry_output import compute_linear_velocity_covariance, compute_pose_covariance, compute_twist, compute_twist_covariance  # noqa: E402


def get_yawed_state() -> EkfState:
    """
    Get a filter state yawed +90 deg and moving along world +y at 0.3 m/s.

    Returns
    -------
    EkfState
        Initial state with rotation Exp( ( 0, 0, pi / 2 ) ), velocity
        ( 0, 0.3, 0 ) m/s in the world frame and velocity covariance
        diag( 1, 4, 9 ) (m/s)^2 in the world frame.
    """


    # pseudo-code:
    # R     = Exp( ( 0, 0, pi / 2 ) )
    # state = initial state at R with four nominal feet
    # P_v   = diag( 1, 4, 9 )
    # return state with v = ( 0, 0.3, 0 ) and P_v


    # Base yawed +90 deg, moving along world +y at 0.3 m/s
    rotation   = compute_so3_exp( np.array( [ 0.0, 0.0, np.pi / 2 ] ) )
    feet       = np.array( [ [ 0.19, 0.14, -0.3 ], [ 0.19, -0.14, -0.3 ], [ -0.19, 0.14, -0.3 ], [ -0.19, -0.14, -0.3 ] ] )
    state      = get_initial_state( rotation, feet, EkfNoise() )
    covariance = state.covariance.copy()
    covariance[ IDX_V, IDX_V ] = np.diag( [ 1.0, 4.0, 9.0 ] )


    return state.__class__( **{ **state.__dict__, "velocity" : np.array( [ 0.0, 0.3, 0.0 ] ), "covariance" : covariance } )


def test_base_twist_is_body_frame() -> None:
    """
    With twist_frame base the published linear velocity is in base axes.

    The base is yawed +90 deg, so the world +y velocity of 0.3 m/s is 0.3 m/s
    along body +x; the body angular velocity passes through unchanged.
    """


    # pseudo-code:
    # v_b, w_b = compute_twist( state, w_b = ( 0, 0, 0.5 ), "base" )
    # expect v_b = R^T ( 0, 0.3, 0 ) = ( 0.3, 0, 0 ), w_b = ( 0, 0, 0.5 )


    linear, angular = compute_twist( get_yawed_state(), np.array( [ 0.0, 0.0, 0.5 ] ), "base" )


    assert np.allclose( linear, [ 0.3, 0.0, 0.0 ] )  # forward in the body
    assert np.allclose( angular, [ 0.0, 0.0, 0.5 ] )


def test_world_twist_is_world_frame() -> None:
    """
    With twist_frame world the published linear velocity is in world axes.

    The base is yawed +90 deg: the velocity stays ( 0, 0.3, 0 ) m/s, the body
    roll rate 0.1 rad/s maps to world +y, and the world velocity covariance
    diag( 1, 4, 9 ) becomes diag( 4, 1, 9 ) in base axes (x and y swap).
    """


    # pseudo-code:
    # v_w, w_w = compute_twist( state, w_b = ( 0.1, 0, 0.5 ), "world" )
    # expect v_w = ( 0, 0.3, 0 ), w_w = R w_b = ( 0, 0.1, 0.5 )
    # expect diag( P_v,world ) = ( 1, 4, 9 ), diag( R^T P_v R ) = ( 4, 1, 9 )


    state           = get_yawed_state()
    linear, angular = compute_twist( state, np.array( [ 0.1, 0.0, 0.5 ] ), "world" )


    assert np.allclose( linear, [ 0.0, 0.3, 0.0 ] )
    assert np.allclose( angular, [ 0.0, 0.1, 0.5 ] )  # body x (roll rate) points along world y


    cov_world = compute_linear_velocity_covariance( state, "world" )
    cov_base  = compute_linear_velocity_covariance( state, "base" )


    assert np.allclose( np.diag( cov_world ), [ 1.0, 4.0, 9.0 ] )
    assert np.allclose( np.diag( cov_base ), [ 4.0, 1.0, 9.0 ] )


def test_unknown_frame_rejected() -> None:
    """
    An unknown twist_frame raises ValueError.
    """


    # pseudo-code:
    # compute_twist( state, 0, "odom" )
    # pass on ValueError, fail otherwise


    try:
        compute_twist( get_yawed_state(), np.zeros( 3 ), "odom" )
    except ValueError:
        return
    raise AssertionError( "expected ValueError" )


def test_pose_and_twist_covariance_blocks() -> None:
    """
    The 6x6 odometry covariances are the filter blocks on the diagonal.

    The pose covariance is blockdiag( P_pp, P_thth ); the twist covariance in
    base axes is blockdiag( R^T P_v R, gyro_noise^2 I ) = blockdiag( diag( 4, 1, 9 ), 0.01 I ).
    """


    # pseudo-code:
    # Sigma_pose  = compute_pose_covariance( state ) ; expect blocks P_pp and P_thth, zero cross terms
    # Sigma_twist = compute_twist_covariance( state, "base", 0.1 ) ; expect diag( 4, 1, 9, 0.01, 0.01, 0.01 )


    state      = get_yawed_state()
    pose       = compute_pose_covariance( state )
    twist      = compute_twist_covariance( state, "base", 0.1 )


    assert np.allclose( pose[ :3, :3 ], state.covariance[ IDX_P, IDX_P ] )
    assert np.allclose( pose[ 3:, 3: ], state.covariance[ IDX_TH, IDX_TH ] )
    assert np.allclose( pose[ :3, 3: ], 0.0 )
    assert np.allclose( twist, np.diag( [ 4.0, 1.0, 9.0, 0.01, 0.01, 0.01 ] ) )


if __name__ == "__main__":
    test_base_twist_is_body_frame()
    test_world_twist_is_world_frame()
    test_unknown_frame_rejected()
    test_pose_and_twist_covariance_blocks()

    print( "All tests passed." )
