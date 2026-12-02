"""
Created on Tue Dec 01 13:03:26 2026

Output conventions for the published odometry.

ROS-independent. ``nav_msgs/Odometry`` by convention (REP 105) carries the
twist in the child (base) frame. The OCS2 controller's ``FromOdomTopic``
instead copies the twist straight in as world-frame velocity, so the node
can optionally publish a world-frame twist (``twist_frame: world``).

@author: Andrew Schwebel
"""

from __future__ import annotations

from enum import StrEnum

import numpy as np

from state_estimation.ekf_core import IDX_V, EkfState, get_body_angular_velocity, get_body_linear_velocity


class TwistFrame( StrEnum ):
    BASE  = "base"    # REP 105: twist in the child (base) frame
    WORLD = "world"   # twist in the odom/world frame, for the OCS2 controller's FromOdomTopic


def compute_twist( state : EkfState, gyro_measured : np.ndarray, twist_frame : TwistFrame ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the (linear, angular) velocity in the requested frame.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    gyro_measured : array_like, shape (3,)
        Latest gyroscope sample, body frame.
    twist_frame : TwistFrame
        BASE: v_b = R^T v, w_b = w_m - b_g (REP 105, default).
        WORLD: v = v_world, w = R (w_m - b_g).

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        Linear (3,) and angular (3,) velocity.

    Raises
    ------
    ValueError
        If twist_frame is not a TwistFrame value (from TwistFrame).
    """


    # pseudo-code:
    # w_b = w_m - b_g
    # base:  ( R^T v, w_b ) ; world: ( v, R w_b )


    w_body = get_body_angular_velocity( state, gyro_measured )


    match TwistFrame( twist_frame ):
        case TwistFrame.BASE:
            return get_body_linear_velocity( state ), w_body
        case TwistFrame.WORLD:
            return state.velocity.copy(), state.rotation @ w_body


def compute_linear_velocity_covariance( state : EkfState, twist_frame : TwistFrame ) -> np.ndarray:
    """
    Compute the 3x3 linear-velocity covariance in the requested frame.

    The filter's velocity covariance P_vv is in the world frame; in the base
    frame it is R^T P_vv R.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    twist_frame : TwistFrame
        Frame of the published twist.

    Returns
    -------
    ndarray, shape (3, 3)
        Linear-velocity covariance.
    """


    # pseudo-code:
    # world: P_vv ; base: R^T P_vv R


    p_vv = state.covariance[ IDX_V, IDX_V ]
    if TwistFrame( twist_frame ) == TwistFrame.WORLD:
        return p_vv.copy()


    return state.rotation.T @ p_vv @ state.rotation
