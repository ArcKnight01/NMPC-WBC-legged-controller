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

from state_estimation.ekf_core import IDX_P, IDX_TH, IDX_V, EkfState, get_body_angular_velocity, get_body_linear_velocity


class TwistFrame( StrEnum ):
    """Frame the published odometry twist is expressed in."""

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


def compute_pose_covariance( state : EkfState ) -> np.ndarray:
    """
    Compute the 6x6 pose covariance of nav_msgs/Odometry from the filter covariance.

    Parameters
    ----------
    state : EkfState
        Current estimate.

    Returns
    -------
    ndarray, shape (6, 6)
        Block diagonal: position (m^2, world frame), then orientation error (rad^2); the cross terms are zero.
    """


    # pseudo-code:
    # Sigma_pose = blockdiag( P_pp, P_thth )


    pose_covariance              = np.zeros( ( 6, 6 ) )
    pose_covariance[ :3, :3 ]    = state.covariance[ IDX_P, IDX_P ]
    pose_covariance[ 3:, 3: ]    = state.covariance[ IDX_TH, IDX_TH ]


    return pose_covariance


def compute_twist_covariance( state : EkfState, twist_frame : TwistFrame, gyro_noise : float ) -> np.ndarray:
    """
    Compute the 6x6 twist covariance of nav_msgs/Odometry.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    twist_frame : TwistFrame
        Frame of the published twist.
    gyro_noise : float
        Gyroscope white-noise standard deviation, rad/s.

    Returns
    -------
    ndarray, shape (6, 6)
        Block diagonal: linear velocity in the twist frame (m^2/s^2), then angular velocity sigma_g^2 I (rad^2/s^2).
    """


    # pseudo-code:
    # Sigma_twist = blockdiag( P_vv in the twist frame, sigma_g^2 I )


    twist_covariance             = np.zeros( ( 6, 6 ) )
    twist_covariance[ :3, :3 ]   = compute_linear_velocity_covariance( state, twist_frame )
    twist_covariance[ 3:, 3: ]   = np.eye( 3 ) * gyro_noise**2


    return twist_covariance


# ---------------------------------------------------------------------------
# Proposed stubs (review): rigid-body state and covariance export.
# Not called by the node; each raises NotImplementedError.
# ---------------------------------------------------------------------------


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly" (exported state, Euler angles, world angular velocity); diagram block "Assemble Rigid-Body State"
def build_rigid_body_state( state : EkfState, gyro_measured : np.ndarray, joint_positions : np.ndarray, joint_velocities : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Build OCS2's 36-entry rigid-body state from the estimate and the joint states.

    Parameters
    ----------
    state : EkfState
        Posterior estimate X+.
    gyro_measured : array_like, shape (3,)
        Latest gyroscope sample, body frame, rad/s.
    joint_positions : array_like, shape (12,)
        q_j, FL, FR, RL, RR x ( hip, thigh, calf ), rad.
    joint_velocities : array_like, shape (12,)
        q_dot_j, same order, rad/s.

    Returns
    -------
    ndarray, shape (36,)
        x_rbd = ( theta_b, p_b, q_j, omega_b, v_b, q_dot_j ).

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    theta_b = zyx( R ) = ( yaw, pitch, roll ) ; p_b = p ;
    omega_b = R ( w_m - b_g ) (world) ; v_b = v (world).
    Layout as RigidBodyState.msg (traversability_aware_legged_interfaces).
    Review: state_output_review.md recommends not exporting x_rbd (the MPC
    builds it from Odometry and JointState); keep or drop.
    """


    # pseudo-code:
    # ( roll, pitch, yaw ) = compute_euler_zyx( R )   (evaluation module) ; theta_b = ( yaw, pitch, roll )
    # ( v_W, omega_W )     = compute_twist( x, w_m, WORLD )
    # x_rbd = [ theta_b, p, q_j, omega_W, v_W, q_dot_j ]


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): odometry-fusion-and-output diagram block "Export Covariance" (Sigma_b, 12 x 12; no equation in the reference, see code_vs_design_review.md item C4)
def compute_base_state_covariance( state : EkfState, gyro_noise : float, dt : float ) -> np.ndarray:
    """
    Proposed stub. Compute the covariance of the base state x_b = ( theta_b, p_b, omega_b, v_b ).

    Parameters
    ----------
    state : EkfState
        Posterior estimate.
    gyro_noise : float
        sigma_g, gyroscope white-noise density, rad/s/sqrt(Hz).
    dt : float
        IMU sample period, s (turns the density into a per-sample variance).

    Returns
    -------
    ndarray, shape (12, 12)
        Sigma_b, block diagonal in the order ( theta_b ZYX, p, omega_W, v_W ).

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    Sigma_theta = E P_thth E^T with E = d zyx / d dtheta at R (right error);
    Sigma_p = P_pp ; Sigma_omega = R ( sigma_g^2 / dt I + P_bgbg ) R^T ;
    Sigma_v = P_vv. Cross terms omitted.
    Review: the reference gives no equation; keep the cross terms (P_p theta,
    P_v theta) or not; who consumes Sigma_b.
    """


    # pseudo-code:
    # E           = Jacobian of the ZYX angles with respect to the right rotation error at R
    # Sigma_theta = E P_thth E^T ; Sigma_p = P_pp ; Sigma_v = P_vv
    # Sigma_omega = R ( sigma_g^2 / dt I3 + P_bgbg ) R^T
    # Sigma_b     = blockdiag( Sigma_theta, Sigma_p, Sigma_omega, Sigma_v )


    raise NotImplementedError( "proposed stub: needs review" )
