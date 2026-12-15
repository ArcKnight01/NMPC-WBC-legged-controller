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

from state_estimation.ekf_core import IDX_BG, IDX_P, IDX_TH, IDX_V, EkfState, get_body_angular_velocity, get_body_linear_velocity
from state_estimation.evaluation import compute_euler_zyx


class TwistFrame( StrEnum ):
    """Represents the frame the published odometry twist is expressed in (the twist_frame parameter).

    The pose is always odom -> base; only the twist changes. REP 105 puts it in the child (base) frame, while the OCS2
    controller's FromOdomTopic reads it in the odom/world frame.

    @see design.md
    @see ../pseudocode/odometry_output.md
    """

    #: Twist in the child (base) frame, as REP 105 specifies.
    BASE  = "base"

    #: Twist in the odom/world frame, for the OCS2 controller's FromOdomTopic.
    WORLD = "world"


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


    # Reference: alg:se-compute-twist
    # Companion: ../pseudocode/odometry_output.md#compute-twist-pseudocode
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


    # Reference: alg:se-compute-linear-velocity-covariance
    # Companion: ../pseudocode/odometry_output.md#compute-linear-velocity-covariance-pseudocode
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


    # Reference: alg:se-compute-pose-covariance
    # Companion: ../pseudocode/odometry_output.md#compute-pose-covariance-pseudocode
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


    # Reference: alg:se-compute-twist-covariance
    # Companion: ../pseudocode/odometry_output.md#compute-twist-covariance-pseudocode
    # pseudo-code:
    # Sigma_twist = blockdiag( P_vv in the twist frame, sigma_g^2 I )


    twist_covariance             = np.zeros( ( 6, 6 ) )
    twist_covariance[ :3, :3 ]   = compute_linear_velocity_covariance( state, twist_frame )
    twist_covariance[ 3:, 3: ]   = np.eye( 3 ) * gyro_noise**2


    return twist_covariance


# ---------------------------------------------------------------------------
# Proposed (implemented 2026-12-06, not wired; review): rigid-body state and covariance export.
# Not called by the node.
# ---------------------------------------------------------------------------


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly" (exported state, Euler angles, world angular velocity); diagram block "Assemble Rigid-Body State"
def build_rigid_body_state( state : EkfState, gyro_measured : np.ndarray, joint_positions : np.ndarray, joint_velocities : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Build OCS2's 36-entry rigid-body state from the estimate and the joint states.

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

    Notes
    -----
    theta_b = zyx( R ) = ( yaw, pitch, roll ) ; p_b = p ;
    omega_b = R ( w_m - b_g ) (world) ; v_b = v (world).
    Layout as RigidBodyState.msg (traversability_aware_legged_interfaces).
    Review: state_output_review.md recommends not exporting x_rbd (the MPC
    builds it from Odometry and JointState); keep or drop.
    """


    # Reference: alg:se-build-rigid-body-state
    # Companion: ../pseudocode/odometry_output.md#build-rigid-body-state-pseudocode
    # pseudo-code:
    # ( roll, pitch, yaw ) = compute_euler_zyx( R )   (evaluation module) ; theta_b = ( yaw, pitch, roll )
    # ( v_W, omega_W )     = compute_twist( x, w_m, WORLD )
    # x_rbd = [ theta_b, p, q_j, omega_W, v_W, q_dot_j ]


    roll, pitch, yaw                  = compute_euler_zyx( state.rotation )
    linear_velocity, angular_velocity = compute_twist( state, gyro_measured, TwistFrame.WORLD )


    return np.concatenate( [ [ yaw, pitch, roll ], state.position, joint_positions, angular_velocity, linear_velocity, joint_velocities ] )


# PROPOSED (implemented 2026-12-06, not wired; review): odometry-fusion-and-output diagram block "Export Covariance" (Sigma_b, 12 x 12; no equation in the reference, see code_vs_design_review.md item C4)
def compute_base_state_covariance( state : EkfState, gyro_noise : float, dt : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the covariance of the base state x_b = ( theta_b, p_b, omega_b, v_b ).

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

    Notes
    -----
    Sigma_theta = E P_thth E^T with E = d zyx / d dtheta at R (right error);
    Sigma_p = P_pp ; Sigma_omega = R ( sigma_g^2 / dt I + P_bgbg ) R^T ;
    Sigma_v = P_vv. Cross terms omitted.
    Review: the reference gives no equation; keep the cross terms (P_p theta,
    P_v theta) or not; who consumes Sigma_b.
    """


    # Reference: alg:se-compute-base-state-covariance
    # Companion: ../pseudocode/odometry_output.md#compute-base-state-covariance-pseudocode
    # pseudo-code:
    # E           = Jacobian of the ZYX angles with respect to the right rotation error at R
    # Sigma_theta = E P_thth E^T ; Sigma_p = P_pp ; Sigma_v = P_vv
    # Sigma_omega = R ( sigma_g^2 / dt I3 + P_bgbg ) R^T
    # Sigma_b     = blockdiag( Sigma_theta, Sigma_p, Sigma_omega, Sigma_v )
    #
    # E rows ( yaw, pitch, roll ), from w_B = W( theta ) theta_dot inverted for R = Rz( yaw ) Ry( pitch ) Rx( roll ):
    #     yaw   = [ 0, sin( roll ) / cos( pitch ), cos( roll ) / cos( pitch ) ]
    #     pitch = [ 0, cos( roll ),                -sin( roll ) ]
    #     roll  = [ 1, sin( roll ) tan( pitch ),   cos( roll ) tan( pitch ) ]
    # (singular at pitch = +-90 deg, the ZYX gimbal lock)


    roll, pitch, _ = compute_euler_zyx( state.rotation )
    euler_jacobian = np.array( [ [ 0.0, np.sin( roll ) / np.cos( pitch ), np.cos( roll ) / np.cos( pitch ) ],
                                 [ 0.0, np.cos( roll ),                   -np.sin( roll ) ],
                                 [ 1.0, np.sin( roll ) * np.tan( pitch ), np.cos( roll ) * np.tan( pitch ) ] ] )


    rot                               = state.rotation
    base_covariance                   = np.zeros( ( 12, 12 ) )
    base_covariance[ 0 : 3, 0 : 3 ]   = euler_jacobian @ state.covariance[ IDX_TH, IDX_TH ] @ euler_jacobian.T
    base_covariance[ 3 : 6, 3 : 6 ]   = state.covariance[ IDX_P, IDX_P ]
    base_covariance[ 6 : 9, 6 : 9 ]   = rot @ ( gyro_noise**2 / dt * np.eye( 3 ) + state.covariance[ IDX_BG, IDX_BG ] ) @ rot.T
    base_covariance[ 9 : 12, 9 : 12 ] = state.covariance[ IDX_V, IDX_V ]


    return base_covariance
