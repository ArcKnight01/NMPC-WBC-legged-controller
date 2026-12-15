"""
Created on Tue Dec 01 18:12:42 2026

Analytic inverse kinematics of the Go2 legs: foot position in the base frame -> hip, thigh and calf angles.

Each leg is a hip joint about the base x axis, then a thigh and a calf joint
about the (rotated) y axis, with the dimensions of go2_constants.py:

    p = h_i + R_x( q_hip ) [ ( 0, s_i l_y, 0 ) + R_y( q_thigh ) ( ( 0, 0, -L_1 ) + R_y( q_calf ) ( 0, 0, -L_2 ) ) ]

with h_i the hip joint position, s_i = +1 for left and -1 for right legs,
l_y = HIP_TO_THIGH_Y, L_1 = THIGH_LENGTH and L_2 = CALF_LENGTH. The point p
is the foot-sphere centre (frame <leg>_foot), the same point the forward
kinematics return. Of the solutions, the one returned has the foot below the
hip (the leg is not folded over the body) and the knee bent backwards
(q_calf < 0), which is the only branch the URDF calf limits allow.

Targets out of reach, and angles outside the URDF limits, are clipped to the
nearest reachable configuration and flagged, so a caller can always command
the result but knows when it is not the requested foot position.

ROS-independent and Pinocchio-independent: NumPy only.

@author: Andrew Schwebel
"""

from __future__ import annotations

import numpy as np
from typing_extensions import deprecated

from .go2_constants import (
    CALF_LENGTH,
    HIP_OFFSET_X,
    HIP_OFFSET_Y,
    HIP_TO_THIGH_Y,
    JOINT_LOWER_LIMITS,
    JOINT_UPPER_LIMITS,
    LEG_FRONT_SIGNS,
    LEG_SIDE_SIGNS,
    NUM_FEET,
    THIGH_LENGTH,
)


@deprecated( "Not wired in (code audit 2026-12-14): only unit tests and the unwired compute_leg_joint_angles call it. See CODE_REVIEW.md" )
def compute_hip_position_body( leg_index : int ) -> np.ndarray:
    """
    Compute the hip joint position of one leg in the base frame.

    Parameters
    ----------
    leg_index : int
        Leg, order FOOT_NAMES (0 FL, 1 FR, 2 RL, 3 RR).

    Returns
    -------
    ndarray, shape (3,)
        h_i = ( +-HIP_OFFSET_X, +-HIP_OFFSET_Y, 0 ), m.
    """


    # Reference: contract:se-analytic-hip-offset
    # Companion: ../../pseudocode/inverse_kinematics.md#compute-hip-position-body-pseudocode
    # pseudo-code:
    # h_i = ( s_front,i * HIP_OFFSET_X, s_side,i * HIP_OFFSET_Y, 0 )


    return np.array( [ LEG_FRONT_SIGNS[ leg_index ] * HIP_OFFSET_X, LEG_SIDE_SIGNS[ leg_index ] * HIP_OFFSET_Y, 0.0 ] )


@deprecated( "Not wired in (code audit 2026-12-14): only unit tests and the unwired compute_foot_joint_angles call it. See CODE_REVIEW.md" )
def compute_leg_joint_angles( foot_position_body : np.ndarray, leg_index : int ) -> tuple[ np.ndarray, bool ]:
    """
    Compute the hip, thigh and calf angles that put one foot at a base-frame position.

    Parameters
    ----------
    foot_position_body : array_like, shape (3,)
        Foot-sphere centre in the base frame, m.
    leg_index : int
        Leg, order FOOT_NAMES (0 FL, 1 FR, 2 RL, 3 RR).

    Returns
    -------
    tuple[ ndarray, bool ]
        ( q, is_exact ): q = ( q_hip, q_thigh, q_calf ), rad, always within
        JOINT_LOWER_LIMITS..JOINT_UPPER_LIMITS; is_exact is False if the target
        was out of reach or a joint had to be clipped to its limit, in which
        case q is the nearest configuration found, not an exact solution.
    """


    # Reference: contract:se-analytic-leg-inverse
    # Companion: ../../pseudocode/inverse_kinematics.md#compute-leg-joint-angles-pseudocode
    # pseudo-code:
    # x, y, z = p - h_i                              (relative to the hip joint)
    # u_z = -sqrt( y^2 + z^2 - l_y^2 )               (leg length in the hip's y-z plane, foot below the hip)
    # q_hip = atan2( z, y ) - atan2( u_z, s_i l_y )
    # cos q_calf = ( x^2 + u_z^2 - L_1^2 - L_2^2 ) / ( 2 L_1 L_2 ),  q_calf = -acos( . )   (knee bent backwards)
    # q_thigh = atan2( -x, -u_z ) - atan2( L_2 sin q_calf, L_1 + L_2 cos q_calf )
    # clip squared and cosine terms that leave their range, wrap and clip to the joint limits;  is_exact = nothing clipped


    x, y, z             = np.asarray( foot_position_body, dtype = float ) - compute_hip_position_body( leg_index )
    signed_hip_to_thigh = LEG_SIDE_SIGNS[ leg_index ] * HIP_TO_THIGH_Y
    plane_length_square = y * y + z * z - HIP_TO_THIGH_Y * HIP_TO_THIGH_Y
    is_exact            = bool( plane_length_square >= 0.0 )
    u_z                 = -np.sqrt( max( plane_length_square, 0.0 ) )
    hip                 = np.arctan2( z, y ) - np.arctan2( u_z, signed_hip_to_thigh )


    knee_cosine         = ( x * x + u_z * u_z - THIGH_LENGTH * THIGH_LENGTH - CALF_LENGTH * CALF_LENGTH ) / ( 2.0 * THIGH_LENGTH * CALF_LENGTH )
    is_exact            = is_exact and bool( -1.0 <= knee_cosine <= 1.0 )
    calf                = -np.arccos( np.clip( knee_cosine, -1.0, 1.0 ) )
    thigh               = np.arctan2( -x, -u_z ) - np.arctan2( CALF_LENGTH * np.sin( calf ), THIGH_LENGTH + CALF_LENGTH * np.cos( calf ) )


    lower               = np.array( JOINT_LOWER_LIMITS )
    upper               = np.array( JOINT_UPPER_LIMITS )
    angles              = np.array( [ hip, thigh, calf ] )
    angles              = np.where( angles < lower, angles + 2.0 * np.pi, angles )   # the thigh range spans more than pi
    angles              = np.where( angles > upper, angles - 2.0 * np.pi, angles )
    clipped             = np.clip( angles, lower, upper )
    is_exact            = is_exact and bool( np.allclose( clipped, angles, rtol = 0.0, atol = 1e-12 ) )


    return clipped, is_exact


@deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )
def compute_foot_joint_angles( foot_positions_body : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the joint angles of all four legs from the four foot positions.

    Parameters
    ----------
    foot_positions_body : array_like, shape (4, 3)
        Foot-sphere centres in the base frame, m, order FL, FR, RL, RR.

    Returns
    -------
    tuple[ ndarray, ndarray ]
        ( q, is_exact ): q shape (4, 3), rad, rows per leg and columns hip,
        thigh, calf (q.ravel() is in JOINT_NAMES order); is_exact shape (4,),
        bool, as in compute_leg_joint_angles.
    """


    # Reference: contract:se-analytic-four-leg-inverse
    # Companion: ../../pseudocode/inverse_kinematics.md#compute-foot-joint-angles-pseudocode
    # pseudo-code:
    # for each leg i:  q_i, exact_i = compute_leg_joint_angles( p_i, i )


    solutions = [ compute_leg_joint_angles( foot_positions_body[ i ], i ) for i in range( NUM_FEET ) ]


    return np.array( [ q for q, _ in solutions ] ), np.array( [ exact for _, exact in solutions ] )
