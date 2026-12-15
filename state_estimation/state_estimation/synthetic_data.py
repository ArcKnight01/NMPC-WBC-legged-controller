"""
Created on Tue Dec 01 05:49:15 2026

Synthetic trotting data for testing the EKF without a simulator.

Generates a known base trajectory, a trot gait with stationary stance feet, and
the IMU and forward-kinematics measurements a Go2 would produce, with noise and
IMU biases. ROS-independent.

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from state_estimation.ekf_core import GRAVITY_WORLD, compute_skew, compute_so3_exp
from state_estimation.robot_model.go2_constants import NUM_FEET


# Nominal foot offsets from the base in the horizontal plane, order FL, FR, RL, RR
#: Nominal horizontal foot offsets from the base, m, base frame, shape (4, 2), order FL, FR, RL, RR.
NOMINAL_FOOT_OFFSETS_XY = np.array( [ [ 0.19, 0.14 ], [ 0.19, -0.14 ], [ -0.19, 0.14 ], [ -0.19, -0.14 ] ] )

#: Feet of the first trot pair (FL and RR), in stance during the first half of the gait period.
TROT_PAIR_A             = ( 0, 3 )

#: Trot gait period, s.
GAIT_PERIOD             = 0.5

#: Peak swing-foot height above the stance height, m.
SWING_HEIGHT            = 0.06

#: Constant accelerometer bias of the synthetic IMU, m/s^2, base frame.
DEFAULT_ACCEL_BIAS      = ( 0.05, -0.03, 0.02 )

#: Constant gyroscope bias of the synthetic IMU, rad/s, base frame.
DEFAULT_GYRO_BIAS       = ( 0.002, -0.001, 0.003 )


@dataclass( frozen = True )
class SyntheticLog:
    """Ground truth and measurements for one synthetic run.

    Attributes
    ----------
    times : np.ndarray
        (N,).
    positions, velocities : np.ndarray
        True base position and world-frame velocity, (N, 3).
    rotations : np.ndarray
        True R_world_base, (N, 3, 3).
    foot_positions_world : np.ndarray
        True foot positions, (N, 4, 3).
    contact_flags : np.ndarray
        True stance flags, (N, 4).
    accel_measured, gyro_measured : np.ndarray
        Noisy, biased IMU samples, body frame, (N, 3).
    foot_positions_body_measured : np.ndarray
        Noisy forward-kinematics foot positions, base frame, (N, 4, 3).
    """

    #: Sample times, s, shape (N,).
    times                        : np.ndarray

    #: True base position, m, world frame, shape (N, 3).
    positions                    : np.ndarray

    #: True base velocity, m/s, world frame, shape (N, 3).
    velocities                   : np.ndarray

    #: True base orientation R_world_base, shape (N, 3, 3).
    rotations                    : np.ndarray

    #: True foot positions, m, world frame, shape (N, 4, 3).
    foot_positions_world         : np.ndarray

    #: True stance flags, shape (N, 4).
    contact_flags                : np.ndarray

    #: Noisy, biased accelerometer samples, m/s^2, base frame, shape (N, 3).
    accel_measured               : np.ndarray

    #: Noisy, biased gyroscope samples, rad/s, base frame, shape (N, 3).
    gyro_measured                : np.ndarray

    #: Noisy forward-kinematics foot positions, m, base frame, shape (N, 4, 3).
    foot_positions_body_measured : np.ndarray


def compute_rotation_from_euler_zyx( yaw : float, pitch : float, roll : float ) -> np.ndarray:
    """
    Compute R = Rz(yaw) Ry(pitch) Rx(roll).

    Parameters
    ----------
    yaw, pitch, roll : float
        ZYX Euler angles, rad.

    Returns
    -------
    ndarray, shape (3, 3)
        R.
    """


    # pseudo-code:
    # R = Rz( yaw ) Ry( pitch ) Rx( roll )


    cz, sz = np.cos( yaw ), np.sin( yaw )
    cy, sy = np.cos( pitch ), np.sin( pitch )
    cx, sx = np.cos( roll ), np.sin( roll )
    rz     = np.array( [ [ cz, -sz, 0.0 ], [ sz, cz, 0.0 ], [ 0.0, 0.0, 1.0 ] ] )
    ry     = np.array( [ [ cy, 0.0, sy ], [ 0.0, 1.0, 0.0 ], [ -sy, 0.0, cy ] ] )
    rx     = np.array( [ [ 1.0, 0.0, 0.0 ], [ 0.0, cx, -sx ], [ 0.0, sx, cx ] ] )


    return rz @ ry @ rx


def compute_so3_log( rotation : np.ndarray ) -> np.ndarray:
    """
    Map a rotation matrix to its rotation vector.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (3,)
        Log(R).
    """


    # pseudo-code:
    # theta = acos( ( trace(R) - 1 ) / 2 ) ; vee = ( R - R^T )^vee
    # Log(R) = theta / ( 2 sin theta ) vee   ( vee / 2 for small theta )


    cos_theta = np.clip( ( np.trace( rotation ) - 1.0 ) / 2.0, -1.0, 1.0 )
    theta     = np.arccos( cos_theta )
    vee       = np.array( [ rotation[ 2, 1 ] - rotation[ 1, 2 ], rotation[ 0, 2 ] - rotation[ 2, 0 ], rotation[ 1, 0 ] - rotation[ 0, 1 ] ] )
    if theta < 1e-8:
        return 0.5 * vee


    return theta / ( 2.0 * np.sin( theta ) ) * vee


def compute_true_base_pose( t : float ) -> tuple[ np.ndarray, np.ndarray, float ]:
    """
    Compute the true base position, velocity, and yaw at time t.

    Forward walk at 0.3 m/s with a slow turn, lateral sway, and vertical bounce.

    Parameters
    ----------
    t : float
        Time, s.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray, float ]
        Position (3,), world velocity (3,), yaw (rad).
    """


    # pseudo-code:
    # p = [ 0.3 t, 0.02 sin( w_s t ), 0.30 + 0.01 sin( w_b t ) ] ; v = dp/dt
    # yaw = 0.1 t + 0.05 sin( 2 pi 0.3 t )


    w_sway, w_bounce = 2 * np.pi * 0.5, 2 * np.pi * 4.0
    position         = np.array( [ 0.3 * t, 0.02 * np.sin( w_sway * t ), 0.30 + 0.01 * np.sin( w_bounce * t ) ] )
    velocity         = np.array( [ 0.3, 0.02 * w_sway * np.cos( w_sway * t ), 0.01 * w_bounce * np.cos( w_bounce * t ) ] )
    yaw              = 0.1 * t + 0.05 * np.sin( 2 * np.pi * 0.3 * t )


    return position, velocity, yaw


def compute_true_rotation( t : float ) -> np.ndarray:
    """
    Compute the true R_world_base at time t (small roll/pitch oscillation).

    Parameters
    ----------
    t : float
        Time, s.

    Returns
    -------
    ndarray, shape (3, 3)
        R.
    """


    # pseudo-code:
    # pitch = 0.02 sin( 2 pi 1.5 t ) ; roll = 0.03 sin( 2 pi t ) ; R = R_zyx( yaw, pitch, roll )


    _, _, yaw = compute_true_base_pose( t )
    pitch     = 0.02 * np.sin( 2 * np.pi * 1.5 * t )
    roll      = 0.03 * np.sin( 2 * np.pi * 1.0 * t )


    return compute_rotation_from_euler_zyx( yaw, pitch, roll )


def compute_nominal_foot_position( t : float, foot_index : int ) -> np.ndarray:
    """
    Compute where a foot should touch down if the base were at its pose at t.

    Parameters
    ----------
    t : float
        Time, s.
    foot_index : int
        0..3 for FL, FR, RL, RR.

    Returns
    -------
    ndarray, shape (3,)
        Touchdown point on the ground (z = 0), world frame.
    """


    # pseudo-code:
    # d = [ p_xy + Rz( yaw ) offset_xy, 0 ]


    position, _, yaw = compute_true_base_pose( t )
    c, s             = np.cos( yaw ), np.sin( yaw )
    offset           = np.array( [ [ c, -s ], [ s, c ] ] ) @ NOMINAL_FOOT_OFFSETS_XY[ foot_index ]


    return np.array( [ position[ 0 ] + offset[ 0 ], position[ 1 ] + offset[ 1 ], 0.0 ] )


def is_synthetic_foot_in_stance( t : float, foot_index : int ) -> bool:
    """
    Determine whether a foot is in stance in the synthetic trot.

    Trot: FL+RR stand in the first half of each cycle, FR+RL in the second.

    Parameters
    ----------
    t : float
        Time, s.
    foot_index : int
        0..3 for FL, FR, RL, RR.

    Returns
    -------
    bool
        True in stance.
    """


    # pseudo-code:
    # first_half = ( t mod T ) < T / 2 ; stance = first_half for pair A, else not first_half


    first_half = ( t % GAIT_PERIOD ) < 0.5 * GAIT_PERIOD


    return first_half if foot_index in TROT_PAIR_A else not first_half


def run_synthetic_trot( duration             : float = 10.0,
                        dt                   : float = 0.002,
                        accel_bias           : np.ndarray | None = None,
                        gyro_bias            : np.ndarray | None = None,
                        accel_noise_std      : float = 0.05,
                        gyro_noise_std       : float = 0.005,
                        kinematics_noise_std : float = 0.005,
                        seed                 : int = 0 ) -> SyntheticLog:
    """
    Generate a synthetic trotting run with ground truth and measurements.

    Parameters
    ----------
    duration, dt : float
        Length and sample period, s.
    accel_bias, gyro_bias : array_like, shape (3,), optional
        Constant IMU biases; None uses DEFAULT_ACCEL_BIAS / DEFAULT_GYRO_BIAS.
    accel_noise_std, gyro_noise_std, kinematics_noise_std : float
        Per-sample noise standard deviations.
    seed : int
        Random seed.

    Returns
    -------
    SyntheticLog
        Ground truth and measurements.
    """


    # pseudo-code:
    # truth: p(t), v(t), R(t) ; feet: stance feet fixed, swing feet arc to the next touchdown
    # IMU: a_k = R_k^T ( (v_{k+1} - v_k)/dt - g ) + b_a + n ; w_k = Log( R_k^T R_{k+1} )/dt + b_g + n
    # FK: s_i = R^T ( d_i - p ) + n


    accel_bias = np.array( DEFAULT_ACCEL_BIAS ) if accel_bias is None else np.asarray( accel_bias )
    gyro_bias  = np.array( DEFAULT_GYRO_BIAS ) if gyro_bias is None else np.asarray( gyro_bias )
    rng        = np.random.default_rng( seed )
    num_steps  = int( round( duration / dt ) )
    times      = np.arange( num_steps + 1 ) * dt


    positions  = np.zeros( ( num_steps + 1, 3 ) )
    velocities = np.zeros( ( num_steps + 1, 3 ) )
    rotations  = np.zeros( ( num_steps + 1, 3, 3 ) )
    for k, t in enumerate( times ):
        positions[ k ], velocities[ k ], _ = compute_true_base_pose( t )
        rotations[ k ]                     = compute_true_rotation( t )


    # Feet: stance feet stay put; swing feet arc from lift-off to the next touchdown
    feet    = np.zeros( ( num_steps + 1, NUM_FEET, 3 ) )
    contact = np.zeros( ( num_steps + 1, NUM_FEET ), dtype = bool )
    for foot_index in range( NUM_FEET ):
        anchor                                 = compute_nominal_foot_position( 0.0, foot_index )
        swing_start, swing_target, liftoff_time = anchor, anchor, 0.0
        was_stance                             = True
        for k, t in enumerate( times ):
            stance = is_synthetic_foot_in_stance( t, foot_index )
            if not stance and was_stance:
                liftoff_time = t
                swing_start  = anchor
                swing_target = compute_nominal_foot_position( t + 0.5 * GAIT_PERIOD, foot_index )
            if stance and not was_stance:
                anchor = swing_target
            if stance:
                feet[ k, foot_index ] = anchor
            else:
                s                         = np.clip( ( t - liftoff_time ) / ( 0.5 * GAIT_PERIOD ), 0.0, 1.0 )
                feet[ k, foot_index ]     = swing_start + s * ( swing_target - swing_start )
                feet[ k, foot_index, 2 ] += SWING_HEIGHT * np.sin( np.pi * s )
            contact[ k, foot_index ] = stance
            was_stance               = stance


    # IMU consistent with the discrete propagation used by the filter
    accel = np.zeros( ( num_steps + 1, 3 ) )
    gyro  = np.zeros( ( num_steps + 1, 3 ) )
    for k in range( num_steps ):
        accel_world = ( velocities[ k + 1 ] - velocities[ k ] ) / dt
        accel[ k ]  = rotations[ k ].T @ ( accel_world - GRAVITY_WORLD )
        gyro[ k ]   = compute_so3_log( rotations[ k ].T @ rotations[ k + 1 ] ) / dt
    accel[ -1 ], gyro[ -1 ] = accel[ -2 ], gyro[ -2 ]
    accel                  += accel_bias + rng.normal( 0.0, accel_noise_std, accel.shape )
    gyro                   += gyro_bias + rng.normal( 0.0, gyro_noise_std, gyro.shape )


    # Forward kinematics measurement: s_i = R^T (d_i - p) + noise
    feet_body  = np.einsum( "kji,kfj->kfi", rotations, feet - positions[ :, None, : ] )
    feet_body += rng.normal( 0.0, kinematics_noise_std, feet_body.shape )


    return SyntheticLog( times                        = times,
                         positions                    = positions,
                         velocities                   = velocities,
                         rotations                    = rotations,
                         foot_positions_world         = feet,
                         contact_flags                = contact,
                         accel_measured               = accel,
                         gyro_measured                = gyro,
                         foot_positions_body_measured = feet_body )


def run_imu_dead_reckoning( log : SyntheticLog ) -> np.ndarray:
    """
    Integrate the IMU alone from the true initial state (baseline).

    Parameters
    ----------
    log : SyntheticLog
        Synthetic run.

    Returns
    -------
    ndarray, shape (N, 3)
        World-frame velocity from IMU integration only.
    """


    # pseudo-code:
    # v_{k+1} = v_k + ( R_k a_k + g ) dt ; R_{k+1} = R_k Exp( w_k dt )


    rot, vel  = log.rotations[ 0 ].copy(), log.velocities[ 0 ].copy()
    out       = np.zeros_like( log.velocities )
    out[ 0 ]  = vel
    for k in range( len( log.times ) - 1 ):
        dt           = log.times[ k + 1 ] - log.times[ k ]
        vel          = vel + ( rot @ log.accel_measured[ k ] + GRAVITY_WORLD ) * dt
        rot          = rot @ compute_so3_exp( log.gyro_measured[ k ] * dt )
        out[ k + 1 ] = vel


    return out


__all__ = [ "SyntheticLog",
            "run_synthetic_trot",
            "run_imu_dead_reckoning",
            "compute_rotation_from_euler_zyx",
            "compute_so3_log",
            "compute_skew" ]
