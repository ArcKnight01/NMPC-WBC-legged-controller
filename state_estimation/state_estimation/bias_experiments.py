"""
Created on Tue Dec 01 14:36:39 2026

Experiments on the systematic distance under-read (REPORT.md, Task B).

ROS-independent. Variants of the replay used to test one hypothesis at a time:
contact timing (threshold, hysteresis, stance trimming), the IMU time base,
and the rolling-foot term. The filter core (ekf_core) is unchanged; the
rolling term is applied to the nominal foot positions between steps, with the
same functions the node and ``replay.run_replay`` use.

@author: Andrew Schwebel
"""

from __future__ import annotations

import numpy as np

from state_estimation.contact import is_foot_in_stance
from state_estimation.ekf_core import (
    EkfNoise,
    apply_rolling_foot_motion,
    compute_rotation_from_quaternion,
    get_initial_state,
    update_state_estimate,
)
from state_estimation.evaluation import Trajectory
from state_estimation.replay import MAX_DT, ReplayInputs
from state_estimation.robot_model.go2_constants import FOOT_RADIUS
from state_estimation.robot_model.rolling_contact import compute_rolling_foot_center_velocities_body


#: Gazebo physics step, one IMU message per step, s.
PHYSICS_STEP = 0.001

#: Base y axis; the pitch-only rolling variant keeps only this component of the base angular velocity.
PITCH_AXIS   = np.array( [ 0.0, 1.0, 0.0 ] )


def compute_hysteresis_contact_flags( magnitudes : np.ndarray, on_threshold : float, off_threshold : float ) -> np.ndarray:
    """
    Compute Schmitt-trigger contact flags: enter stance above on, leave below off.

    Parameters
    ----------
    magnitudes : array_like, shape (N, 4)
        Foot force magnitudes, N.
    on_threshold : float
        Swing -> stance threshold, N.
    off_threshold : float
        Stance -> swing threshold, N.

    Returns
    -------
    ndarray of bool, shape (N, 4)
        Stance flags.
    """


    # pseudo-code:
    # c_k = |f_k| > off   if c_{k-1}   else   |f_k| > on


    flags = np.zeros( magnitudes.shape, dtype = bool )
    state = magnitudes[ 0 ] > on_threshold
    for k, row in enumerate( magnitudes ):
        state      = np.where( state, row > off_threshold, row > on_threshold )
        flags[ k ] = state


    return flags


def compute_trimmed_contact_flags( flags : np.ndarray, times : np.ndarray, trim_start : float, trim_end : float ) -> np.ndarray:
    """
    Compute contact flags with the first and last part of each stance treated as swing.

    Parameters
    ----------
    flags : array_like of bool, shape (N, 4)
        Stance flags.
    times : array_like, shape (N,)
        Sample stamps, s.
    trim_start, trim_end : float
        Time removed from the start and the end of each stance, s.

    Returns
    -------
    ndarray of bool, shape (N, 4)
        Trimmed stance flags.
    """


    # pseudo-code:
    # for each stance interval [t0, t1] of each foot: c(t) = c(t) and t0 + trim_start <= t <= t1 - trim_end


    out = flags.copy()
    for i in range( flags.shape[ 1 ] ):
        f     = flags[ :, i ].astype( int )
        edges = np.flatnonzero( np.diff( np.concatenate( [ [ 0 ], f, [ 0 ] ] ) ) )
        for start, end in zip( edges[ ::2 ], edges[ 1::2 ] ):   # stance on [start, end)
            t0, t1         = times[ start ], times[ end - 1 ]
            seg            = slice( start, end )
            out[ seg, i ] &= ( times[ seg ] >= t0 + trim_start ) & ( times[ seg ] <= t1 - trim_end )


    return out


def compute_reconstructed_times( times : np.ndarray, step : float = PHYSICS_STEP, max_lead : float = 0.003 ) -> np.ndarray:
    """
    Compute a rebuilt 1 kHz time base from quantized stamps.

    ros2_control stamps each IMU message with the last /clock value received,
    so stamps repeat (dt = 0) or jump, although one message is produced per
    physics step. Assume +1 step per message; resynchronize when the stamps
    run ahead by more than one step (dropped messages) and never let the
    rebuilt time lead the stamp by more than max_lead.

    Parameters
    ----------
    times : array_like, shape (N,)
        Recorded stamps, s.
    step : float
        Physics step, s.
    max_lead : float
        Largest allowed lead of the rebuilt time over the stamp, s.

    Returns
    -------
    ndarray, shape (N,)
        Rebuilt stamps, s.
    """


    # pseudo-code:
    # t_hat_k = t_hat_{k-1} + h ; if t_k - t_hat_k > h: t_hat_k = t_k ; t_hat_k <= t_k + max_lead


    out      = np.empty_like( times )
    out[ 0 ] = times[ 0 ]
    for k in range( 1, len( times ) ):
        t = out[ k - 1 ] + step
        if times[ k ] - t > step:
            t = times[ k ]
        out[ k ] = min( t, times[ k ] + max_lead )


    return out


def run_replay_variant( inputs               : ReplayInputs,
                        noise                : EkfNoise,
                        contact_flags        : np.ndarray | None = None,
                        times                : np.ndarray | None = None,
                        foot_omega_rel_body  : np.ndarray | None = None,
                        foot_radius          : float             = FOOT_RADIUS,
                        foot_force_threshold : float             = 15.0,
                        foot_force_timeout   : float             = 0.05,
                        pitch_only           : bool              = False ) -> Trajectory:
    """
    Run the replay like replay.run_replay, with optional overrides.

    Parameters
    ----------
    inputs : ReplayInputs
        From replay.build_replay_inputs.
    noise : EkfNoise
        Noise parameters.
    contact_flags : np.ndarray, optional
        Stance flags per sample, (N, 4); default = |f| > threshold.
    times : np.ndarray, optional
        Time base for dt, (N,); default = message stamps.
    foot_omega_rel_body : np.ndarray, optional
        Foot angular velocity relative to the base, (N, 4, 3). If given,
        stance foot positions advance by the pure-rolling centre velocity
        before each step: d_i += R v_c,i dt (nominal state only).
    foot_radius : float
        Foot sphere radius for the rolling term, m.
    foot_force_threshold, foot_force_timeout : float
        Same meaning as the node parameters.
    pitch_only : bool
        Use only the base-y component of the base angular velocity as well
        (the foot-relative rate is masked by the caller), i.e. forward rolling only.

    Returns
    -------
    Trajectory
        Estimate after every processed IMU sample.
    """


    # pseudo-code:
    # same loop as replay.run_replay, with contacts, time base and rolling term replaceable


    t_base = inputs.times if times is None else times
    state, last_time = None, None
    out_t, out_p, out_r, out_v = [], [], [], []
    for k in range( len( inputs.times ) ):
        if not inputs.joints_available[ k ] or np.any( inputs.force_age[ k ] > foot_force_timeout ):
            continue
        contact = ( is_foot_in_stance( inputs.force_magnitudes[ k ], foot_force_threshold )
                    if contact_flags is None else contact_flags[ k ] )
        if state is None:
            quat      = inputs.quaternions_wxyz[ k ]
            state     = get_initial_state( compute_rotation_from_quaternion( quat ), inputs.foot_positions_body[ k ], noise )
            last_time = t_base[ k ]
            continue
        dt        = t_base[ k ] - last_time
        last_time = t_base[ k ]
        if dt <= 0.0 or dt > MAX_DT:
            continue


        if foot_omega_rel_body is not None:
            omega_base = inputs.gyro[ k ] - state.gyro_bias
            if pitch_only:
                omega_base = omega_base * PITCH_AXIS
            v_body = compute_rolling_foot_center_velocities_body( omega_base, foot_omega_rel_body[ k ], state.rotation, foot_radius )
            state  = apply_rolling_foot_motion( state, v_body, contact, dt )


        state = update_state_estimate( state, inputs.accel[ k ], inputs.gyro[ k ], inputs.foot_positions_body[ k ], contact, dt, noise )
        out_t.append( inputs.times[ k ] )
        out_p.append( state.position )
        out_r.append( state.rotation )
        out_v.append( state.rotation.T @ state.velocity )


    return Trajectory( np.array( out_t ), np.array( out_p ), np.array( out_r ), np.array( out_v ) )
