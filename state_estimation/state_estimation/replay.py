"""
Created on Tue Dec 01 12:59:19 2026

Offline replay of recorded sensor data through the EKF.

ROS-independent. Mirrors ``state_estimation_node``: per-sample IMU
propagation with stance-conditioned corrections at stamp-based ticks
(imu_propagation every_sample, kinematic_update stance, as the node since
2026-12-09), or the earlier one predict/correct cycle per kept IMU sample
(at_tick and all, this module's defaults so older replays reproduce), using the latest joint state and foot forces at or
before the IMU stamp, the same contact threshold and staleness rule, the same
initialization (IMU orientation + kinematics), and the same dt guard.
Unlike the live node, the replay never drops IMU samples (the live Python
node keeps about 70 % of the 1 kHz stream, see REPORT.md). The no-contact
hold (no_contact_hold_time) is off by default here, so replays of older runs
reproduce their results; pass the node's value to mirror it.

The expensive per-sample inputs (forward kinematics, contact flags) are
computed once by ``build_replay_inputs`` and can be reused across many noise
settings while tuning.

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from state_estimation.contact import is_foot_in_stance
from state_estimation.ekf_core import (
    EkfNoise,
    OrientationSource,
    ERROR_DIM,
    IDX_P,
    IDX_TH,
    apply_imu_prediction,
    apply_rolling_foot_motion,
    compute_kinematics_measurement_noise,
    compute_rotation_from_quaternion,
    correct_state_at_tick,
    get_initial_state,
    get_reinitialized_state,
    get_valid_stance_flags,
    update_state_estimate,
    update_state_with_imu_orientation,
    update_state_with_kinematics,
)
from state_estimation.evaluation import Trajectory
from state_estimation.robot_model.forward_kinematics import (
    compute_foot_angular_velocities_body, compute_foot_positions_body, compute_foot_velocities_body, compute_leg_jacobians_body,
)
from state_estimation.robot_model.go2_constants import NUM_FEET
from state_estimation.robot_model.rolling_contact import compute_rolling_foot_center_velocities_body


#: Largest IMU time step propagated, the same guard as the node, s.
MAX_DT                = 0.1

#: IMU quaternion norm below which the orientation is treated as unset (identity).
MIN_QUATERNION_NORM   = 0.5


@dataclass( frozen = True )
class ReplayInputs:
    """Per-IMU-sample filter inputs.

    Attributes
    ----------
    times : np.ndarray
        IMU stamps, (N,).
    accel, gyro : np.ndarray
        IMU samples, body frame, (N, 3).
    quaternions_wxyz : np.ndarray
        IMU orientation, (N, 4): initialization, the no-contact hold, and the
        measurement update when orientation_source is not FILTER.
    foot_positions_body : np.ndarray
        Forward kinematics from the latest joint state, (N, 4, 3).
    force_magnitudes : np.ndarray
        Latest |f| per foot, (N, 4).
    force_age : np.ndarray
        t_imu - t_force per foot, s, (N, 4); inf before the first force.
    joints_available : np.ndarray
        True once a joint state has arrived, (N,).
    foot_angular_velocities_body : np.ndarray | None
        Foot angular velocity relative to the base from the latest joint
        state, base axes, rad/s, (N, 4, 3); None if the bag has no joint
        velocities. Used by the rolling-foot term.
    leg_jacobians_body : np.ndarray | None
        J_j,i from the latest joint state, m/rad, (N, 4, 3, 3); for
        kinematic_update stance.
    foot_velocities_body : np.ndarray | None
        r_dot_i = J_j,i q_dot_i from the latest joint state, m/s, (N, 4, 3);
        None if the bag has no joint velocities (the slip test then sees zero
        leg velocity).
    """

    #: IMU stamps, s, shape (N,).
    times                        : np.ndarray

    #: IMU linear acceleration, base frame, shape (N, 3).
    accel                        : np.ndarray

    #: IMU angular velocity, base frame, shape (N, 3).
    gyro                         : np.ndarray

    #: IMU orientation (w, x, y, z), shape (N, 4): initialization, the no-contact hold, and the orientation update.
    quaternions_wxyz             : np.ndarray

    #: Forward-kinematics foot positions from the latest joint state, base frame, shape (N, 4, 3).
    foot_positions_body : np.ndarray

    #: Latest contact-force magnitude |f| per foot, N, shape (N, 4).
    force_magnitudes             : np.ndarray

    #: Force age t_imu - t_force per foot, s, shape (N, 4); inf before the first force.
    force_age                    : np.ndarray

    #: True once a joint state has arrived, shape (N,).
    joints_available             : np.ndarray

    #: Foot angular velocity relative to the base, rad/s, base axes, shape (N, 4, 3); None without joint velocities.
    foot_angular_velocities_body : np.ndarray | None = None

    #: Leg Jacobians J_j,i from the latest joint state, m/rad, shape (N, 4, 3, 3); for kinematic_update stance.
    leg_jacobians_body           : np.ndarray | None = None

    #: Foot velocities r_dot_i = J_j,i q_dot_i, m/s, base frame, shape (N, 4, 3); None without joint velocities.
    foot_velocities_body         : np.ndarray | None = None


def get_latest_indices( sample_times : np.ndarray, query_times : np.ndarray ) -> np.ndarray:
    """
    Get the index of the latest sample at or before each query time.

    Parameters
    ----------
    sample_times : array_like, shape (M,)
        Sorted sample stamps, s.
    query_times : array_like, shape (N,)
        Query stamps, s.

    Returns
    -------
    ndarray of int, shape (N,)
        idx_k = max{ j : t_j <= q_k }, or -1 if none.
    """


    # pseudo-code:
    # idx_k = max{ j : t_j <= q_k }


    return np.searchsorted( sample_times, query_times, side = "right" ) - 1


def build_replay_inputs( run : Any, kinematics : Any, t_end : float | None = None ) -> ReplayInputs:
    """
    Build per-IMU-sample inputs from a bag_reader.RunLog.

    Parameters
    ----------
    run : bag_reader.RunLog
        Recorded sensors (typed Any: this core module does not import the ROS bag reader).
    kinematics : robot_model.urdf_model.LegKinematicsModel
        Loaded Pinocchio model.
    t_end : float, optional
        Ignore IMU samples after this stamp.

    Returns
    -------
    ReplayInputs
        Inputs aligned to the IMU samples.
    """


    # pseudo-code:
    # for each IMU stamp t: latest joint state -> FK feet, leg Jacobians (and foot angular and linear velocities, if recorded) ;
    #                       latest force per foot -> |f|, age = t - t_f


    keep  = np.ones( len( run.imu_times ), dtype = bool ) if t_end is None else run.imu_times <= t_end
    times = run.imu_times[ keep ]


    joint_idx = get_latest_indices( run.joint_times, times )
    fk_cache  = {}
    feet      = np.zeros( ( len( times ), NUM_FEET, 3 ) )
    for k, j in enumerate( joint_idx ):
        if j < 0:
            continue
        if j not in fk_cache:
            fk_cache[ j ] = compute_foot_positions_body( kinematics, dict( zip( run.joint_names, run.joint_positions[ j ] ) ) )
        feet[ k ] = fk_cache[ j ]


    jacobian_cache = {}
    jacobians      = np.zeros( ( len( times ), NUM_FEET, 3, 3 ) )
    for k, j in enumerate( joint_idx ):
        if j < 0:
            continue
        if j not in jacobian_cache:
            jacobian_cache[ j ] = compute_leg_jacobians_body( kinematics, dict( zip( run.joint_names, run.joint_positions[ j ] ) ) )
        jacobians[ k ] = jacobian_cache[ j ]


    has_joint_velocities = run.joint_velocities is not None
    velocity_cache       = {}
    foot_velocities      = np.zeros( ( len( times ), NUM_FEET, 3 ) ) if has_joint_velocities else None
    for k, j in enumerate( joint_idx if has_joint_velocities else [] ):
        if j < 0:
            continue
        if j not in velocity_cache:
            velocity_cache[ j ] = compute_foot_velocities_body( kinematics,
                                                                dict( zip( run.joint_names, run.joint_positions[ j ] ) ),
                                                                dict( zip( run.joint_names, run.joint_velocities[ j ] ) ) )
        foot_velocities[ k ] = velocity_cache[ j ]


    omega_cache          = {}
    omega                = np.zeros( ( len( times ), NUM_FEET, 3 ) ) if has_joint_velocities else None
    for k, j in enumerate( joint_idx if has_joint_velocities else [] ):
        if j < 0:
            continue
        if j not in omega_cache:
            omega_cache[ j ] = compute_foot_angular_velocities_body( kinematics,
                                                                     dict( zip( run.joint_names, run.joint_positions[ j ] ) ),
                                                                     dict( zip( run.joint_names, run.joint_velocities[ j ] ) ) )
        omega[ k ] = omega_cache[ j ]


    mags = np.zeros( ( len( times ), NUM_FEET ) )
    age  = np.full( ( len( times ), NUM_FEET ), np.inf )
    for i in range( NUM_FEET ):
        if len( run.force_times[ i ] ) == 0:
            continue
        idx            = get_latest_indices( run.force_times[ i ], times )
        ok             = idx >= 0
        mags[ ok, i ]  = np.linalg.norm( run.force_vectors[ i ][ idx[ ok ] ], axis = 1 )
        age[ ok, i ]   = times[ ok ] - run.force_times[ i ][ idx[ ok ] ]


    return ReplayInputs( times                        = times,
                         accel                        = run.imu_accel[ keep ],
                         gyro                         = run.imu_gyro[ keep ],
                         quaternions_wxyz             = run.imu_quaternions_wxyz[ keep ],
                         foot_positions_body          = feet,
                         force_magnitudes             = mags,
                         force_age                    = age,
                         joints_available             = joint_idx >= 0,
                         foot_angular_velocities_body = omega,
                         leg_jacobians_body           = jacobians,
                         foot_velocities_body         = foot_velocities )


def run_replay( inputs                      : ReplayInputs,
                noise                       : EkfNoise,
                foot_force_threshold        : float = 15.0,
                foot_force_timeout          : float = 0.05,
                assume_stance_without_force : bool  = False,
                imu_decimation              : int   = 1,
                rolling_foot_radius         : float = 0.0,
                no_contact_hold_time        : float = 0.0,
                orientation_source          : OrientationSource = OrientationSource.FILTER,
                imu_propagation             : str   = "at_tick",
                kinematic_update            : str   = "all",
                imu_decimation_mode         : str   = "count",
                imu_period                  : float = 0.001,
                joint_position_noise        : float = 0.01,
                joint_velocity_noise        : float = 0.05,
                slip_velocity_noise         : float = 0.15,
                slip_gate                   : float = 7.81,
                diagnostics                 : list | None = None ) -> Trajectory:
    """
    Run the filter over precomputed inputs.

    Parameters
    ----------
    inputs : ReplayInputs
        From build_replay_inputs.
    noise : EkfNoise
        Noise parameters to evaluate.
    foot_force_threshold, foot_force_timeout, assume_stance_without_force, imu_decimation, rolling_foot_radius, no_contact_hold_time
        Same meaning as the node parameters (0 turns the last two off). The
        rolling-foot term needs inputs.foot_angular_velocities_body.
    orientation_source : OrientationSource
        Same as the node parameter: FILTER (default), IMU_TILT or IMU_FULL.
    imu_propagation, kinematic_update, imu_decimation_mode, imu_period
        Same as the node parameters. The defaults ( at_tick, all, count ) are
        the node's behaviour before 2026-12-09; pass every_sample, stance and
        stamp to mirror the node now.
    joint_position_noise, joint_velocity_noise, slip_velocity_noise, slip_gate
        Same as the node parameters (kinematic_update stance).
    diagnostics : list, optional
        When given, one ( t, NIS_kin, dof_kin, valid_flags, P_pose ) tuple is
        appended per tick with kinematic_update stance; P_pose is the 6 x 6
        ( position, rotation ) covariance, for the NEES against ground truth.

    Returns
    -------
    Trajectory
        Estimate after every correction tick (pose in odom, velocity in
        the base frame), the same quantities the node publishes.
    """


    # pseudo-code:
    # for each IMU sample k with joints available:
    #     contact = |f| > threshold, unless any foot's force is missing/stale
    #     every_sample: dt = t_k - t_last ; skip if dt <= 0 ; dt > MAX_DT restarts the tick time ; x = apply_imu_prediction( x, imu_k, contact, dt )
    #     tick = first sample, or is_imu_sample_due( t_k, t_tick, N, T ) ( stamp ), or every Nth sample ( count ); not a tick: next
    #     first: init ; else dt_tick = t_k - t_tick ; skip if dt_tick <= 0 or dt_tick > MAX_DT
    #     if no stance foot for longer than the hold time: x = reinitialized( x, R_imu, s_k ) ; output ; next
    #     if r > 0: v_c = rolling centre velocity( w_m - b_g, w_rel_k, R, r ) ; d_i += R v_c,i dt for stance feet
    #     stance: ( at_tick: x = apply_imu_prediction( x, imu_k, contact, dt_tick ) )
    #             c_valid = get_valid_stance_flags( x, w_m, s_k, r_dot_k, J_k, contact ) ; R_KF = compute_kinematics_measurement_noise( J_k )
    #             x, eta, m = correct_state_at_tick( x, s_k, c_valid, c_valid_prev, R_KF [, R_imu_k, orientation_source] )
    #     all:    at_tick: x = update_state_estimate( x, imu_k, s_k, contact, dt_tick [, R_imu_k, orientation_source] )
    #             every_sample: x = update_state_with_kinematics( x, s_k ) [, update_state_with_imu_orientation( x, R_imu_k ) ]


    if imu_propagation not in ( "every_sample", "at_tick" ) or kinematic_update not in ( "stance", "all" ) or imu_decimation_mode not in ( "count", "stamp" ):
        raise ValueError( "imu_propagation every_sample | at_tick, kinematic_update stance | all, imu_decimation_mode count | stamp" )
    is_every_sample   = imu_propagation == "every_sample"
    state             = None
    last_time         = None
    last_tick_time    = None
    last_contact_time = None
    previous_valid    = np.zeros( NUM_FEET, dtype = bool )
    count             = 0
    out_t, out_p, out_r, out_v = [], [], [], []
    for k in range( len( inputs.times ) ):
        if not inputs.joints_available[ k ]:
            continue

        # contact = |f| > threshold, unless any foot's force is missing/stale
        if np.any( inputs.force_age[ k ] > foot_force_timeout ):
            if not assume_stance_without_force:
                continue
            contact = np.ones( NUM_FEET, dtype = bool )
        else:
            contact = is_foot_in_stance( inputs.force_magnitudes[ k ], foot_force_threshold )
        count += 1
        stamp  = inputs.times[ k ]
        if state is not None and is_every_sample:
            dt = stamp - last_time
            if dt <= 0.0:
                continue
            last_time = stamp
            if dt > MAX_DT:
                last_tick_time = stamp
                continue
            state = apply_imu_prediction( state, inputs.accel[ k ], inputs.gyro[ k ], contact, dt, noise )
        is_tick = ( state is None or ( stamp - last_tick_time >= ( imu_decimation - 0.5 ) * imu_period if imu_decimation_mode == "stamp"
                                       else count % imu_decimation == 0 ) )   # stamp: is_imu_sample_due of the node
        if not is_tick:
            continue


        if state is None:
            quat              = inputs.quaternions_wxyz[ k ]
            rotation          = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else np.eye( 3 )
            state             = get_initial_state( rotation, inputs.foot_positions_body[ k ], noise )
            last_time         = stamp
            last_tick_time    = stamp
            last_contact_time = stamp
            continue
        dt             = stamp - last_tick_time
        last_tick_time = stamp
        if not is_every_sample:
            last_time = stamp
        if dt <= 0.0 or dt > MAX_DT:
            continue


        if np.any( contact ):
            last_contact_time = stamp
        if no_contact_hold_time > 0.0 and stamp - last_contact_time > no_contact_hold_time:
            quat     = inputs.quaternions_wxyz[ k ]
            rotation = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else state.rotation
            state    = get_reinitialized_state( state, rotation, inputs.foot_positions_body[ k ], noise )
            out_t.append( stamp )
            out_p.append( state.position )
            out_r.append( state.rotation )
            out_v.append( state.rotation.T @ state.velocity )
            continue


        if rolling_foot_radius > 0.0:
            foot_center_velocities = compute_rolling_foot_center_velocities_body( inputs.gyro[ k ] - state.gyro_bias,
                                                                                  inputs.foot_angular_velocities_body[ k ],
                                                                                  state.rotation,
                                                                                  rolling_foot_radius )
            state                  = apply_rolling_foot_motion( state, foot_center_velocities, contact, dt )


        rotation_measured = compute_rotation_from_quaternion( inputs.quaternions_wxyz[ k ] ) if orientation_source != OrientationSource.FILTER else None
        if kinematic_update == "stance":
            if not is_every_sample:
                state = apply_imu_prediction( state, inputs.accel[ k ], inputs.gyro[ k ], contact, dt, noise )
            foot_velocities = ( inputs.foot_velocities_body[ k ] if inputs.foot_velocities_body is not None
                                else np.zeros( ( NUM_FEET, 3 ) ) )
            valid_flags     = get_valid_stance_flags( state, inputs.gyro[ k ], inputs.foot_positions_body[ k ], foot_velocities,
                                                      inputs.leg_jacobians_body[ k ], contact, joint_velocity_noise, slip_velocity_noise, slip_gate )
            kinematic_noise = compute_kinematics_measurement_noise( inputs.leg_jacobians_body[ k ], noise.kinematics_noise, joint_position_noise )
            state, nis, dof = correct_state_at_tick( state, inputs.foot_positions_body[ k ], valid_flags, previous_valid, kinematic_noise, noise,
                                                     rotation_measured, orientation_source )
            previous_valid  = valid_flags
            if diagnostics is not None:
                pose_rows = np.r_[ np.arange( ERROR_DIM )[ IDX_P ], np.arange( ERROR_DIM )[ IDX_TH ] ]
                diagnostics.append( ( stamp, nis, dof, valid_flags, state.covariance[ np.ix_( pose_rows, pose_rows ) ] ) )
        elif not is_every_sample:
            state = update_state_estimate( state, inputs.accel[ k ], inputs.gyro[ k ], inputs.foot_positions_body[ k ], contact, dt, noise,
                                           rotation_measured, orientation_source )
        else:
            state = update_state_with_kinematics( state, inputs.foot_positions_body[ k ], noise )   # already propagated: corrections only
            if orientation_source != OrientationSource.FILTER and rotation_measured is not None:
                state = update_state_with_imu_orientation( state, rotation_measured, orientation_source, noise )
        out_t.append( stamp )
        out_p.append( state.position )
        out_r.append( state.rotation )
        out_v.append( state.rotation.T @ state.velocity )


    return Trajectory( np.array( out_t ), np.array( out_p ), np.array( out_r ), np.array( out_v ) )
