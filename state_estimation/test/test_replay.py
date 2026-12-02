#!/usr/bin/env python3
"""
Created on Tue Dec 01 12:59:19 2026

Tests for the offline replay on synthetic data (no ROS or Pinocchio needed).

Run with ``pytest`` or directly with ``python3 test/test_replay.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.ekf_core import EkfNoise, compute_quaternion_from_rotation  # noqa: E402
from state_estimation.evaluation import compute_path_length  # noqa: E402
from state_estimation.replay import ReplayInputs, run_replay  # noqa: E402
from state_estimation.synthetic_data import run_synthetic_trot  # noqa: E402

STANCE_FORCE, SWING_FORCE = 60.0, 1.0


def get_synthetic_inputs( log ) -> ReplayInputs:
    """Replay inputs from a synthetic log: stance feet push 60 N, swing feet 1 N."""


    n = len( log.times )
    # The filter step k uses IMU sample k and kinematics k+1; shift kinematics to match
    feet = np.concatenate( [ log.foot_positions_body_measured[ 1: ], log.foot_positions_body_measured[ -1: ] ] )
    feet[ 0 ] = log.foot_positions_body_measured[ 0 ]
    contact = np.concatenate( [ log.contact_flags[ :1 ], log.contact_flags[ :-1 ] ] )


    return ReplayInputs(
        times = log.times,
        accel = np.concatenate( [ log.accel_measured[ :1 ], log.accel_measured[ :-1 ] ] ),
        gyro = np.concatenate( [ log.gyro_measured[ :1 ], log.gyro_measured[ :-1 ] ] ),
        quaternions_wxyz = np.array( [ compute_quaternion_from_rotation( r ) for r in log.rotations ] ),
        foot_positions_body = feet,
        force_magnitudes = np.where( contact, STANCE_FORCE, SWING_FORCE ),
        force_age = np.zeros( ( n, 4 ) ),
        joints_available = np.ones( n, dtype = bool ),
    )


def test_replay_tracks_synthetic_trot_with_real_contacts():
    """
    The replay with contact flags from forces tracks the synthetic trot.
    """


    log = run_synthetic_trot( duration = 10.0 )
    estimate = run_replay( get_synthetic_inputs( log ), EkfNoise(), foot_force_threshold = 15.0 )
    true_dist = compute_path_length( log.times, log.positions )
    est_dist = compute_path_length( estimate.times, estimate.positions )
    assert abs( est_dist - true_dist ) / true_dist < 0.05, ( est_dist, true_dist )
    v_true_body = np.einsum( "nji,nj->ni", log.rotations[ 1: ], log.velocities[ 1: ] )
    rmse = np.sqrt( np.mean( np.sum( ( estimate.velocity_body[ 500: ] - v_true_body[ 500: ] ) ** 2, axis = 1 ) ) )
    assert rmse < 0.05, rmse


def test_all_stance_assumption_under_reads_distance():
    """
    Assuming all feet in stance without force data under-reads the distance walked.
    """


    # Known problem 1: with no force data and assume_stance_without_force, every
    # foot is pinned, so the filter thinks the robot barely moves
    log = run_synthetic_trot( duration = 10.0 )
    inputs = get_synthetic_inputs( log )
    stale = ReplayInputs( **{ **inputs.__dict__, "force_age" : np.full( ( len( log.times ), 4 ), np.inf ) } )
    estimate = run_replay( stale, EkfNoise(), assume_stance_without_force = True )
    est_dist = compute_path_length( estimate.times, estimate.positions )
    assert est_dist < 0.5, est_dist
    # and with the default (skip samples) the filter does not run at all
    assert len( run_replay( stale, EkfNoise() ).times ) == 0



def test_no_contact_hold_stops_drift_without_stance():
    """
    With no stance foot, the hold keeps the velocity at zero; without it the accelerometer bias integrates.
    """


    log      = run_synthetic_trot( duration = 4.0 )
    inputs   = get_synthetic_inputs( log )
    lying    = ReplayInputs( **{ **inputs.__dict__,
                                 "accel"            : inputs.accel + np.array( [ 0.1, 0.0, 0.0 ] ),   # uncorrected bias, m/s^2
                                 "force_magnitudes" : np.full( ( len( log.times ), 4 ), SWING_FORCE ) } )


    drifting = run_replay( lying, EkfNoise() )
    held     = run_replay( lying, EkfNoise(), no_contact_hold_time = 0.5 )
    hold_on  = held.times > held.times[ 0 ] + 0.6


    assert np.linalg.norm( drifting.velocity_body[ -1 ] ) > 0.1, drifting.velocity_body[ -1 ]
    assert np.allclose( held.velocity_body[ hold_on ], 0.0, atol = 1e-9 )
    assert np.allclose( held.positions[ hold_on, :2 ], held.positions[ hold_on ][ 0, :2 ], atol = 1e-9 )


if __name__ == "__main__":
    test_replay_tracks_synthetic_trot_with_real_contacts()
    test_all_stance_assumption_under_reads_distance()
    test_no_contact_hold_stops_drift_without_stance()
    print( "All tests passed." )
