#!/usr/bin/env python3
"""
Created on Tue Dec 01 10:54:02 2026

Tests for the ground-truth differentiator (no ROS or Gazebo needed).

Run with ``pytest`` or directly with ``python3 test/test_ground_truth.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.ekf_core import compute_quaternion_from_rotation, compute_so3_exp  # noqa: E402
from state_estimation.ground_truth import (  # noqa: E402
    GroundTruthDifferentiator,
    PoseSample,
    get_base_pose_from_entities,
)


def test_central_difference_recovers_constant_twist() -> None:
    """
    Central differences of ground-truth poses recover a constant body twist.

    Ten poses at 60 Hz of a base moving at 0.3 m/s along world x while yawing
    at 0.5 rad/s give eight twist samples (the first two poses only fill the
    window), each with the world velocity ( 0.3, 0, 0 ) m/s and the body
    angular velocity ( 0, 0, 0.5 ) rad/s.
    """


    # pseudo-code:
    # for k = 0 .. 9: t = k / 60, feed pose ( p = ( 0.3 t, 0, 0.3 ), R = Exp( ( 0, 0, 0.5 t ) ) )
    # expect 8 samples; last: v_w = ( 0.3, 0, 0 ), w_b = ( 0, 0, 0.5 ), v_b = R^T v_w


    # Base moves at 0.3 m/s along world x while yawing at 0.5 rad/s
    diff = GroundTruthDifferentiator()
    out  = []
    for k in range( 10 ):
        t      = k / 60.0
        rot    = compute_so3_exp( np.array( [ 0.0, 0.0, 0.5 * t ] ) )
        sample = diff.update_with_pose( PoseSample( t, np.array( [ 0.3 * t, 0.0, 0.3 ] ), rot ) )
        if sample is not None:
            out.append( sample )


    assert len( out ) == 8


    last = out[ -1 ]


    assert np.allclose( last.velocity_world, [ 0.3, 0.0, 0.0 ], atol = 1e-9 )
    assert np.allclose( last.angular_velocity_body, [ 0.0, 0.0, 0.5 ], atol = 1e-9 )
    assert np.allclose( last.velocity_body, last.rotation.T @ last.velocity_world )


def test_duplicate_and_gap_handling() -> None:
    """
    Duplicate stamps are ignored and a gap longer than max_gap restarts the differentiator.
    """


    # pseudo-code:
    # max_gap = 0.2 s
    # feed stamps 0.0, 0.0 (duplicate), 0.1, 1.0 (gap 0.9 s > max_gap)
    # expect no sample from any of them


    diff = GroundTruthDifferentiator( max_gap = 0.2 )
    rot  = np.eye( 3 )


    assert diff.update_with_pose( PoseSample( 0.0, np.zeros( 3 ), rot ) ) is None
    assert diff.update_with_pose( PoseSample( 0.0, np.zeros( 3 ), rot ) ) is None  # duplicate stamp
    assert diff.update_with_pose( PoseSample( 0.1, np.zeros( 3 ), rot ) ) is None
    assert diff.update_with_pose( PoseSample( 1.0, np.zeros( 3 ), rot ) ) is None  # gap restarts window


def test_link_pose_composed_with_model_pose() -> None:
    """
    A link pose relative to the model is composed with the model pose into the world frame.

    The model sits at ( 1, 2, 0.3 ) m yawed +90 deg, so the link offset
    ( 0.1, 0, 0 ) m in the model frame is ( 0, 0.1, 0 ) m in the world,
    giving ( 1, 2.1, 0.3 ) m.
    """


    # pseudo-code:
    # model: p_m = ( 1, 2, 0.3 ), R_m = Exp( ( 0, 0, pi / 2 ) ); link: p_l = ( 0.1, 0, 0 ), R_l = I
    # expect p = p_m + R_m p_l = ( 1, 2.1, 0.3 ), R = R_m R_l = R_m
    # expect no pose when the model is missing


    yaw90    = compute_so3_exp( np.array( [ 0.0, 0.0, np.pi / 2 ] ) )
    entities = {
        "robot" : ( np.array( [ 1.0, 2.0, 0.3 ] ), compute_quaternion_from_rotation( yaw90 ) ),
        "base"  : ( np.array( [ 0.1, 0.0, 0.0 ] ), np.array( [ 1.0, 0.0, 0.0, 0.0 ] ) ),
    }


    position, rotation = get_base_pose_from_entities( entities )


    assert np.allclose( position, [ 1.0, 2.1, 0.3 ] )
    assert np.allclose( rotation, yaw90 )
    assert get_base_pose_from_entities( {}, "robot" ) is None


if __name__ == "__main__":
    test_central_difference_recovers_constant_twist()
    test_duplicate_and_gap_handling()
    test_link_pose_composed_with_model_pose()

    print( "All tests passed." )
