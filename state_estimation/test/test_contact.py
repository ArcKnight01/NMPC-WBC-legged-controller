#!/usr/bin/env python3
"""
Created on Tue Dec 01 10:50:10 2026

Tests for foot contact detection and command schedules (no ROS needed).

Run with ``pytest`` or directly with ``python3 test/test_contact.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.contact import compute_force_magnitude, is_foot_force_stale, is_foot_in_stance  # noqa: E402
from state_estimation.gait_commands import build_schedule, compute_ly_for_speed, compute_schedule_duration, get_command_at  # noqa: E402


def test_go2_forward_stick_scale() -> None:
    """Check that 0.5 m/s is full stick on the Go2 OCS2 command path."""


    assert compute_ly_for_speed( 0.25 ) == 0.5
    assert compute_ly_for_speed( 0.5 ) == 1.0
    assert compute_ly_for_speed( 0.75 ) == 1.0
    assert compute_ly_for_speed( -0.75 ) == -1.0


def test_force_magnitude_is_frame_independent() -> None:
    """
    The contact force magnitude is the Euclidean norm, independent of the sensor frame.

    The expected 5.0 N is the 3-4-5 right triangle, placed once in the x-y plane
    and once in the y-z plane with a sign flip.
    """


    # pseudo-code:
    # |( 3, 4, 0 )|  = 5
    # |( 0, -3, 4 )| = 5


    assert np.isclose( compute_force_magnitude( np.array( [ 3.0, 4.0, 0.0 ] ) ), 5.0 )
    assert np.isclose( compute_force_magnitude( np.array( [ 0.0, -3.0, 4.0 ] ) ), 5.0 )


def test_contact_flags_threshold() -> None:
    """
    A foot is in stance only when its force magnitude exceeds the threshold.

    With a 15 N threshold, the 60 N and 75 N feet are in stance and the 1.2 N
    and 1.0 N feet are in swing.
    """


    # pseudo-code:
    # flags = |f| > 15 N for |f| = ( 60, 1.2, 1.0, 75 )
    # expect flags = ( True, False, False, True )


    flags = is_foot_in_stance( np.array( [ 60.0, 1.2, 1.0, 75.0 ] ), 15.0 )


    assert flags.tolist() == [ True, False, False, True ]


def test_stale_feet() -> None:
    """
    Feet with no force message, or one older than the timeout, are stale.

    At now = 1.0 s with a 0.05 s timeout the ages are 0, missing (NaN), 0.1 s
    and 0.01 s, so only the second and third feet are stale.
    """


    # pseudo-code:
    # stale_i = isnan( t_i ) or ( now - t_i > timeout ), t = ( 1.0, NaN, 0.9, 0.99 ), now = 1.0, timeout = 0.05
    # expect stale = ( False, True, True, False )


    stale = is_foot_force_stale( np.array( [ 1.0, np.nan, 0.9, 0.99 ] ), now = 1.0, timeout = 0.05 )


    assert stale.tolist() == [ False, True, True, False ]


def test_schedule_command_is_pulsed() -> None:
    """
    The square schedule pulses command 2, then releases it, has four turns and ends.
    """


    # pseudo-code:
    # segments = build_schedule( "square" )
    # expect command( 0.1 s ) = 2, command( 1.0 s ) = 0
    # expect no segment after the schedule duration
    # expect four segments named turn_*


    segments = build_schedule( "square" )


    # first segment sends command 2 briefly, then 0
    assert get_command_at( segments, 0.1 )[ 1 ] == 2
    assert get_command_at( segments, 1.0 )[ 1 ] == 0
    assert get_command_at( segments, compute_schedule_duration( segments ) + 1.0 )[ 0 ] is None
    assert sum( 1 for s in segments if s.name.startswith( "turn_" ) ) == 4


if __name__ == "__main__":
    test_force_magnitude_is_frame_independent()
    test_contact_flags_threshold()
    test_stale_feet()
    test_schedule_command_is_pulsed()

    print( "All tests passed." )
