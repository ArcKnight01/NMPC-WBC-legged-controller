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

from state_estimation.contact import is_foot_in_stance, compute_force_magnitude, is_foot_force_stale  # noqa: E402
from state_estimation.gait_commands import get_command_at, build_schedule, compute_schedule_duration  # noqa: E402


def test_force_magnitude_is_frame_independent():
    """
    The contact force magnitude is the Euclidean norm, independent of the sensor frame.
    """


    assert np.isclose( compute_force_magnitude( np.array( [ 3.0, 4.0, 0.0 ] ) ), 5.0 )
    assert np.isclose( compute_force_magnitude( np.array( [ 0.0, -3.0, 4.0 ] ) ), 5.0 )


def test_contact_flags_threshold():
    """
    A foot is in stance only when its force magnitude exceeds the threshold.
    """


    flags = is_foot_in_stance( np.array( [ 60.0, 1.2, 1.0, 75.0 ] ), 15.0 )
    assert flags.tolist() == [ True, False, False, True ]


def test_stale_feet():
    """
    Feet with no force message, or one older than the timeout, are stale.
    """


    stale = is_foot_force_stale( np.array( [ 1.0, np.nan, 0.9, 0.99 ] ), now = 1.0, timeout = 0.05 )
    assert stale.tolist() == [ False, True, True, False ]


def test_schedule_command_is_pulsed():
    """
    The square schedule pulses command 2, then releases it, has four turns and ends.
    """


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
