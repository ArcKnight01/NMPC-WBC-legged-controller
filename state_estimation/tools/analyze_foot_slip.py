#!/usr/bin/env python3
"""
Created on Tue Dec 01 14:36:39 2026

Separate foot rolling from foot slip during stance, using ground truth (REPORT.md, Task B, hypothesis 3).

Usage
-----
python3 tools/analyze_foot_slip.py <bag_dir> [...]

For each stance phase (|f| > 15 N for > 100 ms) of each foot:
    c(t) = p_gt(t) + R_gt(t) s_i(t)              true foot-sphere centre (world)
    dc_meas = c(end) - c(start)
    dc_roll = sum_k R_k (w_foot,k x r R_k^T e_z) dt   pure-rolling prediction
    slip    = dc_meas - dc_roll                   motion of the ground contact point
Reports totals projected on the direction of base travel during each stance,
as % of that travel. The filter assumes dc = 0.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from investigate_distance_bias import load_case  # noqa: E402
from replay_bag import DEFAULT_URDF  # noqa: E402
from state_estimation.evaluation import get_trajectory_at  # noqa: E402
from state_estimation.robot_model.go2_constants import FOOT_RADIUS  # noqa: E402
from state_estimation.robot_model.rolling_contact import compute_rolling_foot_center_velocities_body  # noqa: E402


#: Stance phases shorter than this are touchdown bounces and are ignored, s.
MIN_STANCE_S = 0.1


def run_slip_analysis( bag : str ) -> dict:
    """
    Sum measured foot-centre drift, rolling prediction and slip over every stance phase of one bag.

    Parameters
    ----------
    bag : str
        Bag directory.

    Returns
    -------
    dict
        Base travel, drift along travel, rolling prediction, slip along and |slip| across travel (m), and the count.
    """


    # pseudo-code:
    # see the module docstring; per bag:
    # keep samples with t0 + 3 s < t < t1 ;  contact_i = | f_i | > 15 N
    # for each foot i and each stance phase [ a, b ) longer than MIN_STANCE_S:
    #     c = p_gt + R_gt s_i  at a and b - 1 ;  dc_meas = c( b - 1 ) - c( a )
    #     dc_roll = sum_k R_k v_c,body,k dt_k   (rolling foot-centre velocity)
    #     d = p_gt,xy( b - 1 ) - p_gt,xy( a ) ;  skip if | d | < 1 mm ;  u = d / | d | ,  n = u rotated by +90 deg
    #     travel += | d | ,  meas += dc_meas,xy . u ,  roll += dc_roll,xy . u
    #     slip += ( dc_meas - dc_roll )_xy . u ,  slip_lat += | ( dc_meas - dc_roll )_xy . n | ,  n_phases += 1


    inputs, omega, truth, ( t0, t1 ) = load_case( bag, DEFAULT_URDF )
    sel     = ( inputs.times > t0 + 3.0 ) & ( inputs.times < t1 )   # walking part of the window
    idx     = np.flatnonzero( sel )
    times   = inputs.times[ idx ]
    gt      = get_trajectory_at( truth, times )
    contact = inputs.force_magnitudes[ idx ] > 15.0
    gyro    = inputs.gyro[ idx ]
    dt      = np.diff( times, append = times[ -1 ] )
    totals  = { "travel" : 0.0, "meas" : 0.0, "roll" : 0.0, "slip" : 0.0, "slip_lat" : 0.0, "n" : 0 }


    for i in range( 4 ):
        f     = contact[ :, i ].astype( int )
        edges = np.flatnonzero( np.diff( np.concatenate( [ [ 0 ], f, [ 0 ] ] ) ) )
        for a, b in zip( edges[ ::2 ], edges[ 1::2 ] ):
            if times[ b - 1 ] - times[ a ] < MIN_STANCE_S:
                continue
            c       = gt.positions[ [ a, b - 1 ] ] + np.einsum( "nij,nj->ni", gt.rotations[ [ a, b - 1 ] ],
                                                                inputs.foot_positions_body[ idx[ [ a, b - 1 ] ], i ] )
            dc_meas = c[ 1 ] - c[ 0 ]
            roll    = np.zeros( 3 )
            for k in range( a, b - 1 ):
                v_body = compute_rolling_foot_center_velocities_body( gyro[ k ], omega[ idx[ k ] ][ i:i + 1 ], gt.rotations[ k ], FOOT_RADIUS )[ 0 ]
                roll  += gt.rotations[ k ] @ v_body * dt[ k ]
            travel = gt.positions[ b - 1, :2 ] - gt.positions[ a, :2 ]
            dist   = np.linalg.norm( travel )
            if dist < 1e-3:
                continue
            u = travel / dist
            n = np.array( [ -u[ 1 ], u[ 0 ] ] )
            totals[ "travel" ]   += dist
            totals[ "meas" ]     += dc_meas[ :2 ] @ u
            totals[ "roll" ]     += roll[ :2 ] @ u
            totals[ "slip" ]     += ( dc_meas - roll )[ :2 ] @ u
            totals[ "slip_lat" ] += abs( ( dc_meas - roll )[ :2 ] @ n )
            totals[ "n" ]        += 1


    return totals


def main() -> None:
    """Print the slip analysis for every bag on the command line."""


    # pseudo-code:
    # for each bag in sys.argv[ 1: ]:  t = run_slip_analysis( bag )
    #     print drift, rolling prediction and slip as % of the base travel t[ "travel" ]


    for bag in sys.argv[ 1: ]:
        t  = run_slip_analysis( bag )
        tr = t[ "travel" ]

        print( f"{os.path.basename( bag.rstrip( '/' ) )}: {t['n']} stance phases, base travel {tr:.2f} m | "
               f"foot-centre drift along travel {100 * t['meas'] / tr:+.2f} % | rolling predicts {100 * t['roll'] / tr:+.2f} % "
               f"| residual slip {100 * t['slip'] / tr:+.2f} % along, {100 * t['slip_lat'] / tr:.2f} % |lateral|" )


if __name__ == "__main__":
    main()
