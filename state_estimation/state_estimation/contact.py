"""
Created on Tue Dec 01 10:50:10 2026

Foot contact detection from per-foot force/torque sensors.

ROS-independent. The Go2 simulation has one force/torque sensor on each foot's
fixed joint; a foot is in stance when the force magnitude exceeds a threshold.

@author: Andrew Schwebel
"""

from __future__ import annotations

import numpy as np

from state_estimation.robot_model.go2_constants import NUM_FEET


def compute_force_magnitude( force : np.ndarray ) -> float:
    """
    Compute the magnitude of a force vector.

    Parameters
    ----------
    force : array_like, shape (3,)
        f = (f_x, f_y, f_z) in any frame, N.

    Returns
    -------
    float
        |f|, N. Frame-independent, so the sensor frame does not matter.
    """


    # pseudo-code:
    # |f| = sqrt( f_x^2 + f_y^2 + f_z^2 )


    return float( np.linalg.norm( force ) )


def is_foot_in_stance( force_magnitudes : np.ndarray, threshold : float ) -> np.ndarray:
    """
    Determine whether each foot is in stance by thresholding its force magnitude.

    Parameters
    ----------
    force_magnitudes : array_like, shape (4,)
        |f_i| for FL, FR, RL, RR, N.
    threshold : float
        Stance threshold, N.

    Returns
    -------
    ndarray of bool, shape (4,)
        contact_i = |f_i| > threshold.
    """


    # pseudo-code:
    # contact_i = |f_i| > threshold


    return np.asarray( force_magnitudes, dtype = float ).reshape( NUM_FEET ) > threshold


def is_foot_force_stale( last_force_times : np.ndarray, now : float, timeout : float ) -> np.ndarray:
    """
    Determine whether each foot's force reading is missing or older than a timeout.

    Parameters
    ----------
    last_force_times : array_like, shape (4,)
        Stamp of the latest force message per foot, s. NaN if none yet.
    now : float
        Current stamp (e.g. the IMU message stamp), s.
    timeout : float
        Maximum accepted age, s.

    Returns
    -------
    ndarray of bool, shape (4,)
        stale_i = (t_i is NaN) or (now - t_i > timeout).
    """


    # pseudo-code:
    # stale_i = isnan( t_i ) or ( now - t_i > timeout )


    times = np.asarray( last_force_times, dtype = float )
    with np.errstate( invalid = "ignore" ):


        return np.isnan( times ) | ( now - times > timeout )
