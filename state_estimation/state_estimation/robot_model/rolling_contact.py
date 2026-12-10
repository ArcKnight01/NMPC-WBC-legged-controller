"""
Created on Tue Dec 01 14:36:39 2026

Rolling-contact geometry of the Go2 foot spheres.

The point the leg kinematics measure is the centre of the foot sphere, not
the ground contact point. When a stance foot rolls without slipping, the
centre moves by w_foot x ( r z ) per unit time, where w_foot is the foot's
angular velocity in the world and z the ground normal (REPORT.md, Task B).

ROS-independent and Pinocchio-independent: NumPy only.

@author: Andrew Schwebel
"""

from __future__ import annotations

import numpy as np


def compute_rolling_foot_center_velocities_body( omega_base_body          : np.ndarray,
                                                 omega_foot_relative_body : np.ndarray,
                                                 rotation                 : np.ndarray,
                                                 radius                   : float ) -> np.ndarray:
    """
    Compute the velocity of each foot-sphere centre for pure rolling on flat ground.

    Parameters
    ----------
    omega_base_body : array_like, shape (3,)
        Base angular velocity, base axes, rad/s (bias-corrected gyro).
    omega_foot_relative_body : array_like, shape (4, 3)
        Foot angular velocity relative to the base, base axes, rad/s.
    rotation : array_like, shape (3, 3)
        R = base orientation in the world frame.
    radius : float
        Foot sphere radius, m.

    Returns
    -------
    ndarray, shape (4, 3)
        v_c,i = foot-sphere centre velocity, base axes, m/s, order FL, FR, RL, RR.
    """


    # Reference: contract:se-rolling-contact-centre
    # Companion: ../../pseudocode/rolling_contact.md#compute-rolling-foot-center-velocities-body-pseudocode
    # pseudo-code:
    # z_body = R^T e_z ; w_foot,i = w_base + w_rel,i ; v_c,i = w_foot,i x ( r z_body )


    up_body = rotation.T @ np.array( [ 0.0, 0.0, 1.0 ] )
    omega   = omega_base_body[ None, : ] + omega_foot_relative_body


    return np.cross( omega, radius * up_body[ None, : ] )
