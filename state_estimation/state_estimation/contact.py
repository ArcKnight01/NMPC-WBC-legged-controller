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


# ---------------------------------------------------------------------------
# Proposed stubs (review): hysteresis, slip test, contact confidence, contact mode.
# None of these is called by the node or the replay; each raises NotImplementedError.
# ---------------------------------------------------------------------------


# PROPOSED STUB (review): 01_sensors/02_joint_encoders_and_foot_force.md, "Step 6: from force to contact, four ways" (B. Hysteresis)
def is_foot_in_stance_with_hysteresis( force_magnitudes : np.ndarray, previous_contact_flags : np.ndarray, on_threshold : float, off_threshold : float ) -> np.ndarray:
    """
    Proposed stub. Determine whether each foot is in stance with two thresholds (hysteresis).

    A swing foot enters stance only above the on threshold and a stance foot
    leaves stance only below the off threshold, so the flag does not chatter
    when the force hovers near one value at touchdown and lift-off. This is the
    per-sample form, for the node; bias_experiments.compute_hysteresis_contact_flags
    already applies the same rule offline to a whole recorded series.

    Parameters
    ----------
    force_magnitudes : array_like, shape (4,)
        |f_i| at sample k for FL, FR, RL, RR, N.
    previous_contact_flags : array_like of bool, shape (4,)
        c_{i,k-1}, the stance flags of the previous sample.
    on_threshold : float
        F_on, swing -> stance threshold, N.
    off_threshold : float
        F_off, stance -> swing threshold, N (F_off < F_on).

    Returns
    -------
    ndarray of bool, shape (4,)
        c_{i,k}.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    c_{i,k} = 1 if F_{i,k} > F_on ; 0 if F_{i,k} < F_off ; c_{i,k-1} otherwise.
    Review: the values of F_on and F_off (the fixed threshold in use is 15 N).
    """


    # pseudo-code:
    # c_i = 1          if |f_i| > F_on
    # c_i = 0          if |f_i| < F_off
    # c_i = c_prev_i   otherwise


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/02_contact_and_kinematic_correction.md, "Contact detection" (slip residual); correction diagram block "Predict Foot Velocity"
def compute_predicted_foot_velocities_world( velocity              : np.ndarray,
                                             rotation              : np.ndarray,
                                             angular_velocity_body : np.ndarray,
                                             foot_positions_body   : np.ndarray,
                                             foot_velocities_body  : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the predicted world-frame velocity of each foot.

    A stance foot should not move in the world frame, so this velocity is the
    slip residual r_slip,i of the slip test.

    Parameters
    ----------
    velocity : array_like, shape (3,)
        v, base velocity in the world frame, m/s.
    rotation : array_like, shape (3, 3)
        R = R_world_base.
    angular_velocity_body : array_like, shape (3,)
        w_B = w_m - b_g, bias-corrected angular velocity in the base frame, rad/s.
    foot_positions_body : array_like, shape (4, 3)
        r_i^B, foot positions in the base frame from forward kinematics, m.
    foot_velocities_body : array_like, shape (4, 3)
        r_dot_i^B = J_i q_dot_i, foot velocities relative to the base, base frame, m/s.

    Returns
    -------
    ndarray, shape (4, 3)
        p_dot_i^W for FL, FR, RL, RR, m/s.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    p_dot_i^W = v + R ( w_B x r_i^B + r_dot_i^B ).
    Review: robot_model has no leg Jacobian or foot linear velocity yet, so
    r_dot_i^B has no producer.
    """


    # pseudo-code:
    # p_dot_i = v + R ( w_B x r_i + r_dot_i )   for each foot i


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/02_contact_and_kinematic_correction.md, "Contact detection" (slip test); correction diagram block "Test for Slip"
def compute_slip_statistics( slip_residuals : np.ndarray, slip_covariances : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the squared Mahalanobis distance of each foot's slip residual.

    Parameters
    ----------
    slip_residuals : array_like, shape (4, 3)
        r_slip,i = p_dot_i^W, m/s.
    slip_covariances : array_like, shape (4, 3, 3)
        S_i, covariance of each residual, m^2/s^2.

    Returns
    -------
    ndarray, shape (4,)
        D_i^2, dimensionless.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    D_i^2 = r_slip,i^T S_i^-1 r_slip,i.
    Review: the reference does not define S_i; one candidate is the velocity
    Jacobian of p_dot_i^W applied to P plus R J_i Sigma_qdot J_i^T R^T.
    """


    # pseudo-code:
    # D_i^2 = r_i^T inverse( S_i ) r_i   for each foot i
    #
    # robust alternative: D_i^2 = r_i^T solve( S_i, r_i )


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/02_contact_and_kinematic_correction.md, "Contact detection" (slip test, chi-square threshold)
def is_foot_slipping( contact_flags : np.ndarray, slip_statistics : np.ndarray, gate_threshold : float ) -> np.ndarray:
    """
    Proposed stub. Determine whether each stance foot fails the chi-square slip gate.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_i, measured stance flags.
    slip_statistics : array_like, shape (4,)
        D_i^2 from compute_slip_statistics.
    gate_threshold : float
        chi^2_3 bound, e.g. 7.81 for 95 % with three degrees of freedom.

    Returns
    -------
    ndarray of bool, shape (4,)
        slip_i = c_i and D_i^2 > chi^2_3.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    slip_i = c_i AND ( D_i^2 > chi^2_{3, 1 - alpha} ).
    Review: the gate level alpha, and whether to drop the foot or inflate its noise.
    """


    # pseudo-code:
    # slip_i = c_i and D_i^2 > chi2_threshold


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): correction diagram block "Compute Contact Confidence" (no equation in the reference; proposed form)
def compute_contact_confidence( contact_flags : np.ndarray, slip_statistics : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute a contact confidence in [0, 1] for each foot.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_i, measured stance flags.
    slip_statistics : array_like, shape (4,)
        D_i^2 from compute_slip_statistics.

    Returns
    -------
    ndarray, shape (4,)
        gamma_i in [0, 1]; zero for swing feet.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    Proposed: gamma_i = c_i ( 1 - F_chi2_3( D_i^2 ) ), the chi-square tail
    probability of the slip statistic, with the closed form
    F_chi2_3( x ) = erf( sqrt( x / 2 ) ) - sqrt( 2 x / pi ) exp( -x / 2 ).
    Review: the reference and diagram give no formula; this form is a proposal.
    """


    # pseudo-code:
    # F_i     = erf( sqrt( D_i^2 / 2 ) ) - sqrt( 2 D_i^2 / pi ) exp( -D_i^2 / 2 )
    # gamma_i = c_i ( 1 - F_i )


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): correction diagram block "Adjust Confidence for Terrain", input "Terrain Contact Capability" (no equation in the reference; proposed form)
def compute_terrain_adjusted_confidence( contact_confidence : np.ndarray, terrain_validity : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the contact confidence after the terrain check.

    A foot on terrain that cannot support a contact (v_i = 0, the feasible
    force set F_i = {0}) gets zero confidence.

    Parameters
    ----------
    contact_confidence : array_like, shape (4,)
        gamma_i from compute_contact_confidence.
    terrain_validity : array_like of bool, shape (4,)
        v_i, whether the terrain under foot i can carry a contact.

    Returns
    -------
    ndarray, shape (4,)
        gamma'_i = v_i gamma_i.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    gamma'_i = v_i gamma_i.
    Review: the diagram also carries a covariance scale s_Sigma,i; whether it
    scales gamma_i or the measurement noise R_KF,i is not specified.
    """


    # pseudo-code:
    # gamma'_i = v_i gamma_i


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): correction diagram data object "Valid Stance Contacts" (c_valid in {0, 1}^4)
def is_stance_contact_valid( contact_flags : np.ndarray, contact_confidence : np.ndarray, confidence_threshold : float ) -> np.ndarray:
    """
    Proposed stub. Determine whether each measured stance contact is trusted.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_i, measured stance flags.
    contact_confidence : array_like, shape (4,)
        gamma_i (or the terrain-adjusted gamma'_i).
    confidence_threshold : float
        gamma_min, minimum confidence for a valid stance contact.

    Returns
    -------
    ndarray of bool, shape (4,)
        c_valid,i.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    c_valid,i = c_i AND ( gamma_i >= gamma_min ).
    Review: gamma_min, and whether c_valid or c_meas selects the anchor process noise.
    """


    # pseudo-code:
    # c_valid_i = c_i and gamma_i >= gamma_min


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/02_contact_and_kinematic_correction.md, "Algorithmic Pseudocode" (touchdown: c_meas[i] and not c_prev[i])
def is_foot_touching_down( contact_flags : np.ndarray, previous_contact_flags : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Determine whether each foot has just gone from swing to stance.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_{i,k}, stance flags of this sample.
    previous_contact_flags : array_like of bool, shape (4,)
        c_{i,k-1}, stance flags of the previous sample.

    Returns
    -------
    ndarray of bool, shape (4,)
        touchdown_i.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    touchdown_i = c_{i,k} AND NOT c_{i,k-1}.
    """


    # pseudo-code:
    # touchdown_i = c_i and not c_prev_i


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly" (contact mode)
def compute_contact_mode( contact_flags : np.ndarray ) -> int:
    """
    Proposed stub. Compute the contact mode number of the four measured flags.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_1..c_4 in the order FL, FR, RL, RR.

    Returns
    -------
    int
        mode_meas in 0..15 (15 = all four feet in stance).

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    mode_meas = 8 c_1 + 4 c_2 + 2 c_3 + c_4 (bit order FL, FR, RL, RR).
    Review: confirm the bit order against the gait scheduler's stanceLegs.
    """


    # pseudo-code:
    # mode = 8 c_FL + 4 c_FR + 2 c_RL + c_RR


    raise NotImplementedError( "proposed stub: needs review" )
