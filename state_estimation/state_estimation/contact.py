"""
Created on Tue Dec 01 10:50:10 2026

Foot contact detection from per-foot force/torque sensors.

ROS-independent. The Go2 simulation has one force/torque sensor on each foot's
fixed joint; a foot is in stance when the force magnitude exceeds a threshold.

@author: Andrew Schwebel
"""

from __future__ import annotations

import math

import numpy as np

from state_estimation.robot_model.go2_constants import NUM_FEET
from typing_extensions import deprecated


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


    # Reference: alg:se-compute-force-magnitude
    # Companion: ../pseudocode/contact.md#compute-force-magnitude-pseudocode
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


    # Reference: alg:se-is-foot-in-stance
    # Companion: ../pseudocode/contact.md#is-foot-in-stance-pseudocode
    # pseudo-code:
    # contact_i = |f_i| > threshold


    return np.asarray( force_magnitudes, dtype = float ).reshape( NUM_FEET ) > threshold


@deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )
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


    # Reference: alg:se-is-foot-force-stale
    # Companion: ../pseudocode/contact.md#is-foot-force-stale-pseudocode
    # pseudo-code:
    # stale_i = isnan( t_i ) or ( now - t_i > timeout )


    times = np.asarray( last_force_times, dtype = float )
    with np.errstate( invalid = "ignore" ):


        return np.isnan( times ) | ( now - times > timeout )


# ---------------------------------------------------------------------------
# Optional live-node hysteresis, followed by proposed slip, confidence and contact-mode functions.
# ---------------------------------------------------------------------------


# Reference: 01_sensors/02_joint_encoders_and_foot_force.md, "Step 6: from force to contact, four ways" (B. Hysteresis)
def is_foot_in_stance_with_hysteresis( force_magnitudes : np.ndarray, previous_contact_flags : np.ndarray, on_threshold : float, off_threshold : float ) -> np.ndarray:
    """
    Determine whether each foot is in stance with two thresholds (hysteresis).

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

    Notes
    -----
    c_{i,k} = 1 if F_{i,k} > F_on ; 0 if F_{i,k} < F_off ; c_{i,k-1} otherwise.
    Review: the values of F_on and F_off (the fixed threshold in use is 15 N).
    """


    # Reference: alg:se-is-foot-in-stance-with-hysteresis
    # Companion: ../pseudocode/contact.md#is-foot-in-stance-with-hysteresis-pseudocode
    # pseudo-code:
    # c_i = 1          if |f_i| > F_on
    # c_i = 0          if |f_i| < F_off
    # c_i = c_prev_i   otherwise


    force_magnitudes       = np.asarray( force_magnitudes, dtype = float )
    previous_contact_flags = np.asarray( previous_contact_flags, dtype = bool )


    return np.where( force_magnitudes > on_threshold, True, np.where( force_magnitudes < off_threshold, False, previous_contact_flags ) )


# 03_state_estimation/02_contact_and_kinematic_correction.md (eq:se-slip-residual); wired 2026-12-09 (kinematic_update stance)
def compute_predicted_foot_velocities_world( velocity              : np.ndarray,
                                             rotation              : np.ndarray,
                                             angular_velocity_body : np.ndarray,
                                             foot_positions_body   : np.ndarray,
                                             foot_velocities_body  : np.ndarray ) -> np.ndarray:
    """
    Compute the predicted world-frame velocity of each foot.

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

    Notes
    -----
    p_dot_i^W = v + R ( w_B x r_i^B + r_dot_i^B ).
    r_dot_i^B comes from robot_model.forward_kinematics.compute_foot_velocities_body.
    """


    # Reference: eq:se-slip-residual (alg:se-compute-predicted-foot-velocities-world)
    # Companion: ../pseudocode/contact.md#compute-predicted-foot-velocities-world-pseudocode
    # pseudo-code:
    # p_dot_i = v + R ( w_B x r_i + r_dot_i )   for each foot i


    return velocity + ( np.cross( angular_velocity_body, foot_positions_body ) + foot_velocities_body ) @ rotation.T


def compute_slip_covariances( velocity_covariance  : np.ndarray,
                              rotation             : np.ndarray,
                              leg_jacobians        : np.ndarray,
                              joint_velocity_noise : float,
                              slip_velocity_noise  : float ) -> np.ndarray:
    """
    Compute the covariance S_i of each foot's slip residual.

    Parameters
    ----------
    velocity_covariance : array_like, shape (3, 3)
        P_vv, the filter's base-velocity covariance in the world frame, m^2/s^2.
    rotation : array_like, shape (3, 3)
        R = R_world_base.
    leg_jacobians : array_like, shape (4, 3, 3)
        J_j,i, m/rad.
    joint_velocity_noise : float
        sigma_qdot, joint-rate noise per joint, rad/s.
    slip_velocity_noise : float
        sigma_slip, allowed stance-foot speed per axis (rolling, compliance), m/s.

    Returns
    -------
    ndarray, shape (4, 3, 3)
        S_i, m^2/s^2.

    Notes
    -----
    S_i = P_vv + R J_j,i sigma_qdot^2 J_j,i^T R^T + sigma_slip^2 I3. The attitude and
    gyro-bias uncertainty are left out (both would enlarge S_i).
    """


    # Reference: eq:se-slip-covariance
    # Companion: ../pseudocode/contact.md#compute-slip-covariances-pseudocode
    # pseudo-code:
    # S_i = P_vv + R J_i sigma_qdot^2 J_i^T R^T + sigma_slip^2 I3   for each foot i


    return np.array( [ velocity_covariance + joint_velocity_noise**2 * rotation @ leg_jacobians[ foot_index ] @ leg_jacobians[ foot_index ].T @ rotation.T
                       + slip_velocity_noise**2 * np.eye( 3 ) for foot_index in range( NUM_FEET ) ] )


def compute_valid_stance_flags( contact_flags : np.ndarray, slipping_flags : np.ndarray ) -> np.ndarray:
    """
    Compute the valid stance flags: measured contact that passes the slip test.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_meas,i.
    slipping_flags : array_like of bool, shape (4,)
        slip_i from is_foot_slipping ( c_meas,i and D_i^2 > chi^2 ).

    Returns
    -------
    ndarray of bool, shape (4,)
        c_valid,i = c_meas,i and not slip_i.
    """


    # Reference: eq:se-valid-stance-force-and-slip-test
    # Companion: ../pseudocode/contact.md#compute-valid-stance-flags-pseudocode
    # pseudo-code:
    # c_valid_i = c_meas_i and not slip_i


    return np.asarray( contact_flags, dtype = bool ) & ~np.asarray( slipping_flags, dtype = bool )


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Contact detection" (slip test); wired 2026-12-09 (kinematic_update stance)
def compute_slip_statistics( slip_residuals : np.ndarray, slip_covariances : np.ndarray ) -> np.ndarray:
    """
    Compute the squared Mahalanobis distance of each foot's slip residual.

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

    Notes
    -----
    D_i^2 = r_slip,i^T S_i^-1 r_slip,i.
    S_i from compute_slip_covariances (eq:se-slip-covariance).
    """


    # Reference: alg:se-compute-slip-statistics
    # Companion: ../pseudocode/contact.md#compute-slip-statistics-pseudocode
    # pseudo-code:
    # D_i^2 = r_i^T inverse( S_i ) r_i   for each foot i
    #
    # robust alternative: D_i^2 = r_i^T solve( S_i, r_i )


    return np.array( [ slip_residuals[ foot_index ] @ np.linalg.inv( slip_covariances[ foot_index ] ) @ slip_residuals[ foot_index ] for foot_index in range( NUM_FEET ) ] )


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Contact detection" (slip test, chi-square threshold); wired 2026-12-09 (kinematic_update stance)
def is_foot_slipping( contact_flags : np.ndarray, slip_statistics : np.ndarray, gate_threshold : float ) -> np.ndarray:
    """
    Determine whether each stance foot fails the chi-square slip gate.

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

    Notes
    -----
    slip_i = c_i AND ( D_i^2 > chi^2_{3, 1 - alpha} ).
    Review: the gate level alpha, and whether to drop the foot or inflate its noise.
    """


    # Reference: alg:se-is-foot-slipping
    # Companion: ../pseudocode/contact.md#is-foot-slipping-pseudocode
    # pseudo-code:
    # slip_i = c_i and D_i^2 > chi2_threshold


    return np.asarray( contact_flags, dtype = bool ) & ( np.asarray( slip_statistics, dtype = float ) > gate_threshold )


# PROPOSED (implemented 2026-12-06, not wired; review): correction diagram block "Compute Contact Confidence" (no equation in the reference; proposed form)
def compute_contact_confidence( contact_flags : np.ndarray, slip_statistics : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute a contact confidence in [0, 1] for each foot.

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

    Notes
    -----
    Proposed: gamma_i = c_i ( 1 - F_chi2_3( D_i^2 ) ), the chi-square tail
    probability of the slip statistic, with the closed form
    F_chi2_3( x ) = erf( sqrt( x / 2 ) ) - sqrt( 2 x / pi ) exp( -x / 2 ).
    Review: the reference and diagram give no formula; this form is a proposal.
    """


    # Reference: alg:se-compute-contact-confidence
    # Companion: ../pseudocode/contact.md#compute-contact-confidence-pseudocode
    # pseudo-code:
    # F_i     = erf( sqrt( D_i^2 / 2 ) ) - sqrt( 2 D_i^2 / pi ) exp( -D_i^2 / 2 )
    # gamma_i = c_i ( 1 - F_i )


    slip_statistics = np.asarray( slip_statistics, dtype = float )
    chi_square_cdf  = np.array( [ math.erf( math.sqrt( x / 2.0 ) ) for x in slip_statistics ] ) - np.sqrt( 2.0 * slip_statistics / np.pi ) * np.exp( -slip_statistics / 2.0 )


    return np.asarray( contact_flags, dtype = float ) * ( 1.0 - chi_square_cdf )


# PROPOSED (implemented 2026-12-06, not wired; review): correction diagram block "Adjust Confidence for Terrain", input "Terrain Contact Capability" (no equation in the reference; proposed form)
def compute_terrain_adjusted_confidence( contact_confidence : np.ndarray, terrain_validity : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute the contact confidence after the terrain check.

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

    Notes
    -----
    gamma'_i = v_i gamma_i.
    Review: the diagram also carries a covariance scale s_Sigma,i; whether it
    scales gamma_i or the measurement noise R_KF,i is not specified.
    """


    # Reference: alg:se-compute-terrain-adjusted-confidence
    # Companion: ../pseudocode/contact.md#compute-terrain-adjusted-confidence-pseudocode
    # pseudo-code:
    # gamma'_i = v_i gamma_i


    return np.asarray( terrain_validity, dtype = float ) * np.asarray( contact_confidence, dtype = float )


# PROPOSED (implemented 2026-12-06, not wired; review): correction diagram data object "Valid Stance Contacts" (c_valid in {0, 1}^4)
def is_stance_contact_valid( contact_flags : np.ndarray, contact_confidence : np.ndarray, confidence_threshold : float ) -> np.ndarray:
    """
    Proposed, not wired. Determine whether each measured stance contact is trusted.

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

    Notes
    -----
    c_valid,i = c_i AND ( gamma_i >= gamma_min ).
    Review: gamma_min, and whether c_valid or c_meas selects the anchor process noise.
    """


    # Reference: alg:se-is-stance-contact-valid
    # Companion: ../pseudocode/contact.md#is-stance-contact-valid-pseudocode
    # pseudo-code:
    # c_valid_i = c_i and gamma_i >= gamma_min


    return np.asarray( contact_flags, dtype = bool ) & ( np.asarray( contact_confidence, dtype = float ) >= confidence_threshold )


# 03_state_estimation/02_contact_and_kinematic_correction.md (eq:se-valid-touchdown, on the valid flags); wired 2026-12-09 (kinematic_update stance)
def is_foot_touching_down( contact_flags : np.ndarray, previous_contact_flags : np.ndarray ) -> np.ndarray:
    """
    Determine whether each foot has just gone from swing to stance (valid stance flags in the node).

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

    Notes
    -----
    touchdown_i = c_{i,k} AND NOT c_{i,k-1}.
    """


    # Reference: eq:se-valid-touchdown (alg:se-is-foot-touching-down)
    # Companion: ../pseudocode/contact.md#is-foot-touching-down-pseudocode
    # pseudo-code:
    # touchdown_i = c_i and not c_prev_i


    return np.asarray( contact_flags, dtype = bool ) & ~np.asarray( previous_contact_flags, dtype = bool )


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly" (contact mode)
def compute_contact_mode( contact_flags : np.ndarray ) -> int:
    """
    Proposed, not wired. Compute the contact mode number of the four measured flags.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_1..c_4 in the order FL, FR, RL, RR.

    Returns
    -------
    int
        mode_meas in 0..15 (15 = all four feet in stance).

    Notes
    -----
    mode_meas = 8 c_1 + 4 c_2 + 2 c_3 + c_4 (bit order FL, FR, RL, RR).
    Review: confirm the bit order against the gait scheduler's stanceLegs.
    """


    # Reference: eq:se-measured-contact-mode
    # Companion: ../pseudocode/contact.md#compute-contact-mode-pseudocode
    # pseudo-code:
    # mode = 8 c_FL + 4 c_FR + 2 c_RL + c_RR


    return int( np.dot( [ 8, 4, 2, 1 ], np.asarray( contact_flags, dtype = int ) ) )
