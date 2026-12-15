"""
Created on Sat Dec 05 12:00:00 2026

Fusion of an external odometry or localization source (FAST-LIO, a VIO, a map localizer): sequential EKF update
(default) or covariance intersection.

ROS-independent. Leg-inertial odometry drifts in position and yaw; an external
visual- or lidar-inertial odometry can bound that drift. Both use the same
IMU, so their errors are correlated by an unknown amount, and covariance
intersection fuses them without knowing that correlation. Every function here
was implemented on 2026-12-06 as a direct transcription of its equation; the
node wires the sequential path (2026-12-07) and, since 2026-12-09, the
source-agnostic corrections of 03.03 "Source-agnostic external odometry":
covariance layout, scale and fusion interval, delay against the filter's pose
history, and the fused degrees of freedom (position and yaw by default).

Order of one proposed fusion step: align timestamps, transform the odometry
into the filter's world frame, compute the pose residual, gate it, choose the
weight omega, fuse, inject. Equation source: the Go2 equation reference,
03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion
(proposed)", "Covariance intersection from first principles" and
"Choosing omega", and the Odometry Fusion & Output diagram.

@author: Andrew Schwebel (proposed stubs added for review)
"""

from __future__ import annotations

from enum import StrEnum

import numpy as np

from state_estimation.ekf_core import (ERROR_DIM, IDX_P, IDX_TH, EkfState, apply_error_reset, compute_innovation_covariance, compute_joseph_covariance,
                                       compute_kalman_gain, compute_normalized_innovation_squared, compute_so3_exp, compute_so3_log,
                                       update_state_with_error, update_state_with_measurement)
from typing_extensions import deprecated


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Choosing omega" (determinant and trace criteria)
class IntersectionCriterion( StrEnum ):
    """Represents the criterion that chooses the covariance-intersection weight omega (external_odometry_criterion).

    Proposed. Read by the node only when external_odometry_update is covariance_intersection.

    @see design.md
    @see ../pseudocode/odometry_fusion.md
    """

    #: Minimize -log det Lambda( omega ): the volume of the fused ellipsoid.
    DETERMINANT = "determinant"

    #: Minimize tr( Lambda( omega )^-1 ): the sum of the fused variances.
    TRACE       = "trace"


# 03_state_estimation/03_odometry_fusion_and_output.md, "Validation on FAST-LIO (2026-12-07): the sequential pose update"
class OdometryUpdate( StrEnum ):
    """Represents how a gated external odometry pose enters the filter (external_odometry_update).

    @see design.md
    @see ../pseudocode/odometry_fusion.md
    """

    #: Ordinary EKF update with R_odo (alg:se-update-state-with-odometry-sequential); the default.
    SEQUENTIAL              = "sequential"

    #: omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H (alg:se-update-state-with-odometry).
    COVARIANCE_INTERSECTION = "covariance_intersection"


# 03_state_estimation/03_odometry_fusion_and_output.md, "Source-agnostic external odometry" (eq:se-odometry-covariance-layout)
class OdometryCovarianceLayout( StrEnum ):
    """Represents the block order and rotation convention of an external source's 6x6 pose covariance.

    The covariance is reordered and its rotation block converted to the filter's right (body-axis) error before use;
    the source is chosen by external_odometry_covariance_layout.

    @see design.md
    @see ../pseudocode/odometry_fusion.md
    """

    #: ( position, rotation ), rotation about the fixed parent axes (REP 103 / nav_msgs); VIO and localizers.
    NAV_MSGS = "nav_msgs"

    #: ( rotation, position ), rotation as a body-axis ( right ) perturbation; FAST-LIO /Odometry.
    FAST_LIO = "fast_lio"


# 03_state_estimation/03_odometry_fusion_and_output.md, "Source-agnostic external odometry" (eq:se-odometry-selection)
class OdometryDegreesOfFreedom( StrEnum ):
    """Represents which pose components of the external odometry are fused (external_odometry_dof).

    @see design.md
    @see ../pseudocode/odometry_fusion.md
    """

    #: All six components ( position and rotation ).
    POSE          = "pose"

    #: Position and world yaw; roll and pitch stay with gravity (the default).
    POSITION_YAW  = "position_yaw"

    #: Horizontal position and world yaw.
    PLANAR_YAW    = "planar_yaw"


# PROPOSED (implemented 2026-12-06, not wired; review): odometry-fusion diagram block "Align Timestamps" (no equation in the reference; proposed form)
def is_odometry_time_aligned( odometry_time : float, estimate_time : float, max_time_offset : float ) -> bool:
    """
    Proposed, not wired. Determine whether an odometry sample is close enough in time to the estimate to be fused.

    Parameters
    ----------
    odometry_time : float
        t_odo, stamp of the (possibly interpolated) odometry pose, s.
    estimate_time : float
        t, stamp of the filter estimate (the IMU sample's), s.
    max_time_offset : float
        Delta t_max, largest accepted offset, s.

    Returns
    -------
    bool
        | t_odo - t | <= Delta t_max.

    Notes
    -----
    aligned = | t_odo - t | <= Delta t_max.
    Review: Delta t_max, and whether late odometry should instead be fused
    against a buffered past estimate.
    """


    # Reference: alg:se-is-odometry-time-aligned
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-time-aligned-pseudocode
    # pseudo-code:
    # aligned = | t_odo - t | <= dt_max


    return bool( abs( odometry_time - estimate_time ) <= max_time_offset )


# PROPOSED (implemented 2026-12-06, not wired; review): odometry-fusion diagram block "Align Timestamps" (no equation in the reference; proposed form)
def compute_interpolated_odometry_pose( times : np.ndarray, positions : np.ndarray, rotations : np.ndarray, query_time : float ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Proposed, not wired. Compute the odometry pose at the estimate's time from the two bracketing samples.

    Parameters
    ----------
    times : array_like, shape (2,)
        t_a <= t <= t_b, stamps of the two odometry samples, s.
    positions : array_like, shape (2, 3)
        p_a, p_b in the odometry frame, m.
    rotations : array_like, shape (2, 3, 3)
        R_a, R_b, odometry frame <- base.
    query_time : float
        t, the estimate's stamp, s.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        p( t ), shape (3,), and R( t ), shape (3, 3), in the odometry frame.

    Notes
    -----
    alpha = ( t - t_a ) / ( t_b - t_a ) ;
    p( t ) = p_a + alpha ( p_b - p_a ) ;
    R( t ) = R_a Exp( alpha Log( R_a^T R_b ) ).
    """


    # Reference: alg:se-compute-interpolated-odometry-pose
    # Companion: ../pseudocode/odometry_fusion.md#compute-interpolated-odometry-pose-pseudocode
    # pseudo-code:
    # alpha = ( t - t_a ) / ( t_b - t_a )
    # p = p_a + alpha ( p_b - p_a )
    # R = R_a Exp( alpha Log( R_a^T R_b ) )


    alpha    = ( query_time - times[ 0 ] ) / ( times[ 1 ] - times[ 0 ] )
    position = positions[ 0 ] + alpha * ( positions[ 1 ] - positions[ 0 ] )
    rotation = rotations[ 0 ] @ compute_so3_exp( alpha * compute_so3_log( rotations[ 0 ].T @ rotations[ 1 ] ) )


    return position, rotation


# 03_state_estimation/03_odometry_fusion_and_output.md (alg:se-compute-odometry-anchor-transform), added 2026-12-06 for wiring the external odometry
def compute_odometry_anchor_transform( base_position       : np.ndarray,
                                       base_rotation       : np.ndarray,
                                       transform_body_base : np.ndarray,
                                       odometry_position   : np.ndarray,
                                       odometry_rotation   : np.ndarray ) -> np.ndarray:
    """
    Fix the external odometry frame O in the filter's world frame W from one time-aligned sample.

    Parameters
    ----------
    base_position : array_like, shape (3,)
        p_hat, the filter's base position at t_0, W, m.
    base_rotation : array_like, shape (3, 3)
        R_hat, the filter's base rotation at t_0, W <- base.
    transform_body_base : array_like, shape (4, 4)
        T_body,B, the fixed transform from the odometry's body frame to our base.
    odometry_position : array_like, shape (3,)
        p_odo at t_0, the odometry body position in O, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo at t_0, O <- body.

    Returns
    -------
    np.ndarray, shape (4, 4)
        T_WO = T_WB_hat( t_0 ) inverse( T_body,B ) inverse( T_O,body( t_0 ) ).
    """


    # Reference: alg:se-compute-odometry-anchor-transform
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-anchor-transform-pseudocode
    # pseudo-code:
    # T_WO = T_WB_hat( t_0 ) inverse( T_body_B ) inverse( T_O_body( t_0 ) )        T = [ R, p ; 0, 1 ]


    transform_world_base         = np.eye( 4 )
    transform_world_base[ :3, :3 ] = base_rotation
    transform_world_base[ :3, 3 ]  = base_position
    transform_odom_body          = np.eye( 4 )
    transform_odom_body[ :3, :3 ]  = odometry_rotation
    transform_odom_body[ :3, 3 ]   = odometry_position


    return transform_world_base @ np.linalg.inv( transform_body_base ) @ np.linalg.inv( transform_odom_body )


# 03_state_estimation/03_odometry_fusion_and_output.md (alg:se-compute-base-pose-from-odometry-body), added 2026-12-06 for wiring the external odometry
def compute_base_pose_from_odometry_body( body_position : np.ndarray, body_rotation : np.ndarray, transform_body_base : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the base pose from the external odometry's body pose, both in W.

    Parameters
    ----------
    body_position : array_like, shape (3,)
        p_body^W, m.
    body_rotation : array_like, shape (3, 3)
        R_body^W, W <- body.
    transform_body_base : array_like, shape (4, 4)
        T_body,B = [ R_bB, t_bB ; 0, 1 ].

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        p_B^W, shape (3,), and R_B^W, shape (3, 3).
    """


    # Reference: alg:se-compute-base-pose-from-odometry-body
    # Companion: ../pseudocode/odometry_fusion.md#compute-base-pose-from-odometry-body-pseudocode
    # pseudo-code:
    # p_B = p_body + R_body t_bB
    # R_B = R_body R_bB


    rotation_body_base    = transform_body_base[ :3, :3 ]
    translation_body_base = transform_body_base[ :3, 3 ]


    return body_position + body_rotation @ translation_body_base, body_rotation @ rotation_body_base


# 03_state_estimation/03_odometry_fusion_and_output.md (alg:se-select-external-odometry-covariance), added 2026-12-06 for wiring the external odometry
def select_external_odometry_covariance( message_covariance : np.ndarray, position_std : float, rotation_std : float ) -> np.ndarray:
    """
    Select the external odometry's pose covariance: the message's plus the configured floor when positive definite, else the floor alone.

    Parameters
    ----------
    message_covariance : array_like, shape (6, 6)
        Sigma_msg, position then rotation, from the odometry message.
    position_std : float
        sigma_p, floor/default position standard deviation, m.
    rotation_std : float
        sigma_theta, floor/default rotation standard deviation, rad.

    Returns
    -------
    np.ndarray, shape (6, 6)
        Sigma_odo.
    """


    # Reference: alg:se-select-external-odometry-covariance
    # Companion: ../pseudocode/odometry_fusion.md#select-external-odometry-covariance-pseudocode
    # pseudo-code:
    # Sigma_odo = Sigma_msg + diag( sigma_p^2 I3, sigma_theta^2 I3 )   if Sigma_msg is positive definite
    # Sigma_odo = diag( sigma_p^2 I3, sigma_theta^2 I3 )     otherwise


    if np.all( np.isfinite( message_covariance ) ) and np.all( np.linalg.eigvalsh( 0.5 * ( message_covariance + message_covariance.T ) ) > 0.0 ):
        return message_covariance + np.diag( [ position_std ** 2 ] * 3 + [ rotation_std ** 2 ] * 3 )


    return np.diag( [ position_std ** 2 ] * 3 + [ rotation_std ** 2 ] * 3 )


# PROPOSED (implemented 2026-12-06, not wired; review): odometry-fusion diagram block "Transform Odometry Frame" (T_W<-odom)
def compute_odometry_pose_in_world( transform_world_odom : np.ndarray, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the odometry pose in the filter's world frame W.

    Parameters
    ----------
    transform_world_odom : array_like, shape (4, 4)
        T_W<-odom = [ R_Wo, t_Wo ; 0, 1 ], fixed transform from the odometry frame to W.
    odometry_position : array_like, shape (3,)
        p_odo in the odometry frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, odometry frame <- base.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        p_odo^W, shape (3,), and R_odo^W, shape (3, 3).

    Notes
    -----
    p_odo^W = R_Wo p_odo + t_Wo ; R_odo^W = R_Wo R_odo.
    Review: how T_W<-odom is obtained (first matched pair at start-up, or a
    static TF), and whether the odometry base frame equals ours.
    """


    # Reference: alg:se-compute-odometry-pose-in-world
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-pose-in-world-pseudocode
    # pseudo-code:
    # p_W = R_Wo p_odo + t_Wo
    # R_W = R_Wo R_odo


    rotation_world_odom    = transform_world_odom[ :3, :3 ]
    translation_world_odom = transform_world_odom[ :3, 3 ]


    return rotation_world_odom @ odometry_position + translation_world_odom, rotation_world_odom @ odometry_rotation


# PROPOSED (implemented 2026-12-06, not wired; review): odometry-fusion diagram block "Transform Odometry Frame" ("covariance rotation"; proposed form)
def compute_odometry_covariance_in_world( rotation_world_odom : np.ndarray, odometry_rotation : np.ndarray, odometry_pose_covariance : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute the odometry pose covariance R_odo in the residual's coordinates.

    nav_msgs/Odometry gives the position covariance in the odometry frame and
    the orientation covariance about that frame's fixed axes; the residual
    uses the world position and the right (base-axis) rotation error.

    Parameters
    ----------
    rotation_world_odom : array_like, shape (3, 3)
        R_Wo, rotation part of T_W<-odom.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, odometry frame <- base.
    odometry_pose_covariance : array_like, shape (6, 6)
        Sigma_odo, ( position, orientation ) covariance as in nav_msgs/Odometry.

    Returns
    -------
    ndarray, shape (6, 6)
        R_odo = A Sigma_odo A^T.

    Notes
    -----
    A = blockdiag( R_Wo, R_odo^T ): a fixed-axis error phi in the odometry
    frame equals the right error R_odo^T phi, and positions rotate by R_Wo.
    Review: derived here; the diagram only says "covariance rotation".
    """


    # Reference: alg:se-compute-odometry-covariance-in-world
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-covariance-in-world-pseudocode
    # pseudo-code:
    # A     = blockdiag( R_Wo, R_odo^T )
    # R_odo = A Sigma_odo A^T


    rotation_block           = np.zeros( ( 6, 6 ) )
    rotation_block[ :3, :3 ] = rotation_world_odom
    rotation_block[ 3:, 3: ] = odometry_rotation.T


    return rotation_block @ odometry_pose_covariance @ rotation_block.T


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (odometry residual)
def compute_odometry_residual( state : EkfState, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute the pose residual between the odometry and the filter.

    Parameters
    ----------
    state : EkfState
        Corrected state X' (supplies p and R).
    odometry_position : array_like, shape (3,)
        p_odo, world frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, world <- base.

    Returns
    -------
    ndarray, shape (6,)
        r_odo = [ r_p ; r_R ], m and rad.

    Notes
    -----
    r_odo = [ p_odo - p ; Log( R^T R_odo ) ].
    """


    # Reference: alg:se-compute-odometry-residual
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-residual-pseudocode
    # pseudo-code:
    # r_p = p_odo - p
    # r_R = Log( R^T R_odo )
    # r   = [ r_p ; r_R ]


    position_residual = odometry_position - state.position
    rotation_residual = compute_so3_log( state.rotation.T @ odometry_rotation )


    return np.concatenate( [ position_residual, rotation_residual ] )


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (H of the pose residual)
def compute_odometry_jacobian() -> np.ndarray:
    """
    Proposed, not wired. Get the Jacobian of the pose residual with respect to the error state.

    Returns
    -------
    ndarray, shape (6, 27)
        H: identity on dp (rows 0:3) and on dtheta (rows 3:6), zero elsewhere.

    Notes
    -----
    To first order p = p_hat + dp and Log( R^T R_odo ) = Log( R_hat^T R_odo ) - dtheta,
    so H = [ I 0 0 ... ; 0 0 I ... ] in the order [ dp, dv, dtheta, dd, db_a, db_g ].
    Review: the reference writes H without its blocks.
    """


    # Reference: alg:se-compute-odometry-jacobian
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-jacobian-pseudocode
    # pseudo-code:
    # H = zeros( 6, 27 ) ; H[ 0:3, dp ] = I3 ; H[ 3:6, dtheta ] = I3


    jac                  = np.zeros( ( 6, ERROR_DIM ) )
    jac[ 0 : 3, IDX_P ]  = np.eye( 3 )
    jac[ 3 : 6, IDX_TH ] = np.eye( 3 )


    return jac


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (fused information matrix)
def compute_covariance_intersection_information( covariance : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the fused information matrix of covariance intersection.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P, filter error covariance.
    jacobian : array_like, shape (6, 27)
        H from compute_odometry_jacobian.
    odometry_covariance : array_like, shape (6, 6)
        R_odo from compute_odometry_covariance_in_world.
    weight : float
        omega in [0, 1].

    Returns
    -------
    ndarray, shape (27, 27)
        Lambda.

    Notes
    -----
    Lambda = omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H.
    """


    # Reference: alg:se-compute-covariance-intersection-information
    # Companion: ../pseudocode/odometry_fusion.md#compute-covariance-intersection-information-pseudocode
    # pseudo-code:
    # Lambda = omega inverse( P ) + ( 1 - omega ) H^T inverse( R_odo ) H


    return weight * np.linalg.inv( covariance ) + ( 1.0 - weight ) * jacobian.T @ np.linalg.inv( odometry_covariance ) @ jacobian


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (fused error estimate)
def compute_covariance_intersection_error( information : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, residual : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the fused error estimate of covariance intersection.

    Parameters
    ----------
    information : array_like, shape (27, 27)
        Lambda from compute_covariance_intersection_information.
    jacobian : array_like, shape (6, 27)
        H.
    odometry_covariance : array_like, shape (6, 6)
        R_odo.
    residual : array_like, shape (6,)
        r_odo from compute_odometry_residual.
    weight : float
        omega in [0, 1].

    Returns
    -------
    ndarray, shape (27,)
        dx, to be injected; the fused covariance is P+ = Lambda^-1.

    Notes
    -----
    dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r_odo.
    Equivalent Kalman form: K_omega = P_omega H^T ( H P_omega H^T + R_omega )^-1
    with P_omega = P / omega and R_omega = R_odo / ( 1 - omega ).
    """


    # Reference: alg:se-compute-covariance-intersection-error
    # Companion: ../pseudocode/odometry_fusion.md#compute-covariance-intersection-error-pseudocode
    # pseudo-code:
    # dx = inverse( Lambda ) ( 1 - omega ) H^T inverse( R_odo ) r
    #
    # alternative: Kalman form with P / omega and R_odo / ( 1 - omega ), reusing compute_kalman_gain


    return np.linalg.inv( information ) @ ( ( 1.0 - weight ) * jacobian.T @ np.linalg.inv( odometry_covariance ) @ residual )


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Choosing omega"
def compute_covariance_intersection_weight( covariance          : np.ndarray,
                                            jacobian            : np.ndarray,
                                            odometry_covariance : np.ndarray,
                                            criterion           : IntersectionCriterion ) -> float:
    """
    Proposed, not wired. Compute the covariance-intersection weight omega that minimizes the chosen criterion.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P.
    jacobian : array_like, shape (6, 27)
        H.
    odometry_covariance : array_like, shape (6, 6)
        R_odo.
    criterion : IntersectionCriterion
        DETERMINANT or TRACE.

    Returns
    -------
    float
        omega* in [0, 1].

    Notes
    -----
    DETERMINANT: omega* = argmin_{omega in [0, 1]} -log det Lambda( omega ),
    stationary where tr( Lambda^-1 ( P^-1 - H^T R_odo^-1 H ) ) = 0.
    TRACE: omega* = argmin_{omega in [0, 1]} tr( Lambda( omega )^-1 ).
    Both are convex in omega; golden-section search or a few Newton steps.
    Review: which criterion; for TRACE, over the 6 observed coordinates or with unit scaling.
    """


    # Reference: alg:se-compute-covariance-intersection-weight
    # Companion: ../pseudocode/odometry_fusion.md#compute-covariance-intersection-weight-pseudocode
    # pseudo-code:
    # DETERMINANT: omega = argmin over [0, 1] of -log det( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H )
    # TRACE:       omega = argmin over [0, 1] of tr( inverse( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H ) )
    # 1-D search: golden section on [0, 1]:
    #     omega_l = b - g ( b - a ) ; omega_r = a + g ( b - a ),  g = ( sqrt(5) - 1 ) / 2
    #     J( omega ) = -log det Lambda( omega )  or  tr( inverse( Lambda( omega ) ) ),  Lambda = compute_covariance_intersection_information( P, H, R_odo, omega )
    #     if J( omega_l ) < J( omega_r ): b = omega_r  else: a = omega_l
    # omega = ( a + b ) / 2 after 40 iterations ( b - a = 0.618^40 ~ 4e-9 )
    #
    # log det is evaluated as slogdet: det of a 27 x 27 information matrix overflows a float


    golden_ratio_inverse = ( np.sqrt( 5.0 ) - 1.0 ) / 2.0
    lower, upper         = 0.0, 1.0
    for _ in range( 40 ):
        omega_left  = upper - golden_ratio_inverse * ( upper - lower )
        omega_right = lower + golden_ratio_inverse * ( upper - lower )
        costs       = []
        for omega in ( omega_left, omega_right ):
            information = compute_covariance_intersection_information( covariance, jacobian, odometry_covariance, omega )
            match criterion:
                case IntersectionCriterion.DETERMINANT:
                    costs.append( -np.linalg.slogdet( information )[ 1 ] )
                case IntersectionCriterion.TRACE:
                    costs.append( np.trace( np.linalg.inv( information ) ) )
        if costs[ 0 ] < costs[ 1 ]:
            upper = omega_right
        else:
            lower = omega_left


    return 0.5 * ( lower + upper )


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" ("fails a Mahalanobis gate"); diagram block "Gate & Fall Back"
def compute_odometry_mahalanobis_distance( residual : np.ndarray, jacobian : np.ndarray, covariance : np.ndarray, odometry_covariance : np.ndarray ) -> float:
    """
    Proposed, not wired. Compute the squared Mahalanobis distance of the odometry residual.

    Parameters
    ----------
    residual : array_like, shape (6,)
        r_odo.
    jacobian : array_like, shape (6, 27)
        H.
    covariance : array_like, shape (27, 27)
        P.
    odometry_covariance : array_like, shape (6, 6)
        R_odo.

    Returns
    -------
    float
        D^2, dimensionless.

    Notes
    -----
    S = H P H^T + R_odo ; D^2 = r_odo^T S^-1 r_odo.
    Review: S assumes independent errors, which covariance intersection does not;
    an alternative gate uses P / omega and R_odo / ( 1 - omega ).
    """


    # Reference: alg:se-compute-odometry-mahalanobis-distance
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-mahalanobis-distance-pseudocode
    # pseudo-code:
    # S   = H P H^T + R_odo
    # D^2 = r^T inverse( S ) r


    innovation_cov = jacobian @ covariance @ jacobian.T + odometry_covariance


    return float( residual @ np.linalg.inv( innovation_cov ) @ residual )


# PROPOSED (implemented 2026-12-06, not wired; review): odometry-fusion diagram block "Gate & Fall Back"
def is_odometry_accepted( mahalanobis_distance : float, gate_threshold : float ) -> bool:
    """
    Proposed, not wired. Determine whether the odometry passes the chi-square gate.

    Parameters
    ----------
    mahalanobis_distance : float
        D^2 from compute_odometry_mahalanobis_distance.
    gate_threshold : float
        chi^2_6 bound, e.g. 12.59 for 95 % with six degrees of freedom.

    Returns
    -------
    bool
        D^2 <= chi^2_6.

    Notes
    -----
    accepted = D^2 <= chi^2_{6, 1 - alpha}; otherwise the filter keeps its kinematic state.
    Review: the gate level, and how many rejections in a row reset T_W<-odom.
    """


    # Reference: alg:se-is-odometry-accepted
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-accepted-pseudocode
    # pseudo-code:
    # accepted = D^2 <= chi2_threshold


    return bool( mahalanobis_distance <= gate_threshold )


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)"; diagram "External Odometry Fusion" group
def update_state_with_odometry( state               : EkfState,
                                odometry_position   : np.ndarray,
                                odometry_rotation   : np.ndarray,
                                odometry_covariance : np.ndarray,
                                gate_threshold      : float,
                                criterion           : IntersectionCriterion ) -> EkfState:
    """
    Proposed, not wired. Fuse one time-aligned, world-frame odometry pose into the state by covariance intersection.

    Parameters
    ----------
    state : EkfState
        Corrected state X'.
    odometry_position : array_like, shape (3,)
        p_odo, world frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, world <- base.
    odometry_covariance : array_like, shape (6, 6)
        R_odo, in the residual's coordinates.
    gate_threshold : float
        chi^2_6 bound.
    criterion : IntersectionCriterion
        Criterion that chooses omega.

    Returns
    -------
    EkfState
        X+: the fused state, or X' unchanged when the odometry fails the gate.

    Notes
    -----
    r = r_odo ; H ; gate on D^2 ; omega* ; Lambda ; dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r ;
    P+ = Lambda^-1 ; inject dx ; reset.
    Review: the reference marks this form as a local linearized adaptation
    that must be validated before it is implemented.
    """


    # Reference: alg:se-update-state-with-odometry
    # Companion: ../pseudocode/odometry_fusion.md#update-state-with-odometry-pseudocode
    # pseudo-code:
    # r = compute_odometry_residual( x, p_odo, R_odo ) ; H = compute_odometry_jacobian()
    # if not is_odometry_accepted( compute_odometry_mahalanobis_distance( r, H, P, R_odo ), chi2 ): return x
    # omega  = compute_covariance_intersection_weight( P, H, R_odo, criterion )
    # Lambda = compute_covariance_intersection_information( P, H, R_odo, omega )
    # dx     = compute_covariance_intersection_error( Lambda, H, R_odo, r, omega )
    # x      = update_state_with_error( x, dx, inverse( Lambda ) ) ; apply_error_reset( x, dx )


    residual = compute_odometry_residual( state, odometry_position, odometry_rotation )
    jac      = compute_odometry_jacobian()
    distance = compute_odometry_mahalanobis_distance( residual, jac, state.covariance, odometry_covariance )
    if not is_odometry_accepted( distance, gate_threshold ):
        return state


    weight      = compute_covariance_intersection_weight( state.covariance, jac, odometry_covariance, criterion )
    information = compute_covariance_intersection_information( state.covariance, jac, odometry_covariance, weight )
    error       = compute_covariance_intersection_error( information, jac, odometry_covariance, residual, weight )
    fused       = update_state_with_error( state, error, np.linalg.inv( information ) )


    return apply_error_reset( fused, error )


# 03_state_estimation/03_odometry_fusion_and_output.md (alg:se-compute-odometry-increment-residual), added 2026-12-07: anchor-free consistency check of the odometry
def compute_odometry_increment_residual( previous_odometry_position : np.ndarray,
                                         previous_odometry_rotation : np.ndarray,
                                         odometry_position          : np.ndarray,
                                         odometry_rotation          : np.ndarray,
                                         previous_position          : np.ndarray,
                                         previous_rotation          : np.ndarray,
                                         position                   : np.ndarray,
                                         rotation                   : np.ndarray ) -> np.ndarray:
    """
    Compute the difference between the odometry's and the filter's pose increments over one odometry period.

    Each increment is the motion between two samples seen from the earlier pose, so it does not depend on the
    anchor or on the filter's accumulated drift in position and yaw; a jump or divergence of the odometry shows
    as a large difference, the filter's slow drift does not.

    Parameters
    ----------
    previous_odometry_position, odometry_position : array_like, shape (3,)
        Odometry base position at the previous and the current sample, W, m.
    previous_odometry_rotation, odometry_rotation : array_like, shape (3, 3)
        Odometry base rotation at the previous and the current sample, W <- base.
    previous_position, position : array_like, shape (3,)
        Filter base position after the previous sample's fusion and now (before this one's), W, m.
    previous_rotation, rotation : array_like, shape (3, 3)
        Filter base rotation at the same two instants, W <- base.

    Returns
    -------
    np.ndarray, shape (6,)
        r_Delta = [ dp_odo - dp_hat ; Log( dR_hat^T dR_odo ) ], m and rad.
    """


    # Reference: alg:se-compute-odometry-increment-residual
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-increment-residual-pseudocode
    # pseudo-code:
    # dp_odo = R_odo,k-1^T ( p_odo,k - p_odo,k-1 ) ; dR_odo = R_odo,k-1^T R_odo,k
    # dp_hat = R_hat,k-1^T ( p_hat,k - p_hat,k-1 ) ; dR_hat = R_hat,k-1^T R_hat,k
    # r_Delta = [ dp_odo - dp_hat ; Log( dR_hat^T dR_odo ) ]


    odometry_increment_position = previous_odometry_rotation.T @ ( odometry_position - previous_odometry_position )
    odometry_increment_rotation = previous_odometry_rotation.T @ odometry_rotation
    filter_increment_position   = previous_rotation.T @ ( position - previous_position )
    filter_increment_rotation   = previous_rotation.T @ rotation


    return np.concatenate( [ odometry_increment_position - filter_increment_position,
                             compute_so3_log( filter_increment_rotation.T @ odometry_increment_rotation ) ] )


# 03_state_estimation/03_odometry_fusion_and_output.md (alg:se-is-odometry-increment-consistent), added 2026-12-07
def is_odometry_increment_consistent( increment_residual : np.ndarray, position_max : float, rotation_max : float ) -> bool:
    """
    Determine whether the odometry moved as the filter did over one odometry period.

    Parameters
    ----------
    increment_residual : array_like, shape (6,)
        r_Delta from compute_odometry_increment_residual.
    position_max : float
        delta_p, largest accepted position difference, m.
    rotation_max : float
        delta_theta, largest accepted rotation difference, rad.

    Returns
    -------
    bool
        || r_Delta,p || <= delta_p and || r_Delta,theta || <= delta_theta.
    """


    # Reference: alg:se-is-odometry-increment-consistent
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-increment-consistent-pseudocode
    # pseudo-code:
    # consistent = || r_Delta[ 0:3 ] || <= delta_p  and  || r_Delta[ 3:6 ] || <= delta_theta


    return bool( np.linalg.norm( increment_residual[ 0 : 3 ] ) <= position_max and np.linalg.norm( increment_residual[ 3 : 6 ] ) <= rotation_max )


# 03_state_estimation/03_odometry_fusion_and_output.md (alg:se-update-state-with-odometry-sequential), added 2026-12-07: covariance intersection gave the odometry zero weight
@deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; the node uses update_state_with_odometry. See CODE_REVIEW.md" )
def update_state_with_odometry_sequential( state               : EkfState,
                                           odometry_position   : np.ndarray,
                                           odometry_rotation   : np.ndarray,
                                           odometry_covariance : np.ndarray ) -> EkfState:
    """
    Fuse one time-aligned, world-frame odometry pose into the state by a sequential EKF update.

    The filter's pose covariance is overconfident (position and yaw are unobservable from the IMU and the
    legs), so covariance intersection chose omega = 1 and gave the odometry no weight, and a chi-square gate
    on the same covariance rejected the odometry once the filter had drifted. The ordinary Kalman update
    weighs the odometry by R_odo, whose configured floor stands in for the shared-IMU correlation; the
    caller gates the sample with is_odometry_increment_consistent.

    Parameters
    ----------
    state : EkfState
        Corrected state X'.
    odometry_position : array_like, shape (3,)
        p_odo, world frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, world <- base.
    odometry_covariance : array_like, shape (6, 6)
        R_odo, in the residual's coordinates.

    Returns
    -------
    EkfState
        X+.

    Notes
    -----
    r = r_odo ; H ; K = P H^T ( H P H^T + R_odo )^-1 ; dx = K r ;
    P+ = ( I - K H ) P ( I - K H )^T + K R_odo K^T ; inject dx.
    """


    # Reference: alg:se-update-state-with-odometry-sequential
    # Companion: ../pseudocode/odometry_fusion.md#update-state-with-odometry-sequential-pseudocode
    # pseudo-code:
    # r = compute_odometry_residual( x, p_odo, R_odo ) ; H = compute_odometry_jacobian()
    # x = update_state_with_measurement( x, r, H, R_odo )      K = P H^T ( H P H^T + R_odo )^-1 ; dx = K r ; Joseph P ; inject dx


    residual = compute_odometry_residual( state, odometry_position, odometry_rotation )
    jac      = compute_odometry_jacobian()


    return update_state_with_measurement( state, residual, jac, odometry_covariance )


def compute_odometry_covariance_layout( message_covariance : np.ndarray, layout : OdometryCovarianceLayout ) -> np.ndarray:
    """
    Reorder the message's pose covariance into ( position, rotation ).

    Parameters
    ----------
    message_covariance : array_like, shape (6, 6)
        Sigma_msg as published.
    layout : OdometryCovarianceLayout
        NAV_MSGS ( position, rotation ) or FAST_LIO ( rotation, position ).

    Returns
    -------
    ndarray, shape (6, 6)
        Sigma_o = Sigma_msg ( nav_msgs ) or Pi Sigma_msg Pi^T ( fast_lio ), Pi = [ 0 I ; I 0 ].
    """


    # Reference: eq:se-odometry-covariance-layout
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-covariance-layout-pseudocode
    # pseudo-code:
    # Sigma_o = Sigma_msg                    if nav_msgs
    #         = Pi Sigma_msg Pi^T            if fast_lio, Pi = [ 0 I3 ; I3 0 ]


    if layout == OdometryCovarianceLayout.NAV_MSGS:
        return np.asarray( message_covariance, dtype = float )
    permutation = np.block( [ [ np.zeros( ( 3, 3 ) ), np.eye( 3 ) ], [ np.eye( 3 ), np.zeros( ( 3, 3 ) ) ] ] )
    return permutation @ message_covariance @ permutation.T


def compute_odometry_covariance_rotation_map( rotation_world_odom : np.ndarray, odometry_rotation : np.ndarray, layout : OdometryCovarianceLayout ) -> np.ndarray:
    """
    Get the map A from the source's ( position, rotation ) error to the residual's ( world position, base-axis rotation ) error.

    Parameters
    ----------
    rotation_world_odom : array_like, shape (3, 3)
        R_WO.
    odometry_rotation : array_like, shape (3, 3)
        R_o, odometry frame <- body.
    layout : OdometryCovarianceLayout
        NAV_MSGS: fixed-axis rotation error; FAST_LIO: body-axis rotation error.

    Returns
    -------
    ndarray, shape (6, 6)
        A = blockdiag( R_WO, R_o^T ) ( nav_msgs ) or blockdiag( R_WO, I3 ) ( fast_lio ).
    """


    # Reference: eq:se-odometry-covariance-layout
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-covariance-rotation-map-pseudocode
    # pseudo-code:
    # A = blockdiag( R_WO, R_o^T )   if nav_msgs   ( a fixed-axis error phi equals the right error R_o^T phi )
    #   = blockdiag( R_WO, I3 )      if fast_lio   ( already a right error )


    rotation_map           = np.zeros( ( 6, 6 ) )
    rotation_map[ :3, :3 ] = rotation_world_odom
    rotation_map[ 3:, 3: ] = odometry_rotation.T if layout == OdometryCovarianceLayout.NAV_MSGS else np.eye( 3 )
    return rotation_map


def compute_scaled_odometry_covariance( rotation_map : np.ndarray, odometry_covariance : np.ndarray, covariance_scale : float ) -> np.ndarray:
    """
    Compute R_odo = kappa A Sigma_o A^T.

    Parameters
    ----------
    rotation_map : array_like, shape (6, 6)
        A from compute_odometry_covariance_rotation_map.
    odometry_covariance : array_like, shape (6, 6)
        Sigma_o with the floor ( select_external_odometry_covariance ).
    covariance_scale : float
        kappa >= 1, the owner-set allowance for the shared IMU and the time-correlated drift.

    Returns
    -------
    ndarray, shape (6, 6)
        R_odo.
    """


    # Reference: eq:se-odometry-covariance-scale
    # Companion: ../pseudocode/odometry_fusion.md#compute-scaled-odometry-covariance-pseudocode
    # pseudo-code:
    # R_odo = kappa A Sigma_o A^T


    return covariance_scale * rotation_map @ odometry_covariance @ rotation_map.T


def is_odometry_fusion_due( odometry_time : float, last_fused_time : float | None, min_interval : float ) -> bool:
    """
    Decide whether an odometry sample is far enough after the last fused one.

    Parameters
    ----------
    odometry_time : float
        t_o, s.
    last_fused_time : float | None
        Stamp of the last fused sample, s; None before the first.
    min_interval : float
        Delta t_fuse, s; 0 fuses every sample.

    Returns
    -------
    bool
        last_fused_time is None or t_o - last_fused_time >= min_interval.
    """


    # Reference: eq:se-odometry-covariance-scale (fusion interval)
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-fusion-due-pseudocode
    # pseudo-code:
    # due = no sample fused yet, or t_o - t_last_fused >= Delta t_fuse


    return last_fused_time is None or odometry_time - last_fused_time >= min_interval


def compute_estimate_pose_at( history_times : np.ndarray, history_positions : np.ndarray, history_rotations : np.ndarray,
                              query_time : float ) -> tuple[ np.ndarray, np.ndarray ] | None:
    """
    Compute the filter's pose at a past time from its pose history.

    Parameters
    ----------
    history_times : array_like, shape (n,)
        t_m, increasing, s.
    history_positions : array_like, shape (n, 3)
        p_hat_m, W, m.
    history_rotations : array_like, shape (n, 3, 3)
        R_hat_m, W <- base.
    query_time : float
        t_o, s.

    Returns
    -------
    ( ndarray, ndarray ) | None
        p_hat( t_o ), R_hat( t_o ); None when t_o is outside [ t_0, t_n-1 ].
    """


    # Reference: eq:se-odometry-delayed-residual (pose at t_o)
    # Companion: ../pseudocode/odometry_fusion.md#compute-estimate-pose-at-pseudocode
    # pseudo-code:
    # if t_o < t_0 or t_o > t_n-1: return None
    # b = first index with t_b >= t_o ; a = max( b - 1, 0 )
    # if t_a == t_b: return the pose at b
    # return compute_interpolated_odometry_pose( ( t_a, t_b ), ( p_a, p_b ), ( R_a, R_b ), t_o )


    times = np.asarray( history_times, dtype = float )
    if times.size == 0 or query_time < times[ 0 ] or query_time > times[ -1 ]:
        return None
    after  = int( np.searchsorted( times, query_time, side = "left" ) )
    before = max( after - 1, 0 )
    if times[ after ] == times[ before ] or times[ after ] == query_time:
        return np.asarray( history_positions[ after ], dtype = float ), np.asarray( history_rotations[ after ], dtype = float )
    return compute_interpolated_odometry_pose( times[ [ before, after ] ], history_positions[ [ before, after ] ],
                                               history_rotations[ [ before, after ] ], query_time )


def compute_delayed_odometry_residual( estimate_position : np.ndarray, estimate_rotation : np.ndarray,
                                       odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> np.ndarray:
    """
    Compute the pose residual between the odometry at t_o and the filter's pose at t_o.

    Parameters
    ----------
    estimate_position : array_like, shape (3,)
        p_hat( t_o ), W, m.
    estimate_rotation : array_like, shape (3, 3)
        R_hat( t_o ).
    odometry_position : array_like, shape (3,)
        p_B, the odometry's base position in W at t_o, m.
    odometry_rotation : array_like, shape (3, 3)
        R_B in W at t_o.

    Returns
    -------
    ndarray, shape (6,)
        r_odo = [ p_B - p_hat( t_o ) ; Log( R_hat( t_o )^T R_B ) ].
    """


    # Reference: eq:se-odometry-delayed-residual
    # Companion: ../pseudocode/odometry_fusion.md#compute-delayed-odometry-residual-pseudocode
    # pseudo-code:
    # r = [ p_B - p_hat( t_o ) ; Log( R_hat( t_o )^T R_B ) ]


    return np.concatenate( [ odometry_position - estimate_position, compute_so3_log( estimate_rotation.T @ odometry_rotation ) ] )


# 03_state_estimation/03_odometry_fusion_and_output.md (eq:se-odometry-post-update-pose), added 2026-12-09: the increment gate's filter reference
def compute_post_update_pose( estimate_position : np.ndarray, estimate_rotation : np.ndarray,
                              position_before   : np.ndarray, rotation_before   : np.ndarray,
                              position_after    : np.ndarray, rotation_after    : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Apply the correction of the current state to the filter's pose at the odometry stamp.

    Parameters
    ----------
    estimate_position : array_like, shape (3,)
        p_hat( t_o ), from the pose history (before the update), W, m.
    estimate_rotation : array_like, shape (3, 3)
        R_hat( t_o ), W <- base.
    position_before, position_after : array_like, shape (3,)
        p_hat^-, p_hat^+, the current position before and after the update, W, m.
    rotation_before, rotation_after : array_like, shape (3, 3)
        R_hat^-, R_hat^+, the current rotation before and after the update, W <- base.

    Returns
    -------
    ( np.ndarray, np.ndarray )
        p_hat^+( t_o ) = p_hat( t_o ) + ( p_hat^+ - p_hat^- ), shape (3,); R_hat^+( t_o ) = R_hat( t_o ) R_hat^-^T R_hat^+, shape (3, 3).
    """


    # Reference: eq:se-odometry-post-update-pose
    # Companion: ../pseudocode/odometry_fusion.md#compute-post-update-pose-pseudocode
    # pseudo-code:
    # p_hat^+( t_o ) = p_hat( t_o ) + ( p_hat^+ - p_hat^- )
    # R_hat^+( t_o ) = R_hat( t_o ) R_hat^-^T R_hat^+          ( R^+ = R^- Exp( dtheta ): the same right correction )


    return estimate_position + ( position_after - position_before ), estimate_rotation @ rotation_before.T @ rotation_after


def compute_odometry_selection( rotation : np.ndarray, degrees_of_freedom : OdometryDegreesOfFreedom ) -> np.ndarray:
    """
    Get the selection M( R ) of the fused pose components.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R_hat, W <- base, at which the base-axis rotation error is mapped to the world yaw error.
    degrees_of_freedom : OdometryDegreesOfFreedom
        POSE, POSITION_YAW or PLANAR_YAW.

    Returns
    -------
    ndarray, shape (6, 6), (4, 6) or (3, 6)
        I6 ; blockdiag( I3, e_z^T R ) ; blockdiag( [ I2 0 ], e_z^T R ).
    """


    # Reference: eq:se-odometry-selection
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-selection-pseudocode
    # pseudo-code:
    # M = I6                                    if pose
    #   = blockdiag( I3, e_z^T R )              if position_yaw
    #   = blockdiag( [ I2 0 ], e_z^T R )        if planar_yaw


    if degrees_of_freedom == OdometryDegreesOfFreedom.POSE:
        return np.eye( 6 )
    position_rows = 3 if degrees_of_freedom == OdometryDegreesOfFreedom.POSITION_YAW else 2
    selection     = np.zeros( ( position_rows + 1, 6 ) )
    selection[ :position_rows, :position_rows ] = np.eye( position_rows )
    selection[ position_rows, 3: ]              = np.asarray( rotation )[ 2, : ]   # e_z^T R
    return selection


def update_state_with_selected_odometry( state               : EkfState,
                                         residual            : np.ndarray,
                                         odometry_covariance : np.ndarray,
                                         estimate_rotation   : np.ndarray,
                                         degrees_of_freedom  : OdometryDegreesOfFreedom ) -> tuple[ EkfState, float, int ]:
    """
    Fuse the selected components of a (possibly delayed) odometry residual by a sequential EKF update with the error reset.

    Parameters
    ----------
    state : EkfState
        Current state X' at the filter time t.
    residual : array_like, shape (6,)
        r_odo from compute_delayed_odometry_residual.
    odometry_covariance : array_like, shape (6, 6)
        R_odo from compute_scaled_odometry_covariance.
    estimate_rotation : array_like, shape (3, 3)
        R_hat( t_o ), at which the residual was formed.
    degrees_of_freedom : OdometryDegreesOfFreedom
        Fused components.

    Returns
    -------
    ( EkfState, float, int )
        X+, the NIS eta of the selected residual, and its dimension.
    """


    # Reference: eq:se-odometry-selected-measurement, eq:se-normalized-innovation
    # Companion: ../pseudocode/odometry_fusion.md#update-state-with-selected-odometry-pseudocode
    # pseudo-code:
    # M_o = compute_odometry_selection( R_hat( t_o ), dof ) ; M_t = compute_odometry_selection( R_hat( t ), dof )
    # r_s = M_o r ; H_s = M_t compute_odometry_jacobian() ; R_s = M_o R_odo M_o^T
    # eta = r_s^T ( H_s P H_s^T + R_s )^-1 r_s
    # K = compute_kalman_gain( P, H_s, R_s ) ; dx = K r_s ; P = Joseph ; x = inject dx ; x = apply_error_reset( x, dx )


    selection_odometry = compute_odometry_selection( estimate_rotation, degrees_of_freedom )
    selection_current  = compute_odometry_selection( state.rotation, degrees_of_freedom )
    selected_residual  = selection_odometry @ residual
    jac                = selection_current @ compute_odometry_jacobian()
    selected_noise     = selection_odometry @ odometry_covariance @ selection_odometry.T
    nis                = compute_normalized_innovation_squared( selected_residual, compute_innovation_covariance( state.covariance, jac, selected_noise ) )


    gain       = compute_kalman_gain( state.covariance, jac, selected_noise )
    error      = gain @ selected_residual
    covariance = compute_joseph_covariance( state.covariance, gain, jac, selected_noise )
    corrected  = update_state_with_error( state, error, covariance )


    return apply_error_reset( corrected, error ), nis, int( selected_residual.size )
