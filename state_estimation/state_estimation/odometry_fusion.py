"""
Created on Sat Dec 05 12:00:00 2026

Proposed stubs (review): fusion of an external odometry source by covariance intersection.

ROS-independent. Leg-inertial odometry drifts in position and yaw; an external
visual- or lidar-inertial odometry can bound that drift. Both use the same
IMU, so their errors are correlated by an unknown amount, and covariance
intersection fuses them without knowing that correlation. Every function here
is a proposed stub with its final signature and equation: it raises
NotImplementedError, and nothing in the node or the replay calls it.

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

from state_estimation.ekf_core import EkfState


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Choosing omega" (determinant and trace criteria)
class IntersectionCriterion( StrEnum ):
    """Proposed. Criterion that chooses the covariance-intersection weight omega."""

    DETERMINANT = "determinant"   # minimize -log det Lambda( omega ): the volume of the fused ellipsoid
    TRACE       = "trace"         # minimize tr( Lambda( omega )^-1 ): the sum of the fused variances


# PROPOSED STUB (review): odometry-fusion diagram block "Align Timestamps" (no equation in the reference; proposed form)
def is_odometry_time_aligned( odometry_time : float, estimate_time : float, max_time_offset : float ) -> bool:
    """
    Proposed stub. Determine whether an odometry sample is close enough in time to the estimate to be fused.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    aligned = | t_odo - t | <= Delta t_max.
    Review: Delta t_max, and whether late odometry should instead be fused
    against a buffered past estimate.
    """


    # pseudo-code:
    # aligned = | t_odo - t | <= dt_max


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): odometry-fusion diagram block "Align Timestamps" (no equation in the reference; proposed form)
def compute_interpolated_odometry_pose( times : np.ndarray, positions : np.ndarray, rotations : np.ndarray, query_time : float ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Proposed stub. Compute the odometry pose at the estimate's time from the two bracketing samples.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    alpha = ( t - t_a ) / ( t_b - t_a ) ;
    p( t ) = p_a + alpha ( p_b - p_a ) ;
    R( t ) = R_a Exp( alpha Log( R_a^T R_b ) ).
    """


    # pseudo-code:
    # alpha = ( t - t_a ) / ( t_b - t_a )
    # p = p_a + alpha ( p_b - p_a )
    # R = R_a Exp( alpha Log( R_a^T R_b ) )


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): odometry-fusion diagram block "Transform Odometry Frame" (T_W<-odom)
def compute_odometry_pose_in_world( transform_world_odom : np.ndarray, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Proposed stub. Compute the odometry pose in the filter's world frame W.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    p_odo^W = R_Wo p_odo + t_Wo ; R_odo^W = R_Wo R_odo.
    Review: how T_W<-odom is obtained (first matched pair at start-up, or a
    static TF), and whether the odometry base frame equals ours.
    """


    # pseudo-code:
    # p_W = R_Wo p_odo + t_Wo
    # R_W = R_Wo R_odo


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): odometry-fusion diagram block "Transform Odometry Frame" ("covariance rotation"; proposed form)
def compute_odometry_covariance_in_world( rotation_world_odom : np.ndarray, odometry_rotation : np.ndarray, odometry_pose_covariance : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the odometry pose covariance R_odo in the residual's coordinates.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    A = blockdiag( R_Wo, R_odo^T ): a fixed-axis error phi in the odometry
    frame equals the right error R_odo^T phi, and positions rotate by R_Wo.
    Review: derived here; the diagram only says "covariance rotation".
    """


    # pseudo-code:
    # A     = blockdiag( R_Wo, R_odo^T )
    # R_odo = A Sigma_odo A^T


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (odometry residual)
def compute_odometry_residual( state : EkfState, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the pose residual between the odometry and the filter.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    r_odo = [ p_odo - p ; Log( R^T R_odo ) ].
    """


    # pseudo-code:
    # r_p = p_odo - p
    # r_R = Log( R^T R_odo )
    # r   = [ r_p ; r_R ]


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (H of the pose residual)
def compute_odometry_jacobian() -> np.ndarray:
    """
    Proposed stub. Get the Jacobian of the pose residual with respect to the error state.

    Returns
    -------
    ndarray, shape (6, 27)
        H: identity on dp (rows 0:3) and on dtheta (rows 3:6), zero elsewhere.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    To first order p = p_hat + dp and Log( R^T R_odo ) = Log( R_hat^T R_odo ) - dtheta,
    so H = [ I 0 0 ... ; 0 0 I ... ] in the order [ dp, dv, dtheta, dd, db_a, db_g ].
    Review: the reference writes H without its blocks.
    """


    # pseudo-code:
    # H = zeros( 6, 27 ) ; H[ 0:3, dp ] = I3 ; H[ 3:6, dtheta ] = I3


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (fused information matrix)
def compute_covariance_intersection_information( covariance : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed stub. Compute the fused information matrix of covariance intersection.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    Lambda = omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H.
    """


    # pseudo-code:
    # Lambda = omega inverse( P ) + ( 1 - omega ) H^T inverse( R_odo ) H


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" (fused error estimate)
def compute_covariance_intersection_error( information : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, residual : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed stub. Compute the fused error estimate of covariance intersection.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r_odo.
    Equivalent Kalman form: K_omega = P_omega H^T ( H P_omega H^T + R_omega )^-1
    with P_omega = P / omega and R_omega = R_odo / ( 1 - omega ).
    """


    # pseudo-code:
    # dx = inverse( Lambda ) ( 1 - omega ) H^T inverse( R_odo ) r
    #
    # alternative: Kalman form with P / omega and R_odo / ( 1 - omega ), reusing compute_kalman_gain


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Choosing omega"
def compute_covariance_intersection_weight( covariance          : np.ndarray,
                                            jacobian            : np.ndarray,
                                            odometry_covariance : np.ndarray,
                                            criterion           : IntersectionCriterion ) -> float:
    """
    Proposed stub. Compute the covariance-intersection weight omega that minimizes the chosen criterion.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    DETERMINANT: omega* = argmin_{omega in [0, 1]} -log det Lambda( omega ),
    stationary where tr( Lambda^-1 ( P^-1 - H^T R_odo^-1 H ) ) = 0.
    TRACE: omega* = argmin_{omega in [0, 1]} tr( Lambda( omega )^-1 ).
    Both are convex in omega; golden-section search or a few Newton steps.
    Review: which criterion; for TRACE, over the 6 observed coordinates or with unit scaling.
    """


    # pseudo-code:
    # DETERMINANT: omega = argmin over [0, 1] of -log det( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H )
    # TRACE:       omega = argmin over [0, 1] of tr( inverse( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H ) )
    # 1-D search: golden section on [0, 1]


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)" ("fails a Mahalanobis gate"); diagram block "Gate & Fall Back"
def compute_odometry_mahalanobis_distance( residual : np.ndarray, jacobian : np.ndarray, covariance : np.ndarray, odometry_covariance : np.ndarray ) -> float:
    """
    Proposed stub. Compute the squared Mahalanobis distance of the odometry residual.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    S = H P H^T + R_odo ; D^2 = r_odo^T S^-1 r_odo.
    Review: S assumes independent errors, which covariance intersection does not;
    an alternative gate uses P / omega and R_odo / ( 1 - omega ).
    """


    # pseudo-code:
    # S   = H P H^T + R_odo
    # D^2 = r^T inverse( S ) r


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): odometry-fusion diagram block "Gate & Fall Back"
def is_odometry_accepted( mahalanobis_distance : float, gate_threshold : float ) -> bool:
    """
    Proposed stub. Determine whether the odometry passes the chi-square gate.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    accepted = D^2 <= chi^2_{6, 1 - alpha}; otherwise the filter keeps its kinematic state.
    Review: the gate level, and how many rejections in a row reset T_W<-odom.
    """


    # pseudo-code:
    # accepted = D^2 <= chi2_threshold


    raise NotImplementedError( "proposed stub: needs review" )


# PROPOSED STUB (review): 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)"; diagram "External Odometry Fusion" group
def update_state_with_odometry( state               : EkfState,
                                odometry_position   : np.ndarray,
                                odometry_rotation   : np.ndarray,
                                odometry_covariance : np.ndarray,
                                gate_threshold      : float,
                                criterion           : IntersectionCriterion ) -> EkfState:
    """
    Proposed stub. Fuse one time-aligned, world-frame odometry pose into the state by covariance intersection.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    r = r_odo ; H ; gate on D^2 ; omega* ; Lambda ; dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r ;
    P+ = Lambda^-1 ; inject dx ; reset.
    Review: the reference marks this form as a local linearized adaptation
    that must be validated before it is implemented.
    """


    # pseudo-code:
    # r = compute_odometry_residual( x, p_odo, R_odo ) ; H = compute_odometry_jacobian()
    # if not is_odometry_accepted( compute_odometry_mahalanobis_distance( r, H, P, R_odo ), chi2 ): return x
    # omega  = compute_covariance_intersection_weight( P, H, R_odo, criterion )
    # Lambda = compute_covariance_intersection_information( P, H, R_odo, omega )
    # dx     = compute_covariance_intersection_error( Lambda, H, R_odo, r, omega )
    # x      = update_state_with_error( x, dx, inverse( Lambda ) ) ; apply_error_reset( x, dx )


    raise NotImplementedError( "proposed stub: needs review" )
