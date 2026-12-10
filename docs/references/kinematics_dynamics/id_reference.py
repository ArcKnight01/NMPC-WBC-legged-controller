#!/usr/bin/env python3
"""
Created on Sat Dec 05 19:00:00 2026

Inverse dynamics reference for a floating-base legged robot (Go2 by default), with Pinocchio.

Given q, v and the generalized acceleration a (and contact forces), find the generalized forces:

    M( q ) a + h( q, v ) = S^T tau + J_c( q )^T f        (floating-base equations of motion)

    M   (nv x nv)  joint-space mass matrix (CRBA)
    h   (nv)       Coriolis, centrifugal and gravity terms (RNEA with a = 0)
    S   (n_j x nv) actuation selector [ 0  I ]: the first 6 rows (free flyer) carry no torque
    J_c (3k x nv)  stacked stance-foot Jacobians, linear rows, world axes
    f   (3k)       contact forces on the feet, world axes, N

Written next to PythonIK_Code/NumericalIKSolverG1.py's Pinocchio helpers; the same calls serve the WBC.

Run it for a self-check: python3 id_reference.py [--urdf PATH]   (source /opt/ros/jazzy/setup.bash first)

@author: Aidan Carrier
"""

from __future__ import annotations

import argparse

import numpy as np
import pinocchio as pin

from fk_reference import (GO2_FOOT_FRAMES, build_standing_configuration, compute_frame_jacobian, get_default_urdf_path,
                          load_robot_model)


FREE_FLYER_VELOCITY_SIZE = 6   # v entries of the floating base; the unactuated rows of the equations of motion


def compute_mass_matrix( model : pin.Model, data : pin.Data, q : np.ndarray ) -> np.ndarray:
    """
    Compute the joint-space mass matrix with the composite rigid body algorithm.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.

    Returns
    -------
    ndarray, shape (nv, nv)
        M( q ), symmetric positive definite.
    """

    # pseudo-code:
    # M = crba( q )                    (Pinocchio fills the upper triangle)
    # M = triu( M ) + triu( M, 1 )^T

    mass_matrix = pin.crba( model, data, np.asarray( q, dtype = float ) )

    return np.triu( mass_matrix ) + np.triu( mass_matrix, 1 ).T


def compute_nonlinear_effects( model : pin.Model, data : pin.Data, q : np.ndarray, v : np.ndarray ) -> np.ndarray:
    """
    Compute the Coriolis, centrifugal and gravity terms.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.
    v : array_like, shape (nv,)
        Generalized velocity.

    Returns
    -------
    ndarray, shape (nv,)
        h( q, v ) = C( q, v ) v + g( q ) = RNEA( q, v, 0 ).
    """

    # pseudo-code:
    # h = nonLinearEffects( q, v )

    return pin.nonLinearEffects( model, data, np.asarray( q, dtype = float ), np.asarray( v, dtype = float ) ).copy()


def compute_gravity_vector( model : pin.Model, data : pin.Data, q : np.ndarray ) -> np.ndarray:
    """
    Compute the generalized gravity term.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.

    Returns
    -------
    ndarray, shape (nv,)
        g( q ) = RNEA( q, 0, 0 ).
    """

    # pseudo-code:
    # g = computeGeneralizedGravity( q )

    return pin.computeGeneralizedGravity( model, data, np.asarray( q, dtype = float ) ).copy()


def compute_contact_jacobian( model : pin.Model, data : pin.Data, q : np.ndarray, contact_frames : tuple[ str, ... ] ) -> np.ndarray:
    """
    Stack the linear Jacobians of the contact frames in world axes.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.
    contact_frames : tuple[ str, ... ]
        Stance-foot frame names.

    Returns
    -------
    ndarray, shape (3 * len( contact_frames ), nv)
        J_c, point contacts (forces only, no moments).
    """

    # pseudo-code:
    # J_c = stack( J_lwa,i( q )[ 0:3, : ] for each contact frame i )

    if not contact_frames:
        return np.zeros( ( 0, model.nv ) )

    return np.vstack( [ compute_frame_jacobian( model, data, q, name )[ :3, : ] for name in contact_frames ] )


def compute_inverse_dynamics( model : pin.Model, data : pin.Data, q : np.ndarray, v : np.ndarray, a : np.ndarray ) -> np.ndarray:
    """
    Compute the generalized forces for a motion without contacts (recursive Newton-Euler).

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.
    v : array_like, shape (nv,)
        Generalized velocity.
    a : array_like, shape (nv,)
        Generalized acceleration.

    Returns
    -------
    ndarray, shape (nv,)
        tau_full = M a + h. Its first 6 entries are the wrench the base would need, which a floating base cannot supply.
    """

    # pseudo-code:
    # tau_full = rnea( q, v, a )            (O(n), equal to M a + h)

    return pin.rnea( model, data, np.asarray( q, dtype = float ), np.asarray( v, dtype = float ), np.asarray( a, dtype = float ) ).copy()


def compute_inverse_dynamics_with_contacts( model          : pin.Model,
                                            data           : pin.Data,
                                            q              : np.ndarray,
                                            v              : np.ndarray,
                                            a              : np.ndarray,
                                            contact_forces : np.ndarray,
                                            contact_frames : tuple[ str, ... ] ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the joint torques for a motion with given contact forces, and the base residual.

    Parameters
    ----------
    model : pinocchio.Model
        Floating-base model.
    data : pinocchio.Data
        Its workspace.
    q, v, a : array_like
        Configuration (nq), velocity (nv) and acceleration (nv).
    contact_forces : array_like, shape (k, 3)
        Force on each stance foot, world axes, N.
    contact_frames : tuple[ str, ... ]
        The k stance-foot frames.

    Returns
    -------
    tuple[ ndarray, ndarray ]
        tau (n_j,) = ( M a + h - J_c^T f )[ 6: ], and the base residual (6,) = ( M a + h - J_c^T f )[ :6 ], which is
        zero only if a and f are dynamically consistent (the WBC enforces it as an equality).
    """

    # pseudo-code:
    # generalized = rnea( q, v, a ) - J_c^T f
    # base residual = generalized[ 0:6 ]    (no actuator there: must be 0)
    # tau           = generalized[ 6: ]

    jacobian    = compute_contact_jacobian( model, data, q, contact_frames )
    generalized = compute_inverse_dynamics( model, data, q, v, a ) - jacobian.T @ np.asarray( contact_forces, dtype = float ).reshape( -1 )

    return generalized[ FREE_FLYER_VELOCITY_SIZE: ], generalized[ :FREE_FLYER_VELOCITY_SIZE ]


def compute_static_stance_forces( model : pin.Model, data : pin.Data, q : np.ndarray, contact_frames : tuple[ str, ... ] ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute contact forces and torques that hold a pose still (a = 0, v = 0): minimum-norm forces from the base rows.

    Parameters
    ----------
    model : pinocchio.Model
        Floating-base model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.
    contact_frames : tuple[ str, ... ]
        Stance-foot frames.

    Returns
    -------
    tuple[ ndarray, ndarray ]
        Forces (k, 3) in world axes, N, and joint torques (n_j,), N m. No friction-cone check: the WBC adds that.
    """

    # pseudo-code:
    # base rows:  J_c,b^T f = g_b                       (6 equations, 3k unknowns)
    # f = lstsq( J_c,b^T, g_b )                          (minimum norm)
    # tau = g_j - J_c,j^T f

    gravity  = compute_gravity_vector( model, data, q )
    jacobian = compute_contact_jacobian( model, data, q, contact_frames )
    base     = slice( 0, FREE_FLYER_VELOCITY_SIZE )
    joints   = slice( FREE_FLYER_VELOCITY_SIZE, model.nv )
    forces   = np.linalg.lstsq( jacobian[ :, base ].T, gravity[ base ], rcond = None )[ 0 ]
    torques  = gravity[ joints ] - jacobian[ :, joints ].T @ forces

    return forces.reshape( -1, 3 ), torques


def main() -> None:
    """
    Self-check: RNEA against M a + h, and a static four-foot stance (forces sum to m g, base residual zero).
    """

    # pseudo-code:
    # random q, v, a: || rnea - ( M a + h ) || ~ 0
    # stand: f, tau = static stance ; sum f_z = m g ; residual( 0, 0, f ) ~ 0

    parser = argparse.ArgumentParser( description = "Go2 inverse dynamics self-check" )
    parser.add_argument( "--urdf", default = None, help = "URDF path (default: installed go2_description)" )
    arguments = parser.parse_args()

    model, data = load_robot_model( arguments.urdf or get_default_urdf_path() )
    rng         = np.random.default_rng( 2 )
    q           = pin.randomConfiguration( model, -np.ones( model.nq ), np.ones( model.nq ) )
    v, a        = rng.normal( size = model.nv ), rng.normal( size = model.nv )
    explicit    = compute_mass_matrix( model, data, q ) @ a + compute_nonlinear_effects( model, data, q, v )
    print( f"max | rnea - ( M a + h ) |: {np.max( np.abs( compute_inverse_dynamics( model, data, q, v, a ) - explicit ) ):.2e}" )

    q_stand          = build_standing_configuration( model )
    forces, torques  = compute_static_stance_forces( model, data, q_stand, GO2_FOOT_FRAMES )
    zero             = np.zeros( model.nv )
    _, base_residual = compute_inverse_dynamics_with_contacts( model, data, q_stand, zero, zero, forces, GO2_FOOT_FRAMES )
    weight           = pin.computeTotalMass( model ) * np.linalg.norm( model.gravity.linear )
    print( f"stand: sum f_z {forces[ :, 2 ].sum():.3f} N against m g {weight:.3f} N; base residual {np.max( np.abs( base_residual ) ):.2e}" )
    print( "stand forces per foot (N):\n", np.round( forces, 3 ) )
    print( "stand torques (N m), FL FR RL RR x ( hip thigh calf ):\n", np.round( torques.reshape( 4, 3 ), 3 ) )


if __name__ == "__main__":
    main()
