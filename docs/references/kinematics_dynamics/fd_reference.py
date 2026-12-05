#!/usr/bin/env python3
"""
Created on Sat Dec 05 19:15:00 2026

Forward dynamics reference for a floating-base legged robot (Go2 by default), with Pinocchio.

Given q, v and the joint torques, find the generalized acceleration a (and, with stance feet, the contact forces):

    free:        a = M^-1 ( S^T tau - h )                                           (ABA, O(n))
    with feet:   [ M     -J_c^T ] [ a ]   [ S^T tau - h      ]
                 [ J_c    0     ] [ f ] = [ -J_c_dot v       ]                      (stance feet do not accelerate)

The second form is the same pair of equations the WBC imposes (dynamics + stance no-acceleration), solved here for
the motion instead of for the torques. Companion of id_reference.py: fd( q, v, id( q, v, a ) ) = a.

Run it for a self-check: python3 fd_reference.py [--urdf PATH]   (source /opt/ros/jazzy/setup.bash first)

@author: Aidan Carrier
"""

from __future__ import annotations

import argparse

import numpy as np
import pinocchio as pin

from fk_reference import (GO2_FOOT_FRAMES, build_standing_configuration, compute_frame_jacobian_derivative_times_velocity,
                          get_default_urdf_path, load_robot_model)
from id_reference import (FREE_FLYER_VELOCITY_SIZE, compute_contact_jacobian, compute_inverse_dynamics, compute_mass_matrix,
                          compute_nonlinear_effects, compute_static_stance_forces)


SIMULATION_STEP = 0.001   # s, step of the self-check integration (the Gazebo physics step)
SIMULATION_TIME = 0.5     # s, length of the self-check stance simulation


def build_generalized_torque( model : pin.Model, joint_torques : np.ndarray ) -> np.ndarray:
    """
    Build S^T tau: zeros on the free-flyer rows, the joint torques after.

    Parameters
    ----------
    model : pinocchio.Model
        Floating-base model.
    joint_torques : array_like, shape (nv - 6,)
        Joint torques, N m.

    Returns
    -------
    ndarray, shape (nv,)
        ( 0_6, tau ).
    """

    # pseudo-code:
    # return concat( zeros( 6 ), tau )

    return np.concatenate( ( np.zeros( FREE_FLYER_VELOCITY_SIZE ), np.asarray( joint_torques, dtype = float ) ) )


def compute_forward_dynamics( model : pin.Model, data : pin.Data, q : np.ndarray, v : np.ndarray, generalized_torque : np.ndarray ) -> np.ndarray:
    """
    Compute the acceleration of the free (no-contact) system with the articulated body algorithm.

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
    generalized_torque : array_like, shape (nv,)
        S^T tau (plus any external generalized force).

    Returns
    -------
    ndarray, shape (nv,)
        a = M^-1 ( tau_full - h ).
    """

    # pseudo-code:
    # a = aba( q, v, tau_full )

    return pin.aba( model, data, np.asarray( q, dtype = float ), np.asarray( v, dtype = float ),
                    np.asarray( generalized_torque, dtype = float ) ).copy()


def compute_forward_dynamics_explicit( model : pin.Model, data : pin.Data, q : np.ndarray, v : np.ndarray, generalized_torque : np.ndarray ) -> np.ndarray:
    """
    Compute the same acceleration from the mass matrix (slower, shows the equation).

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q, v, generalized_torque : array_like
        Configuration (nq), velocity (nv), S^T tau (nv).

    Returns
    -------
    ndarray, shape (nv,)
        a = solve( M, tau_full - h ).
    """

    # pseudo-code:
    # a = solve( M( q ), tau_full - h( q, v ) )        (Cholesky in practice; never invert M)

    mass_matrix = compute_mass_matrix( model, data, q )

    return np.linalg.solve( mass_matrix, np.asarray( generalized_torque, dtype = float ) - compute_nonlinear_effects( model, data, q, v ) )


def compute_contact_forward_dynamics( model          : pin.Model,
                                      data           : pin.Data,
                                      q              : np.ndarray,
                                      v              : np.ndarray,
                                      joint_torques  : np.ndarray,
                                      contact_frames : tuple[ str, ... ] ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the acceleration and contact forces with the stance feet held (rigid point contacts, no friction limit).

    Parameters
    ----------
    model : pinocchio.Model
        Floating-base model.
    data : pinocchio.Data
        Its workspace.
    q, v : array_like
        Configuration (nq) and velocity (nv).
    joint_torques : array_like, shape (nv - 6,)
        Joint torques, N m.
    contact_frames : tuple[ str, ... ]
        Stance-foot frames.

    Returns
    -------
    tuple[ ndarray, ndarray ]
        a (nv,) and contact forces (k, 3) on the feet, world axes, N.
    """

    # pseudo-code (KKT system):
    # K   = [ M  -J_c^T ; J_c  0 ]
    # rhs = [ S^T tau - h ; -J_c_dot v ]
    # ( a, f ) = solve( K, rhs )

    mass_matrix = compute_mass_matrix( model, data, q )
    bias        = compute_nonlinear_effects( model, data, q, v )
    jacobian    = compute_contact_jacobian( model, data, q, contact_frames )
    drift       = np.concatenate( [ compute_frame_jacobian_derivative_times_velocity( model, data, q, v, name ) for name in contact_frames ] ) \
                  if contact_frames else np.zeros( 0 )
    rows        = jacobian.shape[ 0 ]
    kkt         = np.block( [ [ mass_matrix, -jacobian.T ], [ jacobian, np.zeros( ( rows, rows ) ) ] ] )
    rhs         = np.concatenate( ( build_generalized_torque( model, joint_torques ) - bias, -drift ) )
    solution    = np.linalg.solve( kkt, rhs )

    return solution[ :model.nv ], solution[ model.nv: ].reshape( -1, 3 )


def update_state_semi_implicit_euler( model : pin.Model, q : np.ndarray, v : np.ndarray, a : np.ndarray, dt : float ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Advance the state one step: velocity first, then configuration on the manifold.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    q, v, a : array_like
        Configuration (nq), velocity (nv), acceleration (nv).
    dt : float
        Step, s.

    Returns
    -------
    tuple[ ndarray, ndarray ]
        q_next = integrate( q, v_next dt ), v_next = v + a dt.
    """

    # pseudo-code:
    # v_next = v + a dt
    # q_next = integrate( q, v_next dt )        (quaternion stays unit)

    v_next = np.asarray( v, dtype = float ) + np.asarray( a, dtype = float ) * dt

    return pin.integrate( model, np.asarray( q, dtype = float ), v_next * dt ), v_next


def main() -> None:
    """
    Self-check: ABA against M^-1, the ID/FD round trip, and a held stand under the static torques.
    """

    # pseudo-code:
    # random state: aba == solve( M, tau - h ) ; fd( id( a ) ) == a
    # stand: tau from the static stance ; simulate with feet held ; base stays put, forces match ID

    parser = argparse.ArgumentParser( description = "Go2 forward dynamics self-check" )
    parser.add_argument( "--urdf", default = None, help = "URDF path (default: installed go2_description)" )
    arguments = parser.parse_args()

    model, data = load_robot_model( arguments.urdf or get_default_urdf_path() )
    rng         = np.random.default_rng( 3 )
    q           = pin.randomConfiguration( model, -np.ones( model.nq ), np.ones( model.nq ) )
    v, a        = rng.normal( size = model.nv ), rng.normal( size = model.nv )
    tau_full    = compute_inverse_dynamics( model, data, q, v, a )
    print( f"max | aba - solve( M, tau - h ) |: "
           f"{np.max( np.abs( compute_forward_dynamics( model, data, q, v, tau_full ) - compute_forward_dynamics_explicit( model, data, q, v, tau_full ) ) ):.2e}" )
    print( f"max | fd( id( a ) ) - a |: {np.max( np.abs( compute_forward_dynamics( model, data, q, v, tau_full ) - a ) ):.2e}" )

    q_stand                = build_standing_configuration( model )
    forces_id, torques     = compute_static_stance_forces( model, data, q_stand, GO2_FOOT_FRAMES )
    q_sim, v_sim           = q_stand.copy(), np.zeros( model.nv )
    for _ in range( int( SIMULATION_TIME / SIMULATION_STEP ) ):
        a_sim, forces_fd   = compute_contact_forward_dynamics( model, data, q_sim, v_sim, torques, GO2_FOOT_FRAMES )
        q_sim, v_sim       = update_state_semi_implicit_euler( model, q_sim, v_sim, a_sim, SIMULATION_STEP )

    print( f"stand held {SIMULATION_TIME} s: base moved {np.linalg.norm( q_sim[ :3 ] - q_stand[ :3 ] ):.2e} m, "
           f"max | f_fd - f_id | {np.max( np.abs( forces_fd - forces_id ) ):.2e} N" )


if __name__ == "__main__":
    main()
