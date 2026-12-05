#!/usr/bin/env python3
"""
Created on Sat Dec 05 18:45:00 2026

Inverse kinematics reference for a floating-base legged robot (Go2 by default), with Pinocchio.

Damped least-squares Newton-Raphson on SE(3) body-twist errors, as in newton_raphson_ik_pinocchio_g1_arm of
PythonIK_Code/NumericalIKSolverG1.py: log6 error, LOCAL Jacobian, damped pseudo-inverse, step-norm limit,
optional home-posture null-space term, pin.integrate. Adds the multi-foot position IK a quadruped needs
(stack one 3-row position task per foot, base held fixed), as in solve_g1_multi_end_effector_position_ik.

Run it for a self-check: python3 ik_reference.py [--urdf PATH]   (source /opt/ros/jazzy/setup.bash first)

@author: Aidan Carrier
"""

from __future__ import annotations

import argparse

import numpy as np
import pinocchio as pin

from fk_reference import (GO2_FOOT_FRAMES, build_standing_configuration, compute_foot_positions, compute_frame_jacobian,
                          compute_frame_pose, get_default_urdf_path, get_frame_id, load_robot_model)


DEFAULT_MAX_ITERATIONS        = 100     # Newton iterations before giving up
DEFAULT_POSITION_TOLERANCE    = 1e-4    # m, translational error norm to stop
DEFAULT_ORIENTATION_TOLERANCE = 1e-3    # rad, rotational error norm to stop
DEFAULT_DAMPING               = 1e-4    # lambda of the damped pseudo-inverse (same as the G1 solver)
DEFAULT_MAX_STEP_NORM         = 0.25    # rad, largest joint update per iteration
FREE_FLYER_VELOCITY_SIZE      = 6       # v entries of the floating base ( v_b, omega_b )


def compute_body_twist_error( T_current : np.ndarray, T_target : np.ndarray ) -> np.ndarray:
    """
    Compute the body-frame twist that moves the current pose to the target in unit time.

    Parameters
    ----------
    T_current : array_like, shape (4, 4)
        Current frame pose T_WF.
    T_target : array_like, shape (4, 4)
        Target frame pose T_WF*.

    Returns
    -------
    ndarray, shape (6,)
        V_b = log6( T_current^-1 T_target ) = ( linear (m), angular (rad) ), Pinocchio order.
    """

    # pseudo-code:
    # T_err = T_current^-1 T_target        (target seen from the current frame)
    # V_b   = log6( T_err )

    error = pin.SE3( np.asarray( T_current, dtype = float ) ).inverse() * pin.SE3( np.asarray( T_target, dtype = float ) )

    return pin.log6( error ).vector.copy()


def compute_damped_least_squares_step( jacobian : np.ndarray, error : np.ndarray, damping : float ) -> np.ndarray:
    """
    Compute the damped least-squares step.

    Parameters
    ----------
    jacobian : array_like, shape (m, n)
        Task Jacobian J.
    error : array_like, shape (m,)
        Task error e.
    damping : float
        lambda; 0 gives the plain pseudo-inverse (singular near straight legs).

    Returns
    -------
    ndarray, shape (n,)
        delta = J^T ( J J^T + lambda^2 I )^-1 e, the minimiser of || J delta - e ||^2 + lambda^2 || delta ||^2.
    """

    # pseudo-code:
    # A     = J J^T + lambda^2 I
    # delta = J^T solve( A, e )

    jacobian = np.asarray( jacobian, dtype = float )
    gram     = jacobian @ jacobian.T + damping**2 * np.eye( jacobian.shape[ 0 ] )

    return jacobian.T @ np.linalg.solve( gram, np.asarray( error, dtype = float ) )


def compute_nullspace_projector( jacobian : np.ndarray, damping : float ) -> np.ndarray:
    """
    Compute the null-space projector of a task.

    Parameters
    ----------
    jacobian : array_like, shape (m, n)
        Task Jacobian J.
    damping : float
        lambda of the damped pseudo-inverse.

    Returns
    -------
    ndarray, shape (n, n)
        N = I - J^# J, with J^# = J^T ( J J^T + lambda^2 I )^-1; motions N z leave the task (almost) unchanged.
    """

    # pseudo-code:
    # J_pinv = J^T ( J J^T + lambda^2 I )^-1
    # N      = I - J_pinv J

    jacobian = np.asarray( jacobian, dtype = float )
    gram     = jacobian @ jacobian.T + damping**2 * np.eye( jacobian.shape[ 0 ] )
    pinv     = jacobian.T @ np.linalg.inv( gram )

    return np.eye( jacobian.shape[ 1 ] ) - pinv @ jacobian


def apply_step_norm_limit( step : np.ndarray, max_step_norm : float ) -> np.ndarray:
    """
    Scale a step down to a maximum Euclidean norm.

    Parameters
    ----------
    step : array_like, shape (n,)
        Proposed step.
    max_step_norm : float
        Largest allowed norm; a non-positive value disables the limit.

    Returns
    -------
    ndarray, shape (n,)
        step * min( 1, max / ||step|| ).
    """

    # pseudo-code:
    # if max > 0 and ||step|| > max: step *= max / ||step||

    step = np.asarray( step, dtype = float )
    norm = float( np.linalg.norm( step ) )

    if max_step_norm > 0.0 and norm > max_step_norm:
        return step * ( max_step_norm / norm )

    return step


def solve_frame_pose_ik( model                 : pin.Model,
                         data                  : pin.Data,
                         q_initial             : np.ndarray,
                         frame_name            : str,
                         T_target              : np.ndarray,
                         active_velocity_index : np.ndarray | None = None,
                         q_home                : np.ndarray | None = None,
                         nullspace_gain        : float             = 0.0,
                         max_iterations        : int               = DEFAULT_MAX_ITERATIONS,
                         position_tolerance    : float             = DEFAULT_POSITION_TOLERANCE,
                         orientation_tolerance : float             = DEFAULT_ORIENTATION_TOLERANCE,
                         damping               : float             = DEFAULT_DAMPING,
                         max_step_norm         : float             = DEFAULT_MAX_STEP_NORM ) -> dict:
    """
    Solve full-pose (6-D) IK for one frame by damped Newton-Raphson.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q_initial : array_like, shape (nq,)
        Initial configuration.
    frame_name : str
        Frame to place.
    T_target : array_like, shape (4, 4)
        Target pose of the frame in the world.
    active_velocity_index : array_like of int, optional
        Velocity columns the solver may move (default: all nv). Fixing the base means passing only joint columns.
    q_home : array_like, shape (nq,), optional
        Home posture for the null-space term (used only when every column is active).
    nullspace_gain : float, optional
        Gain of the home-posture term; 0 disables it.
    max_iterations, position_tolerance, orientation_tolerance, damping, max_step_norm
        Solver settings, see the DEFAULT_* constants.

    Returns
    -------
    dict
        success, q, iterations, position_error_norm (m), orientation_error_norm (rad).
    """

    # pseudo-code (same loop as the G1 solver):
    # for k in iterations:
    #     V = log6( T( q )^-1 T* ) ; if || V_lin || < eps_p and || V_ang || < eps_r: return success
    #     J = J_local( q )[ :, active ]
    #     delta = J^T ( J J^T + lambda^2 I )^-1 V
    #     if home posture: delta += k_n N ( q_home - q )        (difference taken in the tangent space)
    #     delta = limit( delta, max norm )
    #     q = integrate( q, scatter( delta ) )

    q        = np.asarray( q_initial, dtype = float ).copy()
    frame_id = get_frame_id( model, frame_name )
    active   = np.arange( model.nv ) if active_velocity_index is None else np.asarray( active_velocity_index, dtype = int )

    for iteration in range( max_iterations ):
        twist_error       = compute_body_twist_error( compute_frame_pose( model, data, q, frame_name ), T_target )
        position_error    = float( np.linalg.norm( twist_error[ :3 ] ) )
        orientation_error = float( np.linalg.norm( twist_error[ 3: ] ) )

        if position_error < position_tolerance and orientation_error < orientation_tolerance:
            return { "success" : True, "q" : q, "iterations" : iteration,
                     "position_error_norm" : position_error, "orientation_error_norm" : orientation_error }

        jacobian = pin.computeFrameJacobian( model, data, q, frame_id, pin.ReferenceFrame.LOCAL )[ :, active ]
        step     = compute_damped_least_squares_step( jacobian, twist_error, damping )

        if q_home is not None and nullspace_gain > 0.0 and active.size == model.nv:
            step += nullspace_gain * ( compute_nullspace_projector( jacobian, damping ) @ pin.difference( model, q, q_home ) )

        velocity           = np.zeros( model.nv )
        velocity[ active ] = apply_step_norm_limit( step, max_step_norm )
        q                  = pin.integrate( model, q, velocity )

    return { "success" : False, "q" : q, "iterations" : max_iterations,
             "position_error_norm" : position_error, "orientation_error_norm" : orientation_error }


def solve_foot_positions_ik( model              : pin.Model,
                             data               : pin.Data,
                             q_initial          : np.ndarray,
                             foot_targets       : np.ndarray,
                             foot_frames        : tuple[ str, ... ] = GO2_FOOT_FRAMES,
                             max_iterations     : int               = DEFAULT_MAX_ITERATIONS,
                             position_tolerance : float             = DEFAULT_POSITION_TOLERANCE,
                             damping            : float             = DEFAULT_DAMPING,
                             max_step_norm      : float             = DEFAULT_MAX_STEP_NORM ) -> dict:
    """
    Solve position IK for all feet at once with the base held fixed (joint columns only).

    The quadruped case: each foot gives a 3-row task in world axes; the stacked 3k x n_j system is solved by damped
    least squares. With the base fixed the legs decouple, so each leg's 3 joints see only its own foot.

    Parameters
    ----------
    model : pinocchio.Model
        Floating-base model.
    data : pinocchio.Data
        Its workspace.
    q_initial : array_like, shape (nq,)
        Initial configuration; its base pose is kept.
    foot_targets : array_like, shape (n_feet, 3)
        Target foot positions in the world, m.
    foot_frames : tuple[ str, ... ], optional
        Foot frame names, leg order.
    max_iterations, position_tolerance, damping, max_step_norm
        Solver settings, see the DEFAULT_* constants.

    Returns
    -------
    dict
        success, q, iterations, position_error_norm (m, largest foot error).
    """

    # pseudo-code:
    # for k in iterations:
    #     e_i = p_i* - p_i( q )            for each foot ; stop when max || e_i || < eps
    #     J   = stack( J_lwa,i( q )[ linear rows, joint columns ] )        (3 n_feet x n_j)
    #     delta_j = J^T ( J J^T + lambda^2 I )^-1 e
    #     q = integrate( q, ( 0_6, limit( delta_j ) ) )

    q            = np.asarray( q_initial, dtype = float ).copy()
    foot_targets = np.asarray( foot_targets, dtype = float )
    joints       = np.arange( FREE_FLYER_VELOCITY_SIZE, model.nv )

    for iteration in range( max_iterations ):
        errors        = foot_targets - compute_foot_positions( model, data, q, foot_frames )
        largest_error = float( np.max( np.linalg.norm( errors, axis = 1 ) ) )

        if largest_error < position_tolerance:
            return { "success" : True, "q" : q, "iterations" : iteration, "position_error_norm" : largest_error }

        jacobian           = np.vstack( [ compute_frame_jacobian( model, data, q, name )[ :3, joints ] for name in foot_frames ] )
        step               = compute_damped_least_squares_step( jacobian, errors.reshape( -1 ), damping )
        velocity           = np.zeros( model.nv )
        velocity[ joints ] = apply_step_norm_limit( step, max_step_norm )
        q                  = pin.integrate( model, q, velocity )

    return { "success" : False, "q" : q, "iterations" : max_iterations, "position_error_norm" : largest_error }


def main() -> None:
    """
    Self-check: perturb the stand pose, take its foot positions and one foot pose as targets, solve back from the stand.
    """

    # pseudo-code:
    # q_true = stand + joint noise ; targets = FK( q_true )
    # solve foot positions IK from stand ; solve FL pose IK (leg joints only) ; print errors

    parser = argparse.ArgumentParser( description = "Go2 inverse kinematics self-check" )
    parser.add_argument( "--urdf", default = None, help = "URDF path (default: installed go2_description)" )
    arguments = parser.parse_args()

    model, data = load_robot_model( arguments.urdf or get_default_urdf_path() )
    q_stand     = build_standing_configuration( model )
    q_true      = q_stand.copy()
    q_true[ 7: ] += np.random.default_rng( 1 ).uniform( -0.2, 0.2, size = model.nq - 7 )

    result = solve_foot_positions_ik( model, data, q_stand, compute_foot_positions( model, data, q_true ) )
    print( f"foot positions IK: success {result[ 'success' ]}, {result[ 'iterations' ]} iterations, "
           f"largest foot error {result[ 'position_error_norm' ]:.2e} m, "
           f"joint error {np.max( np.abs( result[ 'q' ][ 7: ] - q_true[ 7: ] ) ):.2e} rad" )

    fl_joints = np.arange( FREE_FLYER_VELOCITY_SIZE, FREE_FLYER_VELOCITY_SIZE + 3 )
    result    = solve_frame_pose_ik( model, data, q_stand, "FL_calf", compute_frame_pose( model, data, q_true, "FL_calf" ),
                                     active_velocity_index = fl_joints )
    print( f"FL_calf pose IK (3 joints, 6-D target): success {result[ 'success' ]}, "
           f"position error {result[ 'position_error_norm' ]:.2e} m, orientation error {result[ 'orientation_error_norm' ]:.2e} rad" )


if __name__ == "__main__":
    main()
