#!/usr/bin/env python3
"""
Created on Sat Dec 05 18:30:00 2026

Forward kinematics reference for a floating-base legged robot (Go2 by default), with Pinocchio.

Frame poses, foot positions in the world and base frames, frame Jacobians, frame velocities and the
Jacobian-derivative term J_dot v. Follows the Pinocchio path of PythonIK_Code/NumericalIKSolverG1.py
(pin_forward_frame_pose, pin_compute_frame_jacobian). Any URDF works, the G1 included.

Configuration convention (Pinocchio free flyer, not the OCS2 Euler form):
    q = ( p_b (3, world), quaternion x y z w (4), q_j (n_j) )        size nq = 7 + n_j
    v = ( v_b (3, base frame), omega_b (3, base frame), q_dot_j (n_j) )    size nv = 6 + n_j

Run it for a self-check: python3 fk_reference.py [--urdf PATH]   (source /opt/ros/jazzy/setup.bash first)

@author: Aidan Carrier
"""

from __future__ import annotations

import argparse

import numpy as np
import pinocchio as pin


GO2_FOOT_FRAMES      = ( "FL_foot", "FR_foot", "RL_foot", "RR_foot" )   # foot-sphere centres, leg order FL, FR, RL, RR
GO2_STAND_JOINTS     = ( 0.0, 0.8, -1.5 )                               # rad, ( hip, thigh, calf ), same on every leg
GO2_STAND_HEIGHT     = 0.3313                                           # m, base height that puts the foot-sphere centres at 0.02 m (feet on z = 0)
GO2_DESCRIPTION      = "go2_description"                               # ROS package installing the Go2 URDF
GO2_URDF_RELATIVE    = "urdf/robot.urdf"                                # path of the URDF inside that package
FINITE_DIFFERENCE_DT = 1e-6                                             # s, step of the self-check finite differences

REFERENCE_FRAMES = { "local"               : pin.ReferenceFrame.LOCAL,                 # the frame's own axes
                     "local_world_aligned" : pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,   # at the frame origin, world axes
                     "world"               : pin.ReferenceFrame.WORLD }                # at the world origin, world axes


def get_default_urdf_path() -> str:
    """
    Get the installed Go2 URDF path from the ament index.

    Returns
    -------
    str
        Absolute path of go2_description/urdf/robot.urdf.

    Raises
    ------
    RuntimeError
        If go2_description is not installed or the workspace is not sourced.
    """

    # pseudo-code:
    # share = ament share directory of go2_description
    # return share / urdf/robot.urdf

    try:
        from ament_index_python.packages import get_package_share_directory
        return f"{get_package_share_directory( GO2_DESCRIPTION )}/{GO2_URDF_RELATIVE}"
    except Exception as error:
        raise RuntimeError( "go2_description not found: source the workspace or pass --urdf" ) from error


def load_robot_model( urdf_path : str, floating_base : bool = True ) -> tuple[ pin.Model, pin.Data ]:
    """
    Load a URDF into a Pinocchio model.

    Parameters
    ----------
    urdf_path : str
        Path to the URDF.
    floating_base : bool, optional
        True: add a free-flyer root joint (q has 7 base entries, v has 6). False: the root link is fixed.

    Returns
    -------
    tuple[ pinocchio.Model, pinocchio.Data ]
        The model and its workspace.
    """

    # pseudo-code:
    # model = buildModelFromUrdf( urdf, FreeFlyer if floating_base else fixed )
    # return model, model.createData()

    if floating_base:
        model = pin.buildModelFromUrdf( urdf_path, pin.JointModelFreeFlyer() )
    else:
        model = pin.buildModelFromUrdf( urdf_path )

    return model, model.createData()


def get_frame_id( model : pin.Model, frame_name : str ) -> int:
    """
    Get a frame id by name.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    frame_name : str
        Frame name in the URDF (link or fixed-joint frame).

    Returns
    -------
    int
        Frame id.

    Raises
    ------
    ValueError
        If the model has no frame of that name.
    """

    # pseudo-code:
    # if not model.existFrame( name ): raise
    # return model.getFrameId( name )

    if not model.existFrame( frame_name ):
        raise ValueError( f"frame '{frame_name}' not in the model" )

    return model.getFrameId( frame_name )


def build_standing_configuration( model : pin.Model ) -> np.ndarray:
    """
    Build the Go2 stand configuration (base level at GO2_STAND_HEIGHT, legs at GO2_STAND_JOINTS).

    Parameters
    ----------
    model : pinocchio.Model
        Floating-base Go2 model (12 leg joints after the free flyer).

    Returns
    -------
    ndarray, shape (nq,)
        q = ( 0, 0, h, 0, 0, 0, 1, stand joints x 4 ).
    """

    # pseudo-code:
    # q = neutral( model )                 (identity quaternion, zero joints)
    # q[ 2 ] = h ; q[ 7: ] = stand joints repeated for the four legs

    q        = pin.neutral( model )
    q[ 2 ]   = GO2_STAND_HEIGHT
    q[ 7: ]  = np.tile( GO2_STAND_JOINTS, 4 )

    return q


def compute_frame_pose( model : pin.Model, data : pin.Data, q : np.ndarray, frame_name : str ) -> np.ndarray:
    """
    Compute a frame's pose in the world frame.

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace; frame placements are updated in place.
    q : array_like, shape (nq,)
        Configuration.
    frame_name : str
        Frame name.

    Returns
    -------
    ndarray, shape (4, 4)
        T_WF = [ R_WF  p_WF ; 0  1 ].
    """

    # pseudo-code:
    # forwardKinematics( q ) ; updateFramePlacements
    # return homogeneous( data.oMf[ frame ] )

    frame_id = get_frame_id( model, frame_name )
    pin.forwardKinematics( model, data, np.asarray( q, dtype = float ) )
    pin.updateFramePlacements( model, data )

    return data.oMf[ frame_id ].homogeneous.copy()


def compute_foot_positions( model       : pin.Model,
                            data        : pin.Data,
                            q           : np.ndarray,
                            foot_frames : tuple[ str, ... ] = GO2_FOOT_FRAMES,
                            in_base     : bool              = False ) -> np.ndarray:
    """
    Compute the foot positions.

    Parameters
    ----------
    model : pinocchio.Model
        Floating-base model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.
    foot_frames : tuple[ str, ... ], optional
        Foot frame names, in leg order.
    in_base : bool, optional
        False: world frame, p_i. True: base frame, r_i = R_WB^T ( p_i - p_b ), the kinematic measurement of the EKF.

    Returns
    -------
    ndarray, shape (n_feet, 3)
        Foot positions, m.
    """

    # pseudo-code:
    # forwardKinematics( q ) ; updateFramePlacements
    # p_i = data.oMf[ foot_i ].translation
    # if in_base: r_i = R_WB^T ( p_i - p_b ), with ( p_b, R_WB ) the root joint placement

    pin.forwardKinematics( model, data, np.asarray( q, dtype = float ) )
    pin.updateFramePlacements( model, data )
    positions = np.array( [ data.oMf[ get_frame_id( model, name ) ].translation for name in foot_frames ] )

    if not in_base:
        return positions

    base = data.oMi[ 1 ]
    return ( positions - base.translation ) @ base.rotation


def compute_frame_jacobian( model           : pin.Model,
                            data            : pin.Data,
                            q               : np.ndarray,
                            frame_name      : str,
                            reference_frame : str = "local_world_aligned" ) -> np.ndarray:
    """
    Compute a frame's 6 x nv Jacobian, rows ( linear, angular ).

    Parameters
    ----------
    model : pinocchio.Model
        The robot model.
    data : pinocchio.Data
        Its workspace.
    q : array_like, shape (nq,)
        Configuration.
    frame_name : str
        Frame name.
    reference_frame : str, optional
        "local", "local_world_aligned" (default: the linear rows give d p_WF / dt in world axes) or "world".

    Returns
    -------
    ndarray, shape (6, nv)
        J such that the frame velocity is J v in the chosen reference frame.
    """

    # pseudo-code:
    # J = computeFrameJacobian( q, frame, reference )        (6 x nv)

    frame_id = get_frame_id( model, frame_name )

    return pin.computeFrameJacobian( model, data, np.asarray( q, dtype = float ), frame_id,
                                     REFERENCE_FRAMES[ reference_frame ] ).copy()


def compute_frame_velocity( model : pin.Model, data : pin.Data, q : np.ndarray, v : np.ndarray, frame_name : str ) -> np.ndarray:
    """
    Compute a frame's spatial velocity in local-world-aligned axes.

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
    frame_name : str
        Frame name.

    Returns
    -------
    ndarray, shape (6,)
        ( p_dot_WF (m/s), omega_WF (rad/s) ), world axes.
    """

    # pseudo-code:
    # V = J_lwa( q ) v

    return compute_frame_jacobian( model, data, q, frame_name ) @ np.asarray( v, dtype = float )


def compute_frame_jacobian_derivative_times_velocity( model : pin.Model, data : pin.Data, q : np.ndarray, v : np.ndarray,
                                                     frame_name : str ) -> np.ndarray:
    """
    Compute J_dot v for a frame's linear rows: the frame's classical acceleration at zero joint acceleration.

    The WBC's stance constraint J a + J_dot v = 0 needs this term.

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
    frame_name : str
        Frame name.

    Returns
    -------
    ndarray, shape (3,)
        J_dot v, m/s^2, world axes.
    """

    # pseudo-code:
    # forwardKinematics( q, v, a = 0 ) ; updateFramePlacements
    # a_classical = getFrameClassicalAcceleration( frame, LOCAL_WORLD_ALIGNED ).linear
    #             = J_dot v + omega x v_frame (the classical, not spatial, acceleration of the point)

    frame_id = get_frame_id( model, frame_name )
    pin.forwardKinematics( model, data, np.asarray( q, dtype = float ), np.asarray( v, dtype = float ), np.zeros( model.nv ) )
    pin.updateFramePlacements( model, data )

    return pin.getFrameClassicalAcceleration( model, data, frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED ).linear.copy()


def main() -> None:
    """
    Self-check: foot positions at the stand pose, and J v against a finite difference of the foot positions.
    """

    # pseudo-code:
    # load Go2 ; q = stand ; print feet in world and base
    # v random ; p( integrate( q, v dt ) ) - p( q ) / dt  ==  J_lwa v   (linear rows)

    parser = argparse.ArgumentParser( description = __doc__.splitlines()[ 3 ] )
    parser.add_argument( "--urdf", default = None, help = "URDF path (default: installed go2_description)" )
    arguments = parser.parse_args()

    model, data = load_robot_model( arguments.urdf or get_default_urdf_path() )
    q           = build_standing_configuration( model )

    print( f"nq {model.nq}, nv {model.nv}, mass {pin.computeTotalMass( model ):.3f} kg" )
    print( "feet in world (m):\n", np.round( compute_foot_positions( model, data, q ), 4 ) )
    print( "feet in base (m):\n", np.round( compute_foot_positions( model, data, q, in_base = True ), 4 ) )

    rng       = np.random.default_rng( 0 )
    v         = rng.normal( size = model.nv )
    q_next    = pin.integrate( model, q, v * FINITE_DIFFERENCE_DT )
    worst     = 0.0
    for name in GO2_FOOT_FRAMES:
        numeric  = ( compute_frame_pose( model, data, q_next, name )[ :3, 3 ] - compute_frame_pose( model, data, q, name )[ :3, 3 ] ) / FINITE_DIFFERENCE_DT
        analytic = compute_frame_velocity( model, data, q, v, name )[ :3 ]
        worst    = max( worst, float( np.max( np.abs( numeric - analytic ) ) ) )

    print( f"max | finite difference - J v | over the feet: {worst:.2e} m/s" )


if __name__ == "__main__":
    main()
