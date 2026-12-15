"""
Created on Tue Dec 01 05:49:15 2026

Load the Go2 URDF into a fixed-base Pinocchio model.

The model has no floating root joint, so the URDF root link (``base``) is the
reference frame and every frame placement comes out in the base frame. The
forward and inverse kinematics in this package use the model built here.

The EKF core and its tests do not import this module, so they run without
Pinocchio.

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass

import pinocchio as pin

from state_estimation.robot_model.go2_constants import FOOT_FRAME_NAMES


#: Default foot frames, order FL, FR, RL, RR.
DEFAULT_FOOT_FRAMES = FOOT_FRAME_NAMES


@dataclass( frozen = True )
class LegKinematicsModel:
    """Represents the fixed-base Pinocchio model of the robot and the lookups that foot forward kinematics needs.

    Built once by load_leg_kinematics_model and shared. The URDF is loaded without a root joint, so the root link
    ("base") is the reference frame and every frame placement comes out in the base frame. The data workspace is
    mutated by every kinematics call, so one instance must not be used from two threads at once.

    @see design.md
    @see ../../pseudocode/urdf_model.md
    """

    #: Fixed-base Pinocchio model; the URDF root link ("base") is the reference frame.
    model          : object

    #: Pinocchio workspace for the model.
    data           : object

    #: Joint name -> index in the configuration vector q.
    joint_q_index  : dict

    #: Pinocchio frame ids of the feet, order FL, FR, RL, RR.
    foot_frame_ids : tuple


def load_leg_kinematics_model( urdf_path : str, foot_frame_names : tuple[ str, ... ] = DEFAULT_FOOT_FRAMES ) -> LegKinematicsModel:
    """
    Load the robot URDF into a fixed-base Pinocchio model.

    Parameters
    ----------
    urdf_path : str
        Path to the robot URDF (e.g. go2_description/urdf/robot.urdf).
    foot_frame_names : tuple[str, ...]
        Foot frame names in the order FL, FR, RL, RR.

    Returns
    -------
    LegKinematicsModel
        Model and lookups.

    Raises
    ------
    ValueError
        If a foot frame is missing from the URDF.
    """


    # Reference: contract:se-fixed-base-model
    # Companion: ../../pseudocode/urdf_model.md#load-leg-kinematics-model-pseudocode
    # pseudo-code:
    # model = buildModelFromUrdf( urdf )   (no root joint: base = reference frame)
    # q_index[ joint ] = model.joints[ joint ].idx_q ; foot ids = frame ids of the foot names


    # No root joint: the root link is fixed at the origin, so all frame
    # placements come out in the base frame.
    model = pin.buildModelFromUrdf( urdf_path )
    data  = model.createData()


    joint_q_index = { model.names[ j ] : model.joints[ j ].idx_q for j in range( 1, model.njoints ) }
    missing       = [ name for name in foot_frame_names if not model.existFrame( name ) ]
    if missing:
        raise ValueError( f"Foot frames not found in URDF: {missing}" )
    foot_frame_ids = tuple( model.getFrameId( name ) for name in foot_frame_names )


    return LegKinematicsModel( model          = model,
                               data           = data,
                               joint_q_index  = joint_q_index,
                               foot_frame_ids = foot_frame_ids )
