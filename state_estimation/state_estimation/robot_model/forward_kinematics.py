"""
Created on Tue Dec 01 05:49:15 2026

Forward kinematics of the Go2 legs with Pinocchio.

Joint angles -> foot positions in the base frame, and joint rates -> foot
angular velocities relative to the base. Both use the fixed-base model from
urdf_model, so every result is expressed in the base frame.

@author: Andrew Schwebel
"""

from __future__ import annotations

import numpy as np
import pinocchio as pin

from state_estimation.robot_model.urdf_model import LegKinematicsModel


def compute_foot_positions_body( kinematics : LegKinematicsModel, joint_positions : dict ) -> np.ndarray:
    """
    Compute foot positions in the base frame from joint angles.

    Parameters
    ----------
    kinematics : LegKinematicsModel
        Loaded model.
    joint_positions : dict[str, float]
        Joint name -> angle (rad). Must cover every joint in the model.

    Returns
    -------
    ndarray, shape (4, 3)
        s_i = base-frame position of each foot, order FL, FR, RL, RR.

    Raises
    ------
    KeyError
        If a model joint is missing from joint_positions.
    """


    # Reference: alg:se-compute-foot-positions-body
    # Companion: ../../pseudocode/forward_kinematics.md#compute-foot-positions-body-pseudocode
    # pseudo-code:
    # q[idx(name)] = angle(name) ; FK ; s_i = translation of foot frame i


    q = pin.neutral( kinematics.model )
    for name, index in kinematics.joint_q_index.items():
        if name not in joint_positions:
            raise KeyError( f"Joint '{name}' missing from joint states" )
        q[ index ] = joint_positions[ name ]


    pin.forwardKinematics( kinematics.model, kinematics.data, q )
    pin.updateFramePlacements( kinematics.model, kinematics.data )


    return np.array( [ kinematics.data.oMf[ fid ].translation.copy() for fid in kinematics.foot_frame_ids ] )


def compute_foot_angular_velocities_body( kinematics : LegKinematicsModel, joint_positions : dict, joint_velocities : dict ) -> np.ndarray:
    """
    Compute each foot frame's angular velocity relative to the base, in base axes.

    Parameters
    ----------
    kinematics : LegKinematicsModel
        Loaded model.
    joint_positions : dict[str, float]
        Joint name -> angle (rad). Must cover every joint in the model.
    joint_velocities : dict[str, float]
        Joint name -> angular rate (rad/s); a missing joint counts as 0 rad/s.

    Returns
    -------
    ndarray, shape (4, 3)
        w_rel_i = angular velocity of foot frame i relative to the base, base
        axes, rad/s, order FL, FR, RL, RR.

    Raises
    ------
    KeyError
        If joint_positions is missing a joint of the model.
    """


    # Reference: alg:se-compute-foot-angular-velocities-body
    # Companion: ../../pseudocode/forward_kinematics.md#compute-foot-angular-velocities-body-pseudocode
    # pseudo-code:
    # q[idx(name)] = angle(name) ; v[idx_v(name)] = rate(name) ; FK with velocities
    # w_rel_i = angular part of the foot frame velocity, LOCAL_WORLD_ALIGNED (the fixed-base "world" is the base)


    q = pin.neutral( kinematics.model )
    v = np.zeros( kinematics.model.nv )
    for name, index in kinematics.joint_q_index.items():
        q[ index ] = joint_positions[ name ]
        v[ kinematics.model.joints[ kinematics.model.getJointId( name ) ].idx_v ] = joint_velocities.get( name, 0.0 )


    pin.forwardKinematics( kinematics.model, kinematics.data, q, v )
    pin.updateFramePlacements( kinematics.model, kinematics.data )


    return np.array( [ pin.getFrameVelocity( kinematics.model, kinematics.data, fid, pin.LOCAL_WORLD_ALIGNED ).angular
                       for fid in kinematics.foot_frame_ids ] )
