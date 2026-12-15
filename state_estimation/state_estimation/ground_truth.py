"""
Created on Tue Dec 01 10:54:02 2026

Ground-truth base pose and velocity from simulator poses.

ROS-independent. Gazebo publishes poses (no velocities) for every dynamic
entity at the scene-broadcaster rate (60 Hz by default). Velocity is
recovered by central differences over three consecutive samples:

    v_world(t_k)  = (p_{k+1} - p_{k-1}) / (t_{k+1} - t_{k-1})
    w_body(t_k)  ~= Log(R_{k-1}^T R_{k+1}) / (t_{k+1} - t_{k-1})

so each sample is output one pose period late, stamped at t_k.

@author: Andrew Schwebel
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from state_estimation.ekf_core import compute_rotation_from_quaternion
from state_estimation.robot_model.go2_constants import BASE_LINK
from state_estimation.synthetic_data import compute_so3_log


#: Number of poses in the window: samples k-1, k, k+1 for a central difference.
WINDOW_SIZE = 3


@dataclass( frozen = True )
class PoseSample:
    """Represents one simulator pose of the base in the world frame at one stamp.

    @see design.md
    @see ../pseudocode/ground_truth.md
    """

    #: Stamp, s.
    time     : float

    #: Position p, m, world frame, shape (3,).
    position : np.ndarray

    #: Orientation R_world_base, shape (3, 3).
    rotation : np.ndarray


@dataclass( frozen = True )
class GroundTruthSample:
    """Represents the ground-truth base pose and twist at one stamp.

    The pose is the middle sample of a three-pose window; the velocities are its central differences, so the sample is
    produced one pose period after its stamp.

    @see design.md
    @see ../pseudocode/ground_truth.md
    """

    #: Stamp, s.
    time                  : float

    #: Base position, m, world frame, shape (3,).
    position              : np.ndarray

    #: Base orientation R_world_base, shape (3, 3).
    rotation              : np.ndarray

    #: Base linear velocity, m/s, world frame, shape (3,).
    velocity_world        : np.ndarray

    #: Base linear velocity R^T v_world, m/s, base frame, shape (3,).
    velocity_body         : np.ndarray

    #: Base angular velocity, rad/s, base frame, shape (3,).
    angular_velocity_body : np.ndarray


def compute_composed_pose( parent_position : np.ndarray, parent_rotation : np.ndarray,
                           child_position  : np.ndarray, child_rotation  : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compose a child pose given relative to its parent with the parent's world pose.

    Parameters
    ----------
    parent_position : array_like, shape (3,)
        Parent position, world frame.
    parent_rotation : array_like, shape (3, 3)
        R_world_parent.
    child_position : array_like, shape (3,)
        Child position, parent frame.
    child_rotation : array_like, shape (3, 3)
        R_parent_child.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        Child position (3,) and R_world_child (3, 3).
    """


    # pseudo-code:
    # p = p_parent + R_parent p_child ; R = R_parent R_child


    return parent_position + parent_rotation @ child_position, parent_rotation @ child_rotation


def get_base_pose_from_entities( entities : dict, model_name : str = "robot", link_name : str = BASE_LINK ) -> tuple[ np.ndarray, np.ndarray ] | None:
    """
    Get the base link's world pose out of a Gazebo Pose_V-like dictionary.

    Parameters
    ----------
    entities : dict
        name -> (position (3,), quaternion wxyz (4,)). In Gazebo's pose
        messages the model pose is in the world frame and link poses are
        relative to their model.
    model_name, link_name : str
        Model and link to report.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ] | None
        (p_world_base, R_world_base), or None if the model is absent. If the
        link is absent the model pose is used (the Go2's base link is the
        model's canonical link at identity).
    """


    # pseudo-code:
    # if model absent: None ; if link absent: model pose
    # else: compose( model pose, link pose )


    if model_name not in entities:
        return None
    model_p, model_q = entities[ model_name ]
    model_r          = compute_rotation_from_quaternion( model_q )
    if link_name not in entities:
        return np.asarray( model_p, dtype = float ), model_r


    link_p, link_q = entities[ link_name ]


    return compute_composed_pose( np.asarray( model_p, float ), model_r, np.asarray( link_p, float ),
                                  compute_rotation_from_quaternion( link_q ) )


def compute_central_difference_sample( previous : PoseSample, current : PoseSample, following : PoseSample ) -> GroundTruthSample:
    """
    Compute the ground-truth twist at the middle of three pose samples.

    Parameters
    ----------
    previous, current, following : PoseSample
        Consecutive samples k-1, k, k+1.

    Returns
    -------
    GroundTruthSample
        Pose of sample k with central-difference velocities.
    """


    # pseudo-code:
    # dt = t_{k+1} - t_{k-1} ; v = dp / dt ; w_body = Log(R_{k-1}^T R_{k+1}) / dt


    dt                    = following.time - previous.time
    velocity_world        = ( following.position - previous.position ) / dt
    angular_velocity_body = compute_so3_log( previous.rotation.T @ following.rotation ) / dt


    return GroundTruthSample( time                  = current.time,
                              position              = current.position,
                              rotation              = current.rotation,
                              velocity_world        = velocity_world,
                              velocity_body         = current.rotation.T @ velocity_world,
                              angular_velocity_body = angular_velocity_body )


class GroundTruthDifferentiator:
    """Manages a three-pose window and turns each new pose into a central-difference ground-truth sample.

    Owns the window only; it is filled by update_with_pose, one call per received pose. Duplicate stamps (closer than
    min_dt) are dropped and a gap larger than max_gap restarts the window, so no difference spans a dropout.

    @see design.md
    @see ../pseudocode/ground_truth.md
    """


    def __init__( self, min_dt : float = 1e-6, max_gap : float = 0.2 ) -> None:
        """
        Create an empty three-sample window.

        Parameters
        ----------
        min_dt : float
            Samples closer than this to the previous one (duplicates) are ignored, s.
        max_gap : float
            A gap larger than this between samples restarts the window, s.
        """


        # pseudo-code:
        # window = empty, at most WINDOW_SIZE samples ; store min_dt and max_gap


        #: Last WINDOW_SIZE poses, oldest first.
        self.__window  = deque( maxlen = WINDOW_SIZE )

        #: Samples closer than this to the previous one are duplicates and ignored, s.
        self.__min_dt  = min_dt

        #: A larger gap between samples restarts the window, s.
        self.__max_gap = max_gap


    def update_with_pose( self, sample : PoseSample ) -> GroundTruthSample | None:
        """
        Add a pose and return the sample for the middle pose once three are available.

        Parameters
        ----------
        sample : PoseSample
            New pose.

        Returns
        -------
        GroundTruthSample | None
            Central-difference sample for the middle pose, or None while the
            window is filling or for a duplicate stamp.
        """


        # pseudo-code:
        # gap = t - t_last ; ignore if gap < min_dt ; restart window if gap > max_gap
        # once 3 samples: central difference of the window


        if self.__window:
            gap = sample.time - self.__window[ -1 ].time
            if gap < self.__min_dt:
                return None
            if gap > self.__max_gap:
                self.__window.clear()
        self.__window.append( sample )
        if len( self.__window ) < WINDOW_SIZE:
            return None


        return compute_central_difference_sample( *self.__window )
