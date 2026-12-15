#!/usr/bin/env python3
"""
Created on Tue Dec 01 14:36:39 2026

Check which link the ground truth describes (REPORT.md, Task B, hypothesis 6). Needs a running simulation.

Usage
-----
python3 tools/probe_gt_links.py [seconds]

Collects Gazebo dynamic poses (with entity names) and /joint_states for a few
seconds, then compares:
* the `base` link pose relative to the `robot` model (ground truth uses
  model ∘ base);
* each `<leg>_foot` link position relative to the model, as reported by
  Gazebo, with the forward-kinematics foot position from this package's
  Pinocchio model and the latest joint state.
Matching foot positions to well under a millimetre mean the ground-truth
frame and the estimator's base frame coincide.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys
import time

import numpy as np
import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from sensor_msgs.msg import JointState

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

from replay_bag import DEFAULT_URDF  # noqa: E402
from state_estimation.ekf_core import compute_rotation_from_quaternion  # noqa: E402
from state_estimation.robot_model.forward_kinematics import compute_foot_positions_body  # noqa: E402
from state_estimation.robot_model.go2_constants import FOOT_NAMES  # noqa: E402
from state_estimation.robot_model.urdf_model import load_leg_kinematics_model  # noqa: E402


#: Gazebo topic of the dynamic entity poses (with entity names).
DYNAMIC_POSE_TOPIC   = "/world/empty/dynamic_pose/info"

#: Default duration of sample collection, s.
DEFAULT_DURATION_S   = 5.0

#: Duration of each rclpy spin while collecting, s.
SPIN_TIMEOUT_S       = 0.05


class LinkProbe:
    """Manages the samples of the ground-truth link probe: Gazebo link poses paired with the latest joint state.

    Fed by the joint-state and Gazebo pose callbacks; a pose message is kept only once the robot, its FL_foot link and
    a joint state are present, so every sample can be compared with forward kinematics.

    @see design.md
    """


    def __init__( self ) -> None:
        """Start with no samples."""


        # pseudo-code:
        # samples = [] ;  joint positions = none yet


        #: Collected link-pose samples.
        self.__samples         = []

        #: Latest joint positions; None until a joint state arrives.
        self.__joint_positions = None


    def joint_states_callback( self, message : JointState ) -> None:
        """
        Store the latest joint angles.

        Parameters
        ----------
        message : sensor_msgs.msg.JointState
            Joint state with names and positions, rad.
        """


        # pseudo-code:
        # q = { name_j : q_j }


        self.__joint_positions = dict( zip( message.name, message.position ) )


    def pose_callback( self, message : Pose_V ) -> None:
        """
        Store every entity pose, with the latest joint angles, once the model and feet are present.

        Parameters
        ----------
        message : gz.msgs10.pose_v_pb2.Pose_V
            Gazebo dynamic poses with entity names: position, m, and orientation quaternion (links relative to their model).
        """


        # pseudo-code:
        # poses = { name : pose } ;  if "robot", "FL_foot" and a joint state are present:
        #     samples.append( ( { name : ( p, q_wxyz ) }, copy of the latest joint angles ) )


        names = { p.name : p for p in message.pose }
        if "robot" in names and "FL_foot" in names and self.__joint_positions is not None:
            self.__samples.append( ( { n : ( np.array( [ p.position.x, p.position.y, p.position.z ] ),
                                             np.array( [ p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z ] ) )
                                       for n, p in names.items() }, dict( self.__joint_positions ) ) )


    def get_samples( self ) -> list[ tuple[ dict, dict ] ]:
        """
        Get the collected (entity poses, joint angles) samples.

        Returns
        -------
        list[ tuple[ dict, dict ] ]
            Copy of the samples: { entity name : ( position (3,), m, quaternion wxyz (4,) ) } and { joint name : angle, rad }.
        """


        # pseudo-code:
        # return a copy of samples


        return list( self.__samples )


def main() -> None:
    """Collect samples for the requested time and print the base-link and foot comparisons."""


    # pseudo-code:
    # collect ( Gazebo poses, joint angles ) for `duration` s, spinning rclpy for /joint_states
    # for each sample:  base offset = ( p_base, R( q_base ) - I ) relative to the model
    #     foot error_i = | p_i,gz - FK_i( q ) |  (both relative to the model / base frame)
    # print the largest base offsets and the median and max foot error per foot


    duration = float( sys.argv[ 1 ] ) if len( sys.argv ) > 1 else DEFAULT_DURATION_S
    probe    = LinkProbe()


    rclpy.init()
    node                      = rclpy.create_node( "probe_gt_links" )

    # depth 10, reliable: the callback keeps only the latest joint state, so a short queue suffices
    joint_states_subscription = node.create_subscription( JointState, "/joint_states", probe.joint_states_callback, 10 )
    gz                        = GzNode()
    gz.subscribe( Pose_V, DYNAMIC_POSE_TOPIC, probe.pose_callback )
    t_end = time.time() + duration
    while time.time() < t_end:
        rclpy.spin_once( node, timeout_sec = SPIN_TIMEOUT_S )
    node.destroy_subscription( joint_states_subscription )
    node.destroy_node()
    rclpy.shutdown()


    kin                       = load_leg_kinematics_model( DEFAULT_URDF )
    samples                   = probe.get_samples()
    base_offsets, foot_errors = [], []
    for ents, joints in samples:
        if "base" in ents:
            p, q = ents[ "base" ]
            base_offsets.append( np.concatenate( [ p, compute_rotation_from_quaternion( q ).ravel() - np.eye( 3 ).ravel() ] ) )
        fk      = compute_foot_positions_body( kin, joints )
        gz_feet = np.array( [ ents[ f"{n}_foot" ][ 0 ] for n in FOOT_NAMES ] )   # relative to the model frame
        foot_errors.append( np.linalg.norm( gz_feet - fk, axis = 1 ) )
    base_offsets, foot_errors = np.array( base_offsets ), np.array( foot_errors )


    print( f"{len( samples )} pose samples" )

    if len( base_offsets ):

        print( f"base link relative to model: max |position| {np.abs( base_offsets[ :, :3 ] ).max():.2e} m, "
               f"max |R - I| {np.abs( base_offsets[ :, 3: ] ).max():.2e}" )

    print( "Gazebo foot link vs FK foot position (base frame), per foot FL FR RL RR:" )
    print( f"  median {np.median( foot_errors, axis = 0 ).round( 5 )} m, max {foot_errors.max( axis = 0 ).round( 5 )} m" )


if __name__ == "__main__":
    main()
