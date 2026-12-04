"""
Created on Tue Dec 01 17:50:12 2026

Names and fixed dimensions of the Unitree Go2 model.

The values match go2_description (quadruped_ros2_control): its URDF
urdf/robot.urdf and its xacro/const.xacro. They are the single place in this
package where leg, joint and frame names are spelled out.

@author: Andrew Schwebel
"""

from __future__ import annotations


FOOT_NAMES = ( "FL", "FR", "RL", "RR" )   # leg order used everywhere: front left, front right, rear left, rear right
NUM_FEET   = len( FOOT_NAMES )


BASE_LINK        = "base"                                           # URDF root link; also the base frame id
FOOT_FRAME_NAMES = tuple( f"{name}_foot" for name in FOOT_NAMES )   # foot-sphere centres (fixed joints <leg>_foot_fixed)
LEG_JOINT_TYPES  = ( "hip", "thigh", "calf" )                       # joint order within a leg, from the base out
JOINT_NAMES      = tuple( f"{name}_{joint}_joint" for name in FOOT_NAMES for joint in LEG_JOINT_TYPES )


FOOT_RADIUS = 0.02   # m: foot collision sphere radius (const.xacro foot_radius; the visual sphere is 0.01 m)


DESCRIPTION_PACKAGE = "go2_description"    # ROS package that installs the URDF
URDF_RELATIVE_PATH  = "urdf/robot.urdf"    # path of the URDF inside that package's share directory


# leg geometry (URDF joint origins), m: the hip joint at ( +-HIP_OFFSET_X, +-HIP_OFFSET_Y, 0 ) in the base frame, the thigh
# joint HIP_TO_THIGH_Y further out along y, the calf joint THIGH_LENGTH below it and the foot centre CALF_LENGTH below that
HIP_OFFSET_X    = 0.1934
HIP_OFFSET_Y    = 0.0465
HIP_TO_THIGH_Y  = 0.0955
THIGH_LENGTH    = 0.213
CALF_LENGTH     = 0.213
LEG_SIDE_SIGNS  = ( 1.0, -1.0, 1.0, -1.0 )   # +1 left legs, -1 right legs, order FOOT_NAMES
LEG_FRONT_SIGNS = ( 1.0, 1.0, -1.0, -1.0 )   # +1 front legs, -1 rear legs, order FOOT_NAMES


# joint limits (URDF <limit lower upper>), rad, the same on all four legs, order LEG_JOINT_TYPES
JOINT_LOWER_LIMITS = ( -1.0472, -1.5708, -2.7227 )
JOINT_UPPER_LIMITS = (  1.0472,  3.4907, -0.83776 )
