"""
Created on Tue Dec 01 17:50:12 2026

Names and fixed dimensions of the Unitree Go2 model.

The values match go2_description (quadruped_ros2_control): its URDF
urdf/robot.urdf and its xacro/const.xacro. They are the single place in this
package where leg, joint and frame names are spelled out.

@author: Andrew Schwebel
"""

from __future__ import annotations


#: Leg order used everywhere: front left, front right, rear left, rear right.
FOOT_NAMES = ( "FL", "FR", "RL", "RR" )

#: Number of feet.
NUM_FEET   = len( FOOT_NAMES )


#: URDF root link; also the base frame id.
BASE_LINK        = "base"

#: Foot-sphere centre frames (fixed joints <leg>_foot_fixed), order FOOT_NAMES.
FOOT_FRAME_NAMES = tuple( f"{name}_foot" for name in FOOT_NAMES )

#: Joint order within a leg, from the base out.
LEG_JOINT_TYPES  = ( "hip", "thigh", "calf" )

#: All twelve joint names, leg by leg in FOOT_NAMES order, joints in LEG_JOINT_TYPES order.
JOINT_NAMES      = tuple( f"{name}_{joint}_joint" for name in FOOT_NAMES for joint in LEG_JOINT_TYPES )


#: Foot collision sphere radius (const.xacro foot_radius; the visual sphere is 0.01 m), m.
FOOT_RADIUS = 0.02


#: ROS package that installs the URDF.
DESCRIPTION_PACKAGE = "go2_description"

#: Path of the URDF inside that package's share directory.
URDF_RELATIVE_PATH  = "urdf/robot.urdf"


# leg geometry (URDF joint origins), m: the hip joint at ( +-HIP_OFFSET_X, +-HIP_OFFSET_Y, 0 ) in the base frame, the thigh
# joint HIP_TO_THIGH_Y further out along y, the calf joint THIGH_LENGTH below it and the foot centre CALF_LENGTH below that
#: Hip joint x offset from the base origin, m, base frame.
HIP_OFFSET_X    = 0.1934

#: Hip joint y offset from the base origin, m, base frame.
HIP_OFFSET_Y    = 0.0465

#: Thigh joint offset outward along y from the hip joint, m.
HIP_TO_THIGH_Y  = 0.0955

#: Distance from the thigh joint down to the calf joint, m.
THIGH_LENGTH    = 0.213

#: Distance from the calf joint down to the foot centre, m.
CALF_LENGTH     = 0.213

#: +1 for left legs, -1 for right legs, order FOOT_NAMES.
LEG_SIDE_SIGNS  = ( 1.0, -1.0, 1.0, -1.0 )

#: +1 for front legs, -1 for rear legs, order FOOT_NAMES.
LEG_FRONT_SIGNS = ( 1.0, 1.0, -1.0, -1.0 )


# joint limits (URDF <limit lower upper>), rad, the same on all four legs, order LEG_JOINT_TYPES
#: Lower joint limits (hip, thigh, calf), the same on all four legs, rad.
JOINT_LOWER_LIMITS = ( -1.0472, -1.5708, -2.7227 )

#: Upper joint limits (hip, thigh, calf), the same on all four legs, rad.
JOINT_UPPER_LIMITS = (  1.0472,  3.4907, -0.83776 )
