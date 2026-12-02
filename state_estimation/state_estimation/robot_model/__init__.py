"""
Created on Tue Dec 01 17:50:12 2026

Robot model of the Unitree Go2: everything that describes the robot rather than the filter.

ROS-independent and filter-independent: nothing in this package imports ROS or
the EKF. The filter, the replay tools and the nodes import from it.

Files
    go2_constants.py       leg, joint and frame names, foot radius, where the URDF lives
    urdf_model.py          URDF loading into a fixed-base Pinocchio model (LegKinematicsModel)
    forward_kinematics.py  joint angles -> foot positions; joint rates -> foot angular velocities
    inverse_kinematics.py  foot positions (base frame) -> joint angles, analytic, within the URDF joint limits
    rolling_contact.py     pure-rolling velocity of the foot-sphere centre

Only go2_constants.py, inverse_kinematics.py and rolling_contact.py work without Pinocchio; the
other modules import it.

@author: Andrew Schwebel
"""
