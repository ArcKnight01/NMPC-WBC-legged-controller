"""
Created on Tue Dec 01 05:49:15 2026

ament_python build description of the state_estimation package: modules,
shared config, launch and world files, and the console entry points.

@author: Andrew Schwebel
"""

from glob import glob

from setuptools import find_packages, setup

#: ROS package name, also the Python package installed.
package_name = "state_estimation"


setup(
    name             = package_name,
    version          = "0.1.0",
    packages         = find_packages( exclude = [ "test" ] ),
    data_files       = [
        ( "share/ament_index/resource_index/packages", [ "resource/" + package_name ] ),
        ( "share/" + package_name, [ "package.xml" ] ),
        ( "share/" + package_name + "/config", glob( "config/*.yaml" ) ),
        ( "share/" + package_name + "/config/core", glob( "config/core/*.yaml" ) ),
        ( "share/" + package_name + "/config/bridges", glob( "config/bridges/*.yaml" ) ),
        ( "share/" + package_name + "/config/third_party", glob( "config/third_party/*.yaml" ) ),
        ( "share/" + package_name + "/launch", glob( "launch/*.launch.py" ) ),
        ( "share/" + package_name + "/worlds", glob( "worlds/*.sdf" ) ),
    ],
    install_requires = [ "setuptools" ],
    zip_safe         = True,
    maintainer       = "Andrew Schwebel",
    maintainer_email = "schwebel.a@northeastern.edu",
    description      = "Contact-aided EKF fusing the IMU with Pinocchio leg kinematics for the Unitree Go2.",
    license          = "MIT",
    tests_require    = [ "pytest" ],
    entry_points     = {
        "console_scripts" : [
            "state_estimation_node = state_estimation.state_estimation_node:main",
            "drive_robot = state_estimation.drive_robot_node:main",
            "ground_truth_node = state_estimation.ground_truth_node:main",
            "waypoint_follower = state_estimation.waypoint_follower_node:main",
        ],
    },
)
