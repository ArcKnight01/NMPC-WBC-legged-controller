import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(get_package_share_directory("locomotion_reference"), "config", "gait.yaml")

    return LaunchDescription([
        Node(
            package = "locomotion_reference",
            executable = "gait_scheduler",
            name = "gait_scheduler",
            output = "screen",
            parameters = [ config, { "use_sim_time" : True } ],
        ),
    ])