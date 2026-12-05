import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_directory = os.path.join(get_package_share_directory("locomotion_reference"), "config")

    return LaunchDescription([
        Node(
            package = "locomotion_reference",
            executable = "footholds_planner",
            name = "footholds_planner",
            output = "screen",
            # geometry.yaml is shared by every node (/** key); footholds.yaml holds this node's own settings
            parameters = [
                os.path.join(config_directory, "geometry.yaml"),
                os.path.join(config_directory, "footholds.yaml"),
                { "use_sim_time" : True },
            ],
        ),
    ])
