#!/usr/bin/env bash

# This script sets the Gazebo controller to this Node
# Run AFTER GAZEBO IS UP
set -e

# Make paths relative to this script, so it works from any directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# Set the directory of the config
CONFIG="${SCRIPT_DIR}/../config/execution_interface.yaml"

# Source ros2
source /home/mgeisel/traversability/install/setup.bash

# If Gazebo isn't running, this will keep running forever
echo "Checking if Gazebo is Up..."

# Wait for one second
until ros2 control list_controllers 2>/dev/null | grep -q "unitree_guide_controller.*active"; do
    sleep 1
done

# Deactivate the old controller
ros2 control switch_controllers --deactivate unitree_guide_controller

# Activate the new controller
ros2 param set /controller_manager effort_controller.type effort_controllers/JointGroupEffortController
ros2 run controller_manager spawner effort_controller -p "${CONFIG}"

