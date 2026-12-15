#!/usr/bin/env bash

# Hand the Go2 joints from unitree_guide_controller to the effort controller that execution_interface publishes to.
# Run after Gazebo is up.
set -e

# Make paths relative to this script, so it works from any directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# The workspace must already be sourced (install/setup.bash), so ros2 and this package are found
if ! command -v ros2 >/dev/null 2>&1; then
    echo "ros2 not found: source the workspace's install/setup.bash first" >&2
    exit 1
fi

# Set the directory of the config: next to the script in the source tree, else the installed share directory
CONFIG="${SCRIPT_DIR}/../config/setups/go2/go2.yaml"
if [ ! -f "${CONFIG}" ]; then
    CONFIG="$(ros2 pkg prefix execution_interface)/share/execution_interface/config/setups/go2/go2.yaml"
fi

# If Gazebo isn't running, this will keep running forever
echo "Checking if Gazebo is Up..."

# Poll once a second until unitree_guide_controller is active
until ros2 control list_controllers 2>/dev/null | grep -q "unitree_guide_controller.*active"; do
    sleep 1
done

# Deactivate the old controller
ros2 control switch_controllers --deactivate unitree_guide_controller

# Load and activate the effort controller with the joint order of setups/go2/go2.yaml
ros2 param set /controller_manager effort_controller.type effort_controllers/JointGroupEffortController
ros2 run controller_manager spawner effort_controller -p "${CONFIG}"

