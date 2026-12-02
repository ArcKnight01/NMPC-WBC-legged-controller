#!/usr/bin/env bash
# Live check of the opt-in integration options (publish_tf, twist_frame):
# fresh headless sim, estimator with the given options, short straight walk,
# record /tf + odometry + ground truth, stop cleanly.
# Usage: scripts/test_integration_options.sh <run_name> <publish_tf> <twist_frame>
set -u
run_name="$1"; publish_tf="$2"; twist_frame="$3"
pkg_dir="$(cd "$(dirname "$0")/.." && pwd)"; scripts="$pkg_dir/scripts"
bag_dir="$pkg_dir/results/bags/$run_name"; log_dir="$pkg_dir/results/bags/${run_name}_logs"
run_dir="/tmp/state_estimation_runs/$run_name"
mkdir -p "$log_dir" "$run_dir"; rm -rf "$bag_dir"
set +u; source "$HOME/ros2_ws/install/setup.bash"; set -u
cleanup() {
    "$scripts/stop_group.sh" "$run_dir/bag.pid" 20
    "$scripts/stop_group.sh" "$run_dir/se.pid"
    "$scripts/stop_group.sh" "$run_dir/sim.pid" 20
}
trap cleanup EXIT
"$scripts/check_sim_clean.sh" || exit 1
"$scripts/start_group.sh" "$run_dir/sim.pid" "$log_dir/sim.log" ros2 launch state_estimation sim_headless.launch.py
for _ in $(seq 1 90); do grep -q "Configured and activated unitree_guide_controller" "$log_dir/sim.log" && break; sleep 1; done
"$scripts/start_group.sh" "$run_dir/se.pid" "$log_dir/state_estimation.log" nice -n 10 \
    ros2 launch state_estimation state_estimation.launch.py output_topic:=/state_estimation/odom \
    publish_tf:="$publish_tf" twist_frame:="$twist_frame"
sleep 6
"$scripts/start_group.sh" "$run_dir/bag.pid" "$log_dir/bag.log" nice -n 10 ros2 bag record --use-sim-time \
    -o "$bag_dir" /tf /tf_static /state_estimation/odom /ground_truth/odom /drive_robot/segment
sleep 3
timeout 300 ros2 run state_estimation drive_robot --ros-args -p scenario:=turn_test -p use_sim_time:=true \
    -p speed_scale:=1.27 -p side_length:=1.0 -p turn_angle_deg:=45.0 >"$log_dir/drive.log" 2>&1
cleanup; trap - EXIT; sleep 2
"$scripts/check_sim_clean.sh"
