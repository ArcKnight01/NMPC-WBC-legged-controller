#!/usr/bin/env bash
# Closed-loop 2 m square in a fresh headless simulation (Task A).
# Usage: [NICE=10] scripts/run_waypoint_test.sh <run_name> <feedback_topic> [waypoint_follower ros-args...]
#   feedback_topic: /state_estimation/odom (estimator) or /ground_truth/odom (upper bound)
# Outputs: results/bags/<run_name>/ (+ _logs), results/<run_name>_waypoints.csv, results/<run_name>_waypoints.png
set -u
NICE="${NICE:-10}"
run_name="$1"; feedback="$2"; shift 2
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
MAX_ATTEMPTS="${MAX_ATTEMPTS:-3}"
for attempt in $(seq 1 "$MAX_ATTEMPTS"); do
"$scripts/check_sim_clean.sh" || { echo "not clean, aborting"; exit 1; }
rm -rf "$bag_dir"
"$scripts/start_group.sh" "$run_dir/sim.pid" "$log_dir/sim.log" ros2 launch state_estimation sim_headless.launch.py ${SIM_ARGS:-}
for _ in $(seq 1 90); do grep -q "Configured and activated unitree_guide_controller" "$log_dir/sim.log" && break; sleep 1; done
grep -q "Configured and activated unitree_guide_controller" "$log_dir/sim.log" || { echo "controller did not start"; exit 1; }
"$scripts/start_group.sh" "$run_dir/se.pid" "$log_dir/state_estimation.log" nice -n "$NICE" \
    ros2 launch state_estimation state_estimation.launch.py output_topic:=/state_estimation/odom ${SE_ARGS:-}
sleep 6
"$scripts/start_group.sh" "$run_dir/bag.pid" "$log_dir/bag.log" nice -n "$NICE" ros2 bag record --use-sim-time \
    -o "$bag_dir" /imu_sensor_broadcaster/imu /joint_states /foot_force/FL /foot_force/FR /foot_force/RL /foot_force/RR \
    /state_estimation/odom /ground_truth/odom /drive_robot/segment /control_input /waypoint_follower/events
sleep 3
echo "[$run_name] standing up"
timeout 120 ros2 run state_estimation drive_robot --ros-args -p scenario:=stand_trot -p use_sim_time:=true \
    >"$log_dir/drive.log" 2>&1
# The controller occasionally rolls over right after entering Trotting (seen
# once in 15 runs); retry in a fresh simulation instead of scoring a fallen robot
sleep 2
height=$(timeout 10 ros2 topic echo --once --field pose.pose.position.z /ground_truth/odom 2>/dev/null | head -1)
echo "[$run_name] attempt $attempt: truth height after stand-up: ${height:-none}" | tee -a "$log_dir/attempts.log"
if ! python3 -c "import sys; sys.exit(0 if float('${height:-0}') > 0.28 else 1)"; then
    echo "[$run_name] attempt $attempt invalid: robot not standing after trot entry; retrying" | tee -a "$log_dir/attempts.log"
    cleanup; sleep 2
    continue
fi
echo "[$run_name] following waypoints with feedback $feedback"
timeout 600 ros2 run state_estimation waypoint_follower --ros-args -p feedback_topic:="$feedback" \
    -p use_sim_time:=true "$@" >"$log_dir/follower.log" 2>&1
sleep 2
break
done
cleanup; trap - EXIT; sleep 2
"$scripts/check_sim_clean.sh" | tee "$log_dir/clean_check.log"
cd "$pkg_dir" && python3 tools/evaluate_waypoints.py "$bag_dir" "$run_name" results | tee "$log_dir/evaluate.log"
