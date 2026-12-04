#!/usr/bin/env bash
# Run one scripted experiment end to end in a fresh headless simulation:
#   start gz (server only) -> state estimation + bridges + ground truth ->
#   rosbag2 record (sim time) -> drive_robot schedule -> stop everything ->
#   verify no gz / clock publisher left -> evaluate.
#
# Usage: [RUN_ESTIMATOR=true|false] [NICE=10] [SE_ARGS="k:=v ..."] [SIM_ARGS="k:=v ..."] scripts/run_experiment.sh <scenario> <run_name> [drive_robot ros-args...]
#   scenario: stand | straight | square | trot_test
#   e.g. scripts/run_experiment.sh square square_1 -p speed_scale:=1.27
#
# Outputs: results/bags/<run_name>/ (bag + logs, git-ignored),
#          results/<run_name>_metrics.csv, results/<run_name>.png
set -u
RUN_ESTIMATOR="${RUN_ESTIMATOR:-true}"
NICE="${NICE:-10}"   # our processes yield CPU to gz: the controller's gait clock is wall time
scenario="$1"; run_name="$2"; shift 2
pkg_dir="$(cd "$(dirname "$0")/.." && pwd)"
scripts="$pkg_dir/scripts"
bag_dir="$pkg_dir/results/bags/$run_name"
log_dir="$pkg_dir/results/bags/${run_name}_logs"
run_dir="/tmp/state_estimation_runs/$run_name"
mkdir -p "$log_dir" "$run_dir"
rm -rf "$bag_dir"

# shellcheck disable=SC1091
set +u; source "$HOME/ros2_ws/install/setup.bash"; set -u

cleanup() {
    "$scripts/stop_group.sh" "$run_dir/bag.pid" 20
    "$scripts/stop_group.sh" "$run_dir/se.pid"
    "$scripts/stop_group.sh" "$run_dir/sim.pid" 20
}
trap cleanup EXIT

"$scripts/check_sim_clean.sh" || { echo "run_experiment: simulation not clean before start, aborting"; exit 1; }

echo "[$run_name] starting simulation"
"$scripts/start_group.sh" "$run_dir/sim.pid" "$log_dir/sim.log" ros2 launch state_estimation sim_headless.launch.py ${SIM_ARGS:-}
for _ in $(seq 1 90); do
    grep -q "Configured and activated unitree_guide_controller" "$log_dir/sim.log" && break
    sleep 1
done
grep -q "Configured and activated unitree_guide_controller" "$log_dir/sim.log" || { echo "controller did not start"; exit 1; }

echo "[$run_name] starting state estimation"
"$scripts/start_group.sh" "$run_dir/se.pid" "$log_dir/state_estimation.log" \
    nice -n "$NICE" ros2 launch state_estimation state_estimation.launch.py output_topic:=/state_estimation/odom run_estimator:="$RUN_ESTIMATOR" ${SE_ARGS:-}
sleep 6

echo "[$run_name] recording"
"$scripts/start_group.sh" "$run_dir/bag.pid" "$log_dir/bag.log" \
    nice -n "$NICE" ros2 bag record --use-sim-time -o "$bag_dir" \
    /imu_sensor_broadcaster/imu /joint_states \
    /foot_force/FL /foot_force/FR /foot_force/RL /foot_force/RR \
    /state_estimation/odom /ground_truth/odom /drive_robot/segment /control_input
sleep 3

echo "[$run_name] driving: $scenario $*"
timeout 300 ros2 run state_estimation drive_robot --ros-args -p scenario:="$scenario" -p use_sim_time:=true "$@" \
    >"$log_dir/drive.log" 2>&1
sleep 1

cleanup
trap - EXIT
sleep 2
"$scripts/check_sim_clean.sh" | tee "$log_dir/clean_check.log"

echo "[$run_name] evaluating"
[ "$RUN_ESTIMATOR" = "true" ] || { echo "[$run_name] no live estimate recorded; evaluate with tools/replay_bag.py"; exit 0; }
cd "$pkg_dir" && python3 tools/evaluate_run.py "$bag_dir" "$run_name" results >"$log_dir/evaluate.log" 2>&1
grep -E "^(dist_gt_m|dist_est_m|dist_error_pct|final_xy_err_m|vel_rmse_mps|yaw_final_deg|valid):" "$log_dir/evaluate.log"
