#!/usr/bin/env bash
# Task D: profile the estimator node live (tools/profile_node.py) in a fresh headless sim.
# Usage: scripts/run_task_d.sh <run_name> <scenario> <profile specs...>   spec = decimation[:receive-only]
set -u
run_name="$1"; scenario="$2"; shift 2
pkg_dir="$(cd "$(dirname "$0")/.." && pwd)"; scripts="$pkg_dir/scripts"
log_dir="$pkg_dir/results/bags/${run_name}_logs"; run_dir="/tmp/state_estimation_runs/$run_name"
mkdir -p "$log_dir" "$run_dir" "$pkg_dir/results/taskD"
set +u; source "$HOME/ros2_ws/install/setup.bash"; set -u
cleanup() { "$scripts/stop_group.sh" "$run_dir/drive.pid"; "$scripts/stop_group.sh" "$run_dir/se.pid"; "$scripts/stop_group.sh" "$run_dir/sim.pid" 20; }
trap cleanup EXIT
"$scripts/check_sim_clean.sh" || exit 1
"$scripts/start_group.sh" "$run_dir/sim.pid" "$log_dir/sim.log" ros2 launch state_estimation sim_headless.launch.py
for _ in $(seq 1 90); do grep -q "Configured and activated unitree_guide_controller" "$log_dir/sim.log" && break; sleep 1; done
"$scripts/start_group.sh" "$run_dir/se.pid" "$log_dir/se.log" ros2 launch state_estimation state_estimation.launch.py run_estimator:=false publish_ground_truth:=false
sleep 5
"$scripts/start_group.sh" "$run_dir/drive.pid" "$log_dir/drive.log" ros2 run state_estimation drive_robot --ros-args \
    -p scenario:="$scenario" -p use_sim_time:=true -p stand_time:=300.0 -p speed_scale:=1.27 -p side_length:=6.0
sleep 25   # stand-up (and trot entry) before profiling
for spec in "$@"; do
    dec="${spec%%:*}"; extra=""; [ "$spec" != "$dec" ] && extra="--receive-only"
    out="$pkg_dir/results/taskD/${run_name}_dec${dec}${extra:+_receive_only}.json"
    python3 "$pkg_dir/tools/profile_node.py" 20 "$dec" "$out" $extra > "$log_dir/profile_${dec}${extra:+_ro}.log" 2>&1
    echo "[$run_name] $spec done: $(python3 -c "import json;d=json.load(open('$out'));print(f\"imu {d['imu_delivered_per_sim_s']:.0f}/s ({100*d['imu_delivered_fraction_of_1kHz']:.0f} %), odom {d['odom_published_per_sim_s']:.0f}/s, cpu {d['cpu_percent_of_one_core']:.0f} %, callback mean {d['callback']['mean_ms']:.3f} ms, RTF {d['real_time_factor']:.2f}\")")"
done
cleanup; trap - EXIT; sleep 2; "$scripts/check_sim_clean.sh"
