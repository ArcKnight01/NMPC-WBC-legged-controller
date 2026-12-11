#!/usr/bin/env bash
# One scripted run with ocs2_quadruped_controller in a fresh headless simulation
# (launch/go2_ocs2_headless.launch.py), recorded with ground truth:
#   start gz (server only) + OCS2 -> ground truth, foot-force bridge (and this EKF
#   on /odom for ESTIMATOR=mine) -> rosbag2 -> stand up / trot (OCS2 keys 2, 3)
#   -> scenario -> stop everything -> verify no gz / clock publisher left.
#
# Usage: ESTIMATOR=builtin|mine|shadow [ROLLING=0.02] [DECIMATION=2] [ORIENTATION_SOURCE=filter] [QOS_DEPTH=50] scripts/run_ocs2_experiment.sh <scenario> <run_name> [waypoints x,y ...]
#   scenario:  stand     stand for STAND_S (30 s)
#              straight  trot, then 0.2 m/s forward for 12 s through trajectory_follower's command_adapter
#              waypoints trajectory_follower's waypoint_follower + command_adapter with go2.yaml, as
#                        bash-scripts/test_go2_waypoints.sh does (default square 2,0 2,2 0,2 0,0)
#   RECORD_SENSORS=0|1  record the 1 kHz IMU, joint and foot-force topics too (default: 1 for builtin and shadow, 0 for mine)
#   RECORD_EARLY=1   record from the start of the simulation instead of once the controller is active
#   SIM_CPUS, AUX_CPUS  optional CPU lists for taskset (e.g. 0-2 and 3): gz, OCS2 and the follower on SIM_CPUS; this
#                    package's nodes, the bridges and the recorder on AUX_CPUS, so they cannot take CPU from the controller
#   ESTIMATOR: builtin   the controller's own estimator (estimator_type linear_kalman, the default); this
#                        package records sensors and ground truth only
#              mine      estimator_type "odom" (FromOdomTopic) through the spawner's --param-file, and this
#                        EKF on /odom with twist_frame world
#              shadow    the controller's own estimator stays in control (linear_kalman); this EKF runs alongside
#                        on /state_estimation/odom only (base-frame twist, no TF), so it cannot reach the controller
# Needs: the workspace that holds this package, ocs2_quadruped_controller and trajectory_follower
# sourced (one workspace only). Bags go to $BAG_ROOT/<run_name> (default ~/state_estimation_runs), outside
# every repository.
set -u
ESTIMATOR="${ESTIMATOR:-builtin}"
ROLLING="${ROLLING:-0.02}"
DECIMATION="${DECIMATION:-2}"
ORIENTATION_SOURCE="${ORIENTATION_SOURCE:-filter}"
sim_pin=""; [ -n "${SIM_CPUS:-}" ] && sim_pin="taskset -c $SIM_CPUS"
aux_pin=""; [ -n "${AUX_CPUS:-}" ] && aux_pin="taskset -c $AUX_CPUS"
orientation_arg=""; [ "$ORIENTATION_SOURCE" != filter ] && orientation_arg=" orientation_source:=$ORIENTATION_SOURCE"
[ -n "${QOS_DEPTH:-}" ] && orientation_arg="$orientation_arg sensor_qos_depth:=$QOS_DEPTH"   # QOS_DEPTH: the node's sensor queue depth
STAND_S="${STAND_S:-30}"
NICE="${NICE:-10}"
scenario="$1"; run_name="$2"; shift 2
waypoints=( "$@" ); [ "${#waypoints[@]}" -eq 0 ] && waypoints=( 2,0 2,2 0,2 0,0 )
pkg_dir="$(cd "$(dirname "$0")/.." && pwd)"; scripts="$pkg_dir/scripts"
BAG_ROOT="${BAG_ROOT:-$HOME/state_estimation_runs}"
bag_dir="$BAG_ROOT/$run_name"; log_dir="$BAG_ROOT/${run_name}_logs"; run_dir="/tmp/state_estimation_runs/$run_name"
mkdir -p "$log_dir" "$run_dir"; rm -rf "$bag_dir"
share="$(ros2 pkg prefix state_estimation)/share/state_estimation"
follower_params="$(ros2 pkg prefix trajectory_follower)/share/trajectory_follower/config/go2.yaml"
[ -f "$follower_params" ] || follower_params="$(dirname "$(ros2 pkg prefix trajectory_follower)")/../src/trajectory_follower/config/go2.yaml"

cleanup() {
    for g in follower adapter cmd bag se sim; do "$scripts/stop_group.sh" "$run_dir/$g.pid" 20; done
}
trap cleanup EXIT
segment() {   # three times, 0.1 s apart: a single message can be missed by the recorder (bag_reader keeps the first of a repeat)
    timeout 10 ros2 topic pub -w 1 -r 10 -t 3 /drive_robot/segment std_msgs/msg/String "{data: $1}" >/dev/null 2>&1; echo "[$run_name] segment $1 at $(date +%T)"; }
press_mode() {   # same as test_go2_waypoints.sh: command for 0.3 s, then released
    ros2 topic pub -w 1 -r 20 -t 6 /control_input control_input_msgs/msg/Inputs "{command: $1}" >/dev/null 2>&1   # -w 1: wait for the controller to match first
    ros2 topic pub -w 1 -r 20 -t 4 /control_input control_input_msgs/msg/Inputs "{command: 0}" >/dev/null 2>&1
}
truth_height() { timeout 10 ros2 topic echo --once --field pose.pose.position.z /ground_truth/odom 2>/dev/null | grep -E '^-?[0-9.]+(e-?[0-9]+)?$' | head -1; }

"$scripts/check_sim_clean.sh" || { echo "run_ocs2_experiment: simulation not clean before start, aborting"; exit 1; }

sim_args=""; se_args="run_estimator:=false"; se_nice="$NICE"
# mine: the EKF is in the control loop, so it runs at normal priority, and by default the recorder leaves out the
# 1 kHz sensor topics (CPU starvation of the Python node made the controller lose its footing, REPORT.md Phase 4)
RECORD_SENSORS="${RECORD_SENSORS:-$( [ "$ESTIMATOR" = mine ] && echo 0 || echo 1 )}"
if [ "$ESTIMATOR" = "mine" ]; then
    se_nice=0
    sim_args="controller_params_file:=$share/config/third_party/ocs2_from_odom.yaml"
    se_args="output_topic:=/odom twist_frame:=world imu_decimation:=$DECIMATION rolling_foot_radius:=$ROLLING$orientation_arg"
elif [ "$ESTIMATOR" = "shadow" ]; then
    # out of the loop: never /odom, never TF; at the harness's nice level so it cannot starve the controller
    se_args="output_topic:=/state_estimation/odom twist_frame:=base publish_tf:=false imu_decimation:=$DECIMATION rolling_foot_radius:=$ROLLING$orientation_arg"
fi
start_recording() {
    sensors=""   # the 1 kHz sensor topics, for offline replay; about 7000 msg/s more for the recorder
    [ "$RECORD_SENSORS" = 1 ] && sensors="/imu_sensor_broadcaster/imu /joint_states /foot_force/FL /foot_force/FR /foot_force/RL /foot_force/RR"
    "$scripts/start_group.sh" "$run_dir/bag.pid" "$log_dir/bag.log" $aux_pin nice -n "$NICE" ros2 bag record --use-sim-time -o "$bag_dir" \
        $sensors /odom /state_estimation/odom /ground_truth/odom /drive_robot/segment /cmd_vel /path   # not /control_input: press_mode waits for its one subscriber, the controller
    sleep 4
}
echo "[$run_name] estimator $ESTIMATOR; starting simulation"
"$scripts/start_group.sh" "$run_dir/sim.pid" "$log_dir/sim.log" $sim_pin ros2 launch state_estimation go2_ocs2_headless.launch.py $sim_args
[ "${RECORD_EARLY:-0}" = 1 ] && start_recording   # RECORD_EARLY=1: record from the start, before the controller is active
# ground truth, the foot-force bridge, and (mine) the EKF on /odom before the controller starts reading it
"$scripts/start_group.sh" "$run_dir/se.pid" "$log_dir/state_estimation.log" $aux_pin nice -n "$se_nice" \
    ros2 launch state_estimation state_estimation.launch.py world_name:=empty $se_args
# the first OCS2 start compiles its CppAD model libraries (a few minutes, about 3.5 min here; cached in ~/ocs2_cpp_ad)
for _ in $(seq 1 2400); do grep -q "Configured and activated ocs2_quadruped_controller" "$log_dir/sim.log" && break; sleep 1; done
grep -q "Configured and activated ocs2_quadruped_controller" "$log_dir/sim.log" || { echo "[$run_name] controller did not start"; exit 1; }
grep -m1 -i "estimator\|FromOdom\|kalman" "$log_dir/sim.log" | head -3
sleep 5

[ "${RECORD_EARLY:-0}" = 1 ] || start_recording

echo "[$run_name] standing up"
press_mode 2; sleep 6
h=$(truth_height); echo "[$run_name] truth height after stand: ${h:-none}" | tee -a "$log_dir/attempts.log"
if ! python3 -c "import sys; sys.exit(0 if float('${h:-0}') > 0.25 else 1)"; then
    press_mode 2; sleep 6; h=$(truth_height); echo "[$run_name] retry stand: ${h:-none}" | tee -a "$log_dir/attempts.log"
fi

case "$scenario" in
stand)
    segment stand; sleep "$STAND_S"; segment done ;;
straight|waypoints)
    press_mode 3; sleep 3
    segment trot_in_place; sleep 3
    "$scripts/start_group.sh" "$run_dir/adapter.pid" "$log_dir/adapter.log" \
        $sim_pin ros2 run trajectory_follower command_adapter.py --ros-args --params-file "$follower_params" -p use_sim_time:=true
    sleep 3
    if [ "$scenario" = straight ]; then
        segment walk
        "$scripts/start_group.sh" "$run_dir/cmd.pid" "$log_dir/cmd.log" \
            ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
        sleep 12
        "$scripts/stop_group.sh" "$run_dir/cmd.pid"
        segment trot_stop
        timeout 6 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
        sleep 2; segment done
    else
        "$scripts/start_group.sh" "$run_dir/follower.pid" "$log_dir/follower.log" \
            $sim_pin ros2 run trajectory_follower waypoint_follower.py --ros-args --params-file "$follower_params" \
            -r model/robot/odometry:=/odom -p use_sim_time:=true
        printf "%s\n" "${waypoints[@]}" > "$log_dir/waypoints.txt"   # the recorder may miss the one /path message
        poses=""
        for w in "${waypoints[@]}"; do IFS=, read -r x y <<< "$w"
            poses="${poses}{header: {frame_id: odom}, pose: {position: {x: $x, y: $y, z: 0.0}, orientation: {w: 1.0}}}, "; done
        segment walk
        timeout 30 ros2 topic pub --once -w 1 /path nav_msgs/msg/Path "{header: {frame_id: odom}, poses: [${poses%, }]}" >/dev/null 2>&1 \
            || echo "[$run_name] follower never subscribed to /path"
        result=timeout
        for _ in $(seq 1 "${WAYPOINT_TIMEOUT_S:-300}"); do
            grep -q -- "-> complete" "$log_dir/follower.log" && { result=complete; break; }
            h=$(truth_height)
            python3 -c "import sys; sys.exit(0 if float('${h:-1}') < 0.2 else 1)" && { result=fell; break; }
            sleep 1
        done
        echo "[$run_name] waypoints: $result" | tee -a "$log_dir/attempts.log"
        segment trot_stop; sleep 3; segment done
    fi ;;
*) echo "unknown scenario $scenario"; exit 1 ;;
esac
sleep 1

cleanup; trap - EXIT; sleep 2
"$scripts/check_sim_clean.sh" | tee "$log_dir/clean_check.log"
echo "[$run_name] done; bag $bag_dir"
