#!/usr/bin/env bash
# Task B live check (branch experiment/distance-bias): rolling-foot term on vs off.
set -u
cd "$(dirname "$0")/.."
A="-p speed:=0.2 -p speed_scale:=1.27 -p side_length:=2.0"
SE_ARGS="rolling_foot_radius:=0.02" scripts/run_experiment.sh box box_roll_live_1 $A
SE_ARGS="rolling_foot_radius:=0.02" scripts/run_experiment.sh box box_roll_live_2 $A
SE_ARGS="rolling_foot_radius:=0.02" scripts/run_experiment.sh straight straight_roll_live_1 $A
SE_ARGS="rolling_foot_radius:=0.0"  scripts/run_experiment.sh box box_noroll_live_2 $A
