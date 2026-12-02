#!/usr/bin/env bash
# Phase 3 evaluation runs: each scenario twice, each in a fresh simulation,
# with the live estimator running. Usage: scripts/run_phase3.sh [suffix]
set -u
cd "$(dirname "$0")/.."
suffix="${1:-}"
SPEED_ARGS="-p speed:=0.2 -p speed_scale:=1.27"   # measured: 0.2 m/s command walks at about 0.255 m/s
for rep in 1 2; do
    scripts/run_experiment.sh stand    "stand_${rep}${suffix}"    -p stand_time:=30.0
    scripts/run_experiment.sh straight "straight_${rep}${suffix}" $SPEED_ARGS -p side_length:=2.0
    scripts/run_experiment.sh square   "square_${rep}${suffix}"   $SPEED_ARGS -p side_length:=2.0 -p turn_mode:=arc
    scripts/run_experiment.sh box      "box_${rep}${suffix}"      $SPEED_ARGS -p side_length:=2.0
done
