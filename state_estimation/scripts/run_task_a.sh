#!/usr/bin/env bash
# Task A: closed-loop 2 m square, 3 runs with the estimator as feedback and 1 with ground truth.
# dwell_s:=0 because a zero-velocity hold at the corners makes the controller stumble (see REPORT.md).
set -u
cd "$(dirname "$0")/.."
for rep in 1 2 3; do
    scripts/run_waypoint_test.sh "wp_est_${rep}" /state_estimation/odom -p dwell_s:=0.0
done
scripts/run_waypoint_test.sh wp_gt_1 /ground_truth/odom -p dwell_s:=0.0
