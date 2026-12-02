#!/usr/bin/env bash
# Task C: evaluation scenarios on low-friction and uneven worlds.
# A run is retried (up to 2 times) only if the robot fell within 3 s of entering
# Trotting, which also happens on flat ground; later falls are results.
set -u
cd "$(dirname "$0")/.."
A="-p speed:=0.2 -p speed_scale:=1.27 -p side_length:=2.0"
WORLDS="${WORLDS:-flat_mu04 flat_mu02 bumps}"
SCENARIOS="${SCENARIOS:-stand straight square box}"
fell_on_entry() {  # $1 = run name; exit 0 if the robot fell within 3 s of trot entry
    python3 - "$1" <<'PY'
import csv, math, sys
r = next(csv.DictReader(open(f"results/{sys.argv[1]}_metrics.csv")))
fall, start = float(r["fall_time"] or "nan"), float(r["t_start"])
# t_start is 1 s after Trotting begins, so this is "fell within 3 s of trot entry"
sys.exit(0 if not math.isnan(fall) and fall < start + 2.0 else 1)
PY
}
for world in $WORLDS; do
    for sc in $SCENARIOS; do
        name="${world}_${sc}"
        for attempt in 1 2 3; do
            extra=$A; [ "$sc" = "stand" ] && extra="-p stand_time:=30.0"
            SIM_ARGS="world:=$PWD/worlds/${world}.sdf" SE_ARGS="world_name:=${world}" \
                scripts/run_experiment.sh "$sc" "$name" $extra
            [ -f "results/${name}_metrics.csv" ] || { echo "[$name] no metrics (attempt $attempt)"; continue; }
            if fell_on_entry "$name"; then echo "[$name] fell on trot entry (attempt $attempt), retrying"; continue; fi
            break
        done
    done
done
