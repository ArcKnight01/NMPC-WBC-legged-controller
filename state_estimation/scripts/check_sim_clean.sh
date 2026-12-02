#!/usr/bin/env bash
# Verify no Gazebo process and no /clock publisher remain (read-only check).
# Usage: scripts/check_sim_clean.sh
set -u
status=0
if pgrep -a -f "gz sim" >/dev/null; then echo "check: gz sim still running:"; pgrep -a -f "gz sim"; status=1; fi
info=$(timeout 15 ros2 topic info /clock 2>&1 || true)
if echo "$info" | grep -q "Publisher count: [1-9]"; then echo "check: /clock still published"; status=1; fi
[ $status -eq 0 ] && echo "check: clean (no gz sim process, no /clock publisher)"
exit $status
