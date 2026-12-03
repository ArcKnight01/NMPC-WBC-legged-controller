#!/usr/bin/env bash
# Stop a process group started by start_group.sh: SIGINT, wait, then SIGTERM.
# Usage: scripts/stop_group.sh <pidfile> [grace_seconds]
set -u
pidfile="$1"; grace="${2:-15}"
[ -f "$pidfile" ] || { echo "stop_group: no pidfile $pidfile"; exit 0; }
pgid=$(cat "$pidfile")
alive() { ps -o pid= -g "$pgid" >/dev/null 2>&1; }
if alive; then
    kill -INT -- "-$pgid" 2>/dev/null
    for _ in $(seq 1 $((grace * 2))); do alive || break; sleep 0.5; done
fi
if alive; then
    echo "stop_group: group $pgid ignored SIGINT, sending SIGTERM"
    kill -TERM -- "-$pgid" 2>/dev/null
    for _ in $(seq 1 10); do alive || break; sleep 0.5; done
fi
if alive; then
    echo "stop_group: group $pgid still alive:"; ps -o pid,cmd -g "$pgid"; exit 1
fi
rm -f "$pidfile"
