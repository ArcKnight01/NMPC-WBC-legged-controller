#!/usr/bin/env bash
# Start a command in its own process group and record the group id.
# Usage: scripts/start_group.sh <pidfile> <logfile> <command...>
# The group id equals the pid of the setsid'd process, so stop_group.sh can
# signal exactly the processes this run started and nothing else.
set -eu
pidfile="$1"; logfile="$2"; shift 2
setsid "$@" >"$logfile" 2>&1 < /dev/null &
echo $! >"$pidfile"
