#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJ_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
PIDFILE="$PROJ_DIR/vm/output/qemu.pid"

if [ -f "$PIDFILE" ]; then
  PID="$(cat "$PIDFILE")"
  if kill -0 "$PID" 2>/dev/null; then
    kill "$PID"
    sleep 1
    echo "Stopped QNX 8.0 VM (PID $PID)."
  fi
  rm -f "$PIDFILE"
else
  echo "No running QNX 8.0 VM pidfile found."
fi
