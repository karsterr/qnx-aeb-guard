#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJ_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
KEY="${QNX_SSH_KEY:-$(ls "$HOME/.ssh/"id_ed25519* 2>/dev/null | grep -v '\.pub$' | head -n 1 || true)}"
PORT="${QNX_SSH_PORT:-2222}"
SCENARIO="${1:-1}"

if [ -z "${QNX_HOST:-}" ] && [ -f "$HOME/qnx800/qnxsdp-env.sh" ]; then
  # shellcheck disable=SC1091
  source "$HOME/qnx800/qnxsdp-env.sh"
fi

cd "$PROJ_DIR"
make

SSH_OPTS=(-p "$PORT" -o BatchMode=yes -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null)
SCP_OPTS=(-P "$PORT" -o BatchMode=yes -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null)
if [ -n "$KEY" ]; then
  SSH_OPTS+=(-i "$KEY")
  SCP_OPTS+=(-i "$KEY")
fi

ssh "${SSH_OPTS[@]}" root@127.0.0.1 \
  'slay -f -s KILL watchdog_supervisor ai_perception vehicle_sim aeb_guard 2>/dev/null || true; rm -f /tmp/aeb_guard /tmp/ai_perception /tmp/vehicle_sim /tmp/watchdog_supervisor'

scp "${SCP_OPTS[@]}" build/aeb_guard build/ai_perception build/vehicle_sim build/watchdog_supervisor root@127.0.0.1:/tmp/

ssh "${SSH_OPTS[@]}" root@127.0.0.1 "
chmod +x /tmp/aeb_guard /tmp/ai_perception /tmp/vehicle_sim /tmp/watchdog_supervisor
/tmp/aeb_guard > /tmp/aeb_guard.log 2>&1 &
sleep 1
/tmp/watchdog_supervisor /tmp/ai_perception > /tmp/supervisor.log 2>&1 &
/tmp/vehicle_sim --scenario $SCENARIO > /tmp/vehicle_sim.log 2>&1 &
sleep 1
pidin -f 'abpeN' | grep -E 'pid|aeb_guard|ai_perception|vehicle_sim|watchdog_super'
"
echo "Deployed and started 4 QNX 8.0 processes (scenario=$SCENARIO)."
echo "  Live telemetry TCP: 127.0.0.1:9000"
echo "  Control/fault TCP:  127.0.0.1:9001"
