#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJ_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
VM_DIR="$PROJ_DIR/vm"

if [ -z "${QNX_HOST:-}" ]; then
  if [ -f "$HOME/qnx800/qnxsdp-env.sh" ]; then
    # shellcheck disable=SC1091
    source "$HOME/qnx800/qnxsdp-env.sh"
  else
    echo "Error: Source qnxsdp-env.sh before running this script." >&2
    exit 1
  fi
fi

PUBKEY="${1:-$(ls "$HOME/.ssh/"*.pub 2>/dev/null | head -n 1 || true)}"
if [ -z "$PUBKEY" ]; then
  echo "Error: Provide an SSH public key path as first argument." >&2
  exit 1
fi

mkdir -p "$VM_DIR"
cd "$VM_DIR"
mkqnximage --type=qemu --arch=x86_64 --cpu=2 --ram=1G --data-size=256 \
  --hostname=qnx-aeb-guard --ssh-ident="$PUBKEY" --noprompt --build=all --force
