#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJ_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
VM_DIR="$PROJ_DIR/vm/output"

if [ ! -f "$VM_DIR/ifs.bin" ] || [ ! -f "$VM_DIR/disk-qemu.vmdk" ]; then
  echo "Error: QNX VM image not found in $VM_DIR. Run scripts/build-qnx-vm.sh first." >&2
  exit 1
fi

PIDFILE="$VM_DIR/qemu.pid"
LOGFILE="$VM_DIR/qemu-serial.log"

if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
  echo "QNX 8.0 VM is already running (PID $(cat "$PIDFILE"))."
  exit 0
fi

KVM_FLAGS=(-cpu max)
if [ -w /dev/kvm ]; then
  KVM_FLAGS=(--enable-kvm -cpu host)
fi

rm -f "$LOGFILE"

qemu-system-x86_64 \
  -smp 2 "${KVM_FLAGS[@]}" \
  -m 1G \
  -drive "file=$VM_DIR/disk-qemu.vmdk,if=ide,id=drv0" \
  -kernel "$VM_DIR/ifs.bin" \
  -netdev "user,id=net0,hostfwd=tcp:127.0.0.1:2222-:22,hostfwd=tcp:127.0.0.1:9000-:9000,hostfwd=tcp:127.0.0.1:9001-:9001" \
  -device virtio-net-pci,netdev=net0 \
  -object rng-random,filename=/dev/urandom,id=rng0 \
  -device virtio-rng-pci,rng=rng0 \
  -display none \
  -serial "file:$LOGFILE" \
  -pidfile "$PIDFILE" \
  -daemonize

echo "Started QNX 8.0 QEMU-KVM VM (PID $(cat "$PIDFILE"))."
echo "  SSH:       ssh -p 2222 qnxuser@127.0.0.1"
echo "  Telemetry: 127.0.0.1:9000"
echo "  Control:   127.0.0.1:9001"
echo "  Serial:    $LOGFILE"
