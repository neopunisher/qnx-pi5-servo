#!/usr/bin/env bash
# deploy-pi.sh - copy the aarch64le build to the Pi 5 and start the driver.
#   usage: scripts/deploy-pi.sh [user@host]   (default qnxuser@qnxpi.local)
# Needs: the Pi booted from the QNX 8.0 Quick Start image and reachable by ssh.
# The last step asks for the root password (QSTI default: root).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PI=${1:-qnxuser@qnxpi.local}
DEST=${PI5_DEST:-/data/home/qnxuser/pi5-servo}
make -C "$ROOT" ARCHES=aarch64le >/dev/null
ssh "$PI" "mkdir -p $DEST"
scp "$ROOT"/build/aarch64le/{pwm-rp1d,servoctl,servo-dance,cpuhog} \
    "$ROOT"/target/pi5-servo-start.sh "$PI:$DEST/"
echo "deploy-pi: copied to $PI:$DEST; starting pwm-rp1d as root (su)"
ssh -t "$PI" "cd $DEST && chmod +x * && su root -c 'sh $DEST/pi5-servo-start.sh'"
