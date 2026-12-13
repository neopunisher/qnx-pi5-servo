#!/usr/bin/env bash
# make-image.sh - build a QNX 8.0 x86_64 QEMU image with the SDP's mkqnximage:
# the stock image (sshd, root ssh key) plus pwm-rp1d, servoctl, servo-dance and
# cpuhog in /system/bin. pwm-rp1d runs there with `-b sim` (no RP1 in QEMU).
#
# usage: image-cfg/make-image.sh [IMAGE_DIR] [SDP_DIR]
#   boot it with: docker/run-qemu.sh IMAGE_DIR/output   (ssh: scripts/qssh)
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
IMG=$(mkdir -p "${1:-$ROOT/image}" && cd "${1:-$ROOT/image}" && pwd)
SDP=${2:-$HOME/qnx800}
# shellcheck disable=SC1091
source "$SDP/qnxsdp-env.sh"
make -C "$ROOT" ARCHES=x86_64
mkdir -p "$IMG/local/snippets"
for f in "$ROOT"/image-cfg/snippets/*.custom; do
  sed -e "s|@ROOT@|$ROOT|g" "$f" > "$IMG/local/snippets/$(basename "$f")"
done
SSH_KEY=${SSH_KEY:-$HOME/.ssh/id_ed25519.pub}
cd "$IMG"
mkqnximage --type=qemu --arch=x86_64 --hostname=pi5s-qnx --ssh-ident="$SSH_KEY" --noprompt --build ${MKQNXIMAGE_OPTS:-}
grep -E "^OPT_(MACADDR|HOSTNAME)=" output/options
echo "image built in $IMG/output; boot: docker/run-qemu.sh $IMG/output"
