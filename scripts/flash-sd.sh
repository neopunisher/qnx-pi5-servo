#!/usr/bin/env bash
# flash-sd.sh - write the QNX 8.0 Raspberry Pi 5 Quick Start image to an SD
# card, then drop Wi-Fi settings and the pi5-servo binaries onto its FAT boot
# partition. Works on macOS (diskutil) and Linux (lsblk).
#
# usage: scripts/flash-sd.sh DEVICE [IMAGE]
#   DEVICE  macOS: /dev/disk4 (see `diskutil list`)   Linux: /dev/sdX (see `lsblk`)
#   IMAGE   .img / .img.zip / .img.xz; default: newest one under sdcard/
#   env WIFI_SSID / WIFI_PSK  write wpa_supplicant.conf (else: use Ethernet)
#   env WIFI_COUNTRY          two-letter country code (default US)
#
# Safety: refuses any device that is not removable/USB/SD, or that is 256 GB
# or larger, or that holds a mounted system volume; shows the device and asks
# you to type its name back before writing anything.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEV=${1:-}
IMG=${2:-$(ls -t "$ROOT"/sdcard/*.img "$ROOT"/sdcard/*.img.zip "$ROOT"/sdcard/*.img.xz "$ROOT"/sdcard/*.zip 2>/dev/null | head -1 || true)}
MAXBYTES=$((256 * 1000 * 1000 * 1000))
die() { echo "flash-sd: $*" >&2; exit 1; }

[ -n "$DEV" ] || die "usage: $0 DEVICE [IMAGE]   (macOS: diskutil list, Linux: lsblk)"
[ -n "$IMG" ] && [ -f "$IMG" ] || die "no image given and none found in $ROOT/sdcard/"
[ -b "$DEV" ] || [ "$(uname)" = Darwin ] || die "$DEV is not a block device"

OS=$(uname)
if [ "$OS" = Darwin ]; then
  INFO=$(diskutil info "$DEV") || die "diskutil does not know $DEV"
  echo "$INFO" | grep -q "Whole: *Yes" || die "$DEV is a partition; pass the whole disk (e.g. /dev/disk4)"
  # External USB reader: Internal No + Removable. Built-in SD slot: Protocol
  # Secure Digital. Anything else (internal SSD, fixed USB disks) is refused.
  if ! echo "$INFO" | grep -Eq "Protocol: *Secure Digital"; then
    echo "$INFO" | grep -Eq "Internal: *No" || die "$DEV is an internal disk - refusing"
    echo "$INFO" | grep -Eq "Removable Media: *(Removable|Yes)" \
      || die "$DEV is not removable media - refusing"
  fi
  echo "$INFO" | grep -Eq "Mount Point: */$" && die "$DEV is the boot disk - refusing"
  SIZE=$(echo "$INFO" | sed -n 's/.*Disk Size:.*(\([0-9]*\) Bytes).*/\1/p')
  MODEL=$(echo "$INFO" | sed -n 's/^ *Device \/ Media Name: *//p')
else
  RM=$(lsblk -dno RM "$DEV" | tr -d ' ')
  TRAN=$(lsblk -dno TRAN "$DEV" | tr -d ' ')
  TYPE=$(lsblk -dno TYPE "$DEV" | tr -d ' ')
  [ "$TYPE" = disk ] || die "$DEV is a $TYPE, not a whole disk"
  # USB card readers report RM=1; built-in readers are mmcblk/TRAN=mmc.
  # USB hard disks (RM=0) are refused here even before the size check.
  { [ "$RM" = 1 ] || [ "$TRAN" = mmc ] || [[ "$DEV" == /dev/mmcblk* ]]; } \
    || die "$DEV is not removable (RM=$RM TRAN=$TRAN) - refusing"
  SIZE=$(lsblk -bdno SIZE "$DEV" | tr -d ' ')
  MODEL=$(lsblk -dno MODEL "$DEV")
  if lsblk -no MOUNTPOINT "$DEV" | grep -Eq '^/($|boot|home|usr|var|mnt/(seagate|DNADRIVE|pgssd))'; then
    die "$DEV holds a system/data mount - refusing"
  fi
fi
[ -n "$SIZE" ] && [ "$SIZE" -gt 0 ] || die "cannot read size of $DEV"
[ "$SIZE" -lt "$MAXBYTES" ] || die "$DEV is $((SIZE / 1000000000)) GB (>= 256 GB) - not an SD card, refusing"

echo
echo "  device : $DEV  ($MODEL, $((SIZE / 1000000000)) GB)"
echo "  image  : $IMG"
echo "  wifi   : ${WIFI_SSID:-<none, Ethernet>}"
echo
echo "EVERYTHING on $DEV will be erased."
read -r -p "Type the device name ($(basename "$DEV")) to continue: " ans
[ "$ans" = "$(basename "$DEV")" ] || die "aborted"

# --- write ---------------------------------------------------------------
case "$IMG" in
  *.zip) CAT=(unzip -p "$IMG") ;;
  *.xz)  CAT=(xz -dc "$IMG") ;;
  *)     CAT=(cat "$IMG") ;;
esac
if [ "$OS" = Darwin ]; then
  diskutil unmountDisk "$DEV"
  RAW=${DEV/\/dev\/disk//dev/rdisk}   # raw device: ~10x faster on macOS
  "${CAT[@]}" | sudo dd of="$RAW" bs=4m
  sync
  sleep 2
  diskutil mountDisk "$DEV" >/dev/null 2>&1 || true
  sleep 2
  BOOT=$(diskutil info "${DEV}s1" 2>/dev/null | sed -n 's/^ *Mount Point: *//p')
else
  for p in $(lsblk -lno NAME "$DEV" | tail -n +2); do umount "/dev/$p" 2>/dev/null || true; done
  "${CAT[@]}" | sudo dd of="$DEV" bs=4M conv=fsync status=progress
  sudo partprobe "$DEV" 2>/dev/null || true
  sleep 2
  P1=$(lsblk -lnpo NAME "$DEV" | sed -n 2p)
  BOOT=$(mktemp -d)
  sudo mount -o uid="$(id -u)" "$P1" "$BOOT" || BOOT=""
fi
echo "flash-sd: image written"

# --- FAT boot partition extras -------------------------------------------
if [ -z "${BOOT:-}" ] || [ ! -d "$BOOT" ]; then
  echo "flash-sd: could not mount the boot partition; add wpa_supplicant.conf by hand"
  exit 0
fi
echo "flash-sd: boot partition at $BOOT"
if [ -n "${WIFI_SSID:-}" ]; then
  [ -n "${WIFI_PSK:-}" ] || die "WIFI_SSID set but WIFI_PSK empty"
  cat > "$BOOT/wpa_supplicant.conf" <<EOF
ctrl_interface=/var/run/wpa_supplicant
ctrl_interface_group=0
update_config=1
country=${WIFI_COUNTRY:-US}

network={
    ssid="$WIFI_SSID"
    psk="$WIFI_PSK"
}
EOF
  echo "flash-sd: wrote wpa_supplicant.conf for SSID '$WIFI_SSID'"
fi
# The driver and tools ride along on the FAT partition so they are on the
# card even without network; scripts/deploy-pi.sh installs them properly.
if [ -d "$ROOT/build/aarch64le" ]; then
  mkdir -p "$BOOT/pi5-servo"
  cp "$ROOT"/build/aarch64le/{pwm-rp1d,servoctl,servo-dance,cpuhog} "$BOOT/pi5-servo/"
  cp "$ROOT"/target/pi5-servo-start.sh "$BOOT/pi5-servo/" 2>/dev/null || true
  echo "flash-sd: copied aarch64le binaries to <boot>/pi5-servo/"
fi
sync
if [ "$OS" = Darwin ]; then diskutil eject "$DEV"; else sudo umount "$BOOT"; rmdir "$BOOT"; fi
echo "flash-sd: done - put the card in the Pi 5 and power it on"
