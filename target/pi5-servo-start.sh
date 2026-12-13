#!/bin/sh
# pi5-servo-start.sh - run as root ON the Raspberry Pi 5 (QNX 8.0 QSTI image).
# Starts pwm-rp1d on the RP1 hardware PWM (GPIO12/13/18/19) with all servos
# homed to 1500 us, and prints its first statistics.
#   usage: sh pi5-servo-start.sh [extra pwm-rp1d options]
DIR=$(cd "$(dirname "$0")" && pwd)
PATH=$DIR:$PATH
if [ "$(id -u)" != 0 ]; then echo "run as root (su)"; exit 1; fi
slay -f pwm-rp1d 2>/dev/null && sleep 0.5
# -b rp1: direct registers (falls back to nothing - we want to know if it fails)
# -H: pulses on at the safe pose at start; -C 1: loop thread on CPU1
pwm-rp1d -b rp1 -H -C 1 -v "$@" </dev/null >/tmp/pwm-rp1d.log 2>&1
sleep 1
cat /tmp/pwm-rp1d.log
if [ -e /dev/servo/ctl ]; then
  cat /dev/servo/regs
  cat /dev/servo/ctl
else
  echo "pwm-rp1d did not start - see /tmp/pwm-rp1d.log"; exit 1
fi
