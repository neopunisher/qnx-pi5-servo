# Raspberry Pi 5 bring-up and demo

What you need: a Raspberry Pi 5 with its USB-C supply, a microSD card (16–64 GB),
1–4 hobby servos (SG90/MG90S/MG996R-class, 50 Hz), a **separate 5–6 V supply for
the servos** (a 4×AA pack or a 5 V/3 A buck/USB supply), and jumper wires.

## 1. Get the QNX 8.0 Quick Start image for the Pi 5

Either:

* qnx.com → log in to myQNX → *QNX Everywhere* → download **QNX 8.0 Quick Start
  Target Image – Raspberry Pi 5**, or
* `qnxsoftwarecenter_clt -myqnx.user YOU -installPackage com.qnx.qnx800.quickstart.rpi5`
  (it asks for your password).

Put the `.img` (or its `.zip`) in `sdcard/`.

## 2. Flash the card

From the machine with the SD reader (macOS or Linux):

```sh
diskutil list            # macOS: find the card, e.g. /dev/disk4   (Linux: lsblk)
WIFI_SSID='YourNetwork' WIFI_PSK='password' scripts/flash-sd.sh /dev/disk4
```

The script refuses anything that isn't removable media, or that is 256 GB or
larger. It asks you to type the device name back, writes the image, then adds
`wpa_supplicant.conf` to the FAT boot partition (leave out the `WIFI_*`
variables to use Ethernet) and puts copies of the binaries in `pi5-servo/` on
the same partition.

Raspberry Pi Imager works too: choose *Use custom* with the `.img`, then copy
`wpa_supplicant.conf` to the boot partition yourself.

## 3. Wire the servos (Pi powered OFF)

| Servo | Signal (orange/yellow) | Pi 5 header pin | RP1 function |
|---|---|---|---|
| ch0 | GPIO12 | **pin 32** | PWM0 channel 0 (funcsel 0) |
| ch1 | GPIO13 | **pin 33** | PWM0 channel 1 (funcsel 0) |
| ch2 | GPIO18 | **pin 12** | PWM0 channel 2 (funcsel 3) |
| ch3 | GPIO19 | **pin 35** | PWM0 channel 3 (funcsel 3) |

* Servo **red (+)** → external supply **+5–6 V**. **Never** the Pi's 5 V pin:
  a stalled servo draws 0.5–2 A and will brown out the Pi.
* Servo **brown/black (−)** → external supply **GND**.
* External supply **GND → Pi GND** (pin 34, 30, 39, 6, 9, 14, 20 or 25).
  Without this common ground the signal has no reference and the servo twitches.
* The 3.3 V signal from the Pi drives standard hobby servos directly.

```
 Pi 5 header (pin 1 = top-left, next to the SD-card end)
   pin 12  GPIO18 ── ch2 signal          pin 32  GPIO12 ── ch0 signal
   pin 33  GPIO13 ── ch1 signal          pin 35  GPIO19 ── ch3 signal
   pin 34  GND ───── supply GND ── all servo GND (brown)
                     supply +5V ── all servo +  (red)
```

## 4. Boot and log in

Insert the card and power on. After about 30 s:

```sh
ssh qnxuser@qnxpi.local          # password: qnxuser
su                               # root password: root
```

If `qnxpi.local` doesn't resolve, find the Pi's IP in your router or with
`arp -a`.

## 5. Install and start the driver

From gputy (or anywhere with this repo built):

```sh
scripts/deploy-pi.sh qnxuser@qnxpi.local     # asks for the root password at the end
```

Or by hand on the Pi as root, using the copies the flash script left on the
card (find where the FAT partition is mounted with `mount`):

```sh
cp -r <boot-partition>/pi5-servo /data/home/qnxuser/ && cd /data/home/qnxuser/pi5-servo
sh pi5-servo-start.sh
```

Expected output:

```
pwm-rp1d: rp1: CLK_PWM0_CTRL 0x... -> 0x...840, DIV_INT 1, ...
pwm-rp1d: rp1: servo ch0 -> GPIO12 -> PWM0 chan 0 (funcsel 0), period 1000000 counts
...
pwm-rp1d: control loop up: 1000 Hz, SCHED_FIFO 60, deadline 500 us, TIMER_PRECISE, tick-aligned
PWM0 @0x1f00098000 GLOBAL_CTRL=0x0000000f
ch0 GPIO12 pwm0 CTRL=0x00000101 RANGE=1000000 DUTY=75000 (1500.000 us) io_ctrl=0x...80 pad=0x5x ...
```

All servos move to centre (1500 µs). If one doesn't move, check its ground and
supply first, then `cat /dev/servo/regs`: `DUTY` should be 75000 and the pin's
`io_ctrl` low five bits must be the funcsel (0 for GPIO12/13, 3 for GPIO18/19).

## 6. The demo (what to film)

```sh
cd /data/home/qnxuser/pi5-servo; export PATH=$PWD:$PATH
echo "ch0 deg 30" > /dev/servo/ctl        # shell control: smooth move, not a snap
echo "all deg 150" > /dev/servo/ctl
servoctl watch 5 &                         # live positions (second ssh window is nicer)

servo-dance -p wave &                      # 4-servo travelling wave
kill -9 $!                                 # ← servos glide back to centre
cat /tmp/pwm-rp1d.log | tail -1            # "pid N closed its fd while holding 4 channel(s) -> safe pose"

servoctl sweep 0 &                         # hold ch0 and sweep it
kill -STOP $!                              # hang it: the 300 ms watchdog takes over
kill -9 $!

servoctl stats -r                          # loop timing under load:
on -p 40 servo-dance -p steps -t 30 &
cpuhog -t 30 &                             # every core busy at SCHED_RR 30
sleep 31; cat /dev/servo/stats             # target: missed 0 at 1 kHz
```

## 7. Optional: start at boot

The Quick Start image's startup scripts vary between releases. To run the
driver at every boot, add this line to the image's post-startup script (as
root), adjusting the path:

```sh
sh /data/home/qnxuser/pi5-servo/pi5-servo-start.sh &
```

## Troubleshooting

* `mmap_device_memory(PWM0 ...) failed` or `RP1 reads back all-ones`: you are
  not root, or this isn't a Pi 5. `-b rpi_gpio` uses QNX's `rpi_gpio` instead
  (coarser 5 µs steps).
* The servo buzzes at its end stops: tighten the limits, e.g.
  `echo "limits ch0 700 2300 1500" > /dev/servo/ctl`.
* The Pi reboots when servos move: the servos are on the Pi's 5 V. Use the
  external supply.
