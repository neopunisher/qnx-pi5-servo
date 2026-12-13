# pi5-servo: a QNX 8.0 hardware-PWM servo driver for the Raspberry Pi 5

`pwm-rp1d` is a QNX 8.0 resource manager that drives up to four hobby servos
from the Raspberry Pi 5's **RP1 hardware PWM block**, programmed directly at the
register level. It runs a **1 kHz deadline loop** that shapes every move with
velocity and acceleration limits, and it holds a **dead-man lease** for each
client. If the program controlling a servo dies (`kill -9`, a crash, a hang),
the servo glides to a safe pose instead of freezing mid-motion or slamming over.

```
 servo-dance / servoctl / your robot code         echo "ch0 deg 90" > /dev/servo/ctl
        │  devctl(DCMD_SERVO_SET_MULTI, ...)                   │  write()
        ▼                                                      ▼
 ┌──────────────────────── pwm-rp1d (QNX resource manager) ─────────────────────┐
 │ /dev/servo/{ctl,0..3,stats,regs}   iofunc + custom OCB = one lease per open   │
 │ io_close_ocb  ◄── procnto closes a dead client's fds ──► lease drop → safe   │
 │        │ PTHREAD_PRIO_INHERIT mutex (one short section per cycle)             │
 │ servo-1khz thread: SCHED_FIFO 60, timer pulse (TIMER_PRECISE, abs. one-shot)  │
 │   watchdog → accel/vel-limited profile → DUTY register → latency histogram    │
 └────────┬───────────────────────────────────────────────────────────────────────┘
          │ mmap_device_memory(PROT_NOCACHE) @ 0x1f_0009_8000 (PCIe BAR → RP1)
          ▼
   RP1 PWM0 ch0..3 ── io_bank0 funcsel ── GPIO12 / 13 / 18 / 19 ── servo signal
```

## Why a new driver? (QNX already ships `rpi_gpio`)

The QNX Quick Start image's `rpi_gpio` resource manager (`/dev/gpio/msg`) can
also start RP1 PWM. For servos it falls short in four ways:

| | `rpi_gpio` PWM | `pwm-rp1d` |
|---|---|---|
| Pulse resolution at 50 Hz | duty is a fraction of `range` ≤ 4095 (client library: 1024) → **4.9–19.5 µs steps** | raw RP1 counts at 50 MHz → **20 ns steps** |
| Servo units | percent of period | µs, degrees, per-channel limits and calibration |
| Motion | jumps to each new duty | 1 kHz accel- and velocity-limited profile |
| Client dies mid-move | PWM keeps its last duty | **lease drops: glide to the safe pose** |
| Client hangs | nothing notices | **watchdog** (default 300 ms) |
| Ownership | anyone can write any pin | exclusive per-channel lease (`EBUSY` for others) |
| Timing evidence | — | per-cycle latency histogram, misses, `/dev/servo/stats` |

`rpi_gpio`'s mode 0 also maps to RP1 *pulse-density* modulation, which a servo
cannot read. `pwm-rp1d` always uses trailing-edge mark/space mode. It can still
run on top of `rpi_gpio` (`-b rpi_gpio`) when direct mapping isn't allowed.

## What's QNX-specific (for reviewers)

| File / function | QNX 8.0 feature |
|---|---|
| `src/pwm-rp1d/main.c` `main()` | `dispatch_create`, `resmgr_attach` ×7, `iofunc_func_init`, custom `iofunc_mount_t`/`iofunc_funcs_t` OCB allocator |
| `main.c` `io_close_ocb()` / `drop_lease()` | client-death detection: procnto closes a killed process's connections |
| `main.c` `io_devctl()` | `devctl()` API with `__DIOT`/`__DIOTF`/`__DIOF` commands (`include/servo_devctl.h`) |
| `main.c` `io_read()/io_write()` | `iofunc_read_verify`, `resmgr_msgget`, per-OCB text snapshots |
| `main.c` after init | `ThreadCtl(_NTO_TCTL_IO)`, `mlockall`, then `procmgr_ability(... PROCMGR_AOP_DENY \| PROCMGR_AOP_LOCK ...)` drops MEM_PHYS, IO, INTERRUPT, PATHSPACE, SPAWN, PRIORITY |
| `src/pwm-rp1d/control.c` `timer_setup()/loop()` | `ChannelCreate(_NTO_CHF_PRIVATE)`, `SIGEV_PULSE_INIT`, `timer_create` + `TIMER_PRECISE` absolute one-shot, `MsgReceivePulse`, `ThreadCtl(_NTO_TCTL_RUNMASK)`, tick-phase alignment |
| `control.c` / `main.c` | `PTHREAD_PRIO_INHERIT` mutex between the resmgr thread and the 1 kHz thread |
| `src/pwm-rp1d/rp1.c` | `mmap_device_memory(PROT_NOCACHE)` of RP1 PWM0, io_bank0+pads and clocks_main through the BCM2712 PCIe window |
| `src/pwm-rp1d/rp1_regs.h` | RP1 register map; addresses cross-checked with QNX's own Pi 5 `rpi_gpio` |
| `src/pwm-rp1d/rpigpio.c` | fallback via `MsgSend` `_IO_MSG` to QNX `rpi_gpio` (`RPI_GPIO_PWM_SETUP/DUTY`) |
| `src/cpuhog`, `src/servo-dance` | `SCHED_RR`/`SCHED_FIFO` priorities, `_syspage_ptr->num_cpu` |
| `image-cfg/`, `docker/` | `mkqnximage` QNX 8.0 x86_64 QEMU image for the hardware-free `sim` backend |

## Build

Requires the **QNX Software Development Platform 8.0** (`qcc`, GCC 12 for
`aarch64le` and `x86_64`).

```sh
source ~/qnx800/qnxsdp-env.sh
make                      # build/aarch64le/* (Pi 5) and build/x86_64/* (QEMU)
make ARCHES=aarch64le     # Pi only
```

## Run on the Raspberry Pi 5 (target: real hardware)

* **QNX version:** QNX 8.0 (SDP 8.0, QNX OS 8.0.0)
* **Target:** Raspberry Pi 5 running the *QNX 8.0 Quick Start Target Image* (QSTI)
* **Toolchain:** `qcc -Vgcc_ntoaarch64le` from SDP 8.0

See **[docs/HARDWARE.md](docs/HARDWARE.md)** for flashing, wiring and the full
demo. Short version:

```sh
scripts/flash-sd.sh /dev/diskN               # macOS or Linux; removable media only
scripts/deploy-pi.sh qnxuser@qnxpi.local     # copies binaries, starts pwm-rp1d as root
# on the Pi:
servo-dance -p wave &                        # smooth 4-servo wave
kill -9 %1                                   # servos glide to 1500 us, no snap
cat /dev/servo/stats                         # 1 kHz loop: misses, latency histogram
```

## Run without hardware (target: QEMU, `sim` backend)

* **Target:** QNX 8.0 x86_64 image built with `mkqnximage`, under QEMU/KVM in Docker

```sh
image-cfg/make-image.sh                      # builds image/output (pwm-rp1d in /system/bin)
HEADLESS=1 docker/run-qemu.sh image/output   # container pi5s-qemu, ssh on 127.0.0.1:2224
scp -P 2224 scripts/sim-test.sh root@127.0.0.1:/tmp/ && scripts/qssh sh /tmp/sim-test.sh
docker rm -f pi5s-qemu
```

`sim` models RP1's double-buffered DUTY register, where a write only reaches the
pin at the next 20 ms frame. With `-L file.csv` it logs every pulse width that
"reaches the pin". [results/sim-test-qemu.txt](results/sim-test-qemu.txt) is a
full run: lease drop on `kill -9`, watchdog on `SIGSTOP`, `EBUSY` for
non-owners, 4-servo choreography, and loop statistics under `cpuhog`.

## Interfaces

Text (shell-friendly; `;` or newline separates commands):

```sh
echo "ch0 1500"            > /dev/servo/ctl   # µs
echo "ch1 deg 45"          > /dev/servo/ctl   # degrees (0..180 → min..max µs)
echo "all deg 90"          > /dev/servo/ctl
echo "ch2 jump 1200"       > /dev/servo/ctl   # skip the profile
echo "ch3 off"             > /dev/servo/ctl   # stop pulses (servo goes limp)
echo "limits ch0 700 2300 1500 1200 5000" > /dev/servo/ctl  # min max safe vmax amax
echo "wd 500"              > /dev/servo/ctl   # watchdog ms (0 = off)
echo safe                  > /dev/servo/ctl   # e-stop: all channels → safe pose
echo "deg 120"             > /dev/servo/2     # per-channel node
cat /dev/servo/ctl /dev/servo/stats /dev/servo/regs
# Take a lease from the shell: keep the fd open
exec 3<>/dev/servo/ctl; echo hold >&3; echo "ch0 2000" >&3; ...; exec 3>&-   # close → safe
```

Binary: `devctl()` with `DCMD_SERVO_SET`, `SET_MULTI` (atomic multi-channel),
`GET`, `SET_LIMITS`, `GET_LIMITS`, `GET_STATS`, `RESET_STATS`, `HEARTBEAT`,
`SAFE`, `SET_WATCHDOG`. Setpoints carrying `SERVO_F_HOLD` take the lease. See
`include/servo_devctl.h` and `src/servoctl/servoctl.c`.

`pwm-rp1d -h` lists the options (backend, GPIOs, frame period, loop rate,
deadline, priority, CPU, limits, watchdog, ...).

## Licence

MIT, see [LICENSE](LICENSE).
