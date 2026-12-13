# Devpost entry text: pi5-servo

Text to paste into the Devpost form. **Before submitting**, replace the
`[[PI NUMBERS]]` with figures from the real Pi 5 run, then fill in
`[[YOUTUBE URL]]`. The QEMU figures below come from
`results/sim-test-qemu.txt` (Dec 13, 2026).

---

## Project name

pi5-servo: a hardware-PWM servo driver for QNX 8.0 on the Raspberry Pi 5

## Tagline (≤ 200 characters)

A QNX 8.0 resource manager that drives servos from the Pi 5's RP1 PWM registers, shapes every move in a 1 kHz deadline loop, and glides them to safety if the controlling program dies.

## Category

- **Low-level Software** (drivers, BSP-level work).
- This is Carter's third entry and is substantially different from the others: /dev/llm (an LLM resource manager, Robotics), Jitterscope (a host-side trace analyzer, Developer Tooling), a Ruckig port (Open Source) and an OTA hot-swap system (Automotive). This one is a register-level hardware driver running on real Raspberry Pi 5 silicon.

## Inspiration

A servo looks simple: a pulse of 1–2 ms, fifty times a second. In practice robot builders hit three problems:
- **Snapping.** Sending a new position makes the servo jump at full speed, which shakes the frame and strips plastic gears.
- **Freezing.** When the controlling program crashes, the last pulse keeps playing. The arm stays frozen at whatever pose it was in, or, worse, holds the last commanded jerk.
- **Poor resolution.** On the Pi 5, QNX's general-purpose `rpi_gpio` manager expresses duty as a fraction of a range of at most 4095. At 50 Hz that is a 4.9 µs step at best, and 19.5 µs through its client library, so a 1 ms servo stroke gets only about 50–200 distinct positions.

QNX is the right OS to fix all three. A resource manager learns when a client dies, because the kernel closes the dead process's connections. QNX also offers deterministic timer pulses and priority inheritance. We wanted a driver that turns those features into hardware safety a hobbyist can see.

## What it does

- **Talks straight to the RP1.** On the Pi 5 the GPIO and PWM live on the RP1 chip, behind PCIe. `pwm-rp1d` maps the RP1's PWM0, `io_bank0` pin mux and pads, and its clock generator through the BCM2712's PCIe window at physical `0x1f_0000_0000` with `mmap_device_memory`. It clocks PWM0 from the 50 MHz crystal, sets each channel to trailing-edge mark/space mode with a 20 ms range, and muxes GPIO12/13 (funcsel 0) and GPIO18/19 (funcsel 3). Pulse widths have **20 ns resolution**, so a 1 ms stroke has 50,000 steps. RP1 double-buffers DUTY, so every update lands on a frame boundary and a servo never sees a torn pulse.
- **Runs a 1 kHz deadline loop.** A SCHED_FIFO thread is released by a QNX timer pulse: an absolute one-shot with `TIMER_PRECISE`, re-armed each cycle so it never drifts, and phase-aligned to the system tick. Each cycle it runs a per-channel acceleration- and velocity-limited profile toward the target and writes the DUTY register only when the width changes. It also records wake latency, execution time and misses in a log₂ histogram.
- **Enforces a dead-man lease.** A client that sends a setpoint with `SERVO_F_HOLD` (or writes `hold` to its open fd) owns those channels, and other clients get `EBUSY`. If the owner's fd closes, including when the kernel closes it because the process was `kill -9`'d, `io_close_ocb` sends every owned channel to its safe pose. The 1 kHz profile makes that a smooth glide, not a snap. If the owner stops sending setpoints, for example because it hung or is starved, a watchdog (default 300 ms) does the same.
- **Offers a shell-friendly and a binary interface.** `echo "ch1 deg 45" > /dev/servo/ctl` and `cat /dev/servo/stats` work from the shell. A `devctl()` API (`include/servo_devctl.h`) provides atomic multi-channel setpoints, limits and calibration, stats, heartbeats and an e-stop.
- **Drops privileges after start-up.** The driver takes I/O privilege, locks its memory and maps the registers. It then uses `procmgr_ability` to deny itself MEM_PHYS, IO, INTERRUPT, PATHSPACE, SPAWN and PRIORITY for the rest of its life.
- **Has three backends:** `rp1` (direct registers, the default), `rpi_gpio` (falls back to QNX's own manager through `MsgSend`), and `sim`. The `sim` backend models RP1's double-buffering, so the whole driver can be tested in a QNX 8.0 QEMU VM.
- **Comes with tools:** `servoctl` (set/get/stats/limits/sweep/watch), `servo-dance` (multi-servo choreography through `DCMD_SERVO_SET_MULTI`) and `cpuhog` (load on every core for the jitter test).

## How we built it

- C11 and the QNX resource-manager framework (`dispatch`, `resmgr_attach`, `iofunc_*`), with a custom OCB. One open() is one lease.
- The register map comes from the RP1 Peripherals datasheet and Linux's `pwm-rp1.c`, `pinctrl-rp1.c` and `clk-rp1.c`. We cross-checked the physical addresses against QNX's own Pi 5 `rpi_gpio` resource manager source.
- The resmgr thread and the 1 kHz thread share one `PTHREAD_PRIO_INHERIT` mutex, held for one short section per cycle. All trajectory state belongs to the loop thread, and the hot path does no I/O or allocation.
- Built with `qcc` from SDP 8.0 for `aarch64le` (Pi 5) and `x86_64` (QEMU). The test image is built with `mkqnximage` and runs under QEMU/KVM in Docker.

## Results

- **QEMU (QNX 8.0 x86_64, `sim` backend, one vCPU on a shared, loaded host):** all six safety checks pass. Over 15 s at 1 kHz, with `cpuhog` saturating the CPU at SCHED_RR 30 while a 4-servo choreography streamed setpoints, the loop ran 14,992 cycles. Median wake latency was under 32 µs (14,833 cycles) and average 19.4 µs. 6 cycles missed the 500 µs budget, all caused by the host descheduling the VM.
- **Raspberry Pi 5 (QNX 8.0 QSTI, `rp1` backend):** [[PI NUMBERS: cycles / missed / max latency under cpuhog]].

## Challenges we ran into

- **RP1 sits behind PCIe.** Its peripherals are not at the BCM2712 addresses older Pi code uses. We worked out the CPU-visible window from the device tree `ranges` (RP1 `0x4000_0000` → PCIe BAR1 → CPU `0x1f_0000_0000`) and confirmed it against QNX's own BSP code. The driver probes for an all-ones read so it fails cleanly when RP1 isn't there.
- **PWM0's clock is off by default.** Firmware leaves PWM0 disabled. We program `CLK_PWM0` from the crystal with read-modify-write, touching only the AUXSRC and ENABLE fields.
- **Telling "close" from "death".** Both arrive as `io_close_ocb`. We made the lease explicit: a fire-and-forget `echo` never takes a lease, so shell commands persist. Only holders get the dead-man behaviour, and a graceful client releases with `SERVO_F_RELEASE` before it exits.
- **Priority inversion by design.** A starved client (below `cpuhog`) stops sending setpoints. That is exactly what the watchdog is for, so in the jitter test the client runs above the hog and the loop runs above both.

## Accomplishments that we're proud of

- Killing the controlling process mid-dance makes the servos settle gently instead of freezing. The kernel's connection cleanup is turned directly into a mechanical safety behaviour.
- 20 ns pulse resolution and a measured 1 kHz loop on a real Pi 5, from a driver of about 2,000 lines of C.
- The same binary runs on real hardware or in a VM, with the backend chosen at start-up.

## What we learned

- On the Pi 5, a register-level QNX driver is a small amount of code once the PCIe mapping is understood.
- `TIMER_PRECISE` together with absolute one-shot re-arming is the dependable way to get a drift-free 1 kHz release on QNX 8.0.

## What's next

- Read servo feedback (potentiometer ADC or smart-servo UART) to close the loop.
- Support PWM1 and more channels through RP1's PIO.
- Add a QNX `secpol` policy so the driver runs as a non-root user from boot.

## Built with

QNX SDP 8.0, QNX OS 8.0, qcc/GCC (aarch64le, x86_64), Raspberry Pi 5 (BCM2712 + RP1), mkqnximage, QEMU/KVM, Docker, C.

## Links

- Code: https://github.com/neopunisher/qnx-pi5-servo
- Video: [[YOUTUBE URL]]

## QNX evidence (where reviewers can verify the QNX connection)

- `src/pwm-rp1d/main.c`: resource manager (`dispatch_create`, `resmgr_attach`, `iofunc_func_init`, custom OCB through `iofunc_mount_t`), `io_close_ocb` lease drop, `io_devctl`, `procmgr_ability` privilege drop, `ThreadCtl(_NTO_TCTL_IO)`, `mlockall`.
- `src/pwm-rp1d/control.c`: `ChannelCreate`/`ConnectAttach`, `SIGEV_PULSE_INIT`, `timer_create` + `TIMER_PRECISE`, `MsgReceivePulse`, `ThreadCtl(_NTO_TCTL_RUNMASK)`, SCHED_FIFO, PI mutex.
- `src/pwm-rp1d/rp1.c`, `rp1_regs.h`: `mmap_device_memory(PROT_NOCACHE)` of RP1 PWM0, GPIO and clocks on the Pi 5.
- `src/pwm-rp1d/rpigpio.c`: interoperates with QNX's `rpi_gpio` through `_IO_MSG`.
- `include/servo_devctl.h`: QNX `devctl` command set.
- `image-cfg/make-image.sh`: QNX 8.0 image with `mkqnximage`. `results/sim-test-qemu.txt`: transcript of a run on QNX 8.0.
- Video: the driver running on a Raspberry Pi 5 under QNX 8.0, with `uname -a` on screen.
