# Demo video script (target 2:45, hard limit < 3:00)

Film on a phone on a tripod, or overhead, with good light on the servos. Put
cardboard arrows or popsicle sticks on the servo horns so the motion reads on
camera. For terminal shots, use a screen recording of two ssh windows with a
large font (≥ 20 pt). No music unless it's royalty-free. Keep third-party
logos out of frame; the Raspberry Pi board itself is fine.

| # | Time | Shot | Voice-over / caption |
|---|---|---|---|
| 1 | 0:00–0:12 | Close-up: Pi 5, four servos with arrows, separate 5 V supply, the ground wire highlighted | "This is a Raspberry Pi 5 running QNX 8.0, driving four servos straight from the RP1 chip's hardware PWM. No Linux, no helper board." |
| 2 | 0:12–0:25 | Terminal: `ssh qnxuser@qnxpi.local`, `uname -a` (shows QNX 8.0.0 aarch64), `su`, `sh pi5-servo-start.sh` scrolls: `PWM0 @0x1f00098000`, `control loop up: 1000 Hz, SCHED_FIFO 60, TIMER_PRECISE`. Cut to the servos snapping to centre. | "pwm-rp1d is a QNX resource manager. It maps RP1's PWM registers through the PCIe window, muxes GPIO 12, 13, 18 and 19, and runs a 1 kHz deadline loop." |
| 3 | 0:25–0:45 | Split screen. Terminal: `echo "ch0 deg 20" > /dev/servo/ctl`, then `echo "all deg 160" > /dev/servo/ctl`. Servos glide. | "From the shell, a write moves a servo, and the 1 kHz loop limits acceleration and speed, so it glides instead of snapping. Pulse widths have 20 ns resolution." |
| 4 | 0:45–1:10 | `servo-dance -p wave &`. Wide shot of the wave across four servos, about 10 s. | "A client streams setpoints for all four channels in one atomic devctl. While it runs, it holds a dead-man lease on the servos." |
| 5 | 1:10–1:35 | **Hero shot.** Terminal and servos together: `kill -9 %1`. Servos ease back to centre in about 0.5 s. Then `tail -1 /tmp/pwm-rp1d.log` shows `pid … closed its fd while holding 4 channel(s) -> safe pose`. | "Now I kill -9 the client mid-motion. The process can't clean up, but QNX closes its connections, the driver sees the lease drop, and every servo glides to its safe pose. No freeze, no slam." |
| 6 | 1:35–1:55 | `servoctl sweep 0 &`, then `kill -STOP $!`. Servo 0 eases to centre after 0.3 s. `servoctl get 0` shows `trips 1`. | "If a client hangs instead of dying, a 300 ms watchdog does the same." |
| 7 | 1:55–2:30 | `servoctl stats -r; on -p 40 servo-dance -p steps -t 30 & cpuhog -t 30 &`. Show `top`/`pidin` with every core busy, then the servos still moving smoothly. At the end, `cat /dev/servo/stats` with **missed 0**, the latency histogram and max latency (zoom in). | "Under full CPU load the 1 kHz loop still meets its deadline. After 30,000 cycles: zero misses, max latency [[X]] µs." |
| 8 | 2:30–2:45 | `cat /dev/servo/regs` (live RP1 registers), then the README table on screen. | "It's open source and runs on real hardware or in a QNX VM with a simulated backend. pi5-servo: safe, smooth servos on QNX 8.0." |

## Checklist before filming

- [ ] `uname -a` visible once (proves QNX 8.0 on the Pi).
- [ ] Every kill is on screen together with the servo reaction (split screen or one take with both visible).
- [ ] The stats show `missed 0` (or the real number, whatever it is).
- [ ] Total length under 3:00.
