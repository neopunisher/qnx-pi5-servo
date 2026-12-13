/*
 * servo_devctl.h - public binary interface of pwm-rp1d (QNX 8.0 devctl()).
 *
 * pwm-rp1d registers these paths:
 *   /dev/servo/ctl     text commands ("ch0 1500", "ch1 deg 90", "safe", ...)
 *                      and every devctl below
 *   /dev/servo/0..3    one node per PWM channel: write "1500" / "deg 90",
 *                      read the channel's live state as one text line
 *   /dev/servo/stats   read-only text: 1 kHz loop latency/miss statistics
 *
 * devctl() works on any of the nodes. A channel node ignores sc_channel /
 * the channel field of the request and acts on its own channel.
 *
 * Ownership + watchdog (the dead-man lease): a setpoint sent with
 * SERVO_F_HOLD (devctl) or after the text command "hold" makes that open file
 * descriptor the channel's owner; other clients then get EBUSY. When the
 * owning descriptor is closed - including by the kernel because the client
 * process died (kill -9) - or when the owner sends no setpoint/heartbeat for
 * the watchdog timeout, the channel glides to its safe pulse width under the
 * normal velocity/acceleration limits. Setpoints without HOLD are "fire and
 * forget" (shell `echo`), and persist after the writer closes.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#ifndef SERVO_DEVCTL_H
#define SERVO_DEVCTL_H

#include <stdint.h>
#include <devctl.h>

#define SERVO_MAX_CH 4

/* Flags for servo_cmd.flags */
#define SERVO_F_DEGREES   0x01u /* value is centi-degrees (9000 = 90.00 deg) */
#define SERVO_F_IMMEDIATE 0x02u /* bypass the profile (jump; still clamped)  */
#define SERVO_F_HOLD      0x04u /* claim the channel: dead-man lease on this fd */
#define SERVO_F_OFF       0x08u /* stop pulses on this channel (servo limp)   */
#define SERVO_F_RELEASE   0x10u /* give up ownership, leave pulse running     */

struct servo_cmd {
    uint32_t channel;   /* 0..3 (ignored on /dev/servo/N)                    */
    uint32_t flags;     /* SERVO_F_*                                         */
    int32_t  value;     /* pulse width in microseconds, or centi-degrees     */
    uint32_t reserved;
};

/* Set several channels at once (applied in the same control-loop cycle). */
struct servo_multi {
    uint32_t mask;                 /* bit n -> value[n] is valid             */
    uint32_t flags;                /* SERVO_F_DEGREES / SERVO_F_IMMEDIATE    */
    int32_t  value[SERVO_MAX_CH];
};

struct servo_limits {
    uint32_t channel;
    uint32_t min_us;         /* hard clamp, e.g. 600                          */
    uint32_t max_us;         /* hard clamp, e.g. 2400                         */
    uint32_t safe_us;        /* pose taken on client death / watchdog         */
    uint32_t vmax_us_s;      /* velocity limit, microseconds of pulse per s   */
    uint32_t amax_us_s2;     /* acceleration limit, us/s^2                    */
    int32_t  deg_min_cdeg;   /* angle mapped to min_us (centi-degrees)        */
    int32_t  deg_max_cdeg;   /* angle mapped to max_us                        */
};

struct servo_state {
    uint32_t channel;
    uint32_t enabled;        /* pulses running                                */
    uint32_t owned;          /* an fd currently owns the channel              */
    pid_t    owner_pid;
    double   target_us;      /* clamped commanded target                      */
    double   pos_us;         /* profile position = pulse width now on the pin */
    double   vel_us_s;
    uint32_t duty_counts;    /* value last written to the RP1 DUTY register   */
    uint32_t safe_trips;     /* times the safety path took this channel over  */
};

#define SERVO_HIST_BUCKETS 16 /* wake latency, 1 us .. 32 ms, log2 buckets */

struct servo_stats {
    uint64_t cycles;          /* control-loop cycles run                      */
    uint64_t missed;          /* cycles whose wake latency > deadline_ns      */
    uint64_t skipped;         /* whole periods lost (woke > 1 period late)    */
    uint64_t period_ns;
    uint64_t deadline_ns;     /* lateness budget per cycle                    */
    uint64_t lat_min_ns, lat_max_ns, lat_sum_ns;
    uint64_t exec_max_ns;     /* longest compute+register-write time          */
    uint64_t hist[SERVO_HIST_BUCKETS]; /* bucket b: latency < 2^b us         */
    uint64_t reg_writes;      /* DUTY register writes                         */
    uint64_t watchdog_trips;  /* owner went silent                            */
    uint64_t client_deaths;   /* owner fd closed while it held channels       */
    uint32_t backend;         /* SERVO_BACKEND_*                              */
    uint32_t loop_prio;
    uint64_t uptime_ns;
};

#define SERVO_BACKEND_SIM     0
#define SERVO_BACKEND_RP1     1
#define SERVO_BACKEND_RPIGPIO 2

/* Watchdog: 0 disables the silence timeout (client death still trips). */
struct servo_watchdog {
    uint32_t timeout_ms;
};

#define DCMD_SERVO_SET         __DIOT (_DCMD_MISC, 0x51, struct servo_cmd)
#define DCMD_SERVO_SET_MULTI   __DIOT (_DCMD_MISC, 0x52, struct servo_multi)
#define DCMD_SERVO_GET         __DIOTF(_DCMD_MISC, 0x53, struct servo_state)
#define DCMD_SERVO_SET_LIMITS  __DIOT (_DCMD_MISC, 0x54, struct servo_limits)
#define DCMD_SERVO_GET_LIMITS  __DIOTF(_DCMD_MISC, 0x55, struct servo_limits)
#define DCMD_SERVO_GET_STATS   __DIOF (_DCMD_MISC, 0x56, struct servo_stats)
#define DCMD_SERVO_RESET_STATS __DION (_DCMD_MISC, 0x57)
#define DCMD_SERVO_HEARTBEAT   __DION (_DCMD_MISC, 0x58)
#define DCMD_SERVO_SAFE        __DION (_DCMD_MISC, 0x59) /* all owned -> safe */
#define DCMD_SERVO_SET_WATCHDOG __DIOT(_DCMD_MISC, 0x5a, struct servo_watchdog)

#endif
