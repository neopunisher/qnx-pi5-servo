/*
 * control.h - shared state between the resource-manager thread and the
 * 1 kHz control thread of pwm-rp1d.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#ifndef PWM_RP1D_CONTROL_H
#define PWM_RP1D_CONTROL_H

#include <pthread.h>
#include <stdint.h>
#include <sys/types.h>
#include "backend.h"
#include "servo_devctl.h"

struct chan {
    /* --- written by the resmgr side, under ctl.mx --------------------- */
    struct servo_limits lim;
    double   target_us;      /* clamped command                           */
    int      enabled;        /* pulses wanted                             */
    int      jump;           /* SERVO_F_IMMEDIATE pending                 */
    const void *owner;       /* owning OCB, NULL = free                   */
    pid_t    owner_pid;
    uint64_t last_cmd_ns;    /* owner's last setpoint/heartbeat           */
    int      tripped;        /* safety path holds the channel at safe_us  */
    uint32_t safe_trips;
    /* --- published by the control thread, under ctl.mx ---------------- */
    double   pub_pos, pub_vel;
    uint32_t pub_duty;
};

struct ctl {
    pthread_mutex_t mx;      /* PTHREAD_PRIO_INHERIT                       */
    struct chan ch[SERVO_MAX_CH];
    int      present[SERVO_MAX_CH];
    uint32_t watchdog_ms;
    struct servo_stats st;   /* published copy                            */
    uint64_t wd_trips, deaths; /* safety counters (resmgr + loop, under mx) */
    int      reset_stats;
    struct backend *be;
    struct be_cfg bc;
    uint64_t period_ns, deadline_ns;
    int      prio;
    int      tick_align;
    int      cpu;            /* runmask the loop to this CPU, -1 = any    */
    volatile int run;
    pthread_t tid;
    uint64_t t_start;
};

extern struct ctl g_ctl;

uint64_t now_ns(void);
int  ctl_start(struct ctl *c);   /* creates the SCHED_FIFO loop thread */
void ctl_stop(struct ctl *c);
double cdeg_to_us(const struct servo_limits *l, int32_t cdeg);
double clamp_us(const struct servo_limits *l, double us);

#endif
