/*
 * control.c - the 1 kHz deadline loop of pwm-rp1d.
 *
 * One SCHED_FIFO thread, released by a QNX timer pulse:
 *   TimerCreate-style timer_create(CLOCK_MONOTONIC, SIGEV_PULSE) armed as an
 *   absolute one-shot with TIMER_PRECISE and re-armed at every ideal release
 *   (so releases never drift), received with MsgReceivePulse() on a private
 *   channel. The pulse is delivered at the loop's own priority.
 *
 * Every cycle (period_ns, default 1 ms):
 *   1. wake, measure lateness vs. the ideal release (ClockCycles-free:
 *      CLOCK_MONOTONIC, which on QNX 8 reads the free-running counter);
 *   2. take the PI mutex once: read targets/limits, run the watchdog,
 *      publish the previous cycle's state + stats; release;
 *   3. per channel run an acceleration- and velocity-limited profile toward
 *      the target and write the pulse width into the RP1 DUTY register
 *      (only if it changed);
 *   4. account execution time and deadline misses.
 *
 * The hot path does no allocation, no I/O and no message passing (the
 * rpi_gpio fallback backend is the documented exception).
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#include <errno.h>
#include <math.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/neutrino.h>
#include <sys/siginfo.h>
#include "control.h"

#define PULSE_RELEASE (_PULSE_CODE_MINAVAIL + 1)
#define PULSE_QUIT    (_PULSE_CODE_MINAVAIL + 2)
#define TICK_LEAD_NS  20000ull

struct ctl g_ctl;

uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

double clamp_us(const struct servo_limits *l, double us)
{
    if (us < l->min_us)
        return l->min_us;
    if (us > l->max_us)
        return l->max_us;
    return us;
}

double cdeg_to_us(const struct servo_limits *l, int32_t cdeg)
{
    double span = (double)l->deg_max_cdeg - l->deg_min_cdeg;
    if (span == 0)
        return l->safe_us;
    double f = ((double)cdeg - l->deg_min_cdeg) / span;
    return clamp_us(l, l->min_us + f * ((double)l->max_us - l->min_us));
}

/* Time-optimal approach under |v| <= vmax, |a| <= amax: aim for the speed
 * from which we can still brake exactly onto the target, change velocity by at
 * most amax*dt per cycle. Re-targeting mid-move just works (it brakes and
 * reverses smoothly), which is what makes the safe-pose glide graceful. */
struct lstate { double pos, vel; uint32_t duty; int hw_on; };

static void profile_step(struct lstate *c, const struct servo_limits *lim, double target,
                         double dt)
{
    double vmax = lim->vmax_us_s, amax = lim->amax_us_s2;
    double d = target - c->pos;
    double dv = amax * dt;
    if (fabs(d) < 0.02 && fabs(c->vel) <= dv) {
        c->pos = target;
        c->vel = 0;
        return;
    }
    double vdes = sqrt(2.0 * amax * fabs(d));
    /* discrete-time correction so we don't overshoot by one step */
    vdes = fmax(0.0, vdes - 0.5 * dv);
    if (vdes > vmax)
        vdes = vmax;
    if (d < 0)
        vdes = -vdes;
    double a = vdes - c->vel;
    if (a > dv)
        a = dv;
    else if (a < -dv)
        a = -dv;
    c->vel += a;
    double step = c->vel * dt;
    if ((d > 0 && step > d) || (d < 0 && step < d)) { /* arrive, don't pass */
        c->pos = target;
        c->vel = 0;
    } else {
        c->pos += step;
    }
}

static int bucket_of(uint64_t lat_ns)
{
    uint64_t us = lat_ns / 1000;
    int b = 0;
    while (b < SERVO_HIST_BUCKETS - 1 && us >= (1ull << b))
        b++;
    return b;
}

struct rt_timer {
    int chid, coid;
    timer_t id;
    unsigned flags;
    uint64_t next;
};

static int arm(struct rt_timer *t, uint64_t when)
{
    struct itimerspec its;
    memset(&its, 0, sizeof its);
    its.it_value.tv_sec = (time_t)(when / 1000000000ull);
    its.it_value.tv_nsec = (long)(when % 1000000000ull);
    return timer_settime(t->id, (int)t->flags, &its, NULL);
}

static int wait_pulse(struct rt_timer *t)
{
    struct _pulse p;
    for (;;) {
        if (MsgReceivePulse(t->chid, &p, sizeof p, NULL) == -1) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        if (p.code == PULSE_RELEASE)
            return 0;
        if (p.code == PULSE_QUIT)
            return 1;
    }
}

static int timer_setup(struct ctl *c, struct rt_timer *t)
{
    t->chid = ChannelCreate(_NTO_CHF_PRIVATE);
    if (t->chid == -1)
        return -1;
    t->coid = ConnectAttach(0, 0, t->chid, _NTO_SIDE_CHANNEL, 0);
    if (t->coid == -1)
        return -1;
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, t->coid, c->prio, PULSE_RELEASE, 0);
    if (timer_create(CLOCK_MONOTONIC, &ev, &t->id) == -1)
        return -1;
    t->flags = TIMER_ABSTIME | TIMER_PRECISE;
    if (arm(t, now_ns() + c->period_ns) == -1) {
        fprintf(stderr, "pwm-rp1d: TIMER_PRECISE refused (%s), using tick timer\n",
                strerror(errno));
        t->flags = TIMER_ABSTIME;
        if (arm(t, now_ns() + c->period_ns) == -1)
            return -1;
    }
    if (wait_pulse(t) != 0)
        return -1;
    /* Releases at a fixed phase just before a system tick: on targets where
     * expiries are still served on the tick, this turns an arbitrary
     * 0..1 ms phase error into a constant, tiny one. */
    uint64_t base = now_ns();
    t->next = c->tick_align ? base + 2 * c->period_ns - TICK_LEAD_NS : base + c->period_ns;
    return arm(t, t->next);
}

static int g_quit_coid = -1;

static void *loop(void *arg)
{
    struct ctl *c = arg;
    struct rt_timer t;
    memset(&t, 0, sizeof t);

    if (c->cpu >= 0) {
        unsigned mask = 1u << c->cpu;
        if (ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask) == -1)
            fprintf(stderr, "pwm-rp1d: runmask cpu%d: %s\n", c->cpu, strerror(errno));
    }
    if (timer_setup(c, &t) == -1) {
        fprintf(stderr, "pwm-rp1d: control timer: %s\n", strerror(errno));
        c->run = 0;
        return NULL;
    }
    g_quit_coid = t.coid;
    fprintf(stderr, "pwm-rp1d: control loop up: %.0f Hz, SCHED_FIFO %d, deadline %llu us%s%s\n",
            1e9 / c->period_ns, c->prio, (unsigned long long)(c->deadline_ns / 1000),
            (t.flags & TIMER_PRECISE) ? ", TIMER_PRECISE" : "",
            c->tick_align ? ", tick-aligned" : "");

    struct servo_stats st;
    memset(&st, 0, sizeof st);
    st.lat_min_ns = UINT64_MAX;
    const double dt = c->period_ns / 1e9;
    const double counts_per_us = c->bc.clk_hz / 1e6;
    struct lstate ls[SERVO_MAX_CH];
    memset(ls, 0, sizeof ls);
    for (unsigned i = 0; i < SERVO_MAX_CH; i++)
        ls[i].pos = c->ch[i].lim.safe_us;

    while (c->run) {
        int r = wait_pulse(&t);
        if (r != 0)
            break;
        uint64_t wake = now_ns();
        uint64_t release = t.next;
        /* Lost whole periods? run once for the latest due release and count
         * the rest as skipped - lateness is never hidden. */
        while (t.next + c->period_ns <= wake) {
            t.next += c->period_ns;
            st.skipped++;
        }
        release = t.next;
        t.next += c->period_ns;
        arm(&t, t.next);
        uint64_t lat = wake - release;

        /* ---- exchange with the resmgr side (one short PI-mutex section) */
        pthread_mutex_lock(&c->mx);
        if (c->reset_stats) {
            memset(&st, 0, sizeof st);
            st.lat_min_ns = UINT64_MAX;
            c->reset_stats = 0;
        }
        for (unsigned i = 0; i < SERVO_MAX_CH; i++) {
            struct chan *ch = &c->ch[i];
            if (!c->present[i])
                continue;
            if (ch->owner && !ch->tripped && c->watchdog_ms && wake > ch->last_cmd_ns &&
                wake - ch->last_cmd_ns > (uint64_t)c->watchdog_ms * 1000000ull) {
                ch->tripped = 1;
                ch->target_us = ch->lim.safe_us;
                ch->safe_trips++;
                c->wd_trips++;
            }
            ch->pub_pos = ls[i].pos;
            ch->pub_vel = ls[i].vel;
            ch->pub_duty = ls[i].duty;
        }
        st.uptime_ns = wake - c->t_start;
        c->st = st;
        struct chan cmd[SERVO_MAX_CH];
        memcpy(cmd, c->ch, sizeof cmd);
        for (unsigned i = 0; i < SERVO_MAX_CH; i++)
            c->ch[i].jump = 0;
        pthread_mutex_unlock(&c->mx);

        /* ---- trajectory + hardware (loop-private state only) */
        for (unsigned i = 0; i < SERVO_MAX_CH; i++) {
            if (!c->present[i])
                continue;
            struct lstate *l = &ls[i];
            if (!cmd[i].enabled) {
                if (l->hw_on) {
                    c->be->set_duty(c->be, i, 0);
                    c->be->enable(c->be, i, 0);
                    l->hw_on = 0;
                }
                l->vel = 0;
                continue;
            }
            if (cmd[i].jump || !l->hw_on) {
                /* first pulse after enable: a hobby servo jumps there anyway,
                 * so start the profile from where we tell it to be */
                if (cmd[i].jump)
                    l->pos = cmd[i].target_us;
                l->vel = 0;
            } else {
                profile_step(l, &cmd[i].lim, cmd[i].target_us, dt);
            }
            uint32_t duty = (uint32_t)lround(l->pos * counts_per_us);
            if (duty != l->duty || !l->hw_on) {
                l->duty = duty;
                c->be->set_duty(c->be, i, duty);
                st.reg_writes++;
            }
            if (!l->hw_on) {
                c->be->enable(c->be, i, 1);
                l->hw_on = 1;
            }
        }
        c->be->commit(c->be);

        /* ---- accounting */
        uint64_t done = now_ns();
        uint64_t exec = done - wake;
        st.cycles++;
        st.lat_sum_ns += lat;
        if (lat < st.lat_min_ns)
            st.lat_min_ns = lat;
        if (lat > st.lat_max_ns)
            st.lat_max_ns = lat;
        if (exec > st.exec_max_ns)
            st.exec_max_ns = exec;
        st.hist[bucket_of(lat)]++;
        if (lat + exec > c->deadline_ns)
            st.missed++;
        st.period_ns = c->period_ns;
        st.deadline_ns = c->deadline_ns;
        st.backend = c->be->id;
        st.loop_prio = (uint32_t)c->prio;
    }
    timer_delete(t.id);
    return NULL;
}

int ctl_start(struct ctl *c)
{
    pthread_attr_t a;
    struct sched_param sp = { .sched_priority = c->prio };
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, SCHED_FIFO);
    pthread_attr_setschedparam(&a, &sp);
    c->run = 1;
    c->t_start = now_ns();
    int e = pthread_create(&c->tid, &a, loop, c);
    pthread_attr_destroy(&a);
    if (e) {
        errno = e;
        return -1;
    }
    pthread_setname_np(c->tid, "servo-1khz");
    return 0;
}

void ctl_stop(struct ctl *c)
{
    c->run = 0;
    if (g_quit_coid != -1)
        MsgSendPulse(g_quit_coid, c->prio, PULSE_QUIT, 0);
    pthread_join(c->tid, NULL);
}
