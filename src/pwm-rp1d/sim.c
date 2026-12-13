/*
 * sim.c - hardware-free backend. Models RP1 PWM0 semantics closely enough to
 * test the daemon in a QNX 8.0 QEMU guest: a DUTY write is only "seen" by the
 * servo at the next frame boundary (period_counts at clk_hz), exactly like the
 * real double-buffered register.
 *
 * With -L FILE every pulse width that reaches the (virtual) pin is appended to
 * FILE as CSV "t_ns,ch,duty_counts,pulse_us". The 1 kHz loop only pushes into
 * a lock-free single-producer ring; a low-priority thread does the file I/O,
 * so logging never adds latency to the control loop.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "backend.h"

#define RING 8192u

struct ev { uint64_t t; uint32_t ch, duty; };

struct sim {
    uint32_t period, clk;
    uint64_t frame_ns;
    uint32_t shadow[SERVO_MAX_CH], live[SERVO_MAX_CH];
    int      on[SERVO_MAX_CH];
    uint64_t next_frame;
    uint64_t frames, writes;
    struct ev ring[RING];
    atomic_uint head, tail;
    uint64_t dropped;
    FILE *log;
    pthread_t flusher;
    atomic_int stop;
};

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void push(struct sim *s, uint64_t t, unsigned ch, uint32_t duty)
{
    unsigned h = atomic_load_explicit(&s->head, memory_order_relaxed);
    unsigned t0 = atomic_load_explicit(&s->tail, memory_order_acquire);
    if (h - t0 >= RING) {
        s->dropped++;
        return;
    }
    s->ring[h % RING] = (struct ev){ t, ch, duty };
    atomic_store_explicit(&s->head, h + 1, memory_order_release);
}

static void *flush_thread(void *arg)
{
    struct sim *s = arg;
    struct sched_param sp = { .sched_priority = 5 };
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    while (!atomic_load(&s->stop)) {
        unsigned h = atomic_load_explicit(&s->head, memory_order_acquire);
        unsigned t = atomic_load_explicit(&s->tail, memory_order_relaxed);
        for (; t != h; t++) {
            struct ev *e = &s->ring[t % RING];
            fprintf(s->log, "%llu,%u,%u,%.3f\n", (unsigned long long)e->t, e->ch, e->duty,
                    e->duty * 1e6 / s->clk);
        }
        atomic_store_explicit(&s->tail, t, memory_order_release);
        fflush(s->log);
        usleep(100000);
    }
    return NULL;
}

static int sim_init(struct backend *b, const struct be_cfg *cfg)
{
    struct sim *s = calloc(1, sizeof *s);
    if (!s)
        return -1;
    b->priv = s;
    s->period = cfg->period_counts;
    s->clk = cfg->clk_hz;
    s->frame_ns = (uint64_t)cfg->period_counts * 1000000000ull / cfg->clk_hz;
    s->next_frame = now_ns() + s->frame_ns;
    if (cfg->sim_log) {
        s->log = fopen(cfg->sim_log, "w");
        if (!s->log) {
            perror("pwm-rp1d: sim: log");
            return -1;
        }
        fprintf(s->log, "t_ns,ch,duty_counts,pulse_us\n");
        pthread_create(&s->flusher, NULL, flush_thread, s);
    }
    if (cfg->verbose)
        fprintf(stderr, "pwm-rp1d: sim: frame %.3f ms, %u counts @ %u Hz%s%s\n",
                s->frame_ns / 1e6, s->period, s->clk, cfg->sim_log ? ", log " : "",
                cfg->sim_log ? cfg->sim_log : "");
    return 0;
}

static void sim_set_duty(struct backend *b, unsigned ch, uint32_t counts)
{
    struct sim *s = b->priv;
    if (s->shadow[ch] != counts) {
        s->shadow[ch] = counts;
        s->writes++;
    }
}

static void sim_enable(struct backend *b, unsigned ch, int on)
{
    struct sim *s = b->priv;
    s->on[ch] = on;
}

/* Frame boundaries that passed since the last cycle latch the shadow value,
 * like RP1's double buffer. */
static void sim_commit(struct backend *b)
{
    struct sim *s = b->priv;
    uint64_t t = now_ns();
    if (t < s->next_frame)
        return;
    while (s->next_frame <= t) {
        s->next_frame += s->frame_ns;
        s->frames++;
    }
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
        uint32_t v = s->on[ch] ? s->shadow[ch] : 0;
        if (v != s->live[ch]) {
            s->live[ch] = v;
            if (s->log)
                push(s, t, ch, v);
        }
    }
}

static void sim_fini(struct backend *b)
{
    struct sim *s = b->priv;
    if (!s || !s->log)
        return;
    atomic_store(&s->stop, 1);
    pthread_join(s->flusher, NULL);
    fclose(s->log);
}

static int sim_dump(struct backend *b, char *buf, int len)
{
    struct sim *s = b->priv;
    int n = snprintf(buf, len, "sim PWM: frame %.3f ms, %llu frames, %llu duty writes, "
                     "%llu log drops\n", s->frame_ns / 1e6, (unsigned long long)s->frames,
                     (unsigned long long)s->writes, (unsigned long long)s->dropped);
    for (unsigned ch = 0; ch < SERVO_MAX_CH && n < len; ch++)
        n += snprintf(buf + n, len - n, "ch%u %s DUTY=%u live=%u (%.3f us on pin)\n", ch,
                      s->on[ch] ? "on " : "off", s->shadow[ch], s->live[ch],
                      s->live[ch] * 1e6 / s->clk);
    return n < len ? n : len - 1;
}

struct backend be_sim = {
    .name = "sim", .id = SERVO_BACKEND_SIM,
    .init = sim_init, .set_duty = sim_set_duty, .enable = sim_enable,
    .commit = sim_commit, .fini = sim_fini, .dump = sim_dump,
};
