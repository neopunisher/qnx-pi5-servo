/*
 * servoctl - command-line client for pwm-rp1d (devctl interface).
 *
 *   servoctl set CH US|DEGd [--jump]   e.g. servoctl set 0 1500, set 1 90d
 *   servoctl off CH
 *   servoctl get [CH]                  live state of one/all channels
 *   servoctl stats [-r]                loop statistics (-r resets them)
 *   servoctl limits CH MIN MAX SAFE [VMAX AMAX]
 *   servoctl watchdog MS
 *   servoctl safe                      e-stop: every channel to its safe pose
 *   servoctl sweep CH [LO HI SECONDS]  hold the channel and sweep it (Ctrl-C /
 *                                      kill -9 me to see the lease drop)
 *   servoctl watch [HZ]                print positions continuously
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <devctl.h>
#include "servo_devctl.h"

static const char *g_dev = "/dev/servo/ctl";

static int dev(void)
{
    int fd = open(g_dev, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "servoctl: open %s: %s (is pwm-rp1d running?)\n", g_dev, strerror(errno));
        exit(1);
    }
    return fd;
}

static void dc(int fd, int cmd, void *data, size_t n, const char *what)
{
    int e = devctl(fd, cmd, data, n, NULL);
    if (e != EOK) {
        fprintf(stderr, "servoctl: %s: %s\n", what, strerror(e));
        exit(1);
    }
}

static int parse_val(const char *s, uint32_t *flags, int32_t *v)
{
    char *e;
    double d = strtod(s, &e);
    if (e == s)
        return -1;
    if (*e == 'd' || *e == 'D') {
        *flags |= SERVO_F_DEGREES;
        *v = (int32_t)lround(d * 100);
    } else {
        *v = (int32_t)lround(d);
    }
    return 0;
}

static void print_state(const struct servo_state *s)
{
    printf("ch%u %-3s %-5s target %7.1f us  pos %7.1f us  vel %8.1f us/s  duty %7u  trips %u",
           s->channel, s->enabled ? "on" : "off", s->owned ? "held" : "free", s->target_us,
           s->pos_us, s->vel_us_s, s->duty_counts, s->safe_trips);
    if (s->owned)
        printf("  (pid %d)", s->owner_pid);
    putchar('\n');
}

static double mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

int main(int argc, char **argv)
{
    if (getenv("SERVO_DEV"))
        g_dev = getenv("SERVO_DEV");
    if (argc < 2) {
        fprintf(stderr, "usage: servoctl set|off|get|stats|limits|watchdog|safe|sweep|watch ...\n");
        return 1;
    }
    const char *cmd = argv[1];
    int fd = dev();

    if (!strcmp(cmd, "set") && argc >= 4) {
        struct servo_cmd c = { .channel = (uint32_t)atoi(argv[2]) };
        if (parse_val(argv[3], &c.flags, &c.value))
            return 1;
        if (argc > 4 && !strcmp(argv[4], "--jump"))
            c.flags |= SERVO_F_IMMEDIATE;
        dc(fd, DCMD_SERVO_SET, &c, sizeof c, "set");
    } else if (!strcmp(cmd, "off") && argc >= 3) {
        struct servo_cmd c = { .channel = (uint32_t)atoi(argv[2]), .flags = SERVO_F_OFF };
        dc(fd, DCMD_SERVO_SET, &c, sizeof c, "off");
    } else if (!strcmp(cmd, "get")) {
        for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
            if (argc >= 3 && (unsigned)atoi(argv[2]) != ch)
                continue;
            struct servo_state s = { .channel = ch };
            if (devctl(fd, DCMD_SERVO_GET, &s, sizeof s, NULL) == EOK)
                print_state(&s);
        }
    } else if (!strcmp(cmd, "stats")) {
        if (argc >= 3 && !strcmp(argv[2], "-r")) {
            dc(fd, DCMD_SERVO_RESET_STATS, NULL, 0, "reset");
            return 0;
        }
        struct servo_stats s;
        dc(fd, DCMD_SERVO_GET_STATS, &s, sizeof s, "stats");
        printf("cycles %llu  missed %llu  skipped %llu  lat min/avg/max %.1f/%.1f/%.1f us  "
               "exec max %.1f us  watchdog trips %llu  lease drops %llu\n",
               (unsigned long long)s.cycles, (unsigned long long)s.missed,
               (unsigned long long)s.skipped, s.lat_min_ns / 1e3,
               s.cycles ? s.lat_sum_ns / 1e3 / s.cycles : 0, s.lat_max_ns / 1e3,
               s.exec_max_ns / 1e3, (unsigned long long)s.watchdog_trips,
               (unsigned long long)s.client_deaths);
    } else if (!strcmp(cmd, "limits") && argc >= 6) {
        struct servo_limits l = { .channel = (uint32_t)atoi(argv[2]) };
        dc(fd, DCMD_SERVO_GET_LIMITS, &l, sizeof l, "get limits");
        l.min_us = (uint32_t)atoi(argv[3]);
        l.max_us = (uint32_t)atoi(argv[4]);
        l.safe_us = (uint32_t)atoi(argv[5]);
        if (argc >= 8) {
            l.vmax_us_s = (uint32_t)atoi(argv[6]);
            l.amax_us_s2 = (uint32_t)atoi(argv[7]);
        }
        dc(fd, DCMD_SERVO_SET_LIMITS, &l, sizeof l, "set limits");
    } else if (!strcmp(cmd, "watchdog") && argc >= 3) {
        struct servo_watchdog w = { .timeout_ms = (uint32_t)atoi(argv[2]) };
        dc(fd, DCMD_SERVO_SET_WATCHDOG, &w, sizeof w, "watchdog");
    } else if (!strcmp(cmd, "safe")) {
        dc(fd, DCMD_SERVO_SAFE, NULL, 0, "safe");
    } else if (!strcmp(cmd, "sweep") && argc >= 3) {
        unsigned ch = (unsigned)atoi(argv[2]);
        double lo = argc > 3 ? atof(argv[3]) : 1000, hi = argc > 4 ? atof(argv[4]) : 2000;
        double per = argc > 5 ? atof(argv[5]) : 3.0;
        printf("servoctl: pid %d holds ch%u, sweeping %.0f..%.0f us every %.1f s "
               "(kill me: the servo glides to its safe pose)\n", getpid(), ch, lo, hi, per);
        fflush(stdout);
        double t0 = mono();
        for (;;) {
            double ph = fmod(mono() - t0, per) / per;
            double us = lo + (hi - lo) * 0.5 * (1 - cos(2 * M_PI * ph));
            struct servo_cmd c = { .channel = ch, .flags = SERVO_F_HOLD,
                                   .value = (int32_t)lround(us) };
            dc(fd, DCMD_SERVO_SET, &c, sizeof c, "sweep");
            usleep(20000);
        }
    } else if (!strcmp(cmd, "watch")) {
        double hz = argc > 2 ? atof(argv[2]) : 10;
        for (;;) {
            for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
                struct servo_state s = { .channel = ch };
                if (devctl(fd, DCMD_SERVO_GET, &s, sizeof s, NULL) == EOK)
                    printf("ch%u %6.0f%c ", ch, s.pos_us, s.owned ? '*' : ' ');
            }
            struct servo_stats st;
            if (devctl(fd, DCMD_SERVO_GET_STATS, &st, sizeof st, NULL) == EOK)
                printf("| miss %llu max %.0f us", (unsigned long long)st.missed,
                       st.lat_max_ns / 1e3);
            putchar('\n');
            fflush(stdout);
            usleep((useconds_t)(1e6 / hz));
        }
    } else {
        fprintf(stderr, "servoctl: bad command\n");
        return 1;
    }
    return 0;
}
