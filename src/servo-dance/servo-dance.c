/*
 * servo-dance - multi-servo choreography client for pwm-rp1d.
 *
 * Holds every channel (dead-man lease) and streams setpoints with
 * DCMD_SERVO_SET_MULTI, so all servos change in the same 1 kHz control cycle.
 *
 *   servo-dance [-p wave|sync|steps|mirror] [-t SECONDS] [-r HZ] [-a DEG]
 *
 *   wave    travelling sine wave across the channels (phase offset per servo)
 *   sync    all servos together, slow sine
 *   steps   coarse step targets every 1.2 s: the *driver's* velocity/accel
 *           profile turns them into smooth moves (watch `servoctl watch`)
 *   mirror  pairs move in opposition
 *
 * Kill it at any moment (Ctrl-C, kill -9, power-cycle the client...): pwm-rp1d
 * sees its connection close and glides every servo to the safe pose.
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

static double mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

int main(int argc, char **argv)
{
    const char *pat = "wave";
    double secs = 0, rate = 50, amp = 60, center = 90;
    int opt;
    while ((opt = getopt(argc, argv, "p:t:r:a:c:")) != -1) {
        switch (opt) {
        case 'p': pat = optarg; break;
        case 't': secs = atof(optarg); break;
        case 'r': rate = atof(optarg); break;
        case 'a': amp = atof(optarg); break;
        case 'c': center = atof(optarg); break;
        default:
            fprintf(stderr, "usage: servo-dance [-p wave|sync|steps|mirror] [-t S] [-r HZ] "
                            "[-a DEG] [-c DEG]\n");
            return 1;
        }
    }
    const char *devp = getenv("SERVO_DEV") ? getenv("SERVO_DEV") : "/dev/servo/ctl";
    int fd = open(devp, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "servo-dance: open %s: %s\n", devp, strerror(errno));
        return 1;
    }
    unsigned mask = 0;
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
        struct servo_state s = { .channel = ch };
        if (devctl(fd, DCMD_SERVO_GET, &s, sizeof s, NULL) == EOK)
            mask |= 1u << ch;
    }
    printf("servo-dance: pid %d, pattern %s, channels 0x%x, %.0f Hz setpoints\n", getpid(), pat,
           mask, rate);
    fflush(stdout);

    double t0 = mono();
    unsigned long n = 0;
    for (;;) {
        double t = mono() - t0;
        if (secs > 0 && t >= secs)
            break;
        struct servo_multi m = { .mask = mask, .flags = SERVO_F_DEGREES | SERVO_F_HOLD };
        for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
            double deg = center;
            if (!strcmp(pat, "wave"))
                deg = center + amp * sin(2 * M_PI * (t / 2.5 - ch * 0.2));
            else if (!strcmp(pat, "sync"))
                deg = center + amp * sin(2 * M_PI * t / 3.0);
            else if (!strcmp(pat, "mirror"))
                deg = center + ((ch & 1) ? -amp : amp) * sin(2 * M_PI * t / 2.0);
            else if (!strcmp(pat, "steps")) {
                static const double seq[] = { 0, 1, -1, 0.5, -0.5, 1, 0 };
                int k = (int)(t / 1.2 + ch) % 7;
                deg = center + amp * seq[k];
            }
            m.value[ch] = (int32_t)lround(deg * 100);
        }
        int e = devctl(fd, DCMD_SERVO_SET_MULTI, &m, sizeof m, NULL);
        if (e != EOK) {
            fprintf(stderr, "servo-dance: SET_MULTI: %s\n", strerror(e));
            return 1;
        }
        n++;
        usleep((useconds_t)(1e6 / rate));
    }
    /* graceful finish: centre, then release so the servos stay put */
    struct servo_multi m = { .mask = mask, .flags = SERVO_F_DEGREES | SERVO_F_RELEASE };
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++)
        m.value[ch] = (int32_t)lround(center * 100);
    devctl(fd, DCMD_SERVO_SET_MULTI, &m, sizeof m, NULL);
    printf("servo-dance: done, %lu setpoint frames\n", n);
    return 0;
}
