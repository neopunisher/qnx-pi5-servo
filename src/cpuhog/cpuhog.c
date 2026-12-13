/*
 * cpuhog - load generator for the jitter demo: N threads that spin (and
 * optionally thrash memory) at a chosen priority, below pwm-rp1d's loop.
 *
 *   cpuhog [-n THREADS] [-P PRIO] [-t SECONDS] [-m MB]
 *
 * Default: one thread per CPU, SCHED_RR priority 30 (the servo loop runs at
 * SCHED_FIFO 60), 60 s, 16 MB of memory traffic per thread.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/syspage.h>

static double g_end;
static size_t g_mb = 16;

static double mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void *spin(void *arg)
{
    (void)arg;
    size_t len = g_mb << 20;
    volatile unsigned char *buf = len ? malloc(len) : NULL;
    unsigned long x = 1, i = 0;
    while (mono() < g_end) {
        for (int k = 0; k < 100000; k++)
            x = x * 6364136223846793005ul + 1442695040888963407ul;
        if (buf)
            for (size_t o = 0; o < len; o += 64)
                buf[o] += (unsigned char)(x >> (o & 31));
        i++;
    }
    return (void *)i;
}

int main(int argc, char **argv)
{
    int n = _syspage_ptr->num_cpu, prio = 30, opt;
    double secs = 60;
    while ((opt = getopt(argc, argv, "n:P:t:m:")) != -1) {
        switch (opt) {
        case 'n': n = atoi(optarg); break;
        case 'P': prio = atoi(optarg); break;
        case 't': secs = atof(optarg); break;
        case 'm': g_mb = (size_t)atoi(optarg); break;
        default:
            fprintf(stderr, "usage: cpuhog [-n THREADS] [-P PRIO] [-t SECONDS] [-m MB]\n");
            return 1;
        }
    }
    g_end = mono() + secs;
    printf("cpuhog: %d threads, SCHED_RR %d, %.0f s, %zu MB each\n", n, prio, secs, g_mb);
    fflush(stdout);
    pthread_t *t = calloc((size_t)n, sizeof *t);
    for (int i = 0; i < n; i++) {
        pthread_attr_t a;
        struct sched_param sp = { .sched_priority = prio };
        pthread_attr_init(&a);
        pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&a, SCHED_RR);
        pthread_attr_setschedparam(&a, &sp);
        if (pthread_create(&t[i], &a, spin, NULL))
            pthread_create(&t[i], NULL, spin, NULL);
    }
    for (int i = 0; i < n; i++)
        pthread_join(t[i], NULL);
    printf("cpuhog: done\n");
    return 0;
}
