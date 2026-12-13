/*
 * rpigpio.c - fallback backend through QNX's own rpi_gpio resource manager
 * (/dev/gpio/msg on the QNX Raspberry Pi Quick Start image).
 *
 * Used when pwm-rp1d is not allowed to map RP1 directly (no MEM_PHYS ability)
 * or when you want to share the PWM block with other rpi_gpio clients. The
 * message layouts below match <sys/rpi_gpio.h> from
 * gitlab.com/qnx/projects/rpi-gpio, declared here so the build does not
 * depend on that header being installed.
 *
 * Cost of this path, and why rp1 is the default:
 *  - duty is a fraction of `range`, and rpi_gpio caps range at 4095, so a
 *    20 ms servo frame has 20000/4000 = 5 us steps (rp1: 20 ns);
 *  - every changed pulse is a synchronous MsgSend() to another process.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/iomgr.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include "backend.h"

#define RPI_GPIO_IOMGR      (_IOMGR_PRIVATE_BASE + 35)
#define RPI_GPIO_PWM_SETUP  5
#define RPI_GPIO_PWM_DUTY   6
#define RPI_PWM_MODE_MS     1 /* mark/space; mode 0 is pulse-density on RP1! */

typedef struct { struct _io_msg hdr; unsigned gpio; unsigned value; } rpi_gpio_msg_t;
typedef struct {
    struct _io_msg hdr;
    unsigned gpio, frequency, range, mode;
} rpi_gpio_pwm_t;

#define RG_RANGE 4000u

struct rg {
    int fd;
    uint32_t period;
    int gpio[SERVO_MAX_CH];
    uint32_t last[SERVO_MAX_CH];
    int on[SERVO_MAX_CH];
};

static int send_duty(struct rg *g, unsigned ch, uint32_t counts)
{
    rpi_gpio_msg_t m;
    memset(&m, 0, sizeof m);
    m.hdr.type = _IO_MSG;
    m.hdr.mgrid = RPI_GPIO_IOMGR;
    m.hdr.subtype = RPI_GPIO_PWM_DUTY;
    m.gpio = (unsigned)g->gpio[ch];
    m.value = (unsigned)(((uint64_t)counts * RG_RANGE + g->period / 2) / g->period);
    return MsgSend(g->fd, &m, sizeof m, NULL, 0);
}

static int rg_init(struct backend *b, const struct be_cfg *cfg)
{
    struct rg *g = calloc(1, sizeof *g);
    if (!g)
        return -1;
    b->priv = g;
    g->period = cfg->period_counts;
    g->fd = open("/dev/gpio/msg", O_RDWR);
    if (g->fd == -1) {
        fprintf(stderr, "pwm-rp1d: rpi_gpio: open /dev/gpio/msg: %s (is rpi_gpio running?)\n",
                strerror(errno));
        return -1;
    }
    unsigned freq = (unsigned)(cfg->clk_hz / cfg->period_counts);
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
        g->gpio[ch] = cfg->gpio[ch];
        if (g->gpio[ch] < 0)
            continue;
        rpi_gpio_pwm_t s;
        memset(&s, 0, sizeof s);
        s.hdr.type = _IO_MSG;
        s.hdr.mgrid = RPI_GPIO_IOMGR;
        s.hdr.subtype = RPI_GPIO_PWM_SETUP;
        s.gpio = (unsigned)g->gpio[ch];
        s.frequency = freq;
        s.range = RG_RANGE;
        s.mode = RPI_PWM_MODE_MS;
        if (MsgSend(g->fd, &s, sizeof s, NULL, 0) == -1) {
            fprintf(stderr, "pwm-rp1d: rpi_gpio: PWM_SETUP GPIO%d: %s\n", g->gpio[ch],
                    strerror(errno));
            return -1;
        }
        send_duty(g, ch, 0);
        if (cfg->verbose)
            fprintf(stderr, "pwm-rp1d: rpi_gpio: ch%u -> GPIO%d, %u Hz, range %u (%.1f us/step)\n",
                    ch, g->gpio[ch], freq, RG_RANGE, 1e6 / freq / RG_RANGE);
    }
    return 0;
}

static void rg_set_duty(struct backend *b, unsigned ch, uint32_t counts)
{
    struct rg *g = b->priv;
    if (g->gpio[ch] < 0 || !g->on[ch] || g->last[ch] == counts)
        return;
    g->last[ch] = counts;
    send_duty(g, ch, counts);
}

static void rg_enable(struct backend *b, unsigned ch, int on)
{
    struct rg *g = b->priv;
    if (g->gpio[ch] < 0 || g->on[ch] == on)
        return;
    g->on[ch] = on;
    g->last[ch] = 0;
    if (!on)
        send_duty(g, ch, 0);
}

static void rg_commit(struct backend *b) { (void)b; }

static void rg_fini(struct backend *b)
{
    struct rg *g = b->priv;
    if (!g || g->fd < 0)
        return;
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++)
        if (g->gpio[ch] >= 0)
            send_duty(g, ch, 0);
    close(g->fd);
}

struct backend be_rpigpio = {
    .name = "rpi_gpio", .id = SERVO_BACKEND_RPIGPIO,
    .init = rg_init, .set_duty = rg_set_duty, .enable = rg_enable,
    .commit = rg_commit, .fini = rg_fini,
};
