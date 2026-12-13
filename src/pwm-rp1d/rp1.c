/*
 * rp1.c - direct-register backend for the Raspberry Pi 5 RP1 PWM0 block.
 *
 * QNX specifics: mmap_device_memory(PROT_NOCACHE) of three RP1 windows that
 * the BCM2712 sees through PCIe BAR1 at 0x1f_xxxx_xxxx. Needs the
 * PROCMGR_AID_MEM_PHYS ability, which main.c keeps only until init is done.
 *
 * Per control cycle the hot path is one 32-bit store per channel whose pulse
 * width changed. RP1 double-buffers DUTY, so the new width starts at the next
 * frame boundary and a pulse is never cut short.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include "backend.h"
#include "rp1_regs.h"

struct rp1 {
    volatile uint32_t *pwm, *clk;
    volatile uint8_t  *gpio;
    int      hwch[SERVO_MAX_CH];   /* PWM0 channel per servo channel, -1 none */
    int      gpio_n[SERVO_MAX_CH];
    uint32_t saved_ctrl[SERVO_MAX_CH], saved_pad[SERVO_MAX_CH];
    uint32_t duty_shadow[SERVO_MAX_CH];
    uint32_t en_mask;
    uint32_t period, clk_hz;
};

static inline uint32_t rd(volatile uint32_t *base, unsigned off) { return base[off / 4]; }
static inline void wr(volatile uint32_t *base, unsigned off, uint32_t v) { base[off / 4] = v; }
#define GPIO32(p, off) ((volatile uint32_t *)((p)->gpio + (off)))

static void *map(uint64_t paddr, size_t len, const char *what)
{
    void *p = mmap_device_memory(NULL, len, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, paddr);
    if (p == MAP_FAILED) {
        fprintf(stderr, "pwm-rp1d: rp1: mmap_device_memory(%s @ 0x%llx) failed: %s\n",
                what, (unsigned long long)paddr, strerror(errno));
        return NULL;
    }
    return p;
}

static const struct rp1_pwm_pin *pin_lookup(int gpio)
{
    for (size_t i = 0; i < sizeof rp1_pwm0_pins / sizeof rp1_pwm0_pins[0]; i++)
        if (rp1_pwm0_pins[i].gpio == gpio)
            return &rp1_pwm0_pins[i];
    return NULL;
}

/* Route clk_pwm0 from the 50 MHz crystal with divider 1 (what the Linux DT
 * asks for with assigned-clock-rates = <50000000>). Firmware leaves PWM0
 * disabled on the Pi 5, so under QNX nobody else has turned this on.
 * Read-modify-write: only AUXSRC and ENABLE are touched. */
static void clock_init(struct rp1 *r, int verbose)
{
    uint32_t c = rd(r->clk, CLK_PWM0_CTRL);
    uint32_t n = (c & ~CLK_CTRL_AUXSRC_MASK) | (CLK_PWM_AUXSRC_XOSC << CLK_CTRL_AUXSRC_SHIFT);
    wr(r->clk, CLK_PWM0_CTRL, n & ~CLK_CTRL_ENABLE); /* change source while gated */
    wr(r->clk, CLK_PWM0_DIV_INT, 1);
    wr(r->clk, CLK_PWM0_DIV_FRAC, 0);
    wr(r->clk, CLK_PWM0_CTRL, n | CLK_CTRL_ENABLE);
    if (verbose)
        fprintf(stderr, "pwm-rp1d: rp1: CLK_PWM0_CTRL 0x%08x -> 0x%08x, DIV_INT %u, SEL 0x%x\n",
                c, rd(r->clk, CLK_PWM0_CTRL), rd(r->clk, CLK_PWM0_DIV_INT),
                rd(r->clk, CLK_PWM0_SEL));
}

static void pin_mux(struct rp1 *r, unsigned ch, unsigned funcsel)
{
    int g = r->gpio_n[ch];
    volatile uint32_t *ctrl = GPIO32(r, IO_BANK0_OFF + IO_GPIO_CTRL(g));
    volatile uint32_t *pad  = GPIO32(r, PADS_BANK0_OFF + PADS_GPIO(g));
    /* Output enabled, input buffer on (so STATUS shows the live level),
     * no pulls, 4 mA drive. */
    *pad = (*pad & ~(PADS_OD | PADS_PUE | PADS_PDE)) | PADS_IE;
    *ctrl = (*ctrl & ~IO_CTRL_FUNCSEL_MASK) | (funcsel & IO_CTRL_FUNCSEL_MASK);
}

static int rp1_init(struct backend *b, const struct be_cfg *cfg)
{
    struct rp1 *r = calloc(1, sizeof *r);
    if (!r)
        return -1;
    b->priv = r;
    r->period = cfg->period_counts;
    r->clk_hz = cfg->clk_hz;

    uint32_t used = 0;
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
        r->hwch[ch] = -1;
        r->gpio_n[ch] = cfg->gpio[ch];
        if (cfg->gpio[ch] < 0)
            continue;
        const struct rp1_pwm_pin *p = pin_lookup(cfg->gpio[ch]);
        if (!p) {
            fprintf(stderr, "pwm-rp1d: rp1: GPIO%d has no PWM0 function (use 12,13,14,15,18,19)\n",
                    cfg->gpio[ch]);
            return -1;
        }
        if (used & (1u << p->chan)) {
            fprintf(stderr, "pwm-rp1d: rp1: GPIO%d shares PWM0 channel %d with another servo\n",
                    cfg->gpio[ch], p->chan);
            return -1;
        }
        used |= 1u << p->chan;
        r->hwch[ch] = p->chan;
    }

    if (!(r->pwm = map(RP1_PWM0_PADDR, RP1_PWM_SIZE, "PWM0")) ||
        !(r->gpio = map(RP1_GPIO_PADDR, RP1_GPIO_SIZE, "io_bank0+pads")) ||
        !(r->clk = map(RP1_CLOCKS_PADDR, RP1_CLOCKS_SIZE, "clocks_main")))
        return -1;

    /* Sanity probe: a PCIe read of an absent/unpowered device returns all
     * ones. GPIO0's CTRL register can never be 0xffffffff on a live RP1. */
    if (*GPIO32(r, IO_BANK0_OFF + IO_GPIO_CTRL(0)) == 0xffffffffu) {
        fprintf(stderr, "pwm-rp1d: rp1: RP1 reads back all-ones - not a Pi 5 / RP1 not up\n");
        return -1;
    }

    if (cfg->init_clock)
        clock_init(r, cfg->verbose);

    uint32_t g = rd(r->pwm, PWM_GLOBAL_CTRL);
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
        int h = r->hwch[ch];
        if (h < 0)
            continue;
        g &= ~PWM_GLB_CHAN_EN(h);
        wr(r->pwm, PWM_CHAN_CTRL(h), PWM_CTRL_FIFO_POP_MASK | PWM_CTRL_MODE_TE_MS);
        wr(r->pwm, PWM_CHAN_RANGE(h), cfg->period_counts);
        wr(r->pwm, PWM_CHAN_PHASE(h), 0);
        wr(r->pwm, PWM_CHAN_DUTY(h), 0);
    }
    wr(r->pwm, PWM_GLOBAL_CTRL, g | PWM_GLB_SET_UPDATE);

    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
        if (r->hwch[ch] < 0)
            continue;
        r->saved_ctrl[ch] = *GPIO32(r, IO_BANK0_OFF + IO_GPIO_CTRL(r->gpio_n[ch]));
        r->saved_pad[ch]  = *GPIO32(r, PADS_BANK0_OFF + PADS_GPIO(r->gpio_n[ch]));
        pin_mux(r, ch, pin_lookup(r->gpio_n[ch])->funcsel);
        if (cfg->verbose)
            fprintf(stderr, "pwm-rp1d: rp1: servo ch%u -> GPIO%d -> PWM0 chan %d "
                    "(funcsel %u), period %u counts\n", ch, r->gpio_n[ch], r->hwch[ch],
                    pin_lookup(r->gpio_n[ch])->funcsel, cfg->period_counts);
    }
    return 0;
}

static void rp1_set_duty(struct backend *b, unsigned ch, uint32_t counts)
{
    struct rp1 *r = b->priv;
    int h = r->hwch[ch];
    if (h < 0 || r->duty_shadow[ch] == counts)
        return;
    r->duty_shadow[ch] = counts;
    wr(r->pwm, PWM_CHAN_DUTY(h), counts);
}

static void rp1_enable(struct backend *b, unsigned ch, int on)
{
    struct rp1 *r = b->priv;
    int h = r->hwch[ch];
    if (h < 0)
        return;
    uint32_t bit = PWM_GLB_CHAN_EN(h);
    if (!!(r->en_mask & bit) == !!on)
        return;
    r->en_mask = on ? (r->en_mask | bit) : (r->en_mask & ~bit);
    uint32_t g = rd(r->pwm, PWM_GLOBAL_CTRL) & ~0xfu;
    wr(r->pwm, PWM_GLOBAL_CTRL, g | r->en_mask | PWM_GLB_SET_UPDATE);
}

static void rp1_commit(struct backend *b) { (void)b; /* DUTY self-latches at wrap */ }

static void rp1_fini(struct backend *b)
{
    struct rp1 *r = b->priv;
    if (!r || !r->pwm)
        return;
    for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++) {
        int h = r->hwch[ch];
        if (h < 0)
            continue;
        wr(r->pwm, PWM_CHAN_DUTY(h), 0);
        r->en_mask &= ~PWM_GLB_CHAN_EN(h);
    }
    uint32_t g = rd(r->pwm, PWM_GLOBAL_CTRL) & ~0xfu;
    wr(r->pwm, PWM_GLOBAL_CTRL, g | r->en_mask | PWM_GLB_SET_UPDATE);
    if (r->gpio)
        for (unsigned ch = 0; ch < SERVO_MAX_CH; ch++)
            if (r->hwch[ch] >= 0) {
                *GPIO32(r, IO_BANK0_OFF + IO_GPIO_CTRL(r->gpio_n[ch])) = r->saved_ctrl[ch];
                *GPIO32(r, PADS_BANK0_OFF + PADS_GPIO(r->gpio_n[ch])) = r->saved_pad[ch];
            }
}

static int rp1_dump(struct backend *b, char *buf, int len)
{
    struct rp1 *r = b->priv;
    int n = snprintf(buf, len, "PWM0 @0x%llx GLOBAL_CTRL=0x%08x\n",
                     (unsigned long long)RP1_PWM0_PADDR, rd(r->pwm, PWM_GLOBAL_CTRL));
    for (unsigned ch = 0; ch < SERVO_MAX_CH && n < len; ch++) {
        int h = r->hwch[ch];
        if (h < 0)
            continue;
        uint32_t st = *GPIO32(r, IO_BANK0_OFF + IO_GPIO_STATUS(r->gpio_n[ch]));
        n += snprintf(buf + n, len - n,
                      "ch%u GPIO%-2d pwm%d CTRL=0x%08x RANGE=%u DUTY=%u (%.3f us) "
                      "io_ctrl=0x%08x pad=0x%02x status=0x%08x\n",
                      ch, r->gpio_n[ch], h, rd(r->pwm, PWM_CHAN_CTRL(h)),
                      rd(r->pwm, PWM_CHAN_RANGE(h)), rd(r->pwm, PWM_CHAN_DUTY(h)),
                      rd(r->pwm, PWM_CHAN_DUTY(h)) * 1e6 / r->clk_hz,
                      *GPIO32(r, IO_BANK0_OFF + IO_GPIO_CTRL(r->gpio_n[ch])),
                      *GPIO32(r, PADS_BANK0_OFF + PADS_GPIO(r->gpio_n[ch])), st);
    }
    if (n < len)
        n += snprintf(buf + n, len - n, "CLK_PWM0_CTRL=0x%08x DIV_INT=%u DIV_FRAC=%u\n",
                      rd(r->clk, CLK_PWM0_CTRL), rd(r->clk, CLK_PWM0_DIV_INT),
                      rd(r->clk, CLK_PWM0_DIV_FRAC));
    return n < len ? n : len - 1;
}

struct backend be_rp1 = {
    .name = "rp1", .id = SERVO_BACKEND_RP1,
    .init = rp1_init, .set_duty = rp1_set_duty, .enable = rp1_enable,
    .commit = rp1_commit, .fini = rp1_fini, .dump = rp1_dump,
};
