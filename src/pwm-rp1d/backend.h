/*
 * backend.h - how pwm-rp1d reaches the PWM hardware.
 *
 *   rp1      direct register access to the Raspberry Pi 5 RP1 PWM0 block,
 *            io_bank0 pin mux and pads, via mmap_device_memory() (rp1.c)
 *   rpi_gpio fallback through QNX's rpi_gpio resource manager
 *            (/dev/gpio/msg, RPI_GPIO_PWM_SETUP/RPI_GPIO_PWM_DUTY) (rpigpio.c)
 *   sim      no hardware: models the RP1 counters/latch so the whole daemon
 *            runs in a QNX QEMU guest (sim.c)
 *
 * Every backend speaks in PWM clock counts (default 50 MHz -> 20 ns/count).
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#ifndef PWM_RP1D_BACKEND_H
#define PWM_RP1D_BACKEND_H

#include <stdint.h>
#include "servo_devctl.h"

struct be_cfg {
    uint32_t clk_hz;              /* PWM counter clock (RP1: 50 MHz from xosc) */
    uint32_t period_counts;       /* servo frame, e.g. 20 ms -> 1,000,000      */
    int      gpio[SERVO_MAX_CH];  /* header GPIO per channel, -1 = unused      */
    int      init_clock;          /* rp1: program CLK_PWM0 (xosc, div 1)       */
    int      verbose;
    const char *sim_log;          /* sim: CSV trace of every latched duty      */
};

struct backend {
    const char *name;
    uint32_t    id;               /* SERVO_BACKEND_* */
    /* Map registers, mux pins, set the frame period, leave outputs low. */
    int  (*init)(struct backend *, const struct be_cfg *);
    /* Called from the 1 kHz loop only. Must not block, allocate or print. */
    void (*set_duty)(struct backend *, unsigned ch, uint32_t counts);
    void (*enable)(struct backend *, unsigned ch, int on);
    /* Once per control cycle after all set_duty calls (latch/commit). */
    void (*commit)(struct backend *);
    /* Outputs off, pins back to a safe function. */
    void (*fini)(struct backend *);
    /* Optional: human readable hardware dump for `servoctl regs`. */
    int  (*dump)(struct backend *, char *buf, int len);
    void *priv;
};

extern struct backend be_rp1, be_rpigpio, be_sim;

#endif
