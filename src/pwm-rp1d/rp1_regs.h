/*
 * rp1_regs.h - Raspberry Pi 5 RP1 registers used by pwm-rp1d.
 *
 * The BCM2712 reaches RP1 over PCIe; firmware places RP1's peripheral BAR at
 * CPU physical 0x1f_0000_0000, so CPU address = 0x1f00000000 + (RP1 address -
 * 0x40000000). QNX's own Pi 5 rpi_gpio resource manager hard-codes the same
 * bases (RP1_GPIO_BASE 0x1f000d0000, RP1_PWM0_BASE 0x1f00098000,
 * RP1_CLOCK_MAIN_BASE 0x1f00018000).
 *
 * Sources: RP1 Peripherals datasheet (2023) sections 3.1.x and 3.4.5; Linux
 * drivers/pwm/pwm-rp1.c, drivers/pinctrl/pinctrl-rp1.c, drivers/clk/clk-rp1.c
 * and arch/arm64/boot/dts/broadcom/rp1.dtsi.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#ifndef RP1_REGS_H
#define RP1_REGS_H

#define RP1_BAR_CPU_PADDR      0x1f00000000ULL
#define RP1_PADDR(rp1_addr)    (RP1_BAR_CPU_PADDR + ((rp1_addr) - 0x40000000ULL))

/* ---- clocks_main (RP1 0x40018000) ------------------------------------ */
#define RP1_CLOCKS_PADDR       RP1_PADDR(0x40018000ULL)
#define RP1_CLOCKS_SIZE        0x1000
#define CLK_PWM0_CTRL          0x74
#define CLK_PWM0_DIV_INT       0x78
#define CLK_PWM0_DIV_FRAC      0x7c
#define CLK_PWM0_SEL           0x80
#define CLK_CTRL_ENABLE        (1u << 11)
#define CLK_CTRL_AUXSRC_SHIFT  5
#define CLK_CTRL_AUXSRC_MASK   (0x1fu << CLK_CTRL_AUXSRC_SHIFT)
#define CLK_PWM_AUXSRC_XOSC    2u /* parents: {-, pll_video_sec, xosc, gp0..} */
#define RP1_XOSC_HZ            50000000u

/* ---- PWM0 (RP1 0x40098000) -------------------------------------------- */
#define RP1_PWM0_PADDR         RP1_PADDR(0x40098000ULL)
#define RP1_PWM_SIZE           0x100
#define PWM_GLOBAL_CTRL        0x000
#define   PWM_GLB_CHAN_EN(ch)  (1u << (ch))
#define   PWM_GLB_SET_UPDATE   (1u << 31) /* self-clearing: latch ctrl/en/phase */
#define PWM_CHAN_CTRL(ch)      (0x014 + 0x10 * (ch))
#define   PWM_CTRL_MODE_MASK   0x7u
#define   PWM_CTRL_MODE_ZERO   0u
#define   PWM_CTRL_MODE_TE_MS  1u          /* trailing-edge mark/space        */
#define   PWM_CTRL_INVERT      (1u << 3)
#define   PWM_CTRL_FIFO_POP_MASK (1u << 8)
#define PWM_CHAN_RANGE(ch)     (0x018 + 0x10 * (ch)) /* period, in clocks      */
#define PWM_CHAN_PHASE(ch)     (0x01c + 0x10 * (ch))
#define PWM_CHAN_DUTY(ch)      (0x020 + 0x10 * (ch)) /* high time, in clocks   */
/* RANGE and DUTY are double-buffered in hardware: a write takes effect at
 * the next counter wrap, so a servo never sees a torn/short pulse. */

/* ---- GPIO bank 0 (io_bank0 0x400d0000, sys_rio0 +0x10000, pads +0x20000) */
#define RP1_GPIO_PADDR         RP1_PADDR(0x400d0000ULL)
#define RP1_GPIO_SIZE          0x2c000
#define IO_BANK0_OFF           0x00000
#define PADS_BANK0_OFF         0x20000
#define IO_GPIO_STATUS(n)      (0x000 + 8 * (n))
#define IO_GPIO_CTRL(n)        (0x004 + 8 * (n))
#define   IO_CTRL_FUNCSEL_MASK 0x1fu
#define   IO_FUNCSEL_NULL      0x1fu
#define   IO_FUNCSEL_SYS_RIO   0x05u
#define PADS_GPIO(n)           (0x004 + 4 * (n))
#define   PADS_OD              (1u << 7) /* output disable (reset 1)        */
#define   PADS_IE              (1u << 6)
#define   PADS_DRIVE_SHIFT     4
#define   PADS_PUE             (1u << 3)
#define   PADS_PDE             (1u << 2)

/* Header pins that carry PWM0 channels (datasheet table 4, pinctrl-rp1.c). */
struct rp1_pwm_pin { int gpio; int chan; unsigned funcsel; };
static const struct rp1_pwm_pin rp1_pwm0_pins[] = {
    { 12, 0, 0 }, { 13, 1, 0 }, { 14, 2, 0 }, { 15, 3, 0 },
    { 18, 2, 3 }, { 19, 3, 3 },
};

#endif
