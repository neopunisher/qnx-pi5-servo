/*
 * pwm-rp1d - QNX 8.0 resource manager for hobby servos on the Raspberry Pi 5
 * RP1 hardware PWM, with a 1 kHz deadline control loop and a dead-man lease.
 *
 *   /dev/servo/ctl     text commands + devctl (see servo_devctl.h)
 *   /dev/servo/0..3    per-channel text nodes
 *   /dev/servo/stats   loop timing statistics (text)
 *   /dev/servo/regs    raw hardware register dump (text)
 *
 * QNX pieces used here: resmgr_attach / dispatch / iofunc_* with a custom OCB
 * (one OCB per open = the unit of ownership), io_close_ocb as the client-death
 * hook (procnto closes a dead process's connections, which reaches us as
 * close_ocb), devctl() with __DIOT/__DIOF commands, ThreadCtl(_NTO_TCTL_IO),
 * mlockall, procmgr_ability() to drop MEM_PHYS/IO/PATHSPACE/... after init,
 * and a PTHREAD_PRIO_INHERIT mutex as the only link to the 1 kHz thread.
 *
 * MIT License, Copyright (c) 2026 Carter Cole
 */
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>

struct sv_ocb;
struct sv_node;
#define IOFUNC_OCB_T  struct sv_ocb
#define IOFUNC_ATTR_T struct sv_node
#include <sys/iofunc.h>
#include <sys/dispatch.h>

#include "control.h"
#include "servo_devctl.h"

enum { N_CTL, N_CHAN, N_STATS, N_REGS };

struct sv_node {
    iofunc_attr_t attr;
    int kind;
    int ch;
    char path[64];
};

struct sv_ocb {
    iofunc_ocb_t hdr;
    char *snap;         /* text snapshot served to read()        */
    int   snap_len;
    int   hold;         /* text "hold": setpoints claim channels */
    pid_t pid;
};

static struct sv_node g_nodes[3 + SERVO_MAX_CH];
static int g_nnodes;
static volatile sig_atomic_t g_quit;
static int g_verbose;

#define LOCK()   pthread_mutex_lock(&g_ctl.mx)
#define UNLOCK() pthread_mutex_unlock(&g_ctl.mx)

/* ------------------------------------------------------------------ */
/* command core (shared by text writes and devctl)                     */

static int ch_ok(unsigned ch)
{
    return ch < SERVO_MAX_CH && g_ctl.present[ch];
}

/* value_us < 0 with SERVO_F_OFF means "stop pulses". Caller holds the lock. */
static int do_set(struct sv_ocb *o, unsigned ch, uint32_t flags, double us)
{
    if (!ch_ok(ch))
        return ENODEV;
    struct chan *c = &g_ctl.ch[ch];
    if (c->owner && c->owner != o)
        return EBUSY;
    uint64_t t = now_ns();
    if (flags & SERVO_F_OFF) {
        c->enabled = 0;
    } else if (!(flags & SERVO_F_RELEASE) || !isnan(us)) {
        if (!isnan(us)) {
            c->target_us = clamp_us(&c->lim, us);
            c->enabled = 1;
            c->jump = !!(flags & SERVO_F_IMMEDIATE);
        }
    }
    if ((flags & SERVO_F_HOLD) || o->hold) {
        if (!c->owner && g_verbose)
            fprintf(stderr, "pwm-rp1d: ch%u now held by pid %d\n", ch, o->pid);
        c->owner = o;
        c->owner_pid = o->pid;
    }
    if (c->owner == o) {
        c->last_cmd_ns = t;
    }
    c->tripped = 0;
    if ((flags & SERVO_F_RELEASE) && c->owner == o) {
        c->owner = NULL;
        c->owner_pid = 0;
    }
    return EOK;
}

static double val_to_us(unsigned ch, uint32_t flags, int32_t v)
{
    return (flags & SERVO_F_DEGREES) ? cdeg_to_us(&g_ctl.ch[ch].lim, v) : (double)v;
}

/* Lease ended: every channel this OCB held glides to its safe pulse. */
static void drop_lease(struct sv_ocb *o, const char *why)
{
    int n = 0;
    LOCK();
    for (unsigned i = 0; i < SERVO_MAX_CH; i++) {
        struct chan *c = &g_ctl.ch[i];
        if (c->owner != o)
            continue;
        c->owner = NULL;
        c->owner_pid = 0;
        c->target_us = c->lim.safe_us;
        c->tripped = 1;
        c->safe_trips++;
        n++;
    }
    if (n)
        g_ctl.deaths++;
    UNLOCK();
    if (n)
        fprintf(stderr, "pwm-rp1d: pid %d %s while holding %d channel(s) -> safe pose\n",
                o->pid, why, n);
}

static void estop(void)
{
    LOCK();
    for (unsigned i = 0; i < SERVO_MAX_CH; i++) {
        struct chan *c = &g_ctl.ch[i];
        if (!g_ctl.present[i])
            continue;
        c->owner = NULL;
        c->owner_pid = 0;
        c->target_us = c->lim.safe_us;
        c->tripped = 1;
    }
    UNLOCK();
}

static int set_limits(struct sv_ocb *o, const struct servo_limits *l)
{
    if (!ch_ok(l->channel))
        return ENODEV;
    if (l->min_us < 100 || l->max_us > 5000 || l->min_us >= l->max_us ||
        l->safe_us < l->min_us || l->safe_us > l->max_us || l->vmax_us_s == 0 ||
        l->amax_us_s2 == 0 || l->deg_min_cdeg == l->deg_max_cdeg)
        return EINVAL;
    if ((uint64_t)l->max_us * g_ctl.bc.clk_hz / 1000000u >= g_ctl.bc.period_counts)
        return EINVAL; /* pulse must fit in the frame */
    int rc = EOK;
    LOCK();
    struct chan *c = &g_ctl.ch[l->channel];
    if (c->owner && c->owner != o)
        rc = EBUSY;
    else {
        c->lim = *l;
        c->target_us = clamp_us(&c->lim, c->target_us);
    }
    UNLOCK();
    return rc;
}

static void heartbeat(struct sv_ocb *o)
{
    uint64_t t = now_ns();
    LOCK();
    for (unsigned i = 0; i < SERVO_MAX_CH; i++)
        if (g_ctl.ch[i].owner == o)
            g_ctl.ch[i].last_cmd_ns = t;
    UNLOCK();
}

/* ------------------------------------------------------------------ */
/* text interface                                                      */

static int parse_ch(const char *s, unsigned *ch, int *all)
{
    *all = 0;
    if (!strcmp(s, "all")) {
        *all = 1;
        return 0;
    }
    if (!strncmp(s, "ch", 2))
        s += 2;
    char *e;
    long v = strtol(s, &e, 10);
    if (e == s || *e || v < 0 || v >= SERVO_MAX_CH)
        return -1;
    *ch = (unsigned)v;
    return 0;
}

/* "<us>" | "deg <d>" | "jump <us>" | "off" | "release" on one channel */
static int text_chan_cmd(struct sv_ocb *o, unsigned ch, char **tok, int ntok)
{
    if (ntok < 1)
        return EINVAL;
    uint32_t flags = 0;
    double us = NAN;
    char *e;
    if (!strcmp(tok[0], "off"))
        flags = SERVO_F_OFF;
    else if (!strcmp(tok[0], "release"))
        flags = SERVO_F_RELEASE;
    else if (!strcmp(tok[0], "deg") || !strcmp(tok[0], "jump")) {
        if (ntok < 2)
            return EINVAL;
        double v = strtod(tok[1], &e);
        if (e == tok[1])
            return EINVAL;
        if (tok[0][0] == 'd')
            us = cdeg_to_us(&g_ctl.ch[ch].lim, (int32_t)lround(v * 100));
        else {
            us = v;
            flags = SERVO_F_IMMEDIATE;
        }
    } else {
        double v = strtod(tok[0], &e);
        if (e == tok[0] || *e)
            return EINVAL;
        us = v;
    }
    LOCK();
    int rc = do_set(o, ch, flags, us);
    UNLOCK();
    return rc;
}

static int text_line(struct sv_ocb *o, struct sv_node *n, char *line)
{
    char *tok[8];
    int nt = 0;
    for (char *p = strtok(line, " \t\r"); p && nt < 8; p = strtok(NULL, " \t\r"))
        tok[nt++] = p;
    if (nt == 0 || tok[0][0] == '#')
        return EOK;

    if (!strcmp(tok[0], "hold")) {
        o->hold = 1;
        return EOK;
    }
    if (!strcmp(tok[0], "unhold")) {
        o->hold = 0;
        return EOK;
    }
    if (!strcmp(tok[0], "hb")) {
        heartbeat(o);
        return EOK;
    }
    if (!strcmp(tok[0], "safe") || !strcmp(tok[0], "estop")) {
        estop();
        return EOK;
    }
    if (n->kind == N_CHAN)
        return text_chan_cmd(o, (unsigned)n->ch, tok, nt);
    if (n->kind != N_CTL)
        return EPERM;

    if (!strcmp(tok[0], "reset")) {
        LOCK();
        g_ctl.reset_stats = 1;
        UNLOCK();
        return EOK;
    }
    if (!strcmp(tok[0], "wd") && nt == 2) {
        LOCK();
        g_ctl.watchdog_ms = (uint32_t)strtoul(tok[1], NULL, 0);
        UNLOCK();
        return EOK;
    }
    if (!strcmp(tok[0], "limits") && nt >= 4) {
        unsigned ch;
        int all;
        if (parse_ch(tok[1], &ch, &all) || all)
            return EINVAL;
        LOCK();
        struct servo_limits l = g_ctl.ch[ch].lim;
        UNLOCK();
        l.channel = ch;
        l.min_us = (uint32_t)strtoul(tok[2], NULL, 0);
        l.max_us = (uint32_t)strtoul(tok[3], NULL, 0);
        if (nt > 4) l.safe_us = (uint32_t)strtoul(tok[4], NULL, 0);
        if (nt > 5) l.vmax_us_s = (uint32_t)strtoul(tok[5], NULL, 0);
        if (nt > 6) l.amax_us_s2 = (uint32_t)strtoul(tok[6], NULL, 0);
        return set_limits(o, &l);
    }
    unsigned ch;
    int all;
    if (parse_ch(tok[0], &ch, &all))
        return EINVAL;
    if (!all)
        return text_chan_cmd(o, ch, tok + 1, nt - 1);
    int rc = EOK;
    for (unsigned i = 0; i < SERVO_MAX_CH; i++)
        if (g_ctl.present[i]) {
            int r = text_chan_cmd(o, i, tok + 1, nt - 1);
            if (r != EOK)
                rc = r;
        }
    return rc;
}

static int text_exec(struct sv_ocb *o, struct sv_node *n, char *buf)
{
    int rc = EOK;
    char *save = NULL;
    for (char *line = strtok_r(buf, "\n;", &save); line; line = strtok_r(NULL, "\n;", &save)) {
        int r = text_line(o, n, line);
        if (r != EOK)
            rc = r;
    }
    return rc;
}

/* ------------------------------------------------------------------ */
/* snapshots for read()                                                */

static const char *be_name(uint32_t id)
{
    return id == SERVO_BACKEND_RP1 ? "rp1" : id == SERVO_BACKEND_RPIGPIO ? "rpi_gpio" : "sim";
}

static int fmt_chan(char *b, int len, unsigned i, const struct chan *c)
{
    return snprintf(b, len,
                    "ch%u gpio%d %-4s %-11s target=%7.1fus pos=%7.1fus vel=%8.1fus/s "
                    "duty=%u limits=%u..%u safe=%u trips=%u\n",
                    i, g_ctl.bc.gpio[i], c->enabled ? "on" : "off",
                    c->tripped ? "SAFE" : (c->owner ? "held" : "free"), c->target_us,
                    c->pub_pos, c->pub_vel, c->pub_duty, c->lim.min_us, c->lim.max_us,
                    c->lim.safe_us, c->safe_trips);
}

static int fmt_stats(char *b, int len)
{
    LOCK();
    struct servo_stats s = g_ctl.st;
    uint64_t wd = g_ctl.wd_trips, cd = g_ctl.deaths;
    uint32_t wdms = g_ctl.watchdog_ms;
    UNLOCK();
    double avg = s.cycles ? (double)s.lat_sum_ns / s.cycles / 1000.0 : 0;
    int n = snprintf(b, len,
                     "backend      %s\n"
                     "rate         %.0f Hz (period %llu us), SCHED_FIFO prio %u\n"
                     "uptime       %.1f s\n"
                     "cycles       %llu\n"
                     "missed       %llu  (wake latency + exec > %llu us)\n"
                     "skipped      %llu  (whole periods lost)\n"
                     "latency      min %.1f  avg %.1f  max %.1f us\n"
                     "exec max     %.1f us\n"
                     "duty writes  %llu\n"
                     "watchdog     %u ms, trips %llu\n"
                     "lease drops  %llu  (holder closed/died)\n"
                     "histogram    (wake latency, cycles)\n",
                     be_name(s.backend), s.period_ns ? 1e9 / s.period_ns : 0,
                     (unsigned long long)(s.period_ns / 1000), s.loop_prio, s.uptime_ns / 1e9,
                     (unsigned long long)s.cycles, (unsigned long long)s.missed,
                     (unsigned long long)(s.deadline_ns / 1000), (unsigned long long)s.skipped,
                     s.cycles ? s.lat_min_ns / 1000.0 : 0, avg, s.lat_max_ns / 1000.0,
                     s.exec_max_ns / 1000.0, (unsigned long long)s.reg_writes, wdms,
                     (unsigned long long)wd, (unsigned long long)cd);
    for (int i = 0; i < SERVO_HIST_BUCKETS && n < len; i++) {
        if (!s.hist[i])
            continue;
        n += snprintf(b + n, len - n, "  < %6llu us  %llu\n", 1ull << i,
                      (unsigned long long)s.hist[i]);
    }
    return n < len ? n : len - 1;
}

static int make_snapshot(struct sv_ocb *o, struct sv_node *n)
{
    int cap = 4096;
    char *b = malloc(cap);
    if (!b)
        return ENOMEM;
    int len = 0;
    if (n->kind == N_STATS) {
        len = fmt_stats(b, cap);
    } else if (n->kind == N_REGS) {
        len = g_ctl.be->dump ? g_ctl.be->dump(g_ctl.be, b, cap)
                             : snprintf(b, cap, "backend %s has no register dump\n",
                                        g_ctl.be->name);
    } else {
        LOCK();
        struct chan cs[SERVO_MAX_CH];
        memcpy(cs, g_ctl.ch, sizeof cs);
        UNLOCK();
        for (unsigned i = 0; i < SERVO_MAX_CH && len < cap; i++) {
            if (!g_ctl.present[i] || (n->kind == N_CHAN && (int)i != n->ch))
                continue;
            len += fmt_chan(b + len, cap - len, i, &cs[i]);
            if (cs[i].owner && len < cap)
                len += snprintf(b + len, cap - len, "    held by pid %d\n", cs[i].owner_pid);
        }
        if (len >= cap)
            len = cap - 1;
    }
    free(o->snap);
    o->snap = b;
    o->snap_len = len;
    return EOK;
}

/* ------------------------------------------------------------------ */
/* resource-manager callbacks                                          */

static struct sv_ocb *ocb_calloc(resmgr_context_t *ctp, struct sv_node *attr)
{
    (void)attr;
    struct sv_ocb *o = calloc(1, sizeof *o);
    if (o)
        o->pid = ctp->info.pid;
    return o;
}

static void ocb_free(struct sv_ocb *o)
{
    free(o->snap);
    free(o);
}

static int io_read(resmgr_context_t *ctp, io_read_t *msg, struct sv_ocb *o)
{
    int st = iofunc_read_verify(ctp, msg, &o->hdr, NULL);
    if (st != EOK)
        return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;
    if (o->hdr.offset == 0 || !o->snap) {
        st = make_snapshot(o, o->hdr.attr);
        if (st != EOK)
            return st;
    }
    off_t off = o->hdr.offset;
    size_t left = off < o->snap_len ? (size_t)(o->snap_len - off) : 0;
    size_t n = left < msg->i.nbytes ? left : msg->i.nbytes;
    _IO_SET_READ_NBYTES(ctp, n);
    if (n == 0)
        return _RESMGR_NPARTS(0);
    SETIOV(ctp->iov, o->snap + off, n);
    o->hdr.offset += n;
    return _RESMGR_NPARTS(1);
}

static int io_write(resmgr_context_t *ctp, io_write_t *msg, struct sv_ocb *o)
{
    int st = iofunc_write_verify(ctp, msg, &o->hdr, NULL);
    if (st != EOK)
        return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;
    size_t n = _IO_WRITE_GET_NBYTES(msg);
    if (n > 1024)
        return E2BIG;
    char buf[1025];
    if (resmgr_msgget(ctp, buf, n, sizeof msg->i) != (ssize_t)n)
        return EIO;
    buf[n] = 0;
    st = text_exec(o, o->hdr.attr, buf);
    if (st != EOK)
        return st;
    _IO_SET_WRITE_NBYTES(ctp, n);
    return _RESMGR_NPARTS(0);
}

static int io_close_ocb(resmgr_context_t *ctp, void *reserved, struct sv_ocb *o)
{
    /* Reached on close(), and also when procnto tears down the connections
     * of a process that died - this is the dead-man switch. */
    drop_lease(o, "closed its fd");
    return iofunc_close_ocb_default(ctp, reserved, &o->hdr);
}

#define NEED(type) do { if (msg->i.nbytes < sizeof(type)) return EINVAL; } while (0)

static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, struct sv_ocb *o)
{
    int st = iofunc_devctl_default(ctp, msg, &o->hdr);
    if (st != _RESMGR_DEFAULT)
        return st;
    struct sv_node *n = o->hdr.attr;
    void *data = _DEVCTL_DATA(msg->i);
    int out = 0;
    int wr = (o->hdr.ioflag & _IO_FLAG_WR) != 0;

    switch (msg->i.dcmd) {
    case DCMD_SERVO_SET: {
        NEED(struct servo_cmd);
        if (!wr)
            return EBADF;
        struct servo_cmd *c = data;
        unsigned ch = n->kind == N_CHAN ? (unsigned)n->ch : c->channel;
        if (!ch_ok(ch))
            return ENODEV;
        LOCK();
        double us = (c->flags & (SERVO_F_OFF | SERVO_F_RELEASE)) && c->value == 0
                        ? NAN : val_to_us(ch, c->flags, c->value);
        st = do_set(o, ch, c->flags, us);
        UNLOCK();
        if (st != EOK)
            return st;
        break;
    }
    case DCMD_SERVO_SET_MULTI: {
        NEED(struct servo_multi);
        if (!wr)
            return EBADF;
        struct servo_multi *m = data;
        st = EOK;
        LOCK(); /* one lock: every channel lands in the same control cycle */
        for (unsigned i = 0; i < SERVO_MAX_CH; i++)
            if ((m->mask & (1u << i)) && ch_ok(i) && g_ctl.ch[i].owner && g_ctl.ch[i].owner != o)
                st = EBUSY;
        if (st == EOK)
            for (unsigned i = 0; i < SERVO_MAX_CH; i++)
                if ((m->mask & (1u << i)) && ch_ok(i))
                    do_set(o, i, m->flags, val_to_us(i, m->flags, m->value[i]));
        UNLOCK();
        if (st != EOK)
            return st;
        break;
    }
    case DCMD_SERVO_GET: {
        NEED(struct servo_state);
        struct servo_state *s = data;
        unsigned ch = n->kind == N_CHAN ? (unsigned)n->ch : s->channel;
        if (!ch_ok(ch))
            return ENODEV;
        LOCK();
        struct chan *c = &g_ctl.ch[ch];
        memset(s, 0, sizeof *s);
        s->channel = ch;
        s->enabled = (uint32_t)c->enabled;
        s->owned = c->owner != NULL;
        s->owner_pid = c->owner_pid;
        s->target_us = c->target_us;
        s->pos_us = c->pub_pos;
        s->vel_us_s = c->pub_vel;
        s->duty_counts = c->pub_duty;
        s->safe_trips = c->safe_trips;
        UNLOCK();
        out = sizeof *s;
        break;
    }
    case DCMD_SERVO_SET_LIMITS: {
        NEED(struct servo_limits);
        if (!wr)
            return EBADF;
        struct servo_limits l = *(struct servo_limits *)data;
        if (n->kind == N_CHAN)
            l.channel = (uint32_t)n->ch;
        st = set_limits(o, &l);
        if (st != EOK)
            return st;
        break;
    }
    case DCMD_SERVO_GET_LIMITS: {
        NEED(struct servo_limits);
        struct servo_limits *l = data;
        unsigned ch = n->kind == N_CHAN ? (unsigned)n->ch : l->channel;
        if (!ch_ok(ch))
            return ENODEV;
        LOCK();
        *l = g_ctl.ch[ch].lim;
        UNLOCK();
        l->channel = ch;
        out = sizeof *l;
        break;
    }
    case DCMD_SERVO_GET_STATS: {
        NEED(struct servo_stats);
        struct servo_stats *s = data;
        LOCK();
        *s = g_ctl.st;
        s->watchdog_trips = g_ctl.wd_trips;
        s->client_deaths = g_ctl.deaths;
        UNLOCK();
        out = sizeof *s;
        break;
    }
    case DCMD_SERVO_RESET_STATS:
        LOCK();
        g_ctl.reset_stats = 1;
        UNLOCK();
        break;
    case DCMD_SERVO_HEARTBEAT:
        heartbeat(o);
        break;
    case DCMD_SERVO_SAFE:
        estop();
        break;
    case DCMD_SERVO_SET_WATCHDOG:
        NEED(struct servo_watchdog);
        if (!wr)
            return EBADF;
        LOCK();
        g_ctl.watchdog_ms = ((struct servo_watchdog *)data)->timeout_ms;
        UNLOCK();
        break;
    default:
        return ENOTTY;
    }
    memset(&msg->o, 0, sizeof msg->o);
    msg->o.ret_val = 0;
    msg->o.nbytes = out;
    return _RESMGR_PTR(ctp, &msg->o, sizeof msg->o + out);
}

/* ------------------------------------------------------------------ */

static void usage(void)
{
    fprintf(stderr,
"usage: pwm-rp1d [options]\n"
"  -b rp1|rpi_gpio|sim|auto  PWM backend (default auto: rp1, else rpi_gpio)\n"
"  -g 12,13,18,19            header GPIO per channel, -1 skips (default)\n"
"  -f US                     servo frame period in us (default 20000 = 50 Hz)\n"
"  -r HZ                     control loop rate (default 1000)\n"
"  -d US                     deadline: max wake latency + exec (default period/2)\n"
"  -P PRIO                   SCHED_FIFO priority of the loop (default 60)\n"
"  -C CPU                    pin the loop thread to one CPU (default none)\n"
"  -c HZ                     PWM clock (default 50000000; RP1 xosc)\n"
"  -n                        don't program CLK_PWM0 (rp1 backend)\n"
"  -l MIN,MAX,SAFE           pulse limits in us for all channels (600,2400,1500)\n"
"  -V US_PER_S -A US_PER_S2  velocity / acceleration limits (1500, 6000)\n"
"  -w MS                     lease watchdog timeout, 0 = off (default 300)\n"
"  -H                        home: start every channel at SAFE with pulses on\n"
"  -T                        don't tick-align the release timer\n"
"  -L FILE                   sim backend: CSV log of every pulse on the pins\n"
"  -p PREFIX                 path prefix (default /dev/servo)\n"
"  -D                        stay in the foreground (default: daemonize)\n"
"  -v                        verbose\n");
}

static void on_sig(int s)
{
    (void)s;
    g_quit = 1;
}

static int add_node(dispatch_t *dpp, resmgr_connect_funcs_t *cf, resmgr_io_funcs_t *iof,
                    iofunc_mount_t *mnt, const char *prefix, const char *leaf, int kind,
                    int ch, mode_t mode)
{
    struct sv_node *n = &g_nodes[g_nnodes++];
    snprintf(n->path, sizeof n->path, "%s/%s", prefix, leaf);
    iofunc_attr_init(&n->attr, S_IFCHR | mode, NULL, NULL);
    n->attr.mount = mnt;
    n->kind = kind;
    n->ch = ch;
    if (resmgr_attach(dpp, NULL, n->path, _FTYPE_ANY, 0, cf, iof, (void *)&n->attr) == -1) {
        fprintf(stderr, "pwm-rp1d: resmgr_attach %s: %s\n", n->path, strerror(errno));
        return -1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    const char *bname = "auto", *prefix = "/dev/servo";
    int gpio[SERVO_MAX_CH] = { 12, 13, 18, 19 };
    unsigned frame_us = 20000, rate = 1000, deadline_us = 0, wd = 300;
    unsigned lmin = 600, lmax = 2400, lsafe = 1500, vmax = 1500, amax = 6000;
    int prio = 60, cpu = -1, init_clk = 1, home = 0, tick_align = 1, fg = 0;
    uint32_t clk = 50000000;
    const char *simlog = NULL;
    int opt;

    while ((opt = getopt(argc, argv, "b:g:f:r:d:P:C:c:nl:V:A:w:HTL:p:Dvh")) != -1) {
        switch (opt) {
        case 'b': bname = optarg; break;
        case 'g': {
            char *s = optarg;
            for (int i = 0; i < SERVO_MAX_CH; i++) {
                gpio[i] = -1;
                if (s && *s) {
                    gpio[i] = (int)strtol(s, &s, 10);
                    if (*s == ',') s++;
                }
            }
            break;
        }
        case 'f': frame_us = (unsigned)atoi(optarg); break;
        case 'r': rate = (unsigned)atoi(optarg); break;
        case 'd': deadline_us = (unsigned)atoi(optarg); break;
        case 'P': prio = atoi(optarg); break;
        case 'C': cpu = atoi(optarg); break;
        case 'c': clk = (uint32_t)strtoul(optarg, NULL, 0); break;
        case 'n': init_clk = 0; break;
        case 'l': sscanf(optarg, "%u,%u,%u", &lmin, &lmax, &lsafe); break;
        case 'V': vmax = (unsigned)atoi(optarg); break;
        case 'A': amax = (unsigned)atoi(optarg); break;
        case 'w': wd = (unsigned)atoi(optarg); break;
        case 'H': home = 1; break;
        case 'T': tick_align = 0; break;
        case 'L': simlog = optarg; break;
        case 'p': prefix = optarg; break;
        case 'D': fg = 1; break;
        case 'v': g_verbose++; break;
        default: usage(); return opt == 'h' ? 0 : 1;
        }
    }
    if (rate < 50 || rate > 10000 || frame_us < 2500 || frame_us > 100000 || lmin >= lmax ||
        lsafe < lmin || lsafe > lmax || lmax >= frame_us) {
        fprintf(stderr, "pwm-rp1d: bad timing/limit options\n");
        return 1;
    }

    struct ctl *c = &g_ctl;
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&c->mx, &ma);
    c->period_ns = 1000000000ull / rate;
    c->deadline_ns = deadline_us ? deadline_us * 1000ull : c->period_ns / 2;
    c->prio = prio;
    c->cpu = cpu;
    c->tick_align = tick_align;
    c->watchdog_ms = wd;
    c->bc.clk_hz = clk;
    c->bc.period_counts = (uint32_t)((uint64_t)frame_us * clk / 1000000u);
    c->bc.init_clock = init_clk;
    c->bc.verbose = g_verbose;
    c->bc.sim_log = simlog;
    for (int i = 0; i < SERVO_MAX_CH; i++) {
        c->bc.gpio[i] = gpio[i];
        c->present[i] = gpio[i] >= 0;
        struct servo_limits *l = &c->ch[i].lim;
        l->channel = (uint32_t)i;
        l->min_us = lmin;
        l->max_us = lmax;
        l->safe_us = lsafe;
        l->vmax_us_s = vmax;
        l->amax_us_s2 = amax;
        l->deg_min_cdeg = 0;
        l->deg_max_cdeg = 18000;
        c->ch[i].target_us = lsafe;
        c->ch[i].enabled = home && c->present[i];
    }

    /* Privileged setup: I/O privilege, locked memory, physical mappings. */
    if (ThreadCtl(_NTO_TCTL_IO, 0) == -1 && g_verbose)
        fprintf(stderr, "pwm-rp1d: ThreadCtl(_NTO_TCTL_IO): %s\n", strerror(errno));
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1 && g_verbose)
        fprintf(stderr, "pwm-rp1d: mlockall: %s\n", strerror(errno));

    struct backend *order[3];
    int nb = 0;
    if (!strcmp(bname, "auto")) {
        order[nb++] = &be_rp1;
        order[nb++] = &be_rpigpio;
    } else if (!strcmp(bname, "rp1")) {
        order[nb++] = &be_rp1;
    } else if (!strcmp(bname, "rpi_gpio")) {
        order[nb++] = &be_rpigpio;
    } else if (!strcmp(bname, "sim")) {
        order[nb++] = &be_sim;
    } else {
        usage();
        return 1;
    }
    for (int i = 0; i < nb && !c->be; i++) {
        if (order[i]->init(order[i], &c->bc) == 0)
            c->be = order[i];
        else {
            if (order[i]->fini)
                order[i]->fini(order[i]);
            if (i + 1 < nb)
                fprintf(stderr, "pwm-rp1d: backend %s unavailable, trying %s\n",
                        order[i]->name, order[i + 1]->name);
        }
    }
    if (!c->be) {
        fprintf(stderr, "pwm-rp1d: no PWM backend could start\n");
        return 1;
    }

    dispatch_t *dpp = dispatch_create();
    if (!dpp) {
        perror("pwm-rp1d: dispatch_create");
        return 1;
    }
    static resmgr_connect_funcs_t cf;
    static resmgr_io_funcs_t iof;
    static iofunc_funcs_t ocbf = { .nfuncs = _IOFUNC_NFUNCS, .ocb_calloc = ocb_calloc, .ocb_free = ocb_free };
    static iofunc_mount_t mnt;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cf, _RESMGR_IO_NFUNCS, &iof);
    iof.read = io_read;
    iof.write = io_write;
    iof.devctl = io_devctl;
    iof.close_ocb = io_close_ocb;
    mnt.funcs = &ocbf;

    if (add_node(dpp, &cf, &iof, &mnt, prefix, "ctl", N_CTL, -1, 0666) ||
        add_node(dpp, &cf, &iof, &mnt, prefix, "stats", N_STATS, -1, 0444) ||
        add_node(dpp, &cf, &iof, &mnt, prefix, "regs", N_REGS, -1, 0444))
        return 1;
    for (int i = 0; i < SERVO_MAX_CH; i++) {
        char leaf[4];
        snprintf(leaf, sizeof leaf, "%d", i);
        if (c->present[i] && add_node(dpp, &cf, &iof, &mnt, prefix, leaf, N_CHAN, i, 0666))
            return 1;
    }

    if (!fg && procmgr_daemon(0, PROCMGR_DAEMON_NOCLOSE | PROCMGR_DAEMON_NODEVNULL) == -1) {
        perror("pwm-rp1d: procmgr_daemon");
        return 1;
    }

    /* The loop thread must not take signals: only main reacts to them. */
    sigset_t ss, old;
    sigfillset(&ss);
    pthread_sigmask(SIG_BLOCK, &ss, &old);
    if (ctl_start(c) == -1) {
        fprintf(stderr, "pwm-rp1d: control thread: %s\n", strerror(errno));
        return 1;
    }
    pthread_sigmask(SIG_SETMASK, &old, NULL);

    /* Least privilege from here on: we keep only what the steady state
     * needs (HIGH_RESOLUTION_TIMER for TIMER_PRECISE re-arms). */
    if (procmgr_ability(0,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK |
                PROCMGR_AID_MEM_PHYS,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK |
                PROCMGR_AID_IO,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK |
                PROCMGR_AID_INTERRUPT,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK |
                PROCMGR_AID_PATHSPACE,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK |
                PROCMGR_AID_SPAWN,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK |
                PROCMGR_AID_PRIORITY,
            PROCMGR_AID_EOL) == -1)
        fprintf(stderr, "pwm-rp1d: procmgr_ability (drop): %s\n", strerror(errno));

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sig;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);

    fprintf(stderr, "pwm-rp1d: backend %s, frame %u us (%u counts @ %u Hz), %s/{ctl,stats,regs,0..3}\n",
            c->be->name, frame_us, c->bc.period_counts, clk, prefix);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (!g_quit && c->run) {
        if (!dispatch_block(ctp)) {
            if (errno == EINTR)
                continue;
            perror("pwm-rp1d: dispatch_block");
            break;
        }
        dispatch_handler(ctp);
    }
    fprintf(stderr, "pwm-rp1d: shutting down, outputs off\n");
    ctl_stop(c);
    c->be->fini(c->be);
    for (int i = 0; i < g_nnodes; i++)
        (void)i; /* paths vanish with the process */
    return 0;
}
