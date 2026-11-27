/*
 * Ingenic X2000 operating system timers (OST), clocked from the 24 MHz EXCLK.
 *
 * Layout as used by the stock kernel's ingenic_ost_init:
 *
 * Global OST at 0x12000000, the clocksource and sched_clock: OSTCCR +0x00,
 * OSTER +0x04 (bit 0 runs), OSTCR +0x08 (write 1 clears), OSTCNTH +0x0C,
 * OSTCNTL +0x10. The kernel reads H, L, H until H is stable.
 *
 * Per-core OST at 0x12100000 + cpu * 0x100, the clockevent: OSTCCR +0x00,
 * OSTER +0x04, OSTCR +0x08 (write 1 clears the counter), OSTFR +0x0C
 * (compare flag; written 0 to acknowledge), OSTMR +0x10 (1 masks), OSTDFR
 * +0x14 (compare), OSTCNT +0x18. When the counter reaches OSTDFR the flag
 * sets and the counter restarts from 0, so periodic mode reloads without
 * software. The flag, unmasked, drives that core's CP0 IP4.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "x2000.h"

typedef struct {
    struct X2000Ost *ost;
    int cpu;
    QEMUTimer timer;
    bool enabled;
    uint32_t ccr, flag, mask, compare;
    uint64_t fraction;
    int64_t start_ns;           /* last synchronization time */
    uint32_t stopped_count;     /* synchronized counter value */
    bool stop_latch_fault;      /* qtest-only: compare races counter shutdown */
    uint32_t stop_latches;
} CoreOst;

struct X2000Ost {
    MemoryRegion global_mr;
    MemoryRegion core_mr;
    bool g_enabled;
    uint32_t g_ccr;
    uint64_t hz, g_fraction;
    int64_t g_start_ns;
    uint64_t g_stopped;
    CoreOst core[X2000_NCPU];
    qemu_irq out[X2000_NCPU];
};

static X2000Ost *the_ost;

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/* Retain fractional ticks across reads, clock gates and divider changes. */
static uint64_t elapsed_ticks(int64_t *last, uint64_t *fraction, uint64_t hz)
{
    int64_t now = now_ns();
    uint64_t delta = now - *last;
    uint64_t partial = (delta % NANOSECONDS_PER_SECOND) * hz + *fraction;

    *last = now;
    *fraction = partial % NANOSECONDS_PER_SECOND;
    return delta / NANOSECONDS_PER_SECOND * hz +
           partial / NANOSECONDS_PER_SECOND;
}

static uint64_t global_count(X2000Ost *s)
{
    s->g_stopped += elapsed_ticks(&s->g_start_ns, &s->g_fraction,
                                 s->g_enabled ? s->hz >> (2 * s->g_ccr) : 0);
    return s->g_stopped;
}

static uint64_t global_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Ost *s = opaque;

    switch (off) {
    case 0x00:
        return s->g_ccr;
    case 0x04:
        return s->g_enabled;
    case 0x0c:
        return global_count(s) >> 32;
    case 0x10:
        return (uint32_t)global_count(s);
    }
    return 0;
}

static void global_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Ost *s = opaque;

    global_count(s);
    switch (off) {
    case 0x00:
        s->g_ccr = v & 3;
        break;
    case 0x04:
        s->g_enabled = v & 1;
        break;
    case 0x08:
        if (v & 1) {
            s->g_stopped = s->g_fraction = 0;
        }
        break;
    }
}

static void core_update_irq(CoreOst *t)
{
    qemu_set_irq(t->ost->out[t->cpu], t->flag && !(t->mask & 1));
}

static uint32_t core_count(CoreOst *t)
{
    uint64_t n = t->stopped_count +
        elapsed_ticks(&t->start_ns, &t->fraction,
                      t->enabled ? t->ost->hz >> (2 * t->ccr) : 0);

    if (t->enabled && t->compare && n >= t->compare) {
        t->flag = 1;
        n %= t->compare;
        core_update_irq(t);
    }
    t->stopped_count = n;
    return t->stopped_count;
}

static void core_arm(CoreOst *t)
{
    uint64_t hz = t->ost->hz >> (2 * t->ccr);
    uint64_t remaining;

    if (!t->enabled || !t->compare || !hz) {
        timer_del(&t->timer);
        return;
    }
    remaining = (uint64_t)(t->compare - t->stopped_count) *
                NANOSECONDS_PER_SECOND - t->fraction;
    timer_mod(&t->timer, now_ns() + DIV_ROUND_UP(remaining, hz));
}

static void core_expire(void *opaque)
{
    CoreOst *t = opaque;

    core_count(t);
    core_arm(t);
}

void x2000_ost_clock_update(void)
{
    X2000Ost *s = the_ost;

    if (!s) {
        return;
    }
    global_count(s);
    for (int c = 0; c < X2000_NCPU; c++) {
        core_count(&s->core[c]);
    }
    s->hz = x2000_cpm_ost_hz();
    for (int c = 0; c < X2000_NCPU; c++) {
        core_arm(&s->core[c]);
    }
}

static uint64_t core_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Ost *s = opaque;
    int c = off >> 8;

    if (c >= X2000_NCPU) {
        return 0;
    }
    CoreOst *t = &s->core[c];

    switch (off & 0xff) {
    case 0x00:
        return t->ccr;
    case 0x04:
        return t->enabled;
    case 0x0c:
        return t->flag;
    case 0x10:
        return t->mask;
    case 0x14:
        return t->compare;
    case 0x18:
        return core_count(t);
    case 0xf0:
        return t->stop_latch_fault;
    case 0xf4:
        return t->stop_latches;
    }
    return 0;
}

static void core_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Ost *s = opaque;
    int c = off >> 8;

    if (c >= X2000_NCPU) {
        return;
    }
    CoreOst *t = &s->core[c];

    core_count(t);
    switch (off & 0xff) {
    case 0x00:
        t->ccr = v & 3;
        break;
    case 0x04:
        /* Synthetic qtest race: a final compare is already latched when
         * software stops the counter. Counter stop does not acknowledge FR.
         * This never gates an interrupt or changes normal timer behavior.
         */
        if (!(v & 1) && t->enabled && t->stop_latch_fault) {
            t->flag = 1;
            t->stop_latches++;
            core_update_irq(t);
        }
        t->enabled = v & 1;
        break;
    case 0x08:
        if (v & 1) {
            t->stopped_count = t->fraction = 0;
        }
        break;
    case 0x0c:
        t->flag = v & 1;
        core_update_irq(t);
        break;
    case 0x10:
        t->mask = v;
        core_update_irq(t);
        break;
    case 0x14:
        t->compare = v;
        core_count(t);
        break;
    case 0xf0:
        t->stop_latch_fault = v & 1;
        break;
    }
    core_arm(t);
}

static const MemoryRegionOps global_ops = {
    .read = global_read,
    .write = global_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps core_ops = {
    .read = core_read,
    .write = core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void ost_reset(void *opaque)
{
    X2000Ost *s = opaque;

    s->g_enabled = false;
    s->g_stopped = s->g_fraction = s->g_ccr = 0;
    s->g_start_ns = now_ns();
    s->hz = X2000_EXT_HZ;
    for (int c = 0; c < X2000_NCPU; c++) {
        CoreOst *t = &s->core[c];

        timer_del(&t->timer);
        t->enabled = false;
        t->stop_latch_fault = false;
        t->stop_latches = 0;
        t->ccr = t->flag = t->compare = t->stopped_count = 0;
        t->mask = 1;
        t->fraction = 0;
        t->start_ns = now_ns();
        core_update_irq(t);
    }
}

X2000Ost *x2000_ost_create(MemoryRegion *sysmem, qemu_irq *cpu_irq)
{
    X2000Ost *s = the_ost = g_new0(X2000Ost, 1);

    s->hz = X2000_EXT_HZ;

    for (int c = 0; c < X2000_NCPU; c++) {
        CoreOst *t = &s->core[c];

        t->ost = s;
        t->cpu = c;
        t->mask = 1;
        s->out[c] = cpu_irq[c];
        timer_init_ns(&t->timer, QEMU_CLOCK_VIRTUAL, core_expire, t);
    }
    qemu_register_reset(ost_reset, s);
    memory_region_init_io(&s->global_mr, NULL, &global_ops, s,
                          "x2000.ost-global", 0x10000);
    memory_region_init_io(&s->core_mr, NULL, &core_ops, s,
                          "x2000.ost-core", 0x10000);
    memory_region_add_subregion(sysmem, 0x12000000, &s->global_mr);
    memory_region_add_subregion(sysmem, 0x12100000, &s->core_mr);
    return s;
}
