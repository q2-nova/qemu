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
    int64_t start_ns;           /* virtual time of counter value 0 */
    uint32_t stopped_count;     /* counter value while disabled */
} CoreOst;

struct X2000Ost {
    MemoryRegion global_mr;
    MemoryRegion core_mr;
    bool g_enabled;
    int64_t g_start_ns;
    uint64_t g_stopped;
    CoreOst core[X2000_NCPU];
    qemu_irq out[X2000_NCPU];
};

static uint64_t ns_to_ticks(int64_t ns)
{
    return muldiv64(ns, X2000_EXT_HZ, NANOSECONDS_PER_SECOND);
}

static int64_t ticks_to_ns(uint64_t ticks)
{
    return muldiv64(ticks, NANOSECONDS_PER_SECOND, X2000_EXT_HZ);
}

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static uint64_t global_count(X2000Ost *s)
{
    return s->g_enabled ? s->g_stopped + ns_to_ticks(now_ns() - s->g_start_ns)
                        : s->g_stopped;
}

static uint64_t global_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Ost *s = opaque;

    switch (off) {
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

    switch (off) {
    case 0x00:
        if (v) {
            qemu_log_mask(LOG_UNIMP, "x2000-ost: global OSTCCR 0x%" PRIx64
                          " (prescale not modelled)\n", v);
        }
        break;
    case 0x04:
        if ((v & 1) != s->g_enabled) {
            s->g_stopped = global_count(s);
            s->g_start_ns = now_ns();
            s->g_enabled = v & 1;
        }
        break;
    case 0x08:
        if (v & 1) {
            s->g_stopped = 0;
            s->g_start_ns = now_ns();
        }
        break;
    }
}

static uint32_t core_count(CoreOst *t)
{
    if (!t->enabled) {
        return t->stopped_count;
    }
    uint64_t n = ns_to_ticks(now_ns() - t->start_ns);
    return t->compare ? n % t->compare : n;
}

static void core_update_irq(CoreOst *t)
{
    qemu_set_irq(t->ost->out[t->cpu], t->flag && !(t->mask & 1));
}

static void core_arm(CoreOst *t)
{
    if (!t->enabled || !t->compare) {
        timer_del(&t->timer);
        return;
    }
    int64_t period = ticks_to_ns(t->compare);
    int64_t now = now_ns();

    /* Restart the counter at each compare match: the next deadline is the
     * first multiple of the period after now. */
    int64_t elapsed = now - t->start_ns;
    if (elapsed >= period) {
        t->start_ns += (elapsed / period) * period;
    }
    timer_mod(&t->timer, t->start_ns + period);
}

static void core_expire(void *opaque)
{
    CoreOst *t = opaque;

    t->flag = 1;
    core_update_irq(t);
    core_arm(t);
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

    switch (off & 0xff) {
    case 0x00:
        t->ccr = v;
        if (v) {
            qemu_log_mask(LOG_UNIMP, "x2000-ost: core OSTCCR 0x%" PRIx64
                          " (prescale not modelled)\n", v);
        }
        break;
    case 0x04:
        if ((v & 1) && !t->enabled) {
            t->start_ns = now_ns() - ticks_to_ns(t->stopped_count);
        } else if (!(v & 1) && t->enabled) {
            t->stopped_count = core_count(t);
        }
        t->enabled = v & 1;
        core_arm(t);
        break;
    case 0x08:
        if (v & 1) {
            t->stopped_count = 0;
            t->start_ns = now_ns();
            core_arm(t);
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
        core_arm(t);
        break;
    }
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
    s->g_stopped = 0;
    for (int c = 0; c < X2000_NCPU; c++) {
        CoreOst *t = &s->core[c];

        timer_del(&t->timer);
        t->enabled = false;
        t->ccr = t->flag = t->compare = t->stopped_count = 0;
        t->mask = 1;
        core_update_irq(t);
    }
}

X2000Ost *x2000_ost_create(MemoryRegion *sysmem, qemu_irq *cpu_irq)
{
    X2000Ost *s = g_new0(X2000Ost, 1);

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
