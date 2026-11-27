/*
 * Ingenic X2000 interrupt controller.
 *
 * The stock kernel (xburst2_irq_*) drives one bank per core at
 * 0x12300000 + cpu * 0x100, each a jz4780-style INTC over 64 sources:
 * group g (0, 1) at g * 0x20 has ICSR +0x00, ICMR +0x04, ICMSR +0x08 (set
 * mask), ICMCR +0x0C (clear mask), ICPR +0x10 (pending = source & ~mask).
 * A core sees CP0 IP2 while its pending set is non-empty. The separate
 * clock-gated bank at 0x10001000 selects system-SLEEP wake sources; it is
 * not an alias of CPU0. Stock enables CLKGR1[26] and writes its masks in
 * arch_suspend_disable_irqs, restoring them in arch_suspend_enable_irqs.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "x2000.h"

struct X2000Intc {
    MemoryRegion core;
    MemoryRegion wake;
    uint32_t wake_mask[2];
    uint32_t mcu_mask[2];
    uint32_t src[2];
    uint32_t mask[X2000_NCPU][2];
    qemu_irq out[X2000_NCPU];
    qemu_irq *in;
};

static X2000Intc *the_intc;

bool x2000_intc_wake_pending(void)
{
    X2000Intc *s = the_intc;

    return s && x2000_cpm_wake_intc_enabled() &&
           ((s->src[0] & ~s->wake_mask[0]) ||
            (s->src[1] & ~s->wake_mask[1]));
}

/* INTC4 has distinct DMR0/1 masks for PDMA alongside the system wake
 * masks. Both banks observe the same raw peripheral lines (PM table 24-2). */
void x2000_intc_mcu_refresh(void)
{
    X2000Intc *s = the_intc;

    if (s) {
        x2000_mcu_intc_level(x2000_cpm_wake_intc_enabled() &&
                             ((s->src[0] & ~s->mcu_mask[0]) ||
                              (s->src[1] & ~s->mcu_mask[1])));
    }
}

static void intc_update(X2000Intc *s)
{
    for (int c = 0; c < X2000_NCPU; c++) {
        bool p = (s->src[0] & ~s->mask[c][0]) || (s->src[1] & ~s->mask[c][1]);
        qemu_set_irq(s->out[c], p);
    }
}

static void intc_set(void *opaque, int n, int level)
{
    X2000Intc *s = opaque;
    uint32_t bit = 1u << (n & 31);

    if (level) {
        s->src[n >> 5] |= bit;
    } else {
        s->src[n >> 5] &= ~bit;
    }
    intc_update(s);
    x2000_intc_mcu_refresh();
}

static uint64_t bank_read(X2000Intc *s, int c, hwaddr off)
{
    int g = (off >> 5) & 1;

    switch (off & 0x1f) {
    case 0x00:
        return s->src[g];
    case 0x04:
        return s->mask[c][g];
    case 0x10:
        return s->src[g] & ~s->mask[c][g];
    }
    qemu_log_mask(LOG_UNIMP, "x2000-intc: read cpu%d +0x%" HWADDR_PRIx "\n",
                  c, off);
    return 0;
}

static void bank_write(X2000Intc *s, int c, hwaddr off, uint32_t v)
{
    int g = (off >> 5) & 1;

    switch (off & 0x1f) {
    case 0x04:
        s->mask[c][g] = v;
        break;
    case 0x08:
        s->mask[c][g] |= v;
        break;
    case 0x0c:
        s->mask[c][g] &= ~v;
        break;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "x2000-intc: write cpu%d +0x%" HWADDR_PRIx " = 0x%x\n",
                      c, off, v);
        return;
    }
    intc_update(s);
}

static uint64_t core_read(void *opaque, hwaddr off, unsigned size)
{
    int c = off >> 8;

    return c < X2000_NCPU && (off & 0xff) < 0x40
        ? bank_read(opaque, c, off & 0xff) : 0;
}

static void core_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    int c = off >> 8;

    if (c < X2000_NCPU && (off & 0xff) < 0x40) {
        bank_write(opaque, c, off & 0xff, v);
    } else {
        qemu_log_mask(LOG_UNIMP, "x2000-intc: write 0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", off, v);
    }
}

/* A gated bank cannot behave as functioning CPU0 MMIO. The model reports
 * a transaction error, rather than claiming the physical open-bus value. */
static MemTxResult wake_read(void *opaque, hwaddr off, uint64_t *data,
                              unsigned size, MemTxAttrs attrs)
{
    X2000Intc *s = opaque;
    unsigned g = off >> 5;

    if (!x2000_cpm_wake_intc_enabled()) {
        *data = 0;
        qemu_log_mask(LOG_GUEST_ERROR, "x2000-intc: wake bank read while clock gated +0x%" HWADDR_PRIx "\n", off);
        return MEMTX_DECODE_ERROR;
    }
    if (off >= 0x34 && off <= 0x48) {
        unsigned bank = (off - 0x34) / 12;
        switch ((off - 0x34) % 12) {
        case 0: *data = s->src[bank]; break;
        case 4: *data = s->mcu_mask[bank]; break;
        case 8: *data = s->src[bank] & ~s->mcu_mask[bank]; break;
        }
        return MEMTX_OK;
    }
    if (g >= 2) {
        return MEMTX_DECODE_ERROR;
    }
    switch (off & 0x1f) {
    case 0x00: *data = s->src[g]; break;
    case 0x04: *data = s->wake_mask[g]; break;
    case 0x10: *data = s->src[g] & ~s->wake_mask[g]; break;
    default: return MEMTX_DECODE_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult wake_write(void *opaque, hwaddr off, uint64_t data,
                               unsigned size, MemTxAttrs attrs)
{
    X2000Intc *s = opaque;
    unsigned g = off >> 5;

    if (!x2000_cpm_wake_intc_enabled()) {
        qemu_log_mask(LOG_GUEST_ERROR, "x2000-intc: wake bank write while clock gated +0x%" HWADDR_PRIx "\n", off);
        return MEMTX_DECODE_ERROR;
    }
    if (off >= 0x34 && off <= 0x48) {
        if (off == 0x38 || off == 0x44) {
            s->mcu_mask[off == 0x44] = data;
            x2000_intc_mcu_refresh();
        }
        return MEMTX_OK;
    }
    if (g >= 2) {
        return MEMTX_DECODE_ERROR;
    }
    switch (off & 0x1f) {
    case 0x04: s->wake_mask[g] = data; break;
    case 0x08: s->wake_mask[g] |= data; break;
    case 0x0c: s->wake_mask[g] &= ~data; break;
    default: return MEMTX_DECODE_ERROR;
    }
    x2000_ccu_refresh();
    return MEMTX_OK;
}

static const MemoryRegionOps wake_ops = {
    .read_with_attrs = wake_read,
    .write_with_attrs = wake_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps core_ops = {
    .read = core_read,
    .write = core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void intc_reset(void *opaque)
{
    X2000Intc *s = opaque;

    for (int c = 0; c < X2000_NCPU; c++) {
        s->mask[c][0] = s->mask[c][1] = 0xffffffff;
    }
    s->mcu_mask[0] = s->mcu_mask[1] = 0xffffffff;
    s->wake_mask[0] = s->wake_mask[1] = 0xffffffff;
    intc_update(s);
}

X2000Intc *x2000_intc_create(MemoryRegion *sysmem, qemu_irq *cpu_irq)
{
    X2000Intc *s = the_intc = g_new0(X2000Intc, 1);

    for (int c = 0; c < X2000_NCPU; c++) {
        s->out[c] = cpu_irq[c];
    }
    intc_reset(s);
    qemu_register_reset(intc_reset, s);
    s->in = qemu_allocate_irqs(intc_set, s, X2000_NIRQ);
    memory_region_init_io(&s->core, NULL, &core_ops, s, "x2000.intc", 0x1000);
    memory_region_add_subregion(sysmem, 0x12300000, &s->core);
    memory_region_init_io(&s->wake, NULL, &wake_ops, s, "x2000.wake-intc", 0x1000);
    memory_region_add_subregion(sysmem, 0x10001000, &s->wake);
    return s;
}

qemu_irq x2000_intc_irq(X2000Intc *s, int n)
{
    return s->in[n];
}
