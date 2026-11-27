/*
 * Ingenic X2000 interrupt controller.
 *
 * The stock kernel (xburst2_irq_*) drives one bank per core at
 * 0x12300000 + cpu * 0x100, each a jz4780-style INTC over 64 sources:
 * group g (0, 1) at g * 0x20 has ICSR +0x00, ICMR +0x04, ICMSR +0x08 (set
 * mask), ICMCR +0x0C (clear mask), ICPR +0x10 (pending = source & ~mask).
 * A core sees CP0 IP2 while its pending set is non-empty. The legacy bank at
 * 0x10001000 has the same layout and is treated as an alias of core 0.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "x2000.h"

struct X2000Intc {
    MemoryRegion core;
    MemoryRegion legacy;
    uint32_t src[2];
    uint32_t mask[X2000_NCPU][2];
    qemu_irq out[X2000_NCPU];
    qemu_irq *in;
};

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

static uint64_t legacy_read(void *opaque, hwaddr off, unsigned size)
{
    return off < 0x40 ? bank_read(opaque, 0, off) : 0;
}

static void legacy_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    if (off < 0x40) {
        bank_write(opaque, 0, off, v);
    }
}

static const MemoryRegionOps core_ops = {
    .read = core_read,
    .write = core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps legacy_ops = {
    .read = legacy_read,
    .write = legacy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void intc_reset(void *opaque)
{
    X2000Intc *s = opaque;

    for (int c = 0; c < X2000_NCPU; c++) {
        s->mask[c][0] = s->mask[c][1] = 0xffffffff;
    }
    intc_update(s);
}

X2000Intc *x2000_intc_create(MemoryRegion *sysmem, qemu_irq *cpu_irq)
{
    X2000Intc *s = g_new0(X2000Intc, 1);

    for (int c = 0; c < X2000_NCPU; c++) {
        s->out[c] = cpu_irq[c];
    }
    intc_reset(s);
    qemu_register_reset(intc_reset, s);
    s->in = qemu_allocate_irqs(intc_set, s, X2000_NIRQ);
    memory_region_init_io(&s->core, NULL, &core_ops, s, "x2000.intc", 0x1000);
    memory_region_init_io(&s->legacy, NULL, &legacy_ops, s,
                          "x2000.intc-legacy", 0x1000);
    memory_region_add_subregion(sysmem, 0x12300000, &s->core);
    memory_region_add_subregion(sysmem, 0x10001000, &s->legacy);
    return s;
}

qemu_irq x2000_intc_irq(X2000Intc *s, int n)
{
    return s->in[n];
}
