/*
 * Ingenic X2000 core control unit (CCU, 0x12200000): core reset and the
 * inter-core mailboxes, as used by the stock kernel's
 * arch/mips/xburst2/core/smp.c (xburst2_boot_secondary, percpu_mailbox_init,
 * xburst2_send_ipi_*, xburst2_mbox_interrupt).
 *
 *   +0x040 core reset: bit n holds core n in reset. Clearing it starts the
 *          core at the reset entry address; setting it stops the core.
 *   +0xF00 reset entry address (KSEG0 or KSEG1).
 *   +0x1000 + 4n  mailbox of core n: software ORs IPI action bits in, the
 *          receiver reads and writes 0. Non-zero raises that core's IP3.
 *
 * PIMR/MIMR/OIMR bits enable each core's peripheral/mailbox/OST inputs.
 * CSSR observes WAIT (reset-held cores are excluded). Other control words
 * remain stored/logged; cache coherency and power sequencing are not modeled.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "x2000.h"

#define CCU_CSSR    0x020
#define CCU_PIPR    0x100
#define CCU_PIMR    0x120
#define CCU_MIPR    0x140
#define CCU_MIMR    0x160
#define CCU_OIPR    0x180
#define CCU_OIMR    0x1a0
#define CCU_CPUS    ((1U << X2000_NCPU) - 1)
#define CCU_CSRR    0x040
#define CCU_RER     0xf00
#define CCU_MBOX    0x1000

struct X2000Ccu {
    MemoryRegion mr;
    uint32_t reg[0x2000 / 4];
    qemu_irq out[3][X2000_NCPU];  /* peripheral, mailbox, OST */
    qemu_irq *in;
    uint32_t pending[3];
    uint32_t delivered[3];
    bool reset_pending;
    X2000CpuStart start;
    X2000CpuSleeping sleeping;
    void *opaque;
};

static X2000Ccu *the_ccu;

static void ccu_update(X2000Ccu *s)
{
    const unsigned masks[] = { CCU_PIMR, CCU_MIMR, CCU_OIMR };

    if (!s->sleeping(s->opaque, 0)) {
        s->reset_pending = false;
    }

    for (int kind = 0; kind < 3; kind++) {
        s->delivered[kind] = s->pending[kind] & s->reg[masks[kind] >> 2] &
                             ~s->reg[CCU_CSRR >> 2] & CCU_CPUS;
        /* Full SLEEP uses the separately clocked external wake bank, not
         * merely CPU0's normal pending inputs. IDLE/IDLE_PD stay per-core.
         * Stock programs this bank before WAIT. This is a digital wake-path
         * model, not oscillator/retention timing or measured power. */
        if (kind == 0 && s->sleeping(s->opaque, 0) &&
            x2000_cpm_sleep_selected()) {
            s->delivered[kind] &= ~1U;
            if ((s->reg[CCU_PIMR >> 2] & 1) &&
                !(s->reg[CCU_CSRR >> 2] & 1) && x2000_intc_wake_pending()) {
                s->delivered[kind] |= 1;
            }
        }
        /* A powered-down CPU wakes at CCU_RER with reset context. Retain
         * SRAM/peripheral state; this is not a whole-machine reset.
         */
        if (kind == 0 && !s->reset_pending && (s->delivered[kind] & 1) &&
            (s->reg[CCU_CSRR >> 2] & 2) && s->sleeping(s->opaque, 0) &&
            ((x2000_cpm_cpu_idle_pd() && x2000_ddr_ram_available()) ||
             x2000_ddr_prepare_wake())) {
            /* One asynchronous CPU reset per wake, even when another pending
             * input changes before the reset callback runs.
             */
            s->reset_pending = true;
            s->start(s->opaque, 0, s->reg[CCU_RER >> 2]);
        }
        for (int cpu = 0; cpu < X2000_NCPU; cpu++) {
            qemu_set_irq(s->out[kind][cpu],
                         !!(s->delivered[kind] & (1U << cpu)));
        }
    }
}

uint32_t x2000_ccu_features(void)
{
    return the_ccu ? the_ccu->reg[0xfe0 >> 2] : 0;
}

void x2000_ccu_refresh(void)
{
    if (the_ccu) {
        ccu_update(the_ccu);
    }
}

static void ccu_input(void *opaque, int n, int level)
{
    X2000Ccu *s = opaque;
    int kind = n < X2000_NCPU ? 0 : 2;
    uint32_t bit = 1U << (n % X2000_NCPU);

    if (level) {
        s->pending[kind] |= bit;
    } else {
        s->pending[kind] &= ~bit;
    }
    ccu_update(s);
}

static uint32_t ccu_sleeping(X2000Ccu *s)
{
    uint32_t value = 0;

    for (int cpu = 0; cpu < X2000_NCPU; cpu++) {
        if (!(s->reg[CCU_CSRR >> 2] & (1U << cpu)) &&
            s->sleeping(s->opaque, cpu)) {
            value |= 1U << cpu;
        }
    }
    return value;
}

void x2000_ccu_stats(GString *out)
{
    X2000Ccu *s = the_ccu;

    g_string_append_printf(out,
        "{\"reset\":%u,\"sleeping\":%u,\"pending\":[%u,%u,%u],"
        "\"delivered\":[%u,%u,%u]}",
        s->reg[CCU_CSRR >> 2] & CCU_CPUS, ccu_sleeping(s),
        s->pending[0], s->pending[1], s->pending[2],
        s->delivered[0], s->delivered[1], s->delivered[2]);
}

static uint64_t ccu_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Ccu *s = opaque;

    switch (off) {
    case CCU_CSSR: return ccu_sleeping(s);
    case CCU_PIPR: return s->pending[0];
    case CCU_MIPR: return s->pending[1];
    case CCU_OIPR: return s->pending[2];
    }
    return off < sizeof(s->reg) ? s->reg[off >> 2] : 0;
}

static void ccu_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Ccu *s = opaque;

    if (off >= sizeof(s->reg)) {
        return;
    }
    switch (off) {
    case CCU_CSSR: case CCU_PIPR: case CCU_MIPR: case CCU_OIPR:
        return;
    }
    if (off == 0xfe0) {
        v &= 0x7ff;
        x2000_cpu_features(v);
    } else if (off == CCU_CSRR) {
        uint32_t released = s->reg[off >> 2] & ~v;
        uint32_t held = v & ~s->reg[off >> 2];

        for (int c = 0; c < X2000_NCPU; c++) {
            if (released & (1u << c)) {
                s->start(s->opaque, c, s->reg[CCU_RER >> 2]);
            } else if (held & (1u << c)) {
                s->start(s->opaque, c, 0);
            }
        }
    } else if (off >= CCU_MBOX && off < CCU_MBOX + 4 * X2000_NCPU) {
        uint32_t bit = 1U << ((off - CCU_MBOX) / 4);

        if (v) {
            s->pending[1] |= bit;
        } else {
            s->pending[1] &= ~bit;
        }
    } else if (off != CCU_RER) {
        qemu_log_mask(LOG_UNIMP, "x2000-ccu: write +0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", off, v);
    }
    s->reg[off >> 2] = v;
    ccu_update(s);
}

static const MemoryRegionOps ccu_ops = {
    .read = ccu_read,
    .write = ccu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void ccu_reset(void *opaque)
{
    X2000Ccu *s = opaque;

    memset(s->reg, 0, sizeof(s->reg));
    /* Out of reset only core 0 runs. */
    s->reg[CCU_CSRR >> 2] = ~1u & ((1u << X2000_NCPU) - 1);
    /* Machine boots after the vendor loader, not at silicon power-on.
     * Stock CPU0 calibrates timers before enabling these gates itself.
     */
    s->reg[CCU_PIMR >> 2] = 1;
    s->reg[CCU_OIMR >> 2] = 1;
    s->reset_pending = false;
    memset(s->pending, 0, sizeof(s->pending));
    ccu_update(s);
}

X2000Ccu *x2000_ccu_create(MemoryRegion *sysmem, qemu_irq *periph_irq,
                           qemu_irq *mbox_irq, qemu_irq *ost_irq,
                           X2000CpuStart start, X2000CpuSleeping sleeping,
                           void *opaque)
{
    X2000Ccu *s = the_ccu = g_new0(X2000Ccu, 1);

    for (int c = 0; c < X2000_NCPU; c++) {
        s->out[0][c] = periph_irq[c];
        s->out[1][c] = mbox_irq[c];
        s->out[2][c] = ost_irq[c];
    }
    s->in = qemu_allocate_irqs(ccu_input, s, 2 * X2000_NCPU);
    s->start = start;
    s->sleeping = sleeping;
    s->opaque = opaque;
    ccu_reset(s);
    qemu_register_reset(ccu_reset, s);
    memory_region_init_io(&s->mr, NULL, &ccu_ops, s, "x2000.ccu", 0x2000);
    memory_region_add_subregion(sysmem, 0x12200000, &s->mr);
    return s;
}

qemu_irq x2000_ccu_periph_irq(X2000Ccu *s, int cpu)
{
    return s->in[cpu];
}

qemu_irq x2000_ccu_ost_irq(X2000Ccu *s, int cpu)
{
    return s->in[X2000_NCPU + cpu];
}
