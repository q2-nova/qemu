/*
 * X2000 PDMA MCU, normal mode (Programming Manual §§24.2, 26.6–7).
 * Linux and the DMA masters access the same SRAM that the MCU fetches
 * instructions from. Its local address is not an XBurst2 KSEG alias.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/boards.h"
#include "hw/clock.h"
#include "hw/qdev-clock.h"
#include "hw/resettable.h"
#include "system/cpus.h"
#include "cpu.h"
#include "x2000.h"

#define PDMA_BASE       0x13420000
#define PDMA_TCSM       0x13422000
#define MCU_TCSM        0xf4000000
#define DMAC            0x1000
#define DMACP           0x101c
#define DSIRQP          0x1020
#define DSIRQM          0x1024
#define DCIRQP          0x1028
#define DCIRQM          0x102c
#define DMCS            0x1030
#define DMNMB           0x1034
#define DMSMB           0x1038
#define DMINT           0x103c
#define DMCS_SC_OFF     0x00ffff00
#define DMINT_N_IP      BIT(16)
#define DMINT_N_IMSK    BIT(0)
#define DMINT_S_IMSK    BIT(1)

typedef struct {
    MemoryRegion bus, soc, ram, local_ram, host_regs, mcu_regs;
    MIPSCPU *cpu;
    qemu_irq mailbox;
    uint32_t dmcs, dmnmb, dmint, dmac, dmacp, dsirqp, dsirqm, dcirqm;
    uint32_t tie; /* DCMn.TIE for channel interrupt routing */
    bool in_reset, clock_on, gated_wait, intc_level;
} X2000Mcu;

static X2000Mcu *mcu;

/* Source table 26.6.12: optional binding of INTC_IRQ to a programmable
 * channel. Only the external IRQ binding is implemented here. Channel
 * transfers and DMA terminal conditions need a PDMA data-path model. */
static uint32_t channel_pending(X2000Mcu *s)
{
    unsigned channel = extract32(s->dmac, 17, 5);

    if (!s->intc_level || !(s->dmac & BIT(16))) {
        return 0;
    }
    return BIT(channel) & s->dmacp & s->tie & ~s->dcirqm;
}

static void drive_mcu_inputs(X2000Mcu *s)
{
    bool active = s->clock_on && !s->in_reset;

    qemu_set_irq(s->cpu->env.irq[2], active && s->intc_level);
    qemu_set_irq(s->cpu->env.irq[3], active && channel_pending(s));
    qemu_set_irq(s->cpu->env.irq[4], active && (s->dsirqp & ~s->dsirqm));
}

void x2000_mcu_intc_level(bool pending)
{
    if (mcu) {
        mcu->intc_level = pending;
        drive_mcu_inputs(mcu);
    }
}

static void drive_mailbox(X2000Mcu *s)
{
    qemu_set_irq(s->mailbox, s->clock_on &&
                 (s->dmint & DMINT_N_IP) && !(s->dmint & DMINT_N_IMSK));
}

static void change_reset(CPUState *cs, run_on_cpu_data data)
{
    X2000Mcu *s = mcu;

    if (data.host_int) {
        uint32_t sticky = s->cpu->env.CP0_Status & (BIT(26) | BIT(25));

        resettable_assert_reset(OBJECT(cs), RESET_TYPE_COLD);
        s->cpu->env.CP0_Status |= sticky;
        cs->halted = true;
        s->gated_wait = false;
    } else {
        resettable_release_reset(OBJECT(cs), RESET_TYPE_COLD);
        cs->halted = !s->clock_on;
    }
    drive_mcu_inputs(s);
}

static void mcu_set_reset(X2000Mcu *s, bool asserted)
{
    if (s->in_reset != asserted) {
        s->in_reset = asserted;
        run_on_cpu(CPU(s->cpu), change_reset, RUN_ON_CPU_HOST_INT(asserted));
    }
}

static void change_clock(CPUState *cs, run_on_cpu_data data)
{
    X2000Mcu *s = mcu;

    if (!data.host_int) {
        s->gated_wait = cs->halted && !s->in_reset;
        cs->halted = true;
    } else {
        cs->halted = s->in_reset || s->gated_wait;
    }
    drive_mcu_inputs(s);
    drive_mailbox(s);
}

void x2000_mcu_set_clock(bool enabled)
{
    if (mcu && mcu->clock_on != enabled) {
        mcu->clock_on = enabled;
        run_on_cpu(CPU(mcu->cpu), change_clock, RUN_ON_CPU_HOST_INT(enabled));
    }
}

static uint64_t pdma_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Mcu *s = mcu;

    switch (off) {
    case DMAC:   return s->dmac;
    case DMACP:  return s->dmacp;
    case DSIRQP: return s->dsirqp;
    case DSIRQM: return s->dsirqm;
    case DCIRQP: return channel_pending(s);
    case DCIRQM: return s->dcirqm;
    case DMCS:
        return s->dmcs | (s->in_reset ? 1 : 0) |
               ((!s->in_reset && !s->cpu->env.xburst0_faulted &&
                 (s->clock_on ? CPU(s->cpu)->halted :
                                   s->gated_wait)) ? BIT(31) : 0);
    case DMNMB:  return s->dmnmb;
    case DMSMB:  return 0;
    case DMINT:  return s->dmint;
    }
    if (off < 0x400 && (off & 31) == 0x14) {
        return (s->tie & BIT(off >> 5)) ? BIT(1) : 0;
    }
    qemu_log_mask(LOG_UNIMP, "x2000-pdma: read +0x%" HWADDR_PRIx "\n", off);
    return 0;
}

static void pdma_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Mcu *s = mcu;
    bool local = opaque == &s->mcu_regs;

    switch (off) {
    case DMCS:
        if (v & BIT(3)) {
            qemu_log_mask(LOG_UNIMP, "x2000-pdma: security call\n");
        }
        /* BCH status applies only to the special raw NAND channels. */
        s->dmcs = v & DMCS_SC_OFF;
        if ((v & 1) && !s->in_reset) {
            /* V0.136 MCU reset clears a pending normal mailbox IRQ
             * while preserving the latched MCU-written data word.
             */
            s->dmint &= ~DMINT_N_IP;
            drive_mailbox(s);
        }
        mcu_set_reset(s, v & 1);
        return;
    case DMNMB:
        /* The normal mailbox carries MCU-to-host data. */
        if (!local) {
            return;
        }
        s->dmnmb = v;
        s->dmint |= DMINT_N_IP;
        drive_mailbox(s);
        return;
    case DMSMB:
        /* Security mailbox writes are inhibited in normal mode. */
        return;
    case DMINT:
        /* Pending is set by a mailbox write and cleared by writing zero.
         * The Q2 ignores normal mask changes while the MCU is held in reset.
         */
        s->dmint = (s->dmint & v & DMINT_N_IP) |
                   ((s->in_reset ? s->dmint : v) & DMINT_N_IMSK) |
                   DMINT_S_IMSK;
        drive_mailbox(s);
        return;
    case DMAC:   s->dmac = v & 0xf83f0003; break;
    case DMACP:  s->dmacp = v; break;
    case DSIRQP: if (local) { s->dsirqp = v; } break;
    case DSIRQM: if (local) { s->dsirqm = v; } break;
    case DCIRQM: if (local) { s->dcirqm = v; } break;
    case DCIRQP: return;
    default:
        if (off < 0x400 && (off & 31) == 0x14) {
            s->tie = deposit32(s->tie, off >> 5, 1, (v >> 1) & 1);
            if (!(v & ~3U)) {
                break;
            }
        }
        qemu_log_mask(LOG_UNIMP, "x2000-pdma: write +0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", off, v);
        return;
    }
    drive_mcu_inputs(s);
}

static const MemoryRegionOps pdma_ops = {
    .read = pdma_read,
    .write = pdma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mcu_reset(void *opaque)
{
    X2000Mcu *s = opaque;

    s->cpu->env.CP0_Status &= ~(BIT(25) | BIT(26));
    s->clock_on = false;
    s->dmcs = 0;
    s->dmnmb = s->dmac = s->dmacp = s->tie = s->dsirqp = 0;
    s->dmint = DMINT_S_IMSK | DMINT_N_IMSK;
    s->dcirqm = s->dsirqm = UINT32_MAX;
    mcu_set_reset(s, true);
    drive_mailbox(s);
    drive_mcu_inputs(s);
}

void x2000_mcu_create(MachineState *ms, MemoryRegion *sysmem, X2000Intc *intc,
                      unsigned wait_irq_insns)
{
    X2000Mcu *s = g_new0(X2000Mcu, 1);
    DeviceState *dev = qdev_new(MIPS_CPU_TYPE_NAME("XBurst0"));
    Clock *clk = clock_new(OBJECT(ms), "mcu-refclk");

    clock_set_hz(clk, 240000000);
    memory_region_init(&s->bus, OBJECT(ms), "xburst0.address-space", UINT32_MAX + 1ULL);
    /* The MCU uses physical SoC addresses (including LPDDR), per libbare
     * CORE_MCU x2000.h. Route through the system bus so DDR self-refresh
     * and peripheral models see these accesses. */
    memory_region_init_alias(&s->soc, OBJECT(ms), "xburst0.soc", sysmem, 0,
                             512 * MiB);
    memory_region_add_subregion(&s->bus, 0, &s->soc);
    memory_region_init_ram(&s->ram, NULL, "x2000.pdma-tcsm", 32 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, PDMA_TCSM, &s->ram);
    memory_region_init_alias(&s->local_ram, OBJECT(ms), "xburst0.local-tcsm",
                             &s->ram, 0, 32 * KiB);
    memory_region_add_subregion(&s->bus, MCU_TCSM, &s->local_ram);
    memory_region_init_io(&s->host_regs, OBJECT(ms), &pdma_ops, &s->host_regs,
                          "x2000.pdma", 0x1040);
    memory_region_add_subregion(sysmem, PDMA_BASE, &s->host_regs);
    memory_region_init_io(&s->mcu_regs, OBJECT(ms), &pdma_ops, &s->mcu_regs,
                          "xburst0.pdma", 0x1040);
    memory_region_add_subregion_overlap(&s->bus, PDMA_BASE, &s->mcu_regs, 1);

    object_property_set_link(OBJECT(dev), "memory", OBJECT(&s->bus), &error_abort);
    object_property_set_bool(OBJECT(dev), "start-powered-off", true, &error_abort);
    qdev_connect_clock_in(dev, "clk-in", clk);
    s->cpu = MIPS_CPU(dev);
    s->cpu->env.xburst0_wait_irq_insns = wait_irq_insns;
    qdev_realize(dev, NULL, &error_abort);
    cpu_mips_irq_init_cpu(s->cpu);
    s->mailbox = x2000_intc_irq(intc, 5);
    mcu = s;
    /* The machine reset handler runs after CPU threads are created. */
    qemu_register_reset(mcu_reset, s);
}
