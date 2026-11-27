/*
 * Ingenic X2000 clock and power management (CPM) at 0x10000000.
 *
 * Raw NAND boots keep the modeled pre-SPL reset values; the SPL executes and
 * programs its own tree. Direct kernel boots replay the stable SPL handoff.
 * Clock dividers report not-busy immediately. PLL fields (vendor ingenic_v1_pll_recalc_rate,
 * upstream x2000-cgu.c): M [28:20] + 1, N [19:14] + 1, OD [13:11] indexing
 * {-, 2, 4, 8, 16, 32, 64}; rate = EXCLK / (N * OD) * M * 2.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "x2000.h"
#include "hw/char/serial.h"
#include "hw/core/cpu.h"

#define CPM_CPCCR   0x00
#define CPM_LCR     0x04
#define CPM_CPPCR   0x0c
#define CPM_CPAPCR  0x10
#define CPM_CPMPCR  0x14
#define CPM_CPEPCR  0x18
#define CPM_CLKGR0  0x20
#define CPM_CLKGR1  0x28
#define CPM_DDRCDR  0x2c
#define CPM_CPCSR   0xd4

#define PLL(m, n, od)   (((m) - 1) << 20 | ((n) - 1) << 14 | (od) << 11 | \
                         1 << 3 | 1)

/* Clock availability is independent of whether a core, wire or bus is busy. */
enum {
    CLOCK_APLL, CLOCK_MPLL, CLOCK_EPLL, CLOCK_CPU, CLOCK_L2,
    CLOCK_AHB0, CLOCK_AHB2, CLOCK_PCLK, CLOCK_DDR, CLOCK_LCD,
    CLOCK_SFC, CLOCK_MSC0, CLOCK_MSC1, CLOCK_MSC2, CLOCK_I2S0,
    CLOCK_I2S1, CLOCK_I2S2, CLOCK_I2S3, CLOCK_COUNT,
};

typedef struct {
    uint64_t hz;
    int64_t nonzero_ns;
    double cycles;
} ClockExposure;

typedef struct {
    MemoryRegion mr;
    qemu_irq soft_irq;
    uint32_t reg[0x400];
    ClockExposure exposure[CLOCK_COUNT];
    int64_t exposure_at_ns;
} X2000Cpm;

/*
 * Only integer divider registers expose bit 28 as busy. USBPCR/PCR1,
 * scratch, power-switch and fractional-audio registers do not. SDK and
 * upstream x2000-cgu.c register map; divider completion remains immediate.
 */
static bool cpm_integer_cdr(hwaddr off)
{
    switch (off) {
    case 0x2c: case 0x30: case 0x4c: case 0x50: case 0x54:
    case 0x58: case 0x5c: case 0x64: case 0x68: case 0x6c:
    case 0x74: case 0x78: case 0xa4: case 0xa8: case 0xdc:
        return true;
    }
    return false;
}

static X2000Cpm *the_cpm;

static SerialState *uarts[10];

/* The external wake controller has a dedicated, active-low clock gate.
 * Stock enables CLKGR1[26] only around system sleep. Per-core IRQ routing
 * remains independent of that external bank while running or in IDLE_PD. */
bool x2000_cpm_sleep_selected(void)
{
    return the_cpm && (the_cpm->reg[0x04 >> 2] & 3) == 1;
}

bool x2000_cpm_wake_intc_enabled(void)
{
    return the_cpm && !(the_cpm->reg[0x28 >> 2] & BIT(26));
}

bool x2000_cpm_deep_sleep(void)
{
    uint32_t opcr = the_cpm->reg[0x24 >> 2];
    uint32_t cpccr = the_cpm->reg[CPM_CPCCR >> 2];
    uint32_t required = BIT(30) | BIT(22) | BIT(21) | BIT(20) | BIT(3) | BIT(2);
    /* X2000 vendor O1SE controls EXCLK retention in SLEEP. Both settings
     * are legal; keeping EXCLK does not turn SLEEP into running/IDLE.
     * Actual oscillator stop/start timing is not modeled here.
     */
    uint32_t cleared = BIT(31) | BIT(26);
    return (the_cpm->reg[0x04 >> 2] & 3) == 1 &&
           (opcr & (required | cleared)) == required &&
           (cpccr & 15) == ((cpccr >> 4) & 15);
}


bool x2000_cpm_cpu_idle_pd(void)
{
    uint32_t opcr = the_cpm->reg[0x24 >> 2];
    uint32_t cpccr = the_cpm->reg[CPM_CPCCR >> 2];

    /* Stock soc_pm_idle_pd_config: IDLE_PD is independent of DDR sleep.
     * CPU/L2 dividers must agree before CPU power-down, as in cpu_sleep.
     * Retention voltages and transition timing remain outside this model.
     */
    return (the_cpm->reg[0x04 >> 2] & 3) == 2 &&
           (opcr & (BIT(30) | BIT(31))) == BIT(30) &&
           (cpccr & 15) == ((cpccr >> 4) & 15);
}


bool x2000_cpm_ddr_reset_wake(void)
{
    /* CPU reset eligibility is separate from manual DDR/PHY shutdown.
     * IDLE_PD keeps DDR available in the ordinary CPU-only case, but SRAM
     * code can also shut DDR down explicitly before its CPU WAIT.
     * DDR's own complete handshake remains a separate prerequisite.
     * No analogue retention/timing or physical success is inferred here.
     */
    return x2000_cpm_deep_sleep() || x2000_cpm_cpu_idle_pd();
}


void x2000_cpm_uart_register(unsigned n, SerialState *s)
{
    uarts[n] = s;
}

static void cpm_uart_update(void)
{
    for (unsigned n = 0; n < ARRAY_SIZE(uarts); n++) {
        unsigned reg = n < 3 ? 0x20 : 0x28;
        unsigned bit = n < 3 ? n + 14 : n + 13;

        if (uarts[n]) {
            serial_set_clock_enabled(uarts[n],
                                     !(the_cpm->reg[reg >> 2] & BIT(bit)));
        }
    }
}

uint64_t x2000_cpm_i2c_hz(unsigned n)
{
    unsigned reg = n < 4 ? 0x20 : 0x28;
    unsigned bit = n < 4 ? 7 + n : n - 4;

    return the_cpm->reg[reg >> 2] & BIT(bit) ? 0 : x2000_cpm_pclk_hz();
}

uint64_t x2000_cpm_ost_hz(void)
{
    return !the_cpm || !(the_cpm->reg[0x20 >> 2] & BIT(20)) ?
           X2000_EXT_HZ : 0;
}

/* Vendor clk-x2000.c calls OPCR[2] mux_wdt. It is independent of the
 * RTC seconds-counter input. Q2's awake counter excludes fixed32768Hz
 * at selector0 and agrees with EXCLK/512; do not retime rtc.c here.
 */
uint64_t x2000_cpm_wdt_rtc_hz(void)
{
    return the_cpm && (the_cpm->reg[0x24 >> 2] & BIT(2)) ?
           32768 : X2000_EXT_HZ / 512;
}

bool x2000_cpm_usb_reset(void)
{
    return the_cpm->reg[0xc4 >> 2] & BIT(12);
}

bool x2000_cpm_usb_enabled(void)
{
    return !(the_cpm->reg[0x20 >> 2] & BIT(3)) &&
           (the_cpm->reg[0x24 >> 2] & BIT(7)) &&
           !(the_cpm->reg[0x24 >> 2] & BIT(23)) &&
           !(the_cpm->reg[0x3c >> 2] & BIT(22)) &&
           !(the_cpm->reg[0x48 >> 2] & BIT(21)) &&
           !x2000_cpm_usb_reset();
}

/* LCD mux/divider and PLL fields from x2000-cgu.c; gates are active low. */
static uint64_t cpm_pll_hz(unsigned reg)
{
    uint32_t v = the_cpm->reg[reg >> 2];
    unsigned od = (v >> 11) & 7;
    unsigned mask = reg == CPM_CPAPCR ? 0x1ff : 0x3ff;
    unsigned bypass = reg == CPM_CPAPCR ? 30 :
                      reg == CPM_CPMPCR ? 28 : 26;

    if (the_cpm->reg[CPM_CPPCR >> 2] & (1U << bypass)) {
        return 24000000;
    }

    if (!(v & 1) || !od || od == 7) {
        return 0;
    }
    return muldiv64(48000000, ((v >> 20) & mask) + 1,
                     (((v >> 14) & 0x3f) + 1) * (1U << od));
}

/* SDK clk-x2000.c: one-bit SCLKA/EPLL mux, fractional M/N and
 * separate active-low I2S gates. Include the audio bus gate here because
 * this helper supplies the effective clock for audio-engine progress.
 */
bool x2000_cpm_audio_enabled(void)
{
    return !(the_cpm->reg[0x20 >> 2] & BIT(11));
}

uint64_t x2000_cpm_i2s_hz(hwaddr cdr)
{
    uint32_t v = the_cpm->reg[cdr >> 2];
    uint32_t m = (v >> 20) & 0x1ff, n = v & 0xfffff;
    uint64_t parent;
    unsigned gate;

    switch (cdr) {
    case 0x60: gate = 8; break;
    case 0x7c: gate = 9; break;
    case 0x84: gate = 10; break;
    case 0x8c: gate = 11; break;
    default: return 0;
    }
    if (!n || !(v & (1U << 29)) ||
        (the_cpm->reg[0x20 >> 2] & (1U << 11)) ||
        (the_cpm->reg[0x28 >> 2] & (1U << gate))) {
        return 0;
    }
    if (v & (1U << 30)) {
        parent = cpm_pll_hz(CPM_CPEPCR);
    } else {
        switch (the_cpm->reg[CPM_CPCCR >> 2] >> 30) {
        case 1: parent = 24000000; break;
        case 2: parent = cpm_pll_hz(CPM_CPAPCR); break;
        default: return 0;
        }
    }
    return muldiv64(parent, m, n);
}

static uint64_t cpm_sclka_hz(uint32_t cpccr)
{
    switch (cpccr >> 30) {
    case 1: return X2000_EXT_HZ;
    case 2: return cpm_pll_hz(CPM_CPAPCR);
    default: return 0;
    }
}

/* CPU, AHB0, AHB2/APB and DDR share this selector encoding. */
static uint64_t cpm_mux_hz(uint32_t cpccr, unsigned select)
{
    switch (select) {
    case 1: return cpm_sclka_hz(cpccr);
    case 2: return cpm_pll_hz(CPM_CPMPCR);
    default: return 0;
    }
}

uint64_t x2000_cpm_pclk_hz(void)
{
    uint32_t v = the_cpm->reg[CPM_CPCCR >> 2];

    if (the_cpm->reg[CPM_CLKGR0 >> 2] & BIT(28)) {
        return 0;
    }
    return cpm_mux_hz(v, (v >> 24) & 3) / (((v >> 16) & 15) + 1);
}

/* SFC divides its input by four. All MSC CGUs divide by 4 * (CDR + 1),
 * matching the stock Q2 tables and the measured MSC2 clock sweep. */
uint64_t x2000_cpm_storage_hz(int msc)
{
    unsigned cdr = msc == 0 ? 0x68 : msc == 1 ? 0xa4 :
                   msc == 2 ? 0xa8 : 0x74;
    unsigned gate_reg = msc == 2 ? 0x28 : 0x20;
    unsigned gate_bit = msc == 2 ? 25 : msc < 0 ? 2 : msc + 4;
    uint32_t v = the_cpm->reg[cdr >> 2];
    uint64_t parent;

    if ((v & BIT(27)) || (the_cpm->reg[gate_reg >> 2] & BIT(gate_bit))) {
        return 0;
    }
    switch (v >> 30) {
    case 0:
        switch (the_cpm->reg[CPM_CPCCR >> 2] >> 30) {
        case 1:
            parent = X2000_EXT_HZ;
            break;
        case 2:
            parent = cpm_pll_hz(CPM_CPAPCR);
            break;
        default: return 0;
        }
        break;
    case 1:
        parent = cpm_pll_hz(CPM_CPMPCR);
        break;
    case 2:
        parent = msc < 0 ? cpm_pll_hz(CPM_CPEPCR) :
                 (the_cpm->reg[0x68 >> 2] & BIT(21)) ? X2000_EXT_HZ : 0;
        break;
    default: return 0;
    }
    return parent / (4 * ((v & 255) + 1));
}

uint64_t x2000_cpm_lcd_hz(void)
{
    uint32_t v = the_cpm->reg[0x64 >> 2];
    uint64_t parent;

    if ((v & (1U << 27)) || (the_cpm->reg[0x20 >> 2] & (1U << 23))) {
        return 0;
    }
    switch (v >> 30) {
    case 0:
        switch (the_cpm->reg[CPM_CPCCR >> 2] >> 30) {
        case 1: parent = 24000000; break;
        case 2: parent = cpm_pll_hz(CPM_CPAPCR); break;
        default: return 0;
        }
        break;
    case 1: parent = cpm_pll_hz(CPM_CPMPCR); break;
    case 2: parent = 24000000; break;
    default: return 0;
    }
    return parent / ((v & 0xff) + 1);
}

static void cpm_exposure_account(X2000Cpm *s, int64_t now)
{
    int64_t dt = now - s->exposure_at_ns;

    if (dt > 0) {
        for (unsigned i = 0; i < CLOCK_COUNT; i++) {
            ClockExposure *clock = &s->exposure[i];
            if (clock->hz) {
                clock->nonzero_ns += dt;
                clock->cycles += clock->hz * (dt / 1e9);
            }
        }
    }
    s->exposure_at_ns = now;
}

static void cpm_exposure_update(X2000Cpm *s)
{
    uint32_t cpccr = s->reg[CPM_CPCCR >> 2];
    uint32_t gates = s->reg[CPM_CLKGR0 >> 2];
    uint32_t ddr = s->reg[CPM_DDRCDR >> 2];
    uint64_t cpu_parent = cpm_mux_hz(cpccr, (cpccr >> 28) & 3);
    uint64_t ahb0_parent = cpm_mux_hz(cpccr, (cpccr >> 26) & 3);
    uint64_t ahb2_parent = cpm_mux_hz(cpccr, (cpccr >> 24) & 3);

    s->exposure[CLOCK_APLL].hz = cpm_pll_hz(CPM_CPAPCR);
    s->exposure[CLOCK_MPLL].hz = cpm_pll_hz(CPM_CPMPCR);
    s->exposure[CLOCK_EPLL].hz = cpm_pll_hz(CPM_CPEPCR);
    s->exposure[CLOCK_CPU].hz = cpu_parent / ((cpccr & 15) + 1);
    s->exposure[CLOCK_L2].hz = cpu_parent / (((cpccr >> 4) & 15) + 1);
    x2000_power_cpu_rate(s->exposure[CLOCK_CPU].hz, s->exposure[CLOCK_L2].hz);
    s->exposure[CLOCK_AHB0].hz = gates & BIT(29) ? 0 :
        ahb0_parent / (((cpccr >> 8) & 15) + 1);
    s->exposure[CLOCK_AHB2].hz = ahb2_parent / (((cpccr >> 12) & 15) + 1);
    s->exposure[CLOCK_PCLK].hz = x2000_cpm_pclk_hz();
    s->exposure[CLOCK_DDR].hz = (ddr & BIT(27)) || (gates & BIT(31)) ? 0 :
        cpm_mux_hz(cpccr, ddr >> 30) / ((ddr & 15) + 1);
    s->exposure[CLOCK_LCD].hz = x2000_cpm_lcd_hz();
    s->exposure[CLOCK_SFC].hz = x2000_cpm_storage_hz(-1);
    for (int i = 0; i < 3; i++) {
        s->exposure[CLOCK_MSC0 + i].hz = x2000_cpm_storage_hz(i);
    }
    static const hwaddr audio_cdr[] = { 0x60, 0x7c, 0x84, 0x8c };
    for (unsigned i = 0; i < G_N_ELEMENTS(audio_cdr); i++) {
        s->exposure[CLOCK_I2S0 + i].hz = x2000_cpm_i2s_hz(audio_cdr[i]);
    }
}

void x2000_cpm_exposure_json(GString *out)
{
    static const char *const names[CLOCK_COUNT] = {
        "apll", "mpll", "epll", "cpu", "l2cache", "ahb0", "ahb2", "pclk",
        "ddr", "lcd", "sfc_wire", "msc0_wire", "msc1_wire", "msc2_wire",
        "i2s0", "i2s1", "i2s2", "i2s3",
    };
    X2000Cpm *s = the_cpm;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    cpm_exposure_account(s, now);
    g_string_append_printf(out, "{\"schema\":1,\"time_ns\":%" PRId64
                           ",\"cpccr\":%u,\"clkgr0\":%u,\"clkgr1\":%u"
                           ",\"ddrcdr\":%u,\"lcr\":%u,\"clocks\":{",
                           now, s->reg[CPM_CPCCR >> 2], s->reg[CPM_CLKGR0 >> 2],
                           s->reg[CPM_CLKGR1 >> 2], s->reg[CPM_DDRCDR >> 2],
                           s->reg[CPM_LCR >> 2]);
    for (unsigned i = 0; i < CLOCK_COUNT; i++) {
        ClockExposure *clock = &s->exposure[i];
        g_string_append_printf(out, "%s\"%s\":{\"hz\":%" PRIu64
                               ",\"nonzero_ns\":%" PRId64
                               ",\"cycles\":%.17g}",
                               i ? "," : "", names[i], clock->hz,
                               clock->nonzero_ns, clock->cycles);
    }
    g_string_append(out, "},\"ddr_controller\":");
    x2000_ddr_exposure_json(out, now);
    g_string_append_c(out, '}');
}

/* Opt-in attribution for the two system-sleep controls. Register values and
 * the executing address only; no guest data/configuration. No trace work when
 * disabled, and no change to register reads, writes or transition semantics.
 */
static void cpm_pm_trace(const char *operation, hwaddr off, uint32_t value)
{
    if ((off == 0x04 || off == 0x24) && qemu_loglevel_mask(LOG_UNIMP)) {
        uint64_t pc = current_cpu ? CPU_GET_CLASS(current_cpu)->get_pc(current_cpu) : 0;
        qemu_log("Q2_CPM_PM op=%s off=0x%02" HWADDR_PRIx
                 " value=0x%08x pc=0x%016" PRIx64 "\n",
                 operation, off, value, pc);
    }
}

static uint64_t cpm_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Cpm *s = opaque;

    cpm_pm_trace("read", off, s->reg[off >> 2]);
    switch (off) {
    case CPM_CPCSR:
        /*
         * No divider change in progress (bits 2:0 clear) and the four clock
         * mux switches settled (bits 31:28 set): the vendor SPL polls for
         * (CPCSR & 0xf0000007) == 0xf0000000 after writing CPCCR (Q2 SPL
         * 0xb24024ec, read-only dump 2026-11-01).
         */
        return 0xf0000000;
    }
    if (cpm_integer_cdr(off)) {
        return s->reg[off >> 2] & ~(1 << 28);   /* *CDR never busy */
    }
    return s->reg[off >> 2];
}

static void cpm_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Cpm *s = opaque;

    /* Finish the old-rate interval before changing a playback clock/gate. */
    x2000_audio_sync();
    x2000_wdt_clock_update();
    x2000_ost_clock_update();
    x2000_i2c_clock_update();
    x2000_sfc_clock_update();
    x2000_msc_clock_update();
    switch (off) {
    case CPM_CPAPCR:
    case CPM_CPMPCR:
    case CPM_CPEPCR:
        /* A PLL locks as soon as it is enabled. */
        v = (v & 1) ? v | (1 << 3) : v & ~(1 << 3);
        break;
    case 0xbc:  /* CPM_SFTINT */
        v &= 1;
        break;
    case CPM_CPCCR:
        /*
         * Divider busy status completes immediately. CE_CPU is a
         * read/write control which Linux verifies before restoring it.
         * Retain the existing immediate-clear behavior for the other
         * change enables.
         */
        v &= ~(3 << 20);
        break;
    }
    if (s->reg[off >> 2] != v) {
        qemu_log_mask(LOG_UNIMP, "x2000-cpm: +0x%02" HWADDR_PRIx " = 0x%08"
                      PRIx64 "\n", off, v);
    }
    cpm_pm_trace("write", off, v);
    if (s->reg[off >> 2] != v) {
        s->reg[off >> 2] = v;
        switch (off) {
        case CPM_CPCCR: case CPM_CPPCR:
        case CPM_CPAPCR: case CPM_CPMPCR: case CPM_CPEPCR:
        case CPM_CLKGR0: case CPM_CLKGR1: case CPM_DDRCDR:
        case 0x60: case 0x64: case 0x68: case 0x74:
        case 0x7c: case 0x84: case 0x8c: case 0xa4: case 0xa8:
            cpm_exposure_account(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
            cpm_exposure_update(s);
            break;
        }
    }
    if (off == 0x20) {
        x2000_mcu_set_clock(!(v & BIT(21)));
    } else if (off == 0x28) {
        x2000_intc_mcu_refresh();
    } else if (off == 0xbc) {
        qemu_set_irq(s->soft_irq, v & 1);
    }
    cpm_uart_update();
    x2000_usb_clock_update();
    x2000_audio_sync();
    x2000_wdt_clock_update();
    x2000_ost_clock_update();
    x2000_i2c_clock_update();
    x2000_sfc_clock_update();
    x2000_msc_clock_update();
    x2000_ccu_refresh();
}

static const MemoryRegionOps cpm_ops = {
    .read = cpm_read,
    .write = cpm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void cpm_reset(void *opaque)
{
    X2000Cpm *s = opaque;

    cpm_exposure_account(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    memset(s->reg, 0, sizeof(s->reg));
    qemu_set_irq(s->soft_irq, 0);
    /* Keep the unused PDMA/MCU clock gated at Q2 boot. */
    s->reg[0x20 >> 2] = BIT(21);

    /* 1200 MHz = 24 MHz / (1 * 2) * 50 * 2 */
    s->reg[CPM_CPAPCR >> 2] = PLL(50, 1, 1);
    s->reg[CPM_CPMPCR >> 2] = PLL(50, 1, 1);
    s->reg[CPM_CPEPCR >> 2] = PLL(50, 1, 1);
    /*
     * SCLK_A = APLL, CPU from SCLK_A, AHB0 and AHB2/APB from MPLL;
     * CPU /1, L2 /2, AHB0 /5, AHB2 /5, PCLK /10.
     */
    s->reg[CPM_CPCCR >> 2] = 2u << 30 | 1u << 28 | 2u << 26 | 2u << 24 |
                             9 << 16 | 4 << 12 | 4 << 8 | 1 << 4 | 0;
    cpm_exposure_update(s);
}

/* Board BootROM/loader handoff, deliberately separate from SoC reset defaults.
 * Same stock SPL bytes and the unchanged normal kernel preserve these bits.
 * Leased read-only Q2 snapshots: LCR=00001f00, OPCR=00701580; Linux manages
 * USB SPENDN(7) itself. Do not infer timing units or analogue lock behavior.
 * This is called only at machine boot, never at a CCU CPU-reset wake.
 */
void x2000_cpm_bootrom_handoff(void)
{
    the_cpm->reg[0x04 >> 2] |= 0x00001f00;
    the_cpm->reg[0x24 >> 2] |= 0x00701500;
    cpm_pm_trace("handoff", 0x04, the_cpm->reg[0x04 >> 2]);
    cpm_pm_trace("handoff", 0x24, the_cpm->reg[0x24 >> 2]);
}

/*
 * The direct-kernel path skips the SPL. Use its exact settled readbacks,
 * verified from the vendor SPL stores/lock wait and stock NAND boot trace.
 * EPLL is enabled at handoff; the unused-clock policy in Linux may disable
 * it later. Keep the drivers' runtime gates and peripheral CDRs separate.
 */
void x2000_cpm_spl_handoff(void)
{
    X2000Cpm *s = the_cpm;

    cpm_exposure_account(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    s->reg[CPM_CPAPCR >> 2] = 0x03100869;
    s->reg[CPM_CPMPCR >> 2] = 0x07c04849;
    s->reg[CPM_CPEPCR >> 2] = 0x03101869;
    s->reg[CPM_CPCCR >> 2] = 0x9a094410;
    s->reg[CPM_DDRCDR >> 2] = 0xa0000001;
    cpm_exposure_update(s);
}

void x2000_cpm_create(MemoryRegion *sysmem, qemu_irq soft_irq)
{
    X2000Cpm *s = the_cpm = g_new0(X2000Cpm, 1);

    s->soft_irq = soft_irq;
    cpm_reset(s);
    qemu_register_reset(cpm_reset, s);
    memory_region_init_io(&s->mr, NULL, &cpm_ops, s, "x2000.cpm", 0x1000);
    memory_region_add_subregion(sysmem, 0x10000000, &s->mr);
}
