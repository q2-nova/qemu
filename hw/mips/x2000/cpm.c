/*
 * Ingenic X2000 clock and power management (CPM) at 0x10000000.
 *
 * A register file preset to clocks the stock kernel accepts: APLL and MPLL at
 * 1200 MHz from the 24 MHz EXCLK, and their "stable" bits set. Clock dividers
 * report not-busy immediately. PLL fields (vendor ingenic_v1_pll_recalc_rate,
 * upstream x2000-cgu.c): M [28:20] + 1, N [19:14] + 1, OD [13:11] indexing
 * {-, 2, 4, 8, 16, 32, 64}; rate = EXCLK / (N * OD) * M * 2.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "x2000.h"

#define CPM_CPCCR   0x00
#define CPM_CPPCR   0x0c
#define CPM_CPAPCR  0x10
#define CPM_CPMPCR  0x14
#define CPM_CPEPCR  0x18
#define CPM_CPCSR   0xd4

#define PLL(m, n, od)   (((m) - 1) << 20 | ((n) - 1) << 14 | (od) << 11 | \
                         1 << 3 | 1)

typedef struct {
    MemoryRegion mr;
    uint32_t reg[0x400];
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

uint64_t x2000_cpm_pclk_hz(void)
{
    uint32_t v = the_cpm->reg[CPM_CPCCR >> 2];
    uint64_t parent;

    if (the_cpm->reg[0x20 >> 2] & BIT(28)) {
        return 0;
    }

    switch ((v >> 24) & 3) {
    case 1:
        switch (v >> 30) {
        case 1: parent = X2000_EXT_HZ; break;
        case 2: parent = cpm_pll_hz(CPM_CPAPCR); break;
        default: return 0;
        }
        break;
    case 2: parent = cpm_pll_hz(CPM_CPMPCR); break;
    default: return 0;
    }
    return parent / (((v >> 16) & 15) + 1);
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

static uint64_t cpm_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Cpm *s = opaque;

    switch (off) {
    case CPM_CPCSR:
        return 0;           /* no divider change in progress */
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
    switch (off) {
    case CPM_CPAPCR:
    case CPM_CPMPCR:
    case CPM_CPEPCR:
        /* A PLL locks as soon as it is enabled. */
        v = (v & 1) ? v | (1 << 3) : v & ~(1 << 3);
        break;
    case CPM_CPCCR:
        v &= ~(7 << 20);    /* change-enable bits complete at once */
        break;
    }
    if (s->reg[off >> 2] != v) {
        qemu_log_mask(LOG_UNIMP, "x2000-cpm: +0x%02" HWADDR_PRIx " = 0x%08"
                      PRIx64 "\n", off, v);
    }
    s->reg[off >> 2] = v;
    x2000_usb_clock_update();
    x2000_audio_sync();
    x2000_wdt_clock_update();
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

    memset(s->reg, 0, sizeof(s->reg));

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
}

void x2000_cpm_create(MemoryRegion *sysmem)
{
    X2000Cpm *s = the_cpm = g_new0(X2000Cpm, 1);

    cpm_reset(s);
    qemu_register_reset(cpm_reset, s);
    memory_region_init_io(&s->mr, NULL, &cpm_ops, s, "x2000.cpm", 0x1000);
    memory_region_add_subregion(sysmem, 0x10000000, &s->mr);
}
