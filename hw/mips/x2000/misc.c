/*
 * Small X2000 blocks: PWM, SADC and the TCU watchdog.
 *
 * PWM (0x134C0000, SDK pwm-ingenic-v2.c "ingenic,x2000-pwm"): CCFG0/1 +0x0/
 * +0x4 prescale, ENS/ENC/EN +0x10/+0x14/+0x18, UP +0x20 (latch new
 * waveform), BUSY +0x24, INITR +0x30 (idle level), WCFG n +0xB0 + 4n (high
 * count [31:16], low count [15:0]), OEN +0x300. Channel 0 is the backlight
 * (`/dev/jz_pwm`, "PC00"). The duty cycle each channel outputs is kept for
 * the power model.
 *
 * SADC (0x10070000, stock soc_adc.ko): ADENA +0x00 (bits 5:0 start channel,
 * 9 repeat, 14 power optimise, 15 power down), +0x04 soft reset, +0x08
 * interrupt mask, +0x0C status (bit per channel, write 1 to clear), results
 * two 10-bit channels per word at +0x10 (ch 0, 1), +0x14 (2, 3), +0x18
 * (4, 5); +0x20-0x28 clock and timing. Conversions finish at once with the
 * value set by x2000_sadc_set (default 0). Which inputs the Q2 wires to the
 * channels is unknown.
 *
 * Watchdog (TCU 0x10002000, SDK ingenic_wdt.h): TDR +0x0 compare, TCER +0x4
 * bit 0 enable, TCNT +0x8 counter, TCSR +0xC (bits 2:0 clock: 1 PCLK, 2 RTC,
 * 4 EXT; bits 5:3 prescale 4^n). The counter running into TDR resets the
 * machine, which is also how the stock kernel reboots.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "qemu/timer.h"
#include "system/runstate.h"
#include "x2000.h"

/* PWM */

#define PWM_NCH 16

typedef struct {
    MemoryRegion mr;
    uint32_t reg[0x400 / 4];
    uint32_t en;
    uint32_t wcfg[PWM_NCH];     /* latched by UP */
} X2000Pwm;

static X2000Pwm *the_pwm;
static int pw_backlight = -1;

double x2000_backlight_duty(void)
{
    /* The stock endpoint path changes PC00 from PWM to GPIO constant output. */
    int gpio = x2000_gpio_output_level(2, 0);

    if (gpio >= 0) {
        return gpio;
    }
    /* PC00 function 0 is PWM0; inputs and other mux functions don't drive it. */
    return x2000_gpio_function(2, 0) == 0 ? x2000_pwm_duty(0) : 0;
}

static void pwm_power(void)
{
    double duty = x2000_backlight_duty();

    x2000_power_set_duty(pw_backlight, duty, x2000_power_param("backlight_full_ma"));
    x2000_dpu_backlight_changed();
}

void x2000_pwm_gpio_changed(void)
{
    if (the_pwm) {
        pwm_power();
    }
}

static uint64_t pwm_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Pwm *s = opaque;

    switch (off) {
    case 0x18:
        return s->en;
    case 0x24:
        return 0;
    }
    return s->reg[off >> 2];
}

static void pwm_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Pwm *s = opaque;

    switch (off) {
    case 0x10:
        s->en |= v;
        break;
    case 0x14:
        s->en &= ~v;
        break;
    case 0x20:
        for (int c = 0; c < PWM_NCH; c++) {
            if (v & (1u << c)) {
                s->wcfg[c] = s->reg[(0xb0 >> 2) + c];
            }
        }
        break;
    default:
        s->reg[off >> 2] = v;
    }
    pwm_power();
}

static const MemoryRegionOps pwm_ops = {
    .read = pwm_read,
    .write = pwm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Fraction of time channel c drives high, 0..1. */
double x2000_pwm_duty(int c)
{
    X2000Pwm *s = the_pwm;
    if (!s || c < 0 || c >= PWM_NCH) {
        return 0;
    }
    uint32_t high = s->wcfg[c] >> 16, low = s->wcfg[c] & 0xffff;

    if (!(s->reg[0x300 >> 2] & (1u << c))) {
        return 0;
    }
    if (!(s->en & (1u << c))) {
        return (s->reg[0x30 >> 2] >> (c + 16)) & 1;
    }
    /* On the Q2 the display was dark at 100%; a register read on the
     * device had high=0/low=9375, differing from the provider's
     * predicted 9375/0. Stock avoids BOTH zero-phase cases via GPIO.
     * Conservatively hold initial level for an unrepresentable waveform;
     * low=0 electrical behavior remains a prediction to calibrate. This
     * is not a full PWM edge/timing model or a diagnosis of that mismatch.
     */
    if (!high || !low) {
        return (s->reg[0x30 >> 2] >> c) & 1;
    }
    return (double)high / (high + low);
}

void x2000_pwm_stats(GString *out, int c)
{
    X2000Pwm *s = the_pwm;
    uint32_t high = s->wcfg[c] >> 16, low = s->wcfg[c] & 0xffff;

    g_string_append_printf(out, "{\"channel\":%d,\"enabled\":%s,"
                           "\"output_enabled\":%s,\"high\":%u,\"low\":%u,"
                           "\"initial_high\":%s,\"idle_high\":%s,"
                           "\"phase_valid\":%s,\"duty\":%.9f,"
                           "\"backlight_duty\":%.9f}",
                           c, s->en & (1u << c) ? "true" : "false",
                           s->reg[0x300 >> 2] & (1u << c) ? "true" : "false",
                           high, low,
                           s->reg[0x30 >> 2] & (1u << c) ? "true" : "false",
                           s->reg[0x30 >> 2] & (1u << (c + 16)) ? "true" : "false",
                           high && low ? "true" : "false", x2000_pwm_duty(c),
                           x2000_backlight_duty());
}

/* SADC */

typedef struct {
    MemoryRegion mr;
    qemu_irq irq;
    uint32_t reg[0x40 / 4];
    uint16_t value[6];
} X2000Sadc;

static X2000Sadc *the_sadc;

static void sadc_update(X2000Sadc *s)
{
    qemu_set_irq(s->irq, s->reg[0x0c >> 2] & ~s->reg[0x08 >> 2] & 0x3f);
}

static void sadc_convert(X2000Sadc *s, uint32_t start)
{
    for (int c = 0; c < 6; c++) {
        if (start & (1u << c)) {
            /* soc_adc.ko's jump table maps AUX0/1, 2/3, 4/5 in order. */
            uint32_t *w = &s->reg[(0x10 >> 2) + c / 2];
            int shift = (c & 1) * 16;

            *w = (*w & ~(0x3ffu << shift)) | (s->value[c] << shift);
            s->reg[0x0c >> 2] |= 1u << c;
        }
    }
    sadc_update(s);
}

static uint64_t sadc_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Sadc *s = opaque;

    return off < sizeof(s->reg) ? s->reg[off >> 2] >> ((off & 3) * 8) : 0;
}

static void sadc_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Sadc *s = opaque;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = (UINT32_MAX >> ((4 - size) * 8)) << shift;

    if (off >= sizeof(s->reg)) {
        return;
    }
    v = (v << shift) & mask;
    off &= ~3;
    if (off == 0x0c) {
        s->reg[off >> 2] &= ~v;
        sadc_update(s);
        return;
    }
    s->reg[off >> 2] = (s->reg[off >> 2] & ~mask) | v;
    if (off == 0x00 && !(s->reg[0] & (1 << 15))) {
        sadc_convert(s, s->reg[0] & 0x3f);
    }
    sadc_update(s);
}

static const MemoryRegionOps sadc_ops = {
    .read = sadc_read,
    .write = sadc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* X2000 SDK v13 uses readw/writew ADENA and readb/writeb IRQ regs. */
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

void x2000_sadc_set(int channel, unsigned value)
{
    if (channel >= 0 && channel < 6) {
        the_sadc->value[channel] = MIN(value, 0x3ff);
    }
}

/* Watchdog */

#define WDT_STOP (1U << 16)
#define WDT_CLRZ (1U << 10)
#define WDT_PHASE_DEN (NANOSECONDS_PER_SECOND * 1024ULL)

typedef struct {
    MemoryRegion mr;
    QEMUTimer timer;
    uint32_t tdr, tcer, tcsr, stop;
    uint32_t count;
    uint64_t fraction;          /* partial tick, denominator WDT_PHASE_DEN */
    int64_t start_ns;
} X2000Wdt;

static X2000Wdt *the_wdt;

static uint64_t wdt_scaled_hz(X2000Wdt *s)
{
    unsigned div = (s->tcsr >> 3) & 7;
    uint64_t in;

    if (!(s->tcer & 1) || s->stop || div > 5) {
        return 0;
    }
    /* Multiple sources and reserved divisors are not defined by the SDK. */
    switch (s->tcsr & 7) {
    case 1: in = x2000_cpm_pclk_hz(); break;
    case 2: in = x2000_cpm_wdt_rtc_hz(); break;
    case 4: in = X2000_EXT_HZ; break;
    default: return 0;
    }
    /* Scale by the largest documented divisor to retain fractional Hz. */
    return in << (10 - 2 * div);
}

static void wdt_sync(X2000Wdt *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t hz = wdt_scaled_hz(s);
    uint64_t elapsed = now - s->start_ns;
    uint64_t lo, hi, previous;

    mulu64(&lo, &hi, elapsed, hz);
    previous = lo;
    lo += s->fraction;
    hi += lo < previous;
    s->fraction = divu128(&lo, &hi, WDT_PHASE_DEN);
    s->count += lo;
    s->start_ns = now;
}

static void wdt_rearm(X2000Wdt *s)
{
    uint64_t hz = wdt_scaled_hz(s);
    uint32_t full = s->tdr & 0xffff;
    uint32_t left = full > s->count ? full - s->count : 0;
    uint64_t remaining = left ? left * WDT_PHASE_DEN -
                               s->fraction : 0;

    if (!hz) {
        timer_del(&s->timer);
        return;
    }
    /* Round up: never reset before the selected counter tick. */
    timer_mod(&s->timer, s->start_ns + (remaining + hz - 1) / hz);
}

/* Called on both sides of CPM writes, preserving old-rate elapsed time. */
void x2000_wdt_clock_update(void)
{
    if (the_wdt) {
        wdt_sync(the_wdt);
        wdt_rearm(the_wdt);
    }
}

static void wdt_expire(void *opaque)
{
    qemu_log_mask(LOG_GUEST_ERROR, "x2000-wdt: watchdog reset\n");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static uint64_t wdt_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Wdt *s = opaque;

    wdt_sync(s);
    switch (off) {
    case 0x0: return s->tdr;
    case 0x4: return s->tcer;
    case 0x8: return s->count & 0xffff;
    case 0xc: return s->tcsr;
    case 0x1c: return s->stop;
    }
    return 0;
}

static void wdt_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Wdt *s = opaque;

    wdt_sync(s);
    switch (off) {
    case 0x0:
        /* Upper half is the SDK pretimeout compare; IRQ not modeled yet. */
        s->tdr = size == 2 ? (s->tdr & 0xffff0000) | (v & 0xffff) : v;
        break;
    case 0x4:
        s->tcer = v & 1;
        break;
    case 0x8:
        s->count = v & 0xffff;
        s->fraction = 0;
        break;
    case 0xc:
        s->tcsr = v & 0x3f;
        if (v & WDT_CLRZ) {
            s->count = 0;
            s->fraction = 0;
        }
        break;
    case 0x2c:
        s->stop |= v & WDT_STOP;
        break;
    case 0x3c:
        s->stop &= ~(v & WDT_STOP);
        break;
    }
    wdt_rearm(s);
}

static bool wdt_access_valid(void *opaque, hwaddr off, unsigned size,
                             bool is_write, MemTxAttrs attrs)
{
    /* Vendor uses byte TCER, halfword TCSR and word TDR/stop aliases. */
    return !(off & 3) && (size == 4 ||
           (size == 2 && off <= 0xc) || (size == 1 && off == 4));
}

static const MemoryRegionOps wdt_ops = {
    .read = wdt_read,
    .write = wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4,
               .accepts = wdt_access_valid },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void misc_reset(void *opaque)
{
    X2000Wdt *w = opaque;

    memset(the_pwm->reg, 0, sizeof(the_pwm->reg));
    memset(the_pwm->wcfg, 0, sizeof(the_pwm->wcfg));
    the_pwm->en = 0;
    pwm_power();
    memset(the_sadc->reg, 0, sizeof(the_sadc->reg));
    the_sadc->reg[0] = 1 << 15;
    sadc_update(the_sadc);
    w->tdr = w->tcer = w->tcsr = w->count = w->stop = 0;
    w->fraction = 0;
    w->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_del(&w->timer);
}

void x2000_misc_create(MemoryRegion *sysmem, qemu_irq sadc_irq)
{
    X2000Pwm *p = the_pwm = g_new0(X2000Pwm, 1);
    X2000Sadc *a = the_sadc = g_new0(X2000Sadc, 1);
    X2000Wdt *w = the_wdt = g_new0(X2000Wdt, 1);

    pw_backlight = x2000_power_component("backlight", "off", 0);
    memory_region_init_io(&p->mr, NULL, &pwm_ops, p, "x2000.pwm", 0x400);
    memory_region_add_subregion(sysmem, 0x134c0000, &p->mr);

    a->irq = sadc_irq;
    memory_region_init_io(&a->mr, NULL, &sadc_ops, a, "x2000.sadc", 0x40);
    memory_region_add_subregion(sysmem, 0x10070000, &a->mr);

    timer_init_ns(&w->timer, QEMU_CLOCK_VIRTUAL, wdt_expire, w);
    memory_region_init_io(&w->mr, NULL, &wdt_ops, w, "x2000.wdt", 0x40);
    memory_region_add_subregion(sysmem, 0x10002000, &w->mr);

    qemu_register_reset(misc_reset, w);
    misc_reset(w);
}
