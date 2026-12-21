/*
 * Ingenic X2000 RTC (0x10003000), SDK soc-x2000/include/soc/rtc.h and
 * stock ingenic_rtc_writel. Nominal 1 Hz counter, alarm and update IRQ.
 * WRDY and WEN model the 32.768 kHz write-domain synchronization delay;
 * oscillator selection/calibration and hibernate wake are not modeled.
 * Warm reset retains the battery-domain register state.
 */
#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "system/rtc.h"
#include "system/runstate.h"
#include "x2000.h"

#define RTC_RTCCR   0x00
#define RTC_RTCSR   0x04
#define RTC_RTCSAR  0x08
#define RTC_HCR     0x20
#define RTC_WENR    0x3c
#define RTC_ENABLE  (1U << 0)
#define RTC_AE      (1U << 2)
#define RTC_AIE     (1U << 3)
#define RTC_AF      (1U << 4)
#define RTC_UIE     (1U << 5)
#define RTC_UF      (1U << 6)
#define RTC_WRDY    (1U << 7)
#define RTC_FLAGS   (RTC_AF | RTC_UF)
/* X2000E 32.768 kHz RTC write-domain synchronization delays (virtual ns). */
#define RTC_WRDY_DELAY_NS  1200000
#define RTC_WEN_DELAY_NS   180000

typedef struct {
    MemoryRegion mr;
    QEMUTimer timer;
    qemu_irq irq;
    uint32_t reg[0x50 / 4];
    uint32_t seconds;
    uint64_t phase_ns;
    int64_t last_ns;
    int64_t wrdy_ready_ns;
    int64_t wen_ready_ns;
    bool write_enabled;
} X2000Rtc;

static void rtc_irq(X2000Rtc *s)
{
    uint32_t ctrl = s->reg[0];

    qemu_set_irq(s->irq, ((ctrl & RTC_AF) && (ctrl & RTC_AIE)) ||
                        ((ctrl & RTC_UF) && (ctrl & RTC_UIE)));
}

static void rtc_sync(X2000Rtc *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (s->reg[0] & RTC_ENABLE) {
        uint64_t elapsed = now - s->last_ns + s->phase_ns;
        uint64_t ticks = elapsed / NANOSECONDS_PER_SECOND;
        uint64_t distance = (uint32_t)(s->reg[RTC_RTCSAR >> 2] - s->seconds);

        s->phase_ns = elapsed % NANOSECONDS_PER_SECOND;
        if (ticks) {
            s->reg[0] |= RTC_UF;
            /* A compare already equal is next reached after the 32-bit
             * counter wraps. Compare on counter transitions, not reads.
             */
            if (!distance) {
                distance = 1ULL << 32;
            }
            if ((s->reg[0] & RTC_AE) && ticks >= distance) {
                s->reg[0] |= RTC_AF;
            }
            s->seconds += ticks;
        }
    }
    s->last_ns = now;
    rtc_irq(s);
}

static void rtc_rearm(X2000Rtc *s)
{
    if (s->reg[0] & RTC_ENABLE) {
        timer_mod(&s->timer, s->last_ns + NANOSECONDS_PER_SECOND - s->phase_ns);
    } else {
        timer_del(&s->timer);
    }
}

static void rtc_tick(void *opaque)
{
    X2000Rtc *s = opaque;

    rtc_sync(s);
    rtc_rearm(s);
}

static uint64_t rtc_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Rtc *s = opaque;
    int64_t now;

    rtc_sync(s);
    now = s->last_ns;
    switch (off) {
    case RTC_RTCCR:
        return s->reg[0] | (now >= s->wrdy_ready_ns ? RTC_WRDY : 0);
    case RTC_RTCSR:
        return s->seconds;
    case RTC_WENR:
        return s->reg[off >> 2] |
               ((s->write_enabled && now >= s->wen_ready_ns) ? 1U << 31 : 0);
    }
    return off < sizeof(s->reg) ? s->reg[off >> 2] : 0;
}

static void rtc_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Rtc *s = opaque;
    int64_t now;

    rtc_sync(s);
    now = s->last_ns;
    if (off == RTC_WENR) {
        if (now < s->wrdy_ready_ns) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "x2000.rtc: WENR write dropped while WRDY=0\n");
            return;
        }
        s->reg[off >> 2] = v & 0xffff;
        s->write_enabled = (v & 0xffff) == 0xa55a;
        s->wen_ready_ns = s->write_enabled ? now + RTC_WEN_DELAY_NS : 0;
        s->wrdy_ready_ns = now + RTC_WRDY_DELAY_NS;
        return;
    }
    if (off >= sizeof(s->reg)) {
        return;
    }
    if (!s->write_enabled || now < s->wen_ready_ns || now < s->wrdy_ready_ns) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "x2000.rtc: write to 0x%02" HWADDR_PRIx
                      " dropped (wen=%d wen_ready=%d wrdy=%d)\n",
                      off, s->write_enabled, now >= s->wen_ready_ns,
                      now >= s->wrdy_ready_ns);
        return;
    }
    s->write_enabled = false;
    s->wen_ready_ns = 0;
    s->wrdy_ready_ns = now + RTC_WRDY_DELAY_NS;
    switch (off) {
    case RTC_RTCCR:
        /* AF and 1HZ are write-zero-to-clear, WRDY is read-only. */
        s->reg[0] = (v & 0x2f) | (s->reg[0] & v & RTC_FLAGS);
        break;
    case RTC_RTCSR:
        s->seconds = v;
        break;
    case RTC_HCR:
        s->reg[off >> 2] = v;
        if (v & 1) {
            qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
        }
        break;
    default:
        s->reg[off >> 2] = v;
        break;
    }
    rtc_irq(s);
    rtc_rearm(s);
}

static const MemoryRegionOps rtc_ops = {
    .read = rtc_read,
    .write = rtc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void rtc_warm_reset(void *opaque)
{
    X2000Rtc *s = opaque;

    /* Battery-domain retention is a model assumption, not a power-loss
     * guarantee. Reassert a retained pending IRQ after the interrupt masks reset.
     */
    rtc_sync(s);
    s->write_enabled = false;
    s->wrdy_ready_ns = 0;
    s->wen_ready_ns = 0;
    rtc_rearm(s);
}

void x2000_rtc_create(MemoryRegion *sysmem, qemu_irq irq)
{
    X2000Rtc *s = g_new0(X2000Rtc, 1);
    struct tm tm;

    qemu_get_timedate(&tm, 0);
    s->seconds = mktimegm(&tm);
    s->reg[0] = RTC_ENABLE;
    s->reg[0x0c >> 2] = 32767;
    s->reg[0x2c >> 2] = 8;
    s->reg[0x34 >> 2] = 0x12345678; /* JZ_REG_RTC_SCRATCHPAD: initialized RTC */
    s->reg[0x48 >> 2] = 0x50064;
    s->irq = irq;
    s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, rtc_tick, s);
    memory_region_init_io(&s->mr, NULL, &rtc_ops, s, "x2000.rtc", 0x1000);
    memory_region_add_subregion(sysmem, 0x10003000, &s->mr);
    qemu_register_reset(rtc_warm_reset, s);
    rtc_rearm(s);
}
