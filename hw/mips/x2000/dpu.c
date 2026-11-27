/*
 * X2000 DPU: direct composer scanout used by the Q2's stock soc_fb.ko.
 * Register/descriptor fields: stock binary and Ingenic fb_stage/dpu_reg.h,
 * dpu_dma_desc.h. The SDK dpu_ctrl_comp_start() queues FRM_CFG_ADDR while
 * running and waits for FRM_CHAIN_SITE to change at the next frame.
 *
 * Frame descriptor words: next, size, control, writeback address/stride,
 * four layer pointers, layer enables/order, interrupt enables.
 * Layer words: size, config, buffer, scaling, rotation, scratch, position,
 * two resize coefficients, stride (pixels), UV buffer/stride.
 *
 * Descriptors latch at frame start; the console holds the last completed
 * frame. Pixel DMA is sampled at frame end, not per scanline. Only unscaled
 * layer 0 RGB888/ARGB8888 in 32-bit storage is supported. Other composition,
 * SRDMA, writeback, TLB and bus contention/underruns remain unimplemented.
 * Display timing uses programmed TFT totals and the CPM LCD clock; clock
 * changes take effect at a frame boundary. This is not cycle-level timing.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "ui/console.h"
#include "x2000.h"

#define FRM_ADDR       0x0000
#define FRM_CTRL       0x0004
#define CTRL           0x2000
#define ST             0x2004
#define CLR_ST         0x2008
#define INTC           0x200c
#define INT_FLAG       0x2010
#define CHAIN_SITE     0x2200
#define TFT_HSYNC      0x9000
#define TFT_VSYNC      0x9004
#define TFT_ST         0x9014
#define WORKING        (1U << 0)
#define DIRECT_WORKING (1U << 4)
#define STOP_ACK       (1U << 6)
#define CMP_END        (1U << 9)
#define CMP_START      (1U << 14)
#define DISP_END       (1U << 17)
#define PANEL_W 320
#define PANEL_H 375

typedef struct {
    MemoryRegion mr;
    qemu_irq irq;
    QEMUTimer frame;
    uint32_t reg[0x10000 / 4];
    QemuConsole *con;
    int pw_scanout, pw_update;
    hwaddr desc;
    uint32_t fd[11], ld[12];
    uint8_t framebuffers[2][PANEL_H * PANEL_W * 4];
    unsigned visible;
    bool scanned;
    bool running, pending, stop, dirty;
    uint64_t frames, errors;
    int64_t period;
} X2000Dpu;

static X2000Dpu *the_dpu;

void x2000_dpu_backlight_changed(void)
{
    if (the_dpu) {
        the_dpu->dirty = true;
    }
}

static void dpu_update_irq(X2000Dpu *s)
{
    qemu_set_irq(s->irq, !!(s->reg[INT_FLAG >> 2] & s->reg[INTC >> 2]));
}

static void dpu_event(X2000Dpu *s, uint32_t events, uint32_t mask)
{
    s->reg[ST >> 2] |= events;
    s->reg[INT_FLAG >> 2] |= events & mask;
    dpu_update_irq(s);
}

static void dpu_gfx_update(void *opaque)
{
    X2000Dpu *s = opaque;
    DisplaySurface *surf = qemu_console_surface(s->con);

    if (!s->dirty) {
        return;
    }
    for (int y = 0; y < PANEL_H; y++) {
        if (x2000_backlight_duty() > 0) {
            memcpy(surface_data(surf) + y * surface_stride(surf),
                   s->framebuffers[s->visible] + y * PANEL_W * 4, PANEL_W * 4);
        } else {
            /* Logical lit/dark observability only. Positive duty preserves
             * exact scanout RGB; no uncalibrated photometric curve is used.
             */
            memset(surface_data(surf) + y * surface_stride(surf), 0, PANEL_W * 4);
        }
    }
    s->dirty = false;
    dpy_gfx_update_full(s->con);
}

static const GraphicHwOps dpu_gfx_ops = { .gfx_update = dpu_gfx_update };

static uint32_t phys_ld(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void dpu_stop(X2000Dpu *s)
{
    timer_del(&s->frame);
    s->running = s->stop = false;
    s->reg[ST >> 2] &= ~(WORKING | DIRECT_WORKING);
    s->reg[TFT_ST >> 2] = 0;
}

static void dpu_schedule(X2000Dpu *s)
{
    uint64_t hz = x2000_cpm_lcd_hz();
    unsigned h = s->reg[TFT_HSYNC >> 2] & 0xfff;
    unsigned v = s->reg[TFT_VSYNC >> 2] & 0xfff;

    s->period = hz && h && v ? muldiv64(h * v, NANOSECONDS_PER_SECOND, hz) : 0;
    /* A stopped clock cannot complete a frame. Poll only to detect ungating. */
    timer_mod(&s->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (s->period ? MAX(s->period, 1) : NANOSECONDS_PER_SECOND / 1000));
}

static void dpu_latch(X2000Dpu *s, hwaddr addr)
{
    s->desc = addr;
    s->reg[CHAIN_SITE >> 2] = addr;
    for (int i = 0; i < ARRAY_SIZE(s->fd); i++) {
        s->fd[i] = phys_ld(addr + 4 * i);
    }
    for (int i = 0; i < ARRAY_SIZE(s->ld); i++) {
        s->ld[i] = s->fd[5] ? phys_ld(s->fd[5] + 4 * i) : 0;
    }
    s->reg[0x3100 >> 2] = s->fd[5];
    s->reg[ST >> 2] |= WORKING;
    if (s->fd[2] & 4) {
        s->reg[ST >> 2] |= DIRECT_WORKING;
        s->reg[TFT_ST >> 2] = 2;
    }
    dpu_event(s, CMP_START, s->fd[10]);
    dpu_schedule(s);
}

static void dpu_scanout(X2000Dpu *s)
{
    unsigned format = (s->ld[1] >> 16) & 15;
    unsigned w = MIN(s->ld[0] & 0xfff, PANEL_W);
    unsigned h = MIN((s->ld[0] >> 16) & 0xfff, PANEL_H);
    uint32_t stride = s->ld[9] * 4;
    uint8_t *next = s->framebuffers[s->visible ^ 1];
    size_t bytes = sizeof(s->framebuffers[0]);
    bool valid = true;

    memset(next, 0, bytes);
    if (s->fd[9] & (1 << 4)) {
        if ((s->fd[9] & 0xef) || (format != 4 && format != 5) ||
            s->ld[4] || s->ld[6] || stride < w * 4) {
            s->errors++;
            valid = false;
            qemu_log_mask(LOG_UNIMP, "x2000-dpu: unsupported layer composition\n");
        } else {
            for (int y = 0; y < h; y++) {
                if (address_space_read(&address_space_memory,
                                       (hwaddr)s->ld[2] + (uint64_t)y * stride,
                                       MEMTXATTRS_UNSPECIFIED,
                                       next + y * PANEL_W * 4, w * 4) != MEMTX_OK) {
                    s->errors++;
                    valid = false;
                    break;
                }
            }
        }
    }
    if (valid) {
        int64_t duration = MIN(s->period, SCALE_MS);

        x2000_power_pulse(s->pw_scanout, "refresh",
                          x2000_power_param("display_scanout_ma"), duration,
                          "idle", 0);
        /* The source of the pixels may change in place with no page flip.
         * Attribute new contents here, independently of host repaint calls.
         */
        if (!s->scanned ||
            memcmp(s->framebuffers[s->visible], next, bytes)) {
            x2000_power_pulse(s->pw_update, "changed",
                              x2000_power_param("display_update_ma"),
                              duration, "idle", 0);
        }
    }
    s->scanned = valid;
    s->visible ^= 1;
    s->dirty = true;
}

static void dpu_frame_done(void *opaque)
{
    X2000Dpu *s = opaque;
    hwaddr next;

    if (!s->period || !x2000_cpm_lcd_hz()) {
        dpu_schedule(s);
        return;
    }
    if (s->fd[2] & 4) {
        dpu_scanout(s);
    }
    s->frames++;
    dpu_event(s, CMP_END | ((s->fd[2] & 4) ? DISP_END : 0), s->fd[10]);
    if (s->stop || (s->fd[2] & 1)) {
        bool ack = s->stop;

        dpu_stop(s);
        if (ack) {
            dpu_event(s, STOP_ACK, STOP_ACK);
        }
        return;
    }
    next = s->pending ? s->reg[FRM_ADDR >> 2] : s->fd[0];
    s->pending = false;
    if (!next) {
        s->errors++;
        dpu_stop(s);
        return;
    }
    dpu_latch(s, next);
}

static uint64_t dpu_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Dpu *s = opaque;

    return s->reg[off >> 2];
}

static void dpu_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Dpu *s = opaque;

    switch (off) {
    case FRM_ADDR:
        s->reg[off >> 2] = v;
        s->pending = s->running;
        return;
    case FRM_CTRL:
        if ((v & 1) && !s->running && s->reg[FRM_ADDR >> 2]) {
            s->running = true;
            s->pending = s->stop = false;
            dpu_latch(s, s->reg[FRM_ADDR >> 2]);
        }
        return;
    case CTRL:
        if (v & 1) {
            dpu_stop(s);
            x2000_power_set(s->pw_scanout, "idle", 0);
            x2000_power_set(s->pw_update, "idle", 0);
        } else if ((v & 8) && s->running) {
            s->stop = true;
        }
        return;
    case CLR_ST:
        s->reg[INT_FLAG >> 2] &= ~v;
        s->reg[ST >> 2] &= ~(v & ~(WORKING | DIRECT_WORKING | (1 << 3) | (1 << 5)));
        dpu_update_irq(s);
        return;
    case ST:
    case INT_FLAG:
    case CHAIN_SITE:
    case TFT_ST:
        return;
    case INTC:
        s->reg[off >> 2] = v;
        dpu_update_irq(s);
        return;
    }
    s->reg[off >> 2] = v;
}

static const MemoryRegionOps dpu_ops = {
    .read = dpu_read,
    .write = dpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void dpu_reset(void *opaque)
{
    X2000Dpu *s = opaque;

    dpu_stop(s);
    x2000_power_set(s->pw_scanout, "idle", 0);
    x2000_power_set(s->pw_update, "idle", 0);
    memset(s->reg, 0, sizeof(s->reg));
    memset(s->framebuffers[s->visible], 0, sizeof(s->framebuffers[0]));
    s->desc = s->frames = s->errors = 0;
    s->pending = false;
    s->scanned = false;
    s->dirty = true;
    dpu_update_irq(s);
}

void x2000_dpu_stats(GString *out)
{
    X2000Dpu *s = the_dpu;

    g_string_append_printf(out,
        "{\"running\":%s,\"frames\":%" PRIu64 ",\"errors\":%" PRIu64
        ",\"descriptor\":%" HWADDR_PRIu ",\"pixel_hz\":%" PRIu64
        ",\"period_ns\":%" PRId64 "}", s->running ? "true" : "false",
        s->frames, s->errors, s->desc, x2000_cpm_lcd_hz(), s->period);
}

void x2000_dpu_create(MemoryRegion *sysmem, qemu_irq irq)
{
    X2000Dpu *s = the_dpu = g_new0(X2000Dpu, 1);

    s->irq = irq;
    timer_init_ns(&s->frame, QEMU_CLOCK_VIRTUAL, dpu_frame_done, s);
    s->pw_scanout = x2000_power_component("display-scanout", "idle", 0);
    s->pw_update = x2000_power_component("display-update", "idle", 0);
    s->con = graphic_console_init(NULL, 0, &dpu_gfx_ops, s);
    qemu_console_resize(s->con, PANEL_W, PANEL_H);
    qemu_register_reset(dpu_reset, s);
    memory_region_init_io(&s->mr, NULL, &dpu_ops, s, "x2000.dpu", 0x10000);
    memory_region_add_subregion(sysmem, 0x13050000, &s->mr);
}
