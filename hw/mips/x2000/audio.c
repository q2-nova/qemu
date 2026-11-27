/*
 * Ingenic X2000 audio subsystem ("as", 0x134D0000), playback path as used
 * by the stock soc_audio_dma.ko, soc_aic.ko and the ecodec sound card:
 *
 * DMA channel c at +0x000 + 24c: +0x00 current address, +0x08 control
 *   (bit 0 run, write 2 resets), +0x0C status (bit 1 busy, bits 2-5 write 1
 *   to clear), +0x10 configuration, +0x14 descriptor address. +0x110 is the
 *   pending-interrupt bitmap. The stock driver registers no interrupt
 *   callback: a kernel thread polls the current address.
 * Descriptor (16 bytes): control (stock cyclic descriptors set bit 8;
 *   bits 6:4 burst 4/16/32/64/128 bytes), buffer address, next descriptor,
 *   length in bursts.
 * FIFO c at +0x1000 + 16c: +0x04 enable, +0x08 configuration.
 * Format converter c at +0x2000 + 4c: bit 0 enable, [10:8] sample width
 *   (0 8-bit, 1-3 12/13/16-bit in 2 bytes, 4-7 18/20/24/32-bit in 4 bytes),
 *   [15:12] channels - 1.
 * DSP routing +0x4000, BAIC DAI d at +0x5000 + 0x1000d: +0x18 bits 23:16
 *   divide MCLK down to the bit clock. I2S frame length is 16*(TDIV[7:0]+1)
 *   bit clocks. DAI1 transmits from CPM div_i2s1 (+0x7C), decoded from its
 *   SCLKA/EPLL parent and M/N fraction. Stock uses 64 bit clocks per frame.
 *   DMA fills allocated FIFO storage in atomic bursts. The BAIC clock
 *   drains frames independently, including after DMA stops. Bus arbitration
 *   timing and the separate BAIC/DSP internal buffers remain unmodeled.
 *
 * A running channel consumes its descriptor ring at fs x frame size on the
 * virtual clock and advances the current address. Channel 0 DMA bytes
 * can be written to a WAV file (machine
 * property audio-wav) and its rate, format, frames and pointer polls are
 * counted (x2000_audio_stats).
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "system/address-spaces.h"
#include "x2000.h"

#define NCH         10
#define FIFO_BYTES  (4096 * 4)
#define TICK_NS     (2 * SCALE_MS)
#define BAIC_DAI1   0x6000
#define I2S1_CDR    0x7c
#define DSP_BTSET   0x4000
#define DSP_BTCLR   0x4004
#define DSP_BTSR    0x4008
#define DSP_BTT0    0x4028

typedef struct {
    bool running, loaded;
    uint8_t fifo[FIFO_BYTES];
    unsigned fifo_head, fifo_len;
    uint32_t desc, ctrl, next, buf, len, pos;   /* current descriptor */
    uint64_t frames;
    uint64_t fraction;             /* fractional frames, denominator 1e9 */
    uint64_t polls;
} AudioCh;

typedef struct X2000Audio {
    MemoryRegion mr;
    qemu_irq irq;
    QEMUTimer tick;
    int64_t last_ns;
    uint32_t reg[0x10000 / 4];
    AudioCh ch[NCH];
    int pw_i2s, pw_dac;
    FILE *wav;
    uint32_t wav_bytes, wav_rate;
    unsigned wav_channels, wav_width;
    bool wav_format_error;
} X2000Audio;

static X2000Audio *the_audio;

static uint32_t ld(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static unsigned ch_width(X2000Audio *s, int c)
{
    unsigned code = (s->reg[(0x2000 >> 2) + c] >> 8) & 7;

    return code == 0 ? 1 : code <= 3 ? 2 : 4;
}

static unsigned ch_channels(X2000Audio *s, int c)
{
    return ((s->reg[(0x2000 >> 2) + c] >> 12) & 0xf) + 1;
}

static uint32_t audio_fs(X2000Audio *s)
{
    uint32_t tdiv = s->reg[(BAIC_DAI1 + 0x18) >> 2];
    uint32_t cfg = s->reg[(BAIC_DAI1 + 0x14) >> 2];
    uint32_t div = (tdiv >> 16) & 0xff;
    unsigned mode = (cfg >> 2) & 0xf;
    unsigned frame_bits = 16 * ((tdiv & 0xff) + 1);
    uint64_t mclk = x2000_cpm_i2s_hz(I2S1_CDR);

    /* Model the Q2 master I2S/left/right-justified playback path. External
     * slave clocks, PCM/TDM and the other BAIC routes are not supplied.
     */
    if (!(cfg & 1) || mode < 4 || mode > 6 ||
        !(s->reg[(BAIC_DAI1 + 0x24) >> 2] & 8)) {
        return 0;
    }
    return div && mclk ? mclk / (div * frame_bits) : 0;
}

static unsigned source_slot(X2000Audio *s, unsigned source)
{
    /* as-v2/as-dsp.h, also the stock audio_connect_dev table. There are
     * reserved holes between some five-bit fields; this is not a packed
     * array of consecutive fields.
     */
    static const uint16_t reg[] = {
        0x401c, 0x401c, 0x401c, 0x401c, 0x401c, 0x401c,
        0x4020, 0x4020, 0x4020, 0x4020, 0x4020,
        0x4024, 0x4024, 0x4024, 0x4024,
    };
    static const uint8_t shift[] = {
        0, 5, 10, 16, 21, 26, 0, 5, 10, 16, 21, 0, 5, 10, 16,
    };

    return (s->reg[reg[source] >> 2] >> shift[source]) & 31;
}

static bool ch_routed(X2000Audio *s, int c)
{
    unsigned slot, target = (s->reg[DSP_BTT0 >> 2] >> 5) & 31;

    /* DMA0..4 are DSP sources 8..12; DMA5..9 are capture targets, not
     * additional playback sources. Only BAIC1's output clock is supplied.
     */
    if (c >= 5) {
        return false;
    }
    slot = source_slot(s, c + 8);
    if (!slot || slot != target || !(s->reg[DSP_BTSR >> 2] & BIT(slot))) {
        return false;
    }
    /* Source collisions are unsupported: do not fabricate a mixed stream
     * or consume both DMA buffers as though each had its own BAIC sink.
     * This refusal is not a model of the hardware's collision arbitration.
     */
    for (unsigned src = 0; src < 15; src++) {
        if (src != c + 8 && source_slot(s, src) == slot) {
            return false;
        }
    }
    return true;
}

static bool ch_enabled(X2000Audio *s, int c)
{
    return (s->reg[(0x1004 + c * 16) >> 2] & 1) &&
           (s->reg[(0x2000 + c * 4) >> 2] & 1) && ch_routed(s, c);
}

static void audio_irq(X2000Audio *s)
{
    uint32_t pending = 0;

    for (int c = 0; c < NCH; c++) {
        if ((s->reg[(c * 24 + 0xc) >> 2] & 0x30) ||
            (s->reg[(0x100c + c * 16) >> 2] & 0x30)) {
            pending |= BIT(c);
        }
    }
    s->reg[0x110 >> 2] = pending;
    qemu_set_irq(s->irq, pending != 0);
}

static unsigned burst_bytes(uint32_t ctrl)
{
    static const unsigned burst[] = { 4, 16, 32, 64, 128, 128, 128, 128 };

    return burst[(ctrl >> 4) & 7];
}

static void load_desc(X2000Audio *s, AudioCh *ch, uint32_t desc)
{
    uint32_t ctrl = ld(desc);

    ch->loaded = true;
    ch->desc = desc;
    ch->ctrl = ctrl;
    ch->next = ld(desc + 8);
    ch->buf = ld(desc + 4);
    ch->len = (ld(desc + 12) & 0xffffff) * burst_bytes(ctrl);
    ch->pos = 0;
}

static void wav_header(X2000Audio *s)
{
    uint8_t h[44];
    uint32_t block = s->wav_channels * s->wav_width;

    memcpy(h, "RIFF", 4);
    stl_le_p(h + 4, 36 + s->wav_bytes);
    memcpy(h + 8, "WAVEfmt ", 8);
    stl_le_p(h + 16, 16);
    stw_le_p(h + 20, 1);
    stw_le_p(h + 22, s->wav_channels);
    stl_le_p(h + 24, s->wav_rate);
    stl_le_p(h + 28, s->wav_rate * block);
    stw_le_p(h + 32, block);
    stw_le_p(h + 34, s->wav_width * 8);
    memcpy(h + 36, "data", 4);
    stl_le_p(h + 40, s->wav_bytes);
    fseek(s->wav, 0, SEEK_SET);
    fwrite(h, sizeof(h), 1, s->wav);
    fseek(s->wav, 0, SEEK_END);
    fflush(s->wav);
}

/* Retain stock cyclic semantics until the SDK/stock LINK-bit discrepancy
 * is resolved. Stock audio_dma_desc_init emits 0x120 and a self pointer,
 * whereas SDK as-v2 declares bit 2 LINK and bit 8 address increment.
 * Do not silently reinterpret the stock descriptor as a one-shot transfer.
 */
static uint32_t ch_consume(X2000Audio *s, int c, uint32_t bytes)
{
    AudioCh *ch = &s->ch[c];
    uint8_t buf[4096];
    uint32_t consumed = 0;

    while (bytes && ch->running) {
        uint32_t n = MIN(MIN(bytes, ch->len - ch->pos), sizeof(buf));

        if (!n) {
            ch->running = false;
            break;
        }
        address_space_read(&address_space_memory, ch->buf + ch->pos,
                           MEMTXATTRS_UNSPECIFIED, buf, n);
        for (unsigned i = 0; i < n; i++) {
            ch->fifo[(ch->fifo_head + ch->fifo_len + i) % FIFO_BYTES] = buf[i];
        }
        ch->fifo_len += n;
        ch->pos += n;
        bytes -= n;
        consumed += n;
        if (ch->pos == ch->len) {
            uint32_t *status = &s->reg[(c * 24 + 0xc) >> 2];

            *status |= BIT(3);
            if ((ch->ctrl | s->reg[(c * 24 + 0x10) >> 2]) & BIT(1)) {
                *status |= BIT(5);
            }
            if (!(ch->ctrl & (1 << 8)) || !ch->next) {
                ch->running = false;
            } else {
                load_desc(s, ch, ch->next);
                ch->running = ch->len != 0;
            }
        }
    }
    return consumed;
}

/*
 * Playback requests another burst when enough FIFO words are free.
 * SDK programs FTH to the DMA burst size; bus transfers are atomic here.
 */
static void fifo_fill(X2000Audio *s, int c)
{
    AudioCh *ch = &s->ch[c];
    unsigned capacity = MIN(s->reg[(0x1000 + c * 16) >> 2] & 0x1fff,
                            FIFO_BYTES / 4) * 4;
    unsigned threshold = (s->reg[(0x1008 + c * 16) >> 2] >> 16) & 0x1fff;

    if (c >= 5 || !(s->reg[(0x1004 + c * 16) >> 2] & 1) ||
        (s->reg[(0x1008 + c * 16) >> 2] & BIT(7)) ||
        !x2000_cpm_audio_enabled()) {
        return;
    }
    while (ch->running && ch->fifo_len <= capacity) {
        unsigned burst = burst_bytes(ch->ctrl);
        unsigned free = capacity - ch->fifo_len;

        if (free < burst || free < threshold * 4 ||
            !ch_consume(s, c, burst)) {
            break;
        }
    }
}

static void fifo_output(X2000Audio *s, int c, unsigned frame)
{
    AudioCh *ch = &s->ch[c];
    uint8_t data[64];

    if (ch->fifo_len < frame) {
        s->reg[(0x100c + c * 16) >> 2] |= BIT(2);
        if (s->reg[(0x1008 + c * 16) >> 2] & BIT(9)) {
            s->reg[(0x100c + c * 16) >> 2] |= BIT(5);
        }
        return;
    }
    for (unsigned i = 0; i < frame; i++) {
        data[i] = ch->fifo[(ch->fifo_head + i) % FIFO_BYTES];
    }
    ch->fifo_head = (ch->fifo_head + frame) % FIFO_BYTES;
    ch->fifo_len -= frame;
    ch->frames++;
    if (s->wav && !s->wav_format_error && c == 0) {
        fwrite(data, frame, 1, s->wav);
        s->wav_bytes += frame;
    }
}

static void audio_power(X2000Audio *s);

static void audio_tick(void *opaque)
{
    X2000Audio *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t fs = audio_fs(s);
    bool any = false;
    int64_t delay = TICK_NS;

    for (int c = 0; c < NCH; c++) {
        AudioCh *ch = &s->ch[c];
        unsigned frame = ch_width(s, c) * ch_channels(s, c);
        uint64_t want;
        uint32_t bytes;

        fifo_fill(s, c);
        if (!ch->running && !ch->fifo_len &&
            !(s->reg[(0x1004 + c * 16) >> 2] & 1)) {
            continue;
        }
        any = true;  /* Keep sampling to report starvation after DMA stops. */
        if (!fs || !ch_enabled(s, c)) {
            continue;
        }
        want = (now - s->last_ns) * (uint64_t)fs + ch->fraction;
        bytes = (want / NANOSECONDS_PER_SECOND) * frame;
        ch->fraction = want % NANOSECONDS_PER_SECOND;
        if (!bytes) {
            continue;
        }
        if (s->wav && c == 0 && !s->wav_format_error) {
            unsigned channels = ch_channels(s, c), width = ch_width(s, c);

            if (!s->wav_bytes) {
                s->wav_rate = fs;
                s->wav_channels = channels;
                s->wav_width = width;
                wav_header(s);
            } else if (s->wav_rate != fs || s->wav_channels != channels ||
                       s->wav_width != width) {
                error_report("x2000-audio: WAV format changed; capture stopped "
                             "to preserve the existing recording");
                s->wav_format_error = true;
            }
        }
        for (uint32_t n = 0; n < bytes / frame; n++) {
            fifo_output(s, c, frame);
            fifo_fill(s, c);
        }
    }
    /*
     * Wake at the next DMA request or first empty-FIFO sample, not at an
     * arbitrary polling boundary. Subsequent underruns coalesce in status.
     */
    for (int c = 0; c < 5 && fs; c++) {
        AudioCh *ch = &s->ch[c];
        unsigned frame = ch_width(s, c) * ch_channels(s, c);
        unsigned frames = ch->fifo_len / frame + 1;
        unsigned capacity = MIN(s->reg[(0x1000 + c * 16) >> 2] & 0x1fff,
                                FIFO_BYTES / 4) * 4;

        if (!ch_enabled(s, c)) {
            continue;
        }
        if (ch->running && ch->fifo_len <= capacity) {
            uint32_t config = s->reg[(0x1008 + c * 16) >> 2];
            unsigned threshold = (config >> 16) & 0x1fff;
            unsigned request = MAX(burst_bytes(ch->ctrl), threshold * 4);
            unsigned free = capacity - ch->fifo_len;

            if (request <= capacity && request > free) {
                frames = DIV_ROUND_UP(request - free, frame);
            }
        } else if (!ch->fifo_len && (s->reg[(0x100c + c * 16) >> 2] & BIT(2))) {
            continue;
        }
        delay = MIN(delay, MAX(1, DIV_ROUND_UP(frames * NANOSECONDS_PER_SECOND -
                                              ch->fraction, fs)));
    }
    s->last_ns = now;
    audio_irq(s);
    if (s->wav && s->wav_bytes) {
        wav_header(s);
    }
    audio_power(s);
    if (any) {
        timer_mod(&s->tick, now + delay);
    } else {
        timer_del(&s->tick);
    }
}

static void audio_power(X2000Audio *s)
{
    bool play = false;

    for (int c = 0; c < NCH; c++) {
        play |= (s->ch[c].running || s->ch[c].fifo_len) &&
                ch_enabled(s, c) && audio_fs(s);
    }
    x2000_power_set(s->pw_i2s, play ? "play" : "idle",
                    play ? x2000_power_param("audio_ma") : 0);
    x2000_power_set(s->pw_dac, play ? "play" : "idle",
                    play ? x2000_power_param("dac_ma") : 0);
}

static void ch_start(X2000Audio *s, int c)
{
    AudioCh *ch = &s->ch[c];

    if (!ch->loaded) {
        load_desc(s, ch, s->reg[(c * 24 + 0x14) >> 2]);
    }
    ch->running = ch->pos < ch->len;
    if (ch->running && !timer_pending(&s->tick)) {
        s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(&s->tick, s->last_ns + TICK_NS);
    }
    audio_power(s);
}

static uint64_t audio_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Audio *s = opaque;

    audio_tick(s);
    if (off == DSP_BTSET || off == DSP_BTCLR) {
        /* Write-only aliases. Use BTSR to observe the enabled slots. */
        return 0;
    }
    if (off < NCH * 24) {
        int c = off / 24;
        AudioCh *ch = &s->ch[c];

        switch (off % 24) {
        case 0x00:
            ch->polls++;
            return ch->buf + ch->pos;
        case 0x0c:
            return (s->reg[off >> 2] & ~2) | (ch->running ? 2 : 0);
        }
    }
    if (off >= 0x1000 && off < 0x1000 + NCH * 16 &&
        (off & 15) == 12) {
        unsigned c = (off - 0x1000) / 16;

        uint32_t level = s->ch[c].fifo_len / 4;

        return (s->reg[off >> 2] & 0xffff) | (level << 16);
    }
    return s->reg[off >> 2];
}

static void audio_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Audio *s = opaque;

    audio_tick(s);
    switch (off) {
    case 0x110: /* AIPR summary is read-only. */
        return;
    case DSP_BTSET:
        s->reg[DSP_BTSR >> 2] |= v & ~1U; /* Slot zero is unassigned. */
        audio_power(s);
        return;
    case DSP_BTCLR:
        s->reg[DSP_BTSR >> 2] &= ~v;
        audio_power(s);
        return;
    case DSP_BTSR:
        return; /* Read-only status, not another route-enable register. */
    }
    if (off < NCH * 24) {
        int c = off / 24;

        switch (off % 24) {
        case 0x08:
            if (v & 2) {
                /* Reset command self-clears; preserve lifetime diagnostics. */
                s->ch[c].running = false;
                s->ch[c].loaded = false;
                s->ch[c].buf = s->ch[c].pos = s->ch[c].len = 0;
                s->ch[c].fraction = 0;
                s->ch[c].fifo_head = s->ch[c].fifo_len = 0;
                s->reg[(c * 24 + 0xc) >> 2] = 0;
                audio_irq(s);
            }
            s->reg[off >> 2] = v & ~2;
            if (v & 1) {
                if (!s->ch[c].running) {
                    ch_start(s, c);
                }
            } else {
                s->ch[c].running = false;
            }
            audio_tick(s);
            return;
        case 0x14:
            if (!s->ch[c].running) {
                s->ch[c].loaded = false;
                s->ch[c].fraction = 0;
            }
            break;
        case 0x0c:
            s->reg[off >> 2] &= ~(v & 0x3c);
            audio_irq(s);
            return;
        }
    }
    if (off >= 0x1000 && off < 0x1000 + NCH * 16) {
        unsigned c = (off - 0x1000) / 16;

        if ((off & 15) == 12) {
            s->reg[off >> 2] &= ~(v & 0x35);
            audio_irq(s);
            return;
        }
        if ((off & 15) == 4 && (v & BIT(2))) {
            s->ch[c].fifo_head = s->ch[c].fifo_len = 0;
            v &= ~BIT(2);
        }
    }
    s->reg[off >> 2] = v;
    audio_tick(s);
}

static const MemoryRegionOps audio_ops = {
    .read = audio_read,
    .write = audio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void x2000_audio_sync(void)
{
    if (the_audio) {
        audio_tick(the_audio);
    }
}

void x2000_audio_stats(GString *out)
{
    X2000Audio *s = the_audio;

    g_string_append_printf(out, "fs=%u", audio_fs(s));
    for (int c = 0; c < NCH; c++) {
        AudioCh *ch = &s->ch[c];

        if (ch->frames || ch->polls || ch->running) {
            g_string_append_printf(out, " ch%d=%s,%ubit,%uch,frames=%" PRIu64
                                   ",polls=%" PRIu64, c,
                                   ch->running ? "run" : "stop",
                                   ch_width(s, c) * 8, ch_channels(s, c),
                                   ch->frames, ch->polls);
        }
    }
}

static void audio_reset(void *opaque)
{
    X2000Audio *s = opaque;

    timer_del(&s->tick);
    memset(s->reg, 0, sizeof(s->reg));
    memset(s->ch, 0, sizeof(s->ch));
    s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_set_irq(s->irq, 0);
    audio_power(s);
}

void x2000_audio_create(MemoryRegion *sysmem, qemu_irq irq, const char *wav)
{
    X2000Audio *s = the_audio = g_new0(X2000Audio, 1);

    s->irq = irq;
    timer_init_ns(&s->tick, QEMU_CLOCK_VIRTUAL, audio_tick, s);
    qemu_register_reset(audio_reset, s);
    /* The DAC follows playback: its own power state is not decoded yet. */
    s->pw_i2s = x2000_power_component("i2s", "idle", 0);
    s->pw_dac = x2000_power_component("dac", "idle", 0);
    if (wav) {
        s->wav = fopen(wav, "wb");
        if (!s->wav) {
            error_report("x2000-audio: cannot write %s", wav);
            exit(1);
        }
    }
    memory_region_init_io(&s->mr, NULL, &audio_ops, s, "x2000.audio",
                          0x10000);
    memory_region_add_subregion(sysmem, 0x134d0000, &s->mr);
}
