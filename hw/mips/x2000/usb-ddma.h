/* Q2 DWC2 non-isochronous device descriptor DMA.
 * Register/descriptor layout: Linux drivers/usb/dwc2/{hw.h,gadget.c}.
 * Memory callbacks MUST use the system address space (including DDR guards).
 */
#ifndef X2000_USB_DDMA_H
#define X2000_USB_DDMA_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define DDMA_OWNER (3u << 30)
#define DDMA_BUSY (1u << 30)
#define DDMA_DONE (2u << 30)
#define DDMA_LAST (1u << 27)
#define DDMA_IOC (1u << 25)
#define DDMA_SETUP (1u << 24)
#define DDMA_COUNT 0xffffu

typedef bool (*DdmaMemory)(void *, uint32_t, void *, size_t, bool);
typedef struct {
    uint32_t address, status, buffer, offset, length;
    bool active;
} DdmaState;
typedef struct {
    unsigned bytes;
    bool complete, interrupt, blocked, error;
} DdmaResult;

static uint32_t ddma_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
           (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static void ddma_put32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4; i++) { p[i] = v >> (i * 8); }
}
static bool ddma_status(DdmaMemory memory, void *opaque, uint32_t addr,
                        uint32_t value)
{
    uint8_t raw[4];
    ddma_put32(raw, value);
    return memory(opaque, addr, raw, sizeof(raw), true);
}
/* One host transaction may stop partway through a descriptor. Hardware retains
 * its owned descriptor and offset until the next transaction or endpoint reset.
 * A bounded chain walk prevents malformed guest chains monopolizing QEMU.
 */
static DdmaResult ddma_transfer(DdmaState *s, uint32_t *cursor,
                                DdmaMemory memory, void *opaque,
                                uint8_t *data, unsigned length,
                                unsigned maxpacket, bool in, bool setup)
{
    DdmaResult r = {0};
    for (unsigned walked = 0; walked < 64; walked++) {
        if (!s->active) {
            uint8_t raw[8];
            if ((*cursor & 3) || *cursor > UINT32_MAX - 7 ||
                !memory(opaque, *cursor, raw, sizeof(raw), false)) {
                r.error = true; return r;
            }
            uint32_t status = ddma_get32(raw);
            if (status & DDMA_OWNER) { r.blocked = true; return r; }
            s->address = *cursor; s->status = status;
            s->buffer = ddma_get32(raw + 4);
            s->length = status & DDMA_COUNT; s->offset = 0;
            if (!ddma_status(memory, opaque, s->address, status | DDMA_BUSY)) {
                r.error = true; return r;
            }
            s->active = true;
        }
        unsigned remaining = s->length - s->offset;
        unsigned available = length - r.bytes;
        unsigned count = remaining < available ? remaining : available;
        if (count && (s->buffer > UINT32_MAX - s->offset ||
                      s->buffer + s->offset > UINT32_MAX - (count - 1) ||
                      !memory(opaque, s->buffer + s->offset,
                              data + r.bytes, count, !in))) {
            r.error = true; return r;
        }
        s->offset += count; r.bytes += count;
        remaining -= count;
        /* A short packet is a property of the host transaction, not of a
         * memory descriptor fragment. A full packet can span descriptors. */
        bool short_out = !in && r.bytes == length &&
                         (setup || !length ||
                          (maxpacket && length % maxpacket));
        bool done = !remaining || short_out;
        uint32_t status = (s->status & ~(DDMA_OWNER | DDMA_COUNT)) |
                          remaining | (done ? DDMA_DONE : DDMA_BUSY);
        if (setup) { status |= DDMA_SETUP; }
        /* Never turn a capacity-limited prefix into a successful USB packet.
         * Preserve the written prefix and report descriptor buffer error.
         * The controller rejects this unsupported overflow with AHBERR. */
        bool overflow = !in && (s->status & DDMA_LAST) &&
                        !remaining && r.bytes < length;
        if (overflow) { status |= 3u << 28; }
        if (!ddma_status(memory, opaque, s->address, status)) {
            r.error = true; return r;
        }
        if (overflow) { r.error = true; return r; }
        if (!done) { return r; }
        bool last = (s->status & DDMA_LAST) || short_out;
        r.interrupt |= !!(s->status & DDMA_IOC);
        s->active = false;
        if (last) { r.complete = true; return r; }
        if (*cursor > UINT32_MAX - 8) { r.error = true; return r; }
        *cursor += 8;
        if (r.bytes == length) { return r; }
    }
    r.error = true;
    return r;
}
#endif
