/*
 * Opt-in data-cache visibility fixture for one physical Q2 RAM page.
 * Both XBurst2 threads see the same clean snapshots. Ordinary RAM is
 * authoritative for KSEG1, device DMA and instruction fetch.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/main-loop.h"
#include "exec/target_page.h"
#include "hw/boards.h"
#include "system/address-spaces.h"
#include "cpu.h"
#include "x2000.h"

#define FIXTURE_RAM_PAGE 0x07f00000
#define FIXTURE_MMIO_PAGE UINT64_C(0x100000000)
#define LINE_SIZE 32

typedef struct {
    bool valid;
    uint8_t data[LINE_SIZE];
} CacheLine;

typedef struct {
    MIPSCacheFixture cpu;
    MemoryRegion mr;
    CacheLine lines[4096 / LINE_SIZE];
    bool replay_enabled;
    bool replay_pending;
} DmaCacheFixture;

static uint64_t cached_read(void *opaque, hwaddr offset, unsigned size)
{
    DmaCacheFixture *s = opaque;
    unsigned index = offset / LINE_SIZE;
    CacheLine *line = &s->lines[index];

    if (!line->valid) {
        address_space_read(&address_space_memory,
                           FIXTURE_RAM_PAGE + index * LINE_SIZE,
                           MEMTXATTRS_UNSPECIFIED, line->data, LINE_SIZE);
        line->valid = true;
    }
    return ldn_le_p(line->data + offset % LINE_SIZE, size);
}

static void cached_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    DmaCacheFixture *s = opaque;
    CacheLine *line = &s->lines[offset / LINE_SIZE];
    uint8_t bytes[8];

    /* Write through; there is no dirty-line or dirty writeback model. */
    stn_le_p(bytes, size, value);
    address_space_write(&address_space_memory, FIXTURE_RAM_PAGE + offset,
                        MEMTXATTRS_UNSPECIFIED, bytes, size);
    if (line->valid) {
        memcpy(line->data + offset % LINE_SIZE, bytes, size);
    }
}

static const MemoryRegionOps cached_ops = {
    .read = cached_read,
    .write = cached_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

static void cached_invalidate(void *opaque, target_ulong offset)
{
    DmaCacheFixture *s = opaque;
    unsigned index = offset / LINE_SIZE;
    CacheLine *line = &s->lines[index];
    uint8_t current[LINE_SIZE];

    BQL_LOCK_GUARD();
    if (s->replay_pending && line->valid) {
        address_space_read(&address_space_memory,
                           FIXTURE_RAM_PAGE + index * LINE_SIZE,
                           MEMTXATTRS_UNSPECIFIED, current, LINE_SIZE);
        if (memcmp(current, line->data, LINE_SIZE) != 0) {
            /*
             * Reintroduce the old line once, at the point it would be
             * invalidated. This is injection, with no prefetcher timing.
             */
            s->replay_pending = false;
            return;
        }
    }
    line->valid = false;
}

static void cached_reset(void *opaque)
{
    DmaCacheFixture *s = opaque;

    memset(s->lines, 0, sizeof(s->lines));
    s->replay_pending = s->replay_enabled;
}

void x2000_dma_cache_fixture_create(MachineState *ms, MemoryRegion *sysmem,
                                    MIPSCPU **cpus, bool replay)
{
    DmaCacheFixture *s = g_new0(DmaCacheFixture, 1);

    QEMU_BUILD_BUG_ON(TARGET_PAGE_SIZE != 4096);
    assert(ms->ram_size >= FIXTURE_RAM_PAGE + TARGET_PAGE_SIZE);
    s->cpu = (MIPSCacheFixture) {
        .kseg0_page = 0x80000000 + FIXTURE_RAM_PAGE,
        .mmio_page = FIXTURE_MMIO_PAGE,
        .invalidate = cached_invalidate,
        .opaque = s,
    };
    s->replay_enabled = replay;
    memory_region_init_io(&s->mr, OBJECT(ms), &cached_ops, s,
                          "x2000.dma-cache-fixture", TARGET_PAGE_SIZE);
    memory_region_add_subregion(sysmem, FIXTURE_MMIO_PAGE, &s->mr);
    for (int i = 0; i < X2000_NCPU; i++) {
        cpus[i]->cache_fixture = &s->cpu;
    }
    qemu_register_reset(cached_reset, s);
}
