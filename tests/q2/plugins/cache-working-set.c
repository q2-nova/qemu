/* Bounded, PC-scoped TCG data-reference and cold shadow-cache observer. */
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

#define MAX_WINDOWS 3
#define L1_LINES 1024
#define L2_LINES 8192

struct cache_window {
    uint64_t start, end, base, span;
    uint64_t loads, stores, bytes, l1_misses, l2_misses, rejected;
    uint64_t l1[L1_LINES], l2[L2_LINES];
    uint64_t footprint[4096], unique_lines;
    uint64_t warm_l1_misses, warm_l2_misses, after_prefix;
    bool auto_base;
};
static struct cache_window windows[MAX_WINDOWS];
static size_t count;
static uint64_t limit;
static bool prefix;

static bool miss(uint64_t *tags, unsigned lines, uint64_t address, unsigned shift)
{
    const uint64_t tag = address >> shift;
    uint64_t *slot = &tags[tag % lines];
    if (*slot == tag + 1) {
        return false;
    }
    *slot = tag + 1;
    return true;
}

static void memory(unsigned cpu, qemu_plugin_meminfo_t info, uint64_t address,
                   void *opaque)
{
    struct cache_window *w = opaque;
    unsigned size = 1U << qemu_plugin_mem_size_shift(info);

    if (cpu != 0) {
        __atomic_fetch_add(&w->rejected, 1, __ATOMIC_RELAXED);
        return;
    }
    uint64_t observed = w->loads + w->stores;
    if (prefix && observed == limit) {
        w->after_prefix++;
        return;
    }
    if (w->auto_base && observed == 0 && !__atomic_load_n(&w->rejected, __ATOMIC_RELAXED) &&
        size == 4 && !(address % 4096) && !qemu_plugin_mem_is_store(info)) {
        w->base = address;
    }
    if (prefix && (qemu_plugin_mem_is_store(info) != (observed % 2 == 1) ||
        address != w->base + ((observed / 2 * 64) % w->span))) {
        __atomic_fetch_add(&w->rejected, 1, __ATOMIC_RELAXED);
        return;
    }
    if (size != 4 || address < w->base ||
        address - w->base >= w->span || (address - w->base) % 64) {
        __atomic_fetch_add(&w->rejected, 1, __ATOMIC_RELAXED);
        return;
    }
    if (observed >= limit) {
        __atomic_fetch_add(&w->rejected, 1, __ATOMIC_RELAXED);
        return;
    }
    if (qemu_plugin_mem_is_store(info)) {
        w->stores++;
    } else {
        w->loads++;
    }
    w->bytes += size;
    uint64_t line = (address - w->base) / 64;
    uint64_t bit = UINT64_C(1) << (line % 64);
    if (!(w->footprint[line / 64] & bit)) {
        w->footprint[line / 64] |= bit;
        w->unique_lines++;
    }
    if (miss(w->l1, L1_LINES, address, 5)) {
        bool warm = observed >= w->span / 32;
        w->l1_misses++;
        w->warm_l1_misses += warm;
        if (miss(w->l2, L2_LINES, address, 6)) {
            w->l2_misses++;
            w->warm_l2_misses += warm;
        }
    }
}

static void translate(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    for (size_t i = 0; i < qemu_plugin_tb_n_insns(tb); i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint64_t pc = qemu_plugin_insn_vaddr(insn);
        for (size_t n = 0; n < count; n++) {
            struct cache_window *w = &windows[n];
            if (w->start <= pc && pc < w->end) {
                qemu_plugin_register_vcpu_mem_cb(insn, memory, QEMU_PLUGIN_CB_NO_REGS,
                                                 QEMU_PLUGIN_MEM_RW, w);
            }
        }
    }
}

static void finish(qemu_plugin_id_t id, void *arg)
{
    for (size_t i = 0; i < count; i++) {
        char text[640];
        const struct cache_window *w = &windows[i];
        int used = snprintf(text, sizeof(text), "Q2_CACHE_WINDOW {\"span\":%" PRIu64
                 ",\"loads\":%" PRIu64 ",\"stores\":%" PRIu64
                 ",\"bytes\":%" PRIu64 ",\"unique_lines\":%" PRIu64
                 ",\"l1_misses\":%" PRIu64
                 ",\"l2_misses\":%" PRIu64 ",\"rejected\":%" PRIu64,
                 w->span, w->loads, w->stores, w->bytes, w->unique_lines, w->l1_misses,
                 w->l2_misses, w->rejected);
        if (prefix) {
            used += snprintf(text + used, sizeof(text) - used,
                             ",\"base\":%" PRIu64 ",\"warm_l1_misses\":%" PRIu64
                             ",\"warm_l2_misses\":%" PRIu64 ",\"after_prefix\":%" PRIu64,
                             w->base, w->warm_l1_misses, w->warm_l2_misses, w->after_prefix);
        }
        snprintf(text + used, sizeof(text) - used, "}\n");
        qemu_plugin_outs(text);
    }
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id,
                                           const qemu_info_t *info, int argc,
                                           char **argv)
{
    for (int i = 0; i < argc; i++) {
        int tail = -1;
        if (strcmp(argv[i], "prefix=1") == 0) {
            prefix = true;
            continue;
        }
        if (sscanf(argv[i], "limit=%" SCNu64 "%n", &limit, &tail) == 1 &&
            tail >= 0 && argv[i][tail] == '\0') {
            continue;
        }
        if (count == MAX_WINDOWS) {
            return -1;
        }
        struct cache_window *w = &windows[count++];
        if (sscanf(argv[i], "window=%" SCNx64 ":%" SCNx64 ":%" SCNx64 ":%" SCNu64 "%n",
                   &w->start, &w->end, &w->base, &w->span, &tail) != 4 ||
            tail < 0 || argv[i][tail] != '\0' || w->start >= w->end ||
            w->span < 64 || w->span > 16 * 1024 * 1024 ||
            (w->span & (w->span - 1)) || w->base % 64 ||
            (count > 1 && windows[count - 2].end > w->start)) {
            return -1;
        }
    }
    if (!limit || limit > 2 * 1024 * 1024 || !count) {
        return -1;
    }
    for (size_t i = 0; i < count; i++) {
        struct cache_window *w = &windows[i];
        if (prefix && (limit % 2 || limit <= w->span / 32)) {
            return -1;
        }
        w->auto_base = prefix && w->base == 0;
    }
    qemu_plugin_register_vcpu_tb_trans_cb(id, translate);
    qemu_plugin_register_atexit_cb(id, finish, NULL);
    return 0;
}
