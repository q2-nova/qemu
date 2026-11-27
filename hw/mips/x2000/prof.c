/*
 * Per-thread CPU profile of the guest, sampled every millisecond of virtual
 * time.
 *
 * For each core that is not in WAIT, the sample goes to the thread it is
 * running, in user or kernel mode. The thread comes from guest memory: the
 * stock kernel's resume() stores thread_info + 8160 in kernelsp[cpu]
 * (0x80B93388 + 4 * cpu) at every context switch; thread_info->task is at
 * offset 0, and in task_struct pid is at +680 and comm at +960 (from
 * show_registers). These offsets belong to the Linux 5.10 kernel in
 * Shanling's stock Q2 firmware; another kernel build needs its own.
 *
 * With -icount the virtual clock advances with instructions, so samples are
 * proportional to instructions executed; without it they measure emulated
 * time, which does not reflect the X2000's speed.
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "cpu.h"
#include "x2000.h"

#define SAMPLE_NS       SCALE_MS
#define KERNELSP        0x00b93388      /* physical */
#define TI_FROM_KSP     8160
#define TASK_PID        680
#define TASK_COMM       960

typedef struct {
    uint64_t user, kernel;
} ProfCount;

static struct {
    QEMUTimer timer;
    CPUState *cpu[X2000_NCPU];
    GHashTable *threads;        /* "pid comm" -> ProfCount */
    uint64_t idle[X2000_NCPU], unavailable[X2000_NCPU], samples;
} prof;

static uint32_t ld(uint32_t kseg0)
{
    return address_space_ldl_le(&address_space_memory, kseg0 & 0x1fffffff,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void prof_sample(void *opaque)
{
    for (int c = 0; c < X2000_NCPU; c++) {
        CPUState *cs = prof.cpu[c];

        if (cs->halted) {
            prof.idle[c]++;
            continue;
        }
        /* Sampling is host instrumentation, not a guest bus master. Do
         * not inspect task memory while real SRAM-only code is running.
         * Retain the active sample in a separate explicit bucket.
         */
        if (!x2000_ddr_ram_available()) {
            prof.unavailable[c]++;
            continue;
        }
        x2000_ddr_inspection(true);
        uint32_t ksp = ld(0x80000000 | (KERNELSP + 4 * c));
        uint32_t task = ksp >= 0x80000000 ? ld(ksp - TI_FROM_KSP) : 0;
        char comm[17] = "?";
        uint32_t pid = 0;

        if (task >= 0x80000000 && task < 0xa0000000) {
            pid = ld(task + TASK_PID);
            address_space_read(&address_space_memory,
                               (task + TASK_COMM) & 0x1fffffff,
                               MEMTXATTRS_UNSPECIFIED, comm, 16);
            comm[16] = 0;
        }
        x2000_ddr_inspection(false);
        g_autofree char *key = g_strdup_printf("%u %s", pid, comm);
        ProfCount *n = g_hash_table_lookup(prof.threads, key);
        if (!n) {
            n = g_new0(ProfCount, 1);
            g_hash_table_insert(prof.threads, g_strdup(key), n);
        }
        bool user = (MIPS_CPU(cs)->env.hflags & MIPS_HFLAG_KSU) ==
                    MIPS_HFLAG_UM;
        if (user) {
            n->user++;
        } else {
            n->kernel++;
        }
    }
    prof.samples++;
    timer_mod(&prof.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SAMPLE_NS);
}

static gint by_total(gconstpointer a, gconstpointer b)
{
    const ProfCount *x = g_hash_table_lookup(prof.threads, *(char **)a);
    const ProfCount *y = g_hash_table_lookup(prof.threads, *(char **)b);
    uint64_t tx = x->user + x->kernel, ty = y->user + y->kernel;

    return tx < ty ? 1 : tx > ty ? -1 : 0;
}

void x2000_prof_report(GString *out, bool reset)
{
    g_autoptr(GPtrArray) keys = g_ptr_array_new();
    GHashTableIter it;
    gpointer k;

    g_hash_table_iter_init(&it, prof.threads);
    while (g_hash_table_iter_next(&it, &k, NULL)) {
        g_ptr_array_add(keys, k);
    }

    g_ptr_array_sort(keys, by_total);
    g_string_append_printf(out, "samples=%" PRIu64 " (1 ms each) idle cpu0=%"
                           PRIu64 " cpu1=%" PRIu64 " sram cpu0=%" PRIu64
                           " cpu1=%" PRIu64, prof.samples,
                           prof.idle[0], prof.idle[1],
                           prof.unavailable[0], prof.unavailable[1]);
    for (int i = 0; i < keys->len && i < 25; i++) {
        ProfCount *n = g_hash_table_lookup(prof.threads, keys->pdata[i]);

        g_string_append_printf(out, " | %s user=%" PRIu64 " kernel=%" PRIu64,
                               (char *)keys->pdata[i], n->user, n->kernel);
    }
    if (reset) {
        g_hash_table_remove_all(prof.threads);
        memset(prof.idle, 0, sizeof(prof.idle));
        memset(prof.unavailable, 0, sizeof(prof.unavailable));
        prof.samples = 0;
    }
}

void x2000_prof_create(CPUState **cpus)
{
    for (int c = 0; c < X2000_NCPU; c++) {
        prof.cpu[c] = cpus[c];
    }
    prof.threads = g_hash_table_new_full(g_str_hash, g_str_equal, g_free,
                                         g_free);
    timer_init_ns(&prof.timer, QEMU_CLOCK_VIRTUAL, prof_sample, NULL);
    timer_mod(&prof.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SAMPLE_NS);
}
