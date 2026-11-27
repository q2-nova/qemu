/*
 * X2000 DDR/PHY control-flow model. Register/status evidence is the Q2
 * stock SPL and kernel deep-sleep code. The model acknowledges digital
 * self-refresh/PHY/DFI/calibration transitions, rejects out-of-order writes
 * and traps DRAM traffic while self-refresh is active. It does not model
 * analog retention, training margins, electrical timing or power saving.
 *
 * 0x13012ff0 is a synthetic qtest-only fault mask, never a hardware ABI:
 * bit0 SR entry ack, bit1 PLL lock, bit2 DFI done, bit3 calibration done,
 * bit4 SR exit ack. Zero is normal. All completion remains immediate.
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/log.h"
#include "hw/sysbus.h"
#include "hw/core/cpu.h"
#include "x2000.h"

#define DDR_BASE 0x13010000
#define DDR_SIZE 0x3000
#define FAULT_REG 0x2ff0
#define DDRC_CTRL      0x10
#define DDRC_DLP       0x20
#define DDRC_AUTOSR_EN 0x28
#define DDRC_AUTOSR_CNT 0x30
#define DDRC_ACTPD     (1u << 15)
#define DDRC_PD_CCE    (1u << 7)
#define DDRC_SR_CCE    (1u << 4)

typedef struct {
    MemoryRegion mr, controller, dram_guard;
    uint32_t reg[DDR_SIZE / 4];
    uint32_t faults;
    uint64_t enters, exits, wakes, violations, dram_accesses;
    uint64_t inspection_accesses, first_access_addr, first_access_pc;
    uint64_t first_protocol_addr, first_protocol_pc;
    bool inspecting, first_access_inspection;
    bool self_refresh, dfi_start, pll_down, calibration, wake_requested;
    bool needs_training;
    bool boot_via_spl, cold_pll_reset_allowed;
    int64_t exposure_at_ns, self_refresh_ns, pll_down_ns, unavailable_ns;
    int64_t auto_powerdown_configured_ns, auto_refresh_configured_ns;
} X2000Ddr;
static X2000Ddr *the_ddr;

void x2000_ddr_inspection(bool active)
{
    if (the_ddr) {
        the_ddr->inspecting = active;
    }
}
bool x2000_ddr_ram_available(void)
{
    return !the_ddr || (!the_ddr->self_refresh && !the_ddr->needs_training);
}
static void dram_access(X2000Ddr *s, hwaddr off)
{
    if (!s->dram_accesses) {
        s->first_access_addr = off;
        s->first_access_pc = current_cpu ? CPU_GET_CLASS(current_cpu)->get_pc(current_cpu) : 0;
        s->first_access_inspection = s->inspecting;
    }
    s->dram_accesses++;
    if (s->inspecting) {
        s->inspection_accesses++;
    }
}
static MemTxResult dram_read(void *opaque, hwaddr off, uint64_t *v,
                             unsigned size, MemTxAttrs attrs)
{
    X2000Ddr *s = opaque;
    dram_access(s, off);
    *v = 0;
    qemu_log_mask(LOG_GUEST_ERROR, "x2000-ddr: DRAM read while unavailable at 0x%"
                  HWADDR_PRIx "\n", off);
    return MEMTX_ERROR;
}
static MemTxResult dram_write(void *opaque, hwaddr off, uint64_t v,
                              unsigned size, MemTxAttrs attrs)
{
    X2000Ddr *s = opaque;
    dram_access(s, off);
    qemu_log_mask(LOG_GUEST_ERROR, "x2000-ddr: DRAM write while unavailable at 0x%"
                  HWADDR_PRIx "\n", off);
    return MEMTX_ERROR;
}
static const MemoryRegionOps dram_ops = {
    .read_with_attrs = dram_read, .write_with_attrs = dram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

bool x2000_ddr_prepare_wake(void)
{
    X2000Ddr *s = the_ddr;
    if (!s || s->wake_requested || !s->self_refresh || !s->pll_down ||
        !s->dfi_start || !x2000_cpm_ddr_reset_wake()) {
        return false;
    }
    s->wake_requested = true;
    s->wakes++;
    return true;
}
void x2000_ddr_stats(GString *out)
{
    X2000Ddr *s = the_ddr;
    g_string_append_printf(out,
        "{\"self_refresh\":%s,\"pll_down\":%s,\"dfi_start\":%s,"
        "\"faults\":%u,\"enters\":%" PRIu64 ",\"exits\":%" PRIu64
        ",\"reset_wakes\":%" PRIu64 ",\"protocol_errors\":%" PRIu64
        ",\"dram_accesses_while_unavailable\":%" PRIu64 "}",
        s->self_refresh ? "true" : "false", s->pll_down ? "true" : "false",
        s->dfi_start ? "true" : "false", s->faults, s->enters, s->exits,
        s->wakes, s->violations, s->dram_accesses);
    /* Keep total guard accesses unchanged; identify host instrumentation
     * separately so an unexpected read is investigated, never hidden.
     */
    g_string_truncate(out, out->len - 1);
    g_string_append_printf(out,
        ",\"profiler_inspection_accesses\":%" PRIu64
        ",\"first_access_addr\":%" PRIu64 ",\"first_access_pc\":%" PRIu64
        ",\"first_access_profiler\":%s}",
        s->inspection_accesses, s->first_access_addr, s->first_access_pc,
        s->first_access_inspection ? "true" : "false");
    g_string_truncate(out, out->len - 1);
    g_string_append_printf(out, ",\"first_protocol_addr\":%" PRIu64
                           ",\"first_protocol_pc\":%" PRIu64
                           ",\"cold_pll_reset_allowed\":%s}",
                           s->first_protocol_addr, s->first_protocol_pc,
                           s->cold_pll_reset_allowed ? "true" : "false");
}
static unsigned ddr_powerdown_timer(X2000Ddr *s)
{
    return (s->reg[DDRC_CTRL >> 2] >> 12) & 7;
}

static bool ddr_active_powerdown_configured(X2000Ddr *s)
{
    unsigned timer = ddr_powerdown_timer(s);

    return (s->reg[DDRC_CTRL >> 2] & DDRC_ACTPD) && timer >= 1 && timer <= 5;
}

static bool ddr_auto_refresh_configured(X2000Ddr *s)
{
    return s->reg[DDRC_AUTOSR_EN >> 2] & 1;
}

static void ddr_exposure_account(X2000Ddr *s, int64_t now)
{
    int64_t dt = MAX(0, now - s->exposure_at_ns);

    if (s->self_refresh) {
        s->self_refresh_ns += dt;
    }
    if (s->pll_down) {
        s->pll_down_ns += dt;
    }
    if (s->self_refresh || s->needs_training) {
        s->unavailable_ns += dt;
    }
    if (ddr_active_powerdown_configured(s)) {
        s->auto_powerdown_configured_ns += dt;
    }
    if (ddr_auto_refresh_configured(s)) {
        s->auto_refresh_configured_ns += dt;
    }
    s->exposure_at_ns = now;
}

void x2000_ddr_exposure_json(GString *out, int64_t now)
{
    X2000Ddr *s = the_ddr;

    ddr_exposure_account(s, now);
    uint32_t ctrl = s->reg[DDRC_CTRL >> 2];

    g_string_append_printf(out, "{\"self_refresh\":%s,\"phy_pll_down\":%s"
                           ",\"available\":%s,\"self_refresh_ns\":%" PRId64
                           ",\"phy_pll_down_ns\":%" PRId64
                           ",\"unavailable_ns\":%" PRId64,
                           s->self_refresh ? "true" : "false",
                           s->pll_down ? "true" : "false",
                           x2000_ddr_ram_available() ? "true" : "false",
                           s->self_refresh_ns, s->pll_down_ns, s->unavailable_ns);
    /* The register-selected policy says nothing about DRAM idle residency.
     * Only guest-driven manual transitions affect the guard and manual time.
     */
    g_string_append_printf(out,
        ",\"automatic_idle_policy\":{\"ctrl\":%u,\"dlp\":%u,"
        "\"autosr_enable\":%u,\"autosr_count\":%u,"
        "\"active_powerdown\":%s,\"powerdown_timer_code\":%u,"
        "\"powerdown_clock_control\":%s,\"self_refresh_clock_control\":%s,"
        "\"automatic_powerdown_configured_ns\":%" PRId64 ","
        "\"automatic_self_refresh_configured_ns\":%" PRId64 ","
        "\"automatic_residency_modeled\":false}}",
        ctrl, s->reg[DDRC_DLP >> 2], s->reg[DDRC_AUTOSR_EN >> 2],
        s->reg[DDRC_AUTOSR_CNT >> 2],
        ctrl & DDRC_ACTPD ? "true" : "false", ddr_powerdown_timer(s),
        ctrl & DDRC_PD_CCE ? "true" : "false",
        ctrl & DDRC_SR_CCE ? "true" : "false",
        s->auto_powerdown_configured_ns, s->auto_refresh_configured_ns);
}

static void violation(X2000Ddr *s, hwaddr off)
{
    uint64_t pc = current_cpu ? CPU_GET_CLASS(current_cpu)->get_pc(current_cpu) : 0;
    if (!s->violations) {
        s->first_protocol_addr = DDR_BASE + off;
        s->first_protocol_pc = pc;
    }
    s->violations++;
    qemu_log_mask(LOG_GUEST_ERROR,
                  "x2000-ddr: invalid transition at +0x%" HWADDR_PRIx
                  " PC=0x%" PRIx64 " sr=%u dfi=%u pll_down=%u\n", off,
                  pc, s->self_refresh, s->dfi_start, s->pll_down);
}
static uint64_t ddr_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Ddr *s = opaque;
    uint32_t v = s->reg[off >> 2];
    switch (off & ~3) {
    case 0: v = (v & ~4U) | (s->self_refresh ? 4 : 0); break;
    case 0x10c8:
        v = (v & ~8U) | (!s->pll_down && !(s->faults & 2) ? 8 : 0); break;
    case 0x10cc:
        v = (v & ~3U) | (!s->pll_down && !s->dfi_start &&
                         !(s->faults & (2 | 4 | 8)) ? 3 : 0); break;
    case 0x2004:
        v = (v & ~1U) | (!s->pll_down && !s->dfi_start &&
                         !(s->faults & (2 | 4)) ? 1 : 0); break;
    case FAULT_REG: v = s->faults; break;
    }
    return v >> ((off & 3) * 8);
}
static void ddr_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Ddr *s = opaque;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = (size == 4 ? 0xffffffffu : ((1u << (size * 8)) - 1)) << shift;
    uint32_t val = (s->reg[off >> 2] & ~mask) | (((uint32_t)v << shift) & mask);

    ddr_exposure_account(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    switch (off & ~3) {
    case FAULT_REG: s->faults = val & 31; return;
    case DDRC_CTRL:
        if ((val & 0x20) && !s->self_refresh) {
            if (s->reg[DDRC_DLP >> 2] || s->reg[DDRC_AUTOSR_EN >> 2] ||
                (val & 0x7040) || s->pll_down) {
                violation(s, off);
            } else if (!(s->faults & 1)) {
                s->self_refresh = true;
                s->wake_requested = false;
                s->enters++;
                /* Preserve the interrupt state at SR entry: a pending local
                 * timer can make WAIT return before a requested wake source.
                 * This is diagnostic evidence, never a wake-source filter.
                 */
                GString *irq_state = g_string_new(NULL);
                x2000_ccu_stats(irq_state);
                qemu_log_mask(LOG_GUEST_ERROR,
                              "x2000-ddr: SR entry IRQ state %s\n", irq_state->str);
                g_string_free(irq_state, true);
                memory_region_set_enabled(&s->dram_guard, true);
            }
        } else if (!(val & 0x20) && s->self_refresh) {
            if (s->pll_down || s->dfi_start) {
                violation(s, off);
            } else if (!(s->faults & 16)) {
                s->self_refresh = false;
                s->needs_training = true;
                s->calibration = false;
                s->exits++;
            }
        }
        break;
    case 0x2000:
        if ((val & 8) && !s->dfi_start && !s->self_refresh) {
            violation(s, off);
        }
        if (!(val & 8) && s->dfi_start && s->pll_down) {
            violation(s, off);
        }
        s->dfi_start = !!(val & 8);
        break;
    case 0x1084:
        if ((val & 2) && !s->pll_down) {
            /* Pinned Q2 SPL PC b2402df4 resets the PHY PLL once before
             * initializing DRAM. That cold reset is not retained-RAM sleep.
             * Direct-kernel boots have already initialized DDR. Consume this
             * one-shot on the first PLL-down transition, so every subsequent
             * runtime transition requires SR and DFI init-start as before.
             */
            if ((!s->self_refresh || !s->dfi_start) &&
                !(s->cold_pll_reset_allowed && !s->self_refresh &&
                  !s->dfi_start && !s->needs_training)) {
                violation(s, off);
            }
            s->cold_pll_reset_allowed = false;
        }
        s->pll_down = !!(val & 2);
        break;
    case 0x1008:
        if (val & 1) {
            if (s->self_refresh || s->dfi_start || s->pll_down) {
                violation(s, off);
            }
            s->calibration = true;
        } else if (s->needs_training && s->calibration &&
                   !s->self_refresh && !s->dfi_start && !s->pll_down &&
                   !(s->faults & (2 | 4 | 8))) {
            s->needs_training = false;
            memory_region_set_enabled(&s->dram_guard, false);
        }
        break;
    }
    if (qemu_loglevel_mask(LOG_UNIMP) &&
        ((off & ~3) == DDRC_CTRL || (off & ~3) == DDRC_DLP ||
         (off & ~3) == DDRC_AUTOSR_EN || (off & ~3) == DDRC_AUTOSR_CNT)) {
        uint64_t pc = current_cpu ? CPU_GET_CLASS(current_cpu)->get_pc(current_cpu) : 0;

        qemu_log("Q2_DDR_POLICY off=0x%02" HWADDR_PRIx " value=0x%08x pc=0x%016" PRIx64 "\n",
                 off & ~3, val, pc);
    }
    s->reg[off >> 2] = val;
}
static const MemoryRegionOps ddr_ops = {
    .read = ddr_read, .write = ddr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};
static void ddr_reset(void *opaque)
{
    X2000Ddr *s = opaque;
    ddr_exposure_account(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    memset(s->reg, 0, sizeof(s->reg));
    s->reg[DDRC_CTRL >> 2] = 0x7040;
    s->reg[DDRC_DLP >> 2] = 7;
    s->reg[DDRC_AUTOSR_EN >> 2] = 1;
    s->faults = 0;
    s->self_refresh = s->dfi_start = s->pll_down = false;
    s->calibration = s->wake_requested = s->needs_training = false;
    s->enters = s->exits = s->wakes = s->violations = s->dram_accesses = 0;
    s->inspection_accesses = s->first_access_addr = s->first_access_pc = 0;
    s->first_protocol_addr = s->first_protocol_pc = 0;
    s->inspecting = s->first_access_inspection = false;
    s->cold_pll_reset_allowed = s->boot_via_spl;
    memory_region_set_enabled(&s->dram_guard, false);
}

void x2000_ddr_spl_handoff(void)
{
    X2000Ddr *s = the_ddr;

    /* Last policy stores from the actual Q2 NAND SPL:
     * CTRL at b2402d00, AUTOSR_CNT at b2402cc4, AUTOSR_EN at b2402d50.
     * Do not import later Linux readbacks or create an automatic residency.
     */
    ddr_exposure_account(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    s->reg[DDRC_CTRL >> 2] = 0x0000b092;
    s->reg[DDRC_AUTOSR_CNT >> 2] = 0x31000101;
    s->reg[DDRC_AUTOSR_EN >> 2] = 1;
}
void x2000_ddr_create(MemoryRegion *sysmem, bool boot_via_spl)
{
    X2000Ddr *s = the_ddr = g_new0(X2000Ddr, 1);
    s->boot_via_spl = boot_via_spl;
    memory_region_init_io(&s->mr, NULL, &ddr_ops, s, "x2000.ddr", DDR_SIZE);
    memory_region_add_subregion_overlap(sysmem, DDR_BASE, &s->mr, 1);
    /* The running Q2 kernel uses this DDRC window, unlike the SPL. */
    memory_region_init_alias(&s->controller, NULL, "x2000.ddrc", &s->mr, 0, 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0x134f0000, &s->controller, 1);
    memory_region_init_io(&s->dram_guard, NULL, &dram_ops, s,
                          "x2000.dram-self-refresh", 128 * 1024 * 1024);
    memory_region_set_enabled(&s->dram_guard, false);
    memory_region_add_subregion_overlap(sysmem, 0, &s->dram_guard, 10);
    qemu_register_reset(ddr_reset, s);
}
