/*
 * Power-state tracing, energy model and simulated battery for `-M q2`.
 *
 * Device models report component states (x2000_power_set) and short bursts
 * of activity (x2000_power_pulse); each state carries a battery current. The
 * model integrates energy per component on the virtual clock, writes every
 * state change to a trace (machine property power-trace=FILE, lines
 * "seconds component state mA"), and runs a battery:
 *
 *   V = OCV(SOC) - I * R0 - V1,  dV1/dt = (I * R1 - V1) / (R1 * C1)
 *
 * whose terminal voltage and state of charge drive the AXP2101 and CW2015
 * readings once a second, so the stock fuel-gauge path and the device-side
 * A/B harness see the modelled battery.
 *
 * Coefficients are battery-equivalent estimates. Historical whole-board
 * USB contrasts inform the quiet, wired-audio and display priors. The
 * per-core active estimate comes from battery voltage sag and assumed R0.
 * See docs/qemu-energy-model.md for the scope of each observation and the
 * measurements still required. The power-model machine property accepts
 * coefficient overrides as name/value lines. Component energy in this
 * emulator is integrated on its virtual clock.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "qemu/timer.h"
#include "qemu/thread.h"
#include "qemu/error-report.h"
#include "hw/core/cpu.h"
#include "cpu.h"
#include "x2000.h"

#define MAX_COMP    32
#define NSTATE      32

typedef struct {
    const char *name;
    double value;
    const char *doc;
} PowerParam;

/* mA at the battery unless noted. */
static PowerParam params[] = {
    { "base_ma", 78, "quiet awake board residual, USB-informed prior" },
    { "cpu_active_ma", 49, "per core executing; from -7.4 mV / R0" },
    { "cpu_wait_ma", 0, "per core in WAIT, above base (guess)" },
    { "backlight_full_ma", 30, "backlight at 100 % duty (guess)" },
    { "panel_ma", 18, "DSI panel awake and displaying (aggregate display prior)" },
    { "panel_blank_ma", 1, "DSI panel awake and blank (guess)" },
    { "display_scanout_ma", 25, "DPU refresh pulse per completed frame (assumed split)" },
    { "display_update_ma", 10, "DPU changed-frame pulse increment (guess)" },
    { "audio_ma", 3, "I2S, audio DMA while playing (guess)" },
    { "dac_ma", 31, "DAC streaming: about 114 mW analog + 7 mW codec digital (coarse)" },
    { "dac_held_ma", 29, "DAC analog held or shutting down (assumed as streaming)" },
    { "dac_digital_ma", 1.7, "DAC digital on, analog off (coarse residual)" },
    { "dac_standby_ma", 0.5, "DAC supply on, blocks powered down or reset (guess)" },
    { "sd_ma", 35, "microSD wire activity fallback (guess)" },
    { "sd_command_ma", -1, "microSD command; defaults to sd_ma" },
    { "sd_transfer_ma", -1, "microSD data transfer; defaults to sd_ma" },
    { "sd_idle_ma", 0.5, "microSD powered, no wire traffic (guess)" },
    { "nand_ma", 20, "SPI NAND activity fallback (guess)" },
    { "nand_array_read_ma", -1, "SPI NAND page read; defaults to nand_ma" },
    { "nand_program_ma", -1, "SPI NAND page program; defaults to nand_ma" },
    { "nand_erase_ma", -1, "SPI NAND block erase; defaults to nand_ma" },
    { "nand_command_ma", -1, "SPI NAND wire command; defaults to nand_ma" },
    { "nand_transfer_ma", -1, "SPI NAND wire transfer; defaults to nand_ma" },
    { "nand_idle_ma", 0.05, "SPI NAND standby (guess)" },
    { "wheel_ma", 1, "CST816T scanning (guess)" },
    { "wheel_touch_ma", 2, "CST816T while in contact (guess)" },
    { "wheel_boot_ma", 1, "CST816T bootloader (guess)" },
    { "touchscreen_reset_ma", 0, "touchscreen held in reset (unmeasured)" },
    { "touchscreen_scan_ma", 1, "touchscreen released from reset (guess)" },
    { "touchscreen_touch_ma", 2, "touchscreen while in contact (guess)" },
    { "wifi_off_ma", 0, "radio powered down" },
    { "wifi_enabled_ma", 5, "enabled, unknown mode: quiet ~20 mW USB contrast at 4 V" },
    { "wifi_ips_ma", 0.2, "inactive power save (guess)" },
    { "wifi_lps_ma", 2, "leisure power save, average incl. beacons (guess)" },
    { "wifi_cam_ma", 45, "awake, receiving idle (guess)" },
    { "wifi_tx_ma", 230, "transmitting (guess)" },
    { "wifi_rx_ma", 65, "receiving a frame (guess)" },
    { "wifi_tail_ms", 0, "awake tail duration after qualified traffic (0 disables)" },
    { "wifi_tail_trigger_bytes", 0, "leaky activity credit required for an automatic tail (0 explicit only)" },
    { "wifi_tail_window_ms", 1000, "time to drain one threshold of activity credit" },
    { "wifi_lps_watchdog", 0, "opt-in RTL8733BS packet-count replay; excludes USB RNDIS in LPS" },
    { "wifi_payload_mbps", 24, "RNDIS Ethernet payload rate proxy (guess)" },
    { "bt_off_ma", 0, "Bluetooth powered down (scenario)" },
    { "bt_idle_ma", 2, "Bluetooth idle (scenario guess)" },
    { "bt_scan_ma", 12, "Bluetooth inquiry (scenario guess)" },
    { "bt_connect_ma", 10, "Bluetooth connection setup (scenario guess)" },
    { "bt_a2dp_ma", 15, "Bluetooth controller streaming (scenario guess)" },
    { "bt_uart_tx_ma", 1, "host UART0 TX shifter incremental current (guess)" },
    { "capacity_mah", 1100, "battery capacity (unknown; guess)" },
    { "r0_ohm", 0.15, "series resistance (assumed)" },
    { "r1_ohm", 0.05, "relaxation resistance (assumed)" },
    { "c1_f", 1200, "relaxation capacitance (assumed, tau = 60 s)" },
    { "soc_start", 0.80, "initial state of charge" },
};

double x2000_power_param(const char *name)
{
    for (int i = 0; i < ARRAY_SIZE(params); i++) {
        if (!strcmp(params[i].name, name)) {
            return params[i].value;
        }
    }
    error_report("x2000-power: no parameter %s", name);
    abort();
}

/* Li-ion open-circuit voltage against SOC (typical curve). */
static const double ocv_table[][2] = {
    { 0.00, 3.30 }, { 0.05, 3.55 }, { 0.10, 3.65 }, { 0.20, 3.72 },
    { 0.30, 3.76 }, { 0.40, 3.80 }, { 0.50, 3.84 }, { 0.60, 3.89 },
    { 0.70, 3.95 }, { 0.80, 4.02 }, { 0.90, 4.09 }, { 1.00, 4.18 },
};

static double ocv(double soc)
{
    int n = ARRAY_SIZE(ocv_table);

    if (soc <= 0) {
        return ocv_table[0][1];
    }
    for (int i = 1; i < n; i++) {
        if (soc <= ocv_table[i][0]) {
            double f = (soc - ocv_table[i - 1][0]) /
                       (ocv_table[i][0] - ocv_table[i - 1][0]);
            return ocv_table[i - 1][1] + f * (ocv_table[i][1] -
                                              ocv_table[i - 1][1]);
        }
    }
    return ocv_table[n - 1][1];
}

typedef struct {
    char name[16];
    int state;                  /* index into states[] */
    const char *states[NSTATE];
    double ma;
    int64_t since;
    int64_t time_ns[NSTATE];
    double mj;
    bool tracks_reads;
    uint64_t read_bytes;
    bool tracks_duty;
    double duty;
    double duty_ns;
    double accounted_volt_s;    /* global voltage integral at last accounting */
    QEMUTimer idle_timer;       /* ends a pulse */
    const char *pulse_idle;
    double pulse_idle_ma;
} PowerComp;

typedef enum {
    CPU_ACTIVE, CPU_WAIT, CPU_OFF, CPU_STATE_COUNT,
} CpuResidencyState;

#define CPU_RATE_POINTS 64
typedef struct {
    uint64_t cpu_hz, l2_hz;
    int64_t ns[CPU_STATE_COUNT][CPU_STATE_COUNT];
} CpuRatePoint;

static struct {
    QemuMutex lock;
    bool init;
    FILE *trace;
    PowerComp comp[MAX_COMP];
    int ncomp;
    int base;
    int cpu[X2000_NCPU];
    CpuResidencyState cpu_state[X2000_NCPU];
    CpuRatePoint cpu_rates[CPU_RATE_POINTS];
    unsigned cpu_rate_count;
    CpuRatePoint *cpu_rate;
    uint64_t cpu_hz, l2_hz;
    bool cpu_rate_known;
    int64_t cpu_rate_overflow_ns;
    unsigned active_cpus;
    int64_t cpu_count_since;
    int64_t cpu_count_ns[X2000_NCPU + 1];
    uint64_t wakeups[X2000_NCPU][8];
    /* battery */
    struct {
        unsigned sample_bytes;
        X2000I2SPcmCount count;
    } i2s_dma0_pcm[8][16];
    double soc, v1, total_ma;
    int64_t batt_ns;
    double volt_s;              /* terminal voltage integrated over virtual time */
    char profile_sha256[65];
    char *run_id;
    bool batt_auto;
    I2CSlave *axp, *cw;
    QEMUTimer batt_timer;
} pw;

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static double vterm(void)
{
    return ocv(pw.soc) - pw.total_ma / 1000.0 * x2000_power_param("r0_ohm") -
           pw.v1;
}

/* Advance the battery to `t` at the present total current. */
static void battery_advance(int64_t t)
{
    double dt = (t - pw.batt_ns) / 1e9;
    double i = pw.total_ma / 1000.0;
    double r1 = x2000_power_param("r1_ohm"), c1 = x2000_power_param("c1_f");

    if (dt <= 0) {
        return;
    }
    double before = vterm();
    pw.soc -= i * dt / 3600.0 / (x2000_power_param("capacity_mah") / 1000.0);
    pw.soc = MAX(pw.soc, 0);
    pw.v1 += (i * r1 - pw.v1) * (1 - exp(-dt / (r1 * c1)));
    pw.volt_s += (before + vterm()) * 0.5 * dt;
    pw.batt_ns = t;
}

/* Close the current interval of component c at time t. */
static void comp_account(PowerComp *c, int64_t t)
{
    int64_t dt = t - c->since;

    if (dt > 0) {
        c->time_ns[c->state] += dt;
        if (c->tracks_duty) {
            c->duty_ns += c->duty * dt;
        }
        c->mj += c->ma * (pw.volt_s - c->accounted_volt_s);
        c->accounted_volt_s = pw.volt_s;
    }
    c->since = t;
}

static int state_index(PowerComp *c, const char *state)
{
    for (int i = 0; i < NSTATE && c->states[i]; i++) {
        if (!strcmp(c->states[i], state)) {
            return i;
        }
    }
    for (int i = 0; i < NSTATE; i++) {
        if (!c->states[i]) {
            c->states[i] = state;
            return i;
        }
    }
    error_report("x2000-power: too many states for %s", c->name);
    abort();
}

static void set_locked_at(int id, const char *state, double ma, int64_t t)
{
    PowerComp *c = &pw.comp[id];
    int s = state_index(c, state);

    if (s == c->state && ma == c->ma) {
        return;
    }
    battery_advance(t);
    comp_account(c, t);
    pw.total_ma += ma - c->ma;
    c->state = s;
    c->ma = ma;
    if (pw.trace) {
        fprintf(pw.trace, "%.6f %s %s %.3f\n", t / 1e9, c->name, state, ma);
    }
}

static void set_locked(int id, const char *state, double ma)
{
    set_locked_at(id, state, ma, now_ns());
}

void x2000_power_set(int id, const char *state, double ma)
{
    if (id < 0) {
        return;
    }
    qemu_mutex_lock(&pw.lock);
    if (pw.comp[id].pulse_idle) {
        timer_del(&pw.comp[id].idle_timer);
        pw.comp[id].pulse_idle = NULL;
    }
    set_locked(id, state, ma);
    qemu_mutex_unlock(&pw.lock);
}

/* Account the pad duty under the same lock and time base as power-json.
 * Duty is independent of the profile's current, even if current is zero. */
void x2000_power_set_duty(int id, double duty, double full_ma)
{
    if (id < 0) {
        return;
    }
    qemu_mutex_lock(&pw.lock);
    PowerComp *c = &pw.comp[id];
    int64_t t = now_ns();

    if (duty != c->duty) {
        battery_advance(t);
        comp_account(c, t);
        c->duty = duty;
    }
    c->tracks_duty = true;
    set_locked_at(id, duty > 0 ? "on" : "off", duty * full_ma, t);
    qemu_mutex_unlock(&pw.lock);
}

/* Monotone completed payload bytes. The observation has no battery cost. */
void x2000_power_add_read_bytes(int id, uint64_t bytes)
{
    qemu_mutex_lock(&pw.lock);
    PowerComp *c = &pw.comp[id];

    c->tracks_reads = true;
    c->read_bytes += bytes;
    qemu_mutex_unlock(&pw.lock);
}

/* Observe completed DMA0 payload without charging it to any power state. */
void x2000_power_i2s_dma0_pcm_add(unsigned code, unsigned channels,
                                  unsigned sample_bytes,
                                  const X2000I2SPcmCount *count)
{
    qemu_mutex_lock(&pw.lock);
    pw.i2s_dma0_pcm[code][channels - 1].sample_bytes = sample_bytes;
    X2000I2SPcmCount *dst = &pw.i2s_dma0_pcm[code][channels - 1].count;
    dst->zero_frames += count->zero_frames;
    dst->nonzero_frames += count->nonzero_frames;
    dst->underrun_attempts += count->underrun_attempts;
    qemu_mutex_unlock(&pw.lock);
}

static void pulse_end(void *opaque)
{
    PowerComp *c = opaque;

    qemu_mutex_lock(&pw.lock);
    if (c->pulse_idle) {
        set_locked(c - pw.comp, c->pulse_idle, c->pulse_idle_ma);
        c->pulse_idle = NULL;
    }
    qemu_mutex_unlock(&pw.lock);
}

void x2000_power_pulse(int id, const char *state, double ma, int64_t ns,
                       const char *idle, double idle_ma)
{
    PowerComp *c;

    if (id < 0) {
        return;
    }
    c = &pw.comp[id];
    qemu_mutex_lock(&pw.lock);
    set_locked(id, state, ma);
    c->pulse_idle = idle;
    c->pulse_idle_ma = idle_ma;
    int64_t end = now_ns() + ns;
    if (!timer_pending(&c->idle_timer) ||
        timer_expire_time_ns(&c->idle_timer) < end) {
        timer_mod(&c->idle_timer, end);
    }
    qemu_mutex_unlock(&pw.lock);
}

int x2000_power_component(const char *name, const char *state, double ma)
{
    PowerComp *c;

    qemu_mutex_lock(&pw.lock);
    assert(pw.ncomp < MAX_COMP);
    c = &pw.comp[pw.ncomp];
    pstrcpy(c->name, sizeof(c->name), name);
    c->state = state_index(c, state);
    c->since = now_ns();
    battery_advance(c->since);
    c->accounted_volt_s = pw.volt_s;
    timer_init_ns(&c->idle_timer, QEMU_CLOCK_VIRTUAL, pulse_end, c);
    int id = pw.ncomp++;
    set_locked(id, state, ma);
    qemu_mutex_unlock(&pw.lock);
    return id;
}

/* Count concurrency under the same lock and clock as marginal CPU states. */
static void account_cpu_count(int64_t t)
{
    if (t > pw.cpu_count_since) {
        int64_t elapsed = t - pw.cpu_count_since;

        pw.cpu_count_ns[ctpop32(pw.active_cpus)] += elapsed;
        if (!pw.cpu_rate && pw.cpu_rate_known &&
            pw.cpu_rate_count < CPU_RATE_POINTS) {
            pw.cpu_rate = &pw.cpu_rates[pw.cpu_rate_count++];
            pw.cpu_rate->cpu_hz = pw.cpu_hz;
            pw.cpu_rate->l2_hz = pw.l2_hz;
        }
        if (pw.cpu_rate) {
            pw.cpu_rate->ns[pw.cpu_state[0]][pw.cpu_state[1]] += elapsed;
        } else {
            pw.cpu_rate_overflow_ns += elapsed;
        }
        pw.cpu_count_since = t;
    }
}

void x2000_power_cpu_rate(uint64_t cpu_hz, uint64_t l2_hz)
{
    qemu_mutex_lock(&pw.lock);
    if (pw.cpu_rate_known && pw.cpu_hz == cpu_hz && pw.l2_hz == l2_hz) {
        qemu_mutex_unlock(&pw.lock);
        return;
    }

    account_cpu_count(now_ns());
    pw.cpu_rate = NULL;
    pw.cpu_hz = cpu_hz;
    pw.l2_hz = l2_hz;
    pw.cpu_rate_known = true;
    for (unsigned i = 0; i < pw.cpu_rate_count; i++) {
        CpuRatePoint *point = &pw.cpu_rates[i];

        if (point->cpu_hz == cpu_hz && point->l2_hz == l2_hz) {
            pw.cpu_rate = point;
            break;
        }
    }
    qemu_mutex_unlock(&pw.lock);
}

static void set_cpu_locked(int n, CpuResidencyState state, double ma)
{
    int64_t t = now_ns();

    account_cpu_count(t);
    pw.cpu_state[n] = state;
    if (state == CPU_ACTIVE) {
        pw.active_cpus |= 1u << n;
    } else {
        pw.active_cpus &= ~(1u << n);
    }
    static const char *const names[] = {
        [CPU_ACTIVE] = "active", [CPU_WAIT] = "wait", [CPU_OFF] = "off",
    };
    set_locked_at(pw.cpu[n], names[state], ma, t);
}

/* CPU active/WAIT from the target hook (vCPU threads). */
static void power_idle_notify(CPUState *cs, bool idle, uint32_t ip)
{
    unsigned n = cs->cpu_index;

    if (n >= X2000_NCPU) {
        return;
    }
    qemu_mutex_lock(&pw.lock);
    if (pw.cpu_state[n] != CPU_OFF && (pw.cpu_state[n] == CPU_WAIT) != idle) {
        if (!idle) {
            for (int b = 0; b < 8; b++) {
                if (ip & (1u << b)) {
                    pw.wakeups[n][b]++;
                }
            }
        }
        set_cpu_locked(n, idle ? CPU_WAIT : CPU_ACTIVE,
                       x2000_power_param(idle ? "cpu_wait_ma" : "cpu_active_ma"));
    }
    qemu_mutex_unlock(&pw.lock);
}

void x2000_power_cpu_off(int n, bool off)
{
    qemu_mutex_lock(&pw.lock);
    set_cpu_locked(n, off ? CPU_OFF : CPU_ACTIVE,
                   off ? 0 : x2000_power_param("cpu_active_ma"));
    qemu_mutex_unlock(&pw.lock);
}

static void battery_tick(void *opaque)
{
    qemu_mutex_lock(&pw.lock);
    battery_advance(now_ns());
    double v = vterm();
    qemu_mutex_unlock(&pw.lock);
    if (pw.batt_auto && pw.axp && pw.cw) {
        unsigned mv = v * 1000, pct = pw.soc * 100 + 0.5;

        x2000_axp2101_set_battery(pw.axp, mv, pct);
        x2000_cw2015_set_battery(pw.cw, mv, pct);
    }
    timer_mod(&pw.batt_timer, now_ns() + NANOSECONDS_PER_SECOND);
}

void x2000_power_battery_manual(bool manual)
{
    pw.batt_auto = !manual;
}

void x2000_power_report(GString *out)
{
    double total = 0;

    qemu_mutex_lock(&pw.lock);
    int64_t t = now_ns();
    battery_advance(t);
    for (int i = 0; i < pw.ncomp; i++) {
        comp_account(&pw.comp[i], t);
        total += pw.comp[i].mj;
    }
    g_string_append_printf(out, "t=%.3fs I=%.1fmA V=%.4f SOC=%.4f%% "
                           "E=%.1fmJ", t / 1e9, pw.total_ma, vterm(),
                           pw.soc * 100, total);
    for (int i = 0; i < pw.ncomp; i++) {
        PowerComp *c = &pw.comp[i];

        g_string_append_printf(out, " | %s %.1fmJ", c->name, c->mj);
        for (int s = 0; s < NSTATE && c->states[s]; s++) {
            g_string_append_printf(out, " %s=%.3fs", c->states[s],
                                   c->time_ns[s] / 1e9);
        }
    }
    for (int n = 0; n < X2000_NCPU; n++) {
        g_string_append_printf(out, " | cpu%d wakeups ip2=%" PRIu64 " ip3=%"
                               PRIu64 " ip4=%" PRIu64 " ip7=%" PRIu64, n,
                               pw.wakeups[n][2], pw.wakeups[n][3],
                               pw.wakeups[n][4], pw.wakeups[n][7]);
    }
    qemu_mutex_unlock(&pw.lock);
}

/* Each cell is board virtual time, indexed by CPU0 then CPU1 state.
 * An off core retains its state under the shared CPM operating point.
 */
static void cpu_rate_json(GString *out)
{
    g_string_append_printf(out, "{\"overflow_ns\":%" PRId64
                           ",\"points\":[", pw.cpu_rate_overflow_ns);
    for (unsigned i = 0; i < pw.cpu_rate_count; i++) {
        const CpuRatePoint *p = &pw.cpu_rates[i];

        g_string_append_printf(out, "%s{\"cpu_hz\":%" PRIu64
                               ",\"l2_hz\":%" PRIu64 ",\"joint_ns\":[",
                               i ? "," : "", p->cpu_hz, p->l2_hz);
        for (unsigned a = 0; a < CPU_STATE_COUNT; a++) {
            g_string_append(out, a ? ",[" : "[");
            for (unsigned b = 0; b < CPU_STATE_COUNT; b++) {
                g_string_append_printf(out, "%s%" PRId64, b ? "," : "",
                                       p->ns[a][b]);
            }
            g_string_append_c(out, ']');
        }
        g_string_append(out, "]}");
    }
    g_string_append(out, "]}");
}

static void i2s_dma0_pcm_json(GString *out)
{
    const char *separator = "";

    g_string_append(out, ",\"i2s_dma0_pcm\":{\"formats\":[");
    for (unsigned code = 0; code < ARRAY_SIZE(pw.i2s_dma0_pcm); code++) {
        for (unsigned ch = 0; ch < ARRAY_SIZE(pw.i2s_dma0_pcm[code]); ch++) {
            unsigned sample_bytes = pw.i2s_dma0_pcm[code][ch].sample_bytes;
            const X2000I2SPcmCount *c = &pw.i2s_dma0_pcm[code][ch].count;

            if (!sample_bytes) {
                continue;
            }
            g_string_append_printf(out,
                "%s{\"format_code\":%u,\"channels\":%u,\"sample_bytes\":%u,"
                "\"zero_frames\":%" PRIu64 ",\"nonzero_frames\":%" PRIu64
                ",\"underrun_attempts\":%" PRIu64 "}", separator, code,
                ch + 1, sample_bytes, c->zero_frames, c->nonzero_frames,
                c->underrun_attempts);
            separator = ",";
        }
    }
    g_string_append(out, "]}");
}

/* Machine-readable cumulative counters. Consumers subtract two snapshots
 * from the same running machine to discard boot and fixture preparation. */
void x2000_power_json(GString *out)
{
    qemu_mutex_lock(&pw.lock);
    int64_t t = now_ns();
    battery_advance(t);
    g_string_append_printf(out, "{\"schema\":1,\"domain\":\"modeled-battery\","
                           "\"time_ns\":%" PRId64 ",\"profile_sha256\":\"%s\","
                           "\"run_id\":\"%s\",\"components\":{", t, pw.profile_sha256, pw.run_id);
    for (int i = 0; i < pw.ncomp; i++) {
        PowerComp *c = &pw.comp[i];
        comp_account(c, t);
        g_string_append_printf(out, "%s\"%s\":{\"energy_mj\":%.12g,"
                               "\"state\":\"%s\",\"ma\":%.12g,\"state_ns\":{",
                               i ? "," : "", c->name, c->mj,
                               c->states[c->state], c->ma);
        for (int j = 0; j < NSTATE && c->states[j]; j++) {
            g_string_append_printf(out, "%s\"%s\":%" PRId64,
                                   j ? "," : "", c->states[j], c->time_ns[j]);
        }
        g_string_append_c(out, '}');
        if (c->tracks_duty) {
            g_string_append_printf(out, ",\"duty_ns\":%.17g", c->duty_ns);
        }
        if (c->tracks_reads) {
            g_string_append_printf(out, ",\"read_bytes\":%" PRIu64, c->read_bytes);
        }
        g_string_append_c(out, '}');
    }
    account_cpu_count(t);
    g_string_append(out, "},\"cpu_active_count_ns\":[");
    for (int i = 0; i <= X2000_NCPU; i++) {
        g_string_append_printf(out, "%s%" PRId64, i ? "," : "",
                               pw.cpu_count_ns[i]);
    }
    g_string_append(out, "],\"cpu_rate_residency\":");
    cpu_rate_json(out);
    g_string_append(out, ",\"headphone_settings\":");
    x2000_cs43131_settings_json(out, t);
    i2s_dma0_pcm_json(out);
    g_string_append_c(out, '}');
    qemu_mutex_unlock(&pw.lock);
}

static void load_params(const char *path)
{
    g_autofree char *text = NULL;

    if (!g_file_get_contents(path, &text, NULL, NULL)) {
        error_report("x2000-power: cannot read %s", path);
        exit(1);
    }
    g_auto(GStrv) lines = g_strsplit(text, "\n", -1);
    for (int i = 0; lines[i]; i++) {
        char name[64], extra;
        double v;
        char *comment = strchr(lines[i], '#');
        if (comment) {
            *comment = 0;
        }
        char *line = g_strstrip(lines[i]);
        if (!*line) {
            continue;
        }
        if (sscanf(line, "%63s %lf %c", name, &v, &extra) != 2 ||
            !isfinite(v) || v < 0 ||
            (!strcmp(name, "soc_start") && v > 1) ||
            ((!strcmp(name, "capacity_mah") || !strcmp(name, "r1_ohm") ||
              !strcmp(name, "c1_f") || !strcmp(name, "wifi_payload_mbps")) && v == 0)) {
            error_report("x2000-power: invalid coefficient at %s:%d", path, i + 1);
            exit(1);
        }
        bool found = false;
        for (int j = 0; j < ARRAY_SIZE(params); j++) {
            if (!strcmp(params[j].name, name)) {
                params[j].value = v;
                found = true;
                break;
            }
        }
        if (!found) {
            error_report("x2000-power: unknown parameter %s in %s", name, path);
            exit(1);
        }
    }
}

void x2000_power_battery(I2CSlave *axp, I2CSlave *cw)
{
    pw.axp = axp;
    pw.cw = cw;
}

void x2000_power_init(const char *trace, const char *model)
{
    qemu_mutex_init(&pw.lock);
    if (model) {
        load_params(model);
    }
    g_autoptr(GChecksum) checksum = g_checksum_new(G_CHECKSUM_SHA256);
    for (int i = 0; i < ARRAY_SIZE(params); i++) {
        char buf[G_ASCII_DTOSTR_BUF_SIZE];
        g_ascii_dtostr(buf, sizeof(buf), params[i].value);
        g_checksum_update(checksum, (const guchar *)params[i].name, strlen(params[i].name) + 1);
        g_checksum_update(checksum, (const guchar *)buf, strlen(buf) + 1);
    }
    pstrcpy(pw.profile_sha256, sizeof(pw.profile_sha256), g_checksum_get_string(checksum));
    if (trace) {
        pw.trace = fopen(trace, "wx");
        if (!pw.trace) {
            error_report("x2000-power: cannot write %s", trace);
            exit(1);
        }
        setvbuf(pw.trace, NULL, _IOLBF, 0);
        fprintf(pw.trace, "# seconds component state mA (virtual clock)\n");
    }
    pw.run_id = g_uuid_string_random();
    pw.soc = x2000_power_param("soc_start");
    pw.batt_auto = true;
    pw.base = x2000_power_component("base", "on",
                                    x2000_power_param("base_ma"));
    for (int n = 0; n < X2000_NCPU; n++) {
        char name[8];

        snprintf(name, sizeof(name), "cpu%d", n);
        pw.cpu_state[n] = n ? CPU_OFF : CPU_ACTIVE;
        pw.cpu[n] = x2000_power_component(name, n ? "off" : "active",
                                          n ? 0 : x2000_power_param("cpu_active_ma"));
    }
    pw.active_cpus = 1;
    pw.cpu_count_since = now_ns();
    mips_idle_notify = power_idle_notify;
    timer_init_ns(&pw.batt_timer, QEMU_CLOCK_VIRTUAL, battery_tick, NULL);
    timer_mod(&pw.batt_timer, now_ns() + NANOSECONDS_PER_SECOND);
    pw.init = true;
}
