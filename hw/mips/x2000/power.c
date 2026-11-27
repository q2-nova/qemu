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
 * Calibration. Only one device measurement constrains the currents so far
 * (docs/qemu-energy-model.md): a core spinning at 100 % lowers the
 * battery voltage by 7.4 mV. With the assumed R0 below that is 49 mA per
 * active core. Every other current, R0, R1, C1, the capacity and the OCV
 * table are datasheet-typical guesses, listed in `params` and
 * overridable with power-model=FILE ("name value" lines). Energy reported
 * here is model output, not a measurement.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/thread.h"
#include "qemu/error-report.h"
#include "hw/core/cpu.h"
#include "cpu.h"
#include "x2000.h"

#define MAX_COMP    32
#define NSTATE      8

typedef struct {
    const char *name;
    double value;
    const char *doc;
} PowerParam;

/* mA at the battery unless noted. */
static PowerParam params[] = {
    { "base_ma", 25, "SoC idle, DDR, PMIC quiescent (guess)" },
    { "cpu_active_ma", 49, "per core executing; from -7.4 mV / R0" },
    { "cpu_wait_ma", 0, "per core in WAIT, above base (guess)" },
    { "backlight_full_ma", 30, "backlight at 100 % duty (guess)" },
    { "panel_ma", 4, "panel and DPU while the display runs (guess)" },
    { "audio_ma", 3, "I2S, audio DMA while playing (guess)" },
    { "dac_ma", 22, "CS43131 playing into headphones (datasheet-typical)" },
    { "sd_ma", 35, "microSD transferring (guess)" },
    { "nand_ma", 20, "SPI NAND busy (guess)" },
    { "wheel_ma", 1, "CST816T scanning (guess)" },
    { "wifi_off_ma", 0, "radio powered down" },
    { "wifi_ips_ma", 0.2, "inactive power save (guess)" },
    { "wifi_lps_ma", 2, "leisure power save, average incl. beacons (guess)" },
    { "wifi_cam_ma", 45, "awake, receiving idle (guess)" },
    { "wifi_tx_ma", 230, "transmitting (guess)" },
    { "wifi_rx_ma", 65, "receiving a frame (guess)" },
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
    double mj;                  /* energy so far */
    QEMUTimer idle_timer;       /* ends a pulse */
    const char *pulse_idle;
    double pulse_idle_ma;
} PowerComp;

static struct {
    QemuMutex lock;
    bool init;
    FILE *trace;
    PowerComp comp[MAX_COMP];
    int ncomp;
    int base;
    int cpu[X2000_NCPU];
    bool cpu_idle[X2000_NCPU];
    uint64_t wakeups[X2000_NCPU][8];
    /* battery */
    double soc, v1, total_ma;
    int64_t batt_ns;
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
    pw.soc -= i * dt / 3600.0 / (x2000_power_param("capacity_mah") / 1000.0);
    pw.soc = MAX(pw.soc, 0);
    pw.v1 += (i * r1 - pw.v1) * (1 - exp(-dt / (r1 * c1)));
    pw.batt_ns = t;
}

/* Close the current interval of component c at time t. */
static void comp_account(PowerComp *c, int64_t t)
{
    int64_t dt = t - c->since;

    if (dt > 0) {
        c->time_ns[c->state] += dt;
        c->mj += c->ma * vterm() * dt / 1e9;    /* mA * V * s = mJ */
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
    return NSTATE - 1;
}

static void set_locked(int id, const char *state, double ma)
{
    PowerComp *c = &pw.comp[id];
    int64_t t = now_ns();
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

void x2000_power_set(int id, const char *state, double ma)
{
    if (id < 0) {
        return;
    }
    qemu_mutex_lock(&pw.lock);
    set_locked(id, state, ma);
    qemu_mutex_unlock(&pw.lock);
}

static void pulse_end(void *opaque)
{
    PowerComp *c = opaque;

    x2000_power_set(c - pw.comp, c->pulse_idle, c->pulse_idle_ma);
}

void x2000_power_pulse(int id, const char *state, double ma, int64_t ns,
                       const char *idle, double idle_ma)
{
    PowerComp *c = &pw.comp[id];

    if (id < 0) {
        return;
    }
    x2000_power_set(id, state, ma);
    c->pulse_idle = idle;
    c->pulse_idle_ma = idle_ma;
    int64_t end = now_ns() + ns;
    if (!timer_pending(&c->idle_timer) ||
        timer_expire_time_ns(&c->idle_timer) < end) {
        timer_mod(&c->idle_timer, end);
    }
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
    timer_init_ns(&c->idle_timer, QEMU_CLOCK_VIRTUAL, pulse_end, c);
    qemu_mutex_unlock(&pw.lock);
    x2000_power_set(pw.ncomp, state, ma);
    return pw.ncomp++;
}

/* CPU active/WAIT from the target hook (vCPU threads). */
static void power_idle_notify(CPUState *cs, bool idle, uint32_t ip)
{
    int n = cs->cpu_index;

    if (n >= X2000_NCPU) {
        return;
    }
    if (!idle) {
        if (pw.cpu_idle[n]) {
            for (int b = 0; b < 8; b++) {
                if (ip & (1u << b)) {
                    pw.wakeups[n][b]++;
                }
            }
        }
        if (!pw.cpu_idle[n]) {
            return;
        }
    } else if (pw.cpu_idle[n]) {
        return;
    }
    pw.cpu_idle[n] = idle;
    x2000_power_set(pw.cpu[n], idle ? "wait" : "active",
                    x2000_power_param(idle ? "cpu_wait_ma" : "cpu_active_ma"));
}

void x2000_power_cpu_off(int n, bool off)
{
    pw.cpu_idle[n] = false;
    x2000_power_set(pw.cpu[n], off ? "off" : "active",
                    off ? 0 : x2000_power_param("cpu_active_ma"));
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
    int64_t t = now_ns();
    double total = 0;

    qemu_mutex_lock(&pw.lock);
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

static void load_params(const char *path)
{
    g_autofree char *text = NULL;

    if (!g_file_get_contents(path, &text, NULL, NULL)) {
        error_report("x2000-power: cannot read %s", path);
        exit(1);
    }
    g_auto(GStrv) lines = g_strsplit(text, "\n", -1);
    for (int i = 0; lines[i]; i++) {
        char name[64];
        double v;

        if (lines[i][0] == '#' || sscanf(lines[i], "%63s %lf", name, &v) != 2) {
            continue;
        }
        bool found = false;
        for (int j = 0; j < ARRAY_SIZE(params); j++) {
            if (!strcmp(params[j].name, name)) {
                params[j].value = v;
                found = true;
            }
        }
        if (!found) {
            error_report("x2000-power: unknown parameter %s in %s", name, path);
            exit(1);
        }
    }
}

/* Forward an interrupt line, marking `comp` busy after each rising edge. */
typedef struct {
    qemu_irq target;
    int comp;
    int level;
} IrqProbe;

static void irq_probe(void *opaque, int n, int level)
{
    IrqProbe *p = opaque;

    if (level && !p->level) {
        x2000_power_pulse(p->comp, "busy", x2000_power_param("sd_ma"),
                          SCALE_MS, "idle", 0);
    }
    p->level = level;
    qemu_set_irq(p->target, level);
}

qemu_irq x2000_power_irq_probe(qemu_irq target, int comp)
{
    IrqProbe *p = g_new0(IrqProbe, 1);

    p->target = target;
    p->comp = comp;
    return qemu_allocate_irq(irq_probe, p, 0);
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
    if (trace) {
        pw.trace = fopen(trace, "w");
        if (!pw.trace) {
            error_report("x2000-power: cannot write %s", trace);
            exit(1);
        }
        setvbuf(pw.trace, NULL, _IOLBF, 0);
        fprintf(pw.trace, "# seconds component state mA (virtual clock)\n");
    }
    pw.soc = x2000_power_param("soc_start");
    pw.batt_auto = true;
    pw.base = x2000_power_component("base", "on",
                                    x2000_power_param("base_ma"));
    for (int n = 0; n < X2000_NCPU; n++) {
        char name[8];

        snprintf(name, sizeof(name), "cpu%d", n);
        pw.cpu[n] = x2000_power_component(name, n ? "off" : "active",
                                          n ? 0 : x2000_power_param("cpu_active_ma"));
    }
    mips_idle_notify = power_idle_notify;
    timer_init_ns(&pw.batt_timer, QEMU_CLOCK_VIRTUAL, battery_tick, NULL);
    timer_mod(&pw.batt_timer, now_ns() + NANOSECONDS_PER_SECOND);
    pw.init = true;
}
