#!/usr/bin/env python3
"""Exercise radio-power.c with a deterministic virtual timer and power sink."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[2]
PREFIX = r'''
#include <assert.h>
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define NANOSECONDS_PER_SECOND 1000000000LL
#define QEMU_CLOCK_VIRTUAL 1

typedef struct {
    int64_t deadline;
    void (*fn)(void *);
    void *opaque;
} QEMUTimer;

typedef struct {
    char str[2048];
} GString;

static int64_t now;
static double rate = 24;
static double tail_ms, tail_trigger, watchdog;
static const char *state[3];
static double current[3];
static int components;
static uint64_t time_ns[2][9];

static void g_string_printf(GString *out, const char *format, ...)
    __attribute__((format(printf, 2, 3)));

static void g_string_printf(GString *out, const char *format, ...)
{
    va_list ap;

    va_start(ap, format);
    int n = vsnprintf(out->str, sizeof(out->str), format, ap);
    va_end(ap);
    assert(n >= 0 && (size_t)n < sizeof(out->str));
}

static int64_t qemu_clock_get_ns(int clock)
{
    assert(clock == QEMU_CLOCK_VIRTUAL);
    return now;
}

static void timer_init_ns(QEMUTimer *t, int clock, void (*fn)(void *),
                          void *opaque)
{
    assert(clock == QEMU_CLOCK_VIRTUAL);
    *t = (QEMUTimer) { -1, fn, opaque };
}

static void timer_mod(QEMUTimer *t, int64_t deadline)
{
    assert(deadline > now);
    t->deadline = deadline;
}

static bool timer_pending(QEMUTimer *t) { return t->deadline >= 0; }
static int64_t timer_expire_time_ns(QEMUTimer *t) { return t->deadline; }
static void timer_del(QEMUTimer *t) { t->deadline = -1; }

static double x2000_power_param(const char *param)
{
    struct { const char *name; double ma; } values[] = {
        { "wifi_enabled_ma", 5 }, { "wifi_off_ma", 0 }, { "wifi_ips_ma", .2 }, { "wifi_lps_ma", 2 },
        { "wifi_cam_ma", 45 }, { "wifi_tx_ma", 230 }, { "wifi_rx_ma", 65 },
        { "bt_off_ma", 0 }, { "bt_idle_ma", 2 }, { "bt_scan_ma", 12 },
        { "bt_connect_ma", 10 }, { "bt_a2dp_ma", 15 }, { "bt_uart_tx_ma", 1 },
    };

    if (!strcmp(param, "wifi_payload_mbps")) {
        return rate;
    }
    if (!strcmp(param, "wifi_lps_watchdog")) {
        return watchdog;
    }
    if (!strcmp(param, "wifi_tail_ms")) {
        return tail_ms;
    }
    if (!strcmp(param, "wifi_tail_trigger_bytes")) {
        return tail_trigger;
    }
    if (!strcmp(param, "wifi_tail_window_ms")) {
        return 1000;
    }
    for (size_t i = 0; i < ARRAY_SIZE(values); i++) {
        if (!strcmp(values[i].name, param)) {
            return values[i].ma;
        }
    }
    assert(!"unknown parameter");
    return 0;
}

static void x2000_power_set(int comp, const char *next, double ma)
{
    assert(comp >= 0 && comp < components);
    state[comp] = next;
    current[comp] = ma;
}

static int x2000_power_component(const char *name, const char *initial, double ma)
{
    const char *names[] = { "wifi", "bluetooth", "bt-uart" };
    assert(components < (int)ARRAY_SIZE(names));
    assert(!strcmp(name, names[components]));
    components++;
    x2000_power_set(components - 1, initial, ma);
    return components - 1;
}
'''
MAIN = r'''
static GString out;

static void advance(int64_t until)
{
    for (;;) {
        QEMUTimer *timer = NULL;
        QEMUTimer *timers[] = { &radio.wifi_timer, &radio.tail_timer, &radio.watchdog_timer };
        int64_t next = until;

        for (size_t i = 0; i < ARRAY_SIZE(timers); i++) {
            if (timer_pending(timers[i]) && timers[i]->deadline <= next) {
                timer = timers[i];
                next = timer->deadline;
            }
        }

        for (int comp = 0; comp < 2; comp++) {
            const RadioState *states = comp ? bt_states : wifi_states;
            size_t n = comp ? ARRAY_SIZE(bt_states) : ARRAY_SIZE(wifi_states);
            int index = find_state(states, n, state[comp]);

            assert(index >= 0);
            time_ns[comp][index] += next - now;
        }
        now = next;
        if (!timer) {
            break;
        }
        timer_del(timer);
        timer->fn(timer->opaque);
    }
}

static void mode(char *component, char *value, bool accepted)
{
    char *args[] = { component, value };

    assert((!strcmp(x2000_radio_control(2, args, &out), "ok")) == accepted);
}

static void report(void)
{
    const char *reply = x2000_radio_control(0, NULL, &out);

    assert(!strncmp(reply, "ok {", 4));
    puts(reply + 3);
}

/* Mirror the 40 paced 16 KiB writes used on the Q2. Ethernet framing
 * here is a scenario input. Real headers, retries and ACKs were not traced. */
static int paced(const char *role)
{
    const bool tx = !strcmp(role, "tx");
    const bool sham = !strcmp(role, "sham");
    int64_t last = 0;
    if (!tx && !sham && strcmp(role, "rx")) {
        return 2;
    }
    x2000_radio_init();
    tail_ms = 8650;
    tail_trigger = 32768;
    mode("wifi", "lps", true);
    for (int piece = 0; piece < 40; piece++) {
        last = piece * INT64_C(125000000);
        advance(last);
        for (unsigned left = sham ? 0 : 16384; left; ) {
            unsigned payload = left < 1460 ? left : 1460;
            x2000_radio_packet(tx, payload + 54);
            left -= payload;
        }
    }
    int64_t deadline = timer_expire_time_ns(&radio.tail_timer);
    assert(sham ? deadline < 0 : deadline > last);
    advance(INT64_C(25000000000));
    assert(!wifi_remaining() && !strcmp(state[0], "lps"));
    printf("{\"role\":\"%s\",\"last_offer_ns\":%" PRId64
           ",\"tail_expiry_ns\":%" PRId64 ",\"lps_ns\":%" PRIu64
           ",\"rx_ns\":%" PRIu64 ",\"tx_ns\":%" PRIu64
           ",\"tail_ns\":%" PRIu64 "}\n",
           role, last, deadline, time_ns[0][WIFI_LPS], time_ns[0][WIFI_RX],
           time_ns[0][WIFI_TX], time_ns[0][WIFI_TAIL]);
    report();
    return 0;
}

static void wlan_frame(char *direction, size_t len, bool accepted)
{
    char size[32];
    char *args[] = { "wifi-frame", direction, size };

    snprintf(size, sizeof(size), "%zu", len);
    assert((!strcmp(x2000_radio_control(3, args, &out), "ok")) == accepted);
}

static int watchdog_paced(const char *role)
{
    bool small = !strcmp(role, "prior-small") || !strcmp(role, "watchdog-small");
    bool prior = !strcmp(role, "prior-small");
    bool tx = !strcmp(role, "watchdog-tx");
    if (!small && !tx && strcmp(role, "watchdog-rx")) {
        return 2;
    }

    x2000_radio_init();
    watchdog = prior ? 0 : 1;
    tail_ms = prior ? 8650 : 0;
    tail_trigger = prior ? 32768 : 0;
    mode("wifi", "lps", true);
    if (!prior) {
        mode("wifi", "tail", false);
        wlan_frame("rx", 54, false);
        /* Production control traffic is excluded even if large or sustained. */
        for (int i = 0; i < 45; i++) {
            x2000_radio_packet(false, 1500);
            x2000_radio_packet(true, 1500);
        }
        assert(!wifi_remaining() && !radio.watchdog_replayed[0] &&
               !radio.watchdog_replayed[1] && !radio.watchdog_awake);
    }
    if (small) {
        /* A synthetic no-user-payload exchange. Its counted small frames
         * are independent inputs, not inferred from opening a socket. */
        for (int i = 1; i <= 5; i++) {
            advance(i * INT64_C(100000000));
            if (prior) {
                x2000_radio_packet(i > 3, 54);
            } else {
                wlan_frame(i > 3 ? "tx" : "rx-unicast", 54, true);
            }
        }
        advance(WATCHDOG_NS - 1);
        assert(!radio.watchdog_awake && !strcmp(state[0], "lps"));
        advance(WATCHDOG_NS);
        assert(!strcmp(state[0], prior ? "lps" : "cam"));
        advance(2 * WATCHDOG_NS);
        assert(!radio.watchdog_awake && !strcmp(state[0], "lps"));
    } else {
        for (int piece = 0; piece < 40; piece++) {
            advance(piece * INT64_C(125000000));
            for (unsigned remaining = 16384; remaining;) {
                unsigned payload = remaining < 1460 ? remaining : 1460;
                wlan_frame(tx ? "tx" : "rx-unicast", payload + 54, true);
                remaining -= payload;
            }
        }
        advance(3 * WATCHDOG_NS);
        assert(!strcmp(state[0], "cam") && radio.watchdog_transition == 7);
        advance(7 * WATCHDOG_NS - 1);
        assert(radio.watchdog_awake && radio.watchdog_transition == 1);
        advance(7 * WATCHDOG_NS);
        assert(!radio.watchdog_awake && !strcmp(state[0], "lps"));
    }
    advance(25 * NANOSECONDS_PER_SECOND);
    printf("{\"role\":\"%s\",\"lps_ns\":%" PRIu64
           ",\"rx_ns\":%" PRIu64 ",\"tx_ns\":%" PRIu64
           ",\"cam_ns\":%" PRIu64 ",\"tail_ns\":%" PRIu64 "}\n",
           role, time_ns[0][WIFI_LPS], time_ns[0][WIFI_RX], time_ns[0][WIFI_TX],
           time_ns[0][WIFI_CAM], time_ns[0][WIFI_TAIL]);
    report();
    return 0;
}

static void watchdog_controls(void)
{
    watchdog = 2;
    tail_ms = 0;
    tail_trigger = 0;
    mode("wifi", "lps", false);
    watchdog = 1;
    tail_ms = 8650;
    mode("wifi", "lps", false);
    tail_ms = 0;
    mode("wifi", "lps", true);
    int64_t start = now;
    for (int i = 0; i < 5; i++) {
        wlan_frame("rx-other", 54, true);
    }
    advance(now + wifi_remaining() + radio.pending_ns);
    advance(start + WATCHDOG_NS);
    assert(!radio.watchdog_awake);
    for (int i = 0; i < 5; i++) {
        wlan_frame("rx-unicast", 54, true);
    }
    assert(radio.watchdog_awake);
    advance(now + wifi_remaining() + radio.pending_ns);
    assert(!strcmp(state[0], "cam"));
    mode("wifi", "off", true);
    assert(!timer_pending(&radio.watchdog_timer) && !radio.watchdog_awake);
    wlan_frame("rx-unicast", 54, false);

    mode("wifi", "lps", true);
    start = now;
    for (int i = 0; i < 8; i++) {
        wlan_frame("tx", 54, true);
    }
    advance(start + WATCHDOG_NS);
    assert(!radio.watchdog_awake);
    advance(now + 1);
    wlan_frame("tx", 54, true);
    assert(radio.watchdog_awake); /* ninth TX, strictly after two seconds */
    mode("wifi", "auto", true);
    assert(!radio.watchdog_awake && !timer_pending(&radio.watchdog_timer));
}

int main(int argc, char **argv)
{
    if (argc == 2) {
        if (!strcmp(argv[1], "watchdog-controls")) {
            x2000_radio_init();
            watchdog_controls();
            return 0;
        }
        return !strncmp(argv[1], "watchdog-", 9) || !strcmp(argv[1], "prior-small")
            ? watchdog_paced(argv[1]) : paced(argv[1]);
    }
    x2000_radio_init();
    assert(components == 3);
    x2000_radio_packet(true, 1200);
    x2000_radio_packet(false, 600);
    report();

    x2000_radio_gpio(0, 0);
    assert(!strcmp(state[0], "off") && !strcmp(state[1], "off"));
    x2000_radio_gpio(1, -1);
    assert(!strcmp(state[0], "enabled") && !strcmp(state[1], "unmodeled"));
    assert(current[0] == 5);

    mode("wifi", "tx", false);
    rate = INFINITY;
    mode("wifi", "lps", false);
    assert(!strcmp(state[0], "enabled"));
    rate = 24;
    mode("wifi", "lps", true);
    mode("wifi", "tail", false);
    mode("bt", "scan", true);
    assert(current[1] == 12);
    mode("bt", "connect", true);
    assert(current[1] == 10);
    mode("bt", "a2dp", true);
    x2000_radio_gpio(0, 0);
    x2000_radio_bt_uart_tx(true, 0);
    assert(current[2] == 1 && current[1] == 15);
    x2000_radio_bt_uart_tx(false, 50000);
    assert(current[2] == 0 && current[1] == 15);
    x2000_radio_bt_uart_tx(true, 0);
    x2000_radio_bt_uart_tx(false, 0);
    assert(current[2] == 0);
    x2000_radio_bt_uart_tx(true, 0);
    x2000_radio_bt_uart_tx(false, 10000);
    assert(current[0] == 2 && current[1] == 15);
    x2000_radio_packet(true, 1200);
    x2000_radio_packet(true, 600);
    x2000_radio_packet(false, 300);
    x2000_radio_packet(false, 300);
    assert(current[0] == 230);
    advance(400000);
    assert(current[0] == 230);
    mode("wifi", "cam", true);
    advance(600000);
    assert(current[0] == 65);
    advance(800000);
    assert(current[0] == 45);
    assert(time_ns[0][WIFI_TX] == 600000);
    assert(time_ns[0][WIFI_RX] == 200000);
    assert(time_ns[1][find_state(bt_states, ARRAY_SIZE(bt_states), "a2dp")] == 800000);
    report();

    x2000_radio_packet(false, 1200);
    x2000_radio_packet(true, 1200);
    advance(900000);
    mode("wifi", "ips", true);
    mode("bt", "auto", true);
    assert(current[0] == .2 && current[1] == 0);
    advance(2000000);
    assert(current[0] == .2 && !timer_pending(&radio.wifi_timer));
    report();

    mode("wifi", "cam", true);
    for (unsigned i = 0; i < RADIO_QUEUE + 3; i++) {
        x2000_radio_packet(i % 2, 300);
    }
    advance(28000000);
    assert(current[0] == 45 && !timer_pending(&radio.wifi_timer));
    report();

    tail_ms = 8.65 * 1000;
    tail_trigger = 32768;
    mode("wifi", "lps", true);
    int64_t begin = now;
    x2000_radio_packet(false, 64);
    advance(begin + NANOSECONDS_PER_SECOND);
    assert(!timer_pending(&radio.tail_timer));
    for (unsigned i = 0; i < 32; i++) {
        x2000_radio_packet(false, 1200);
        if (radio.tail_activity_triggers)
            break;
        advance(now + 1000000);
    }
    int64_t drain = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + wifi_remaining();
    assert(radio.tail_activity_triggers == 1 && !strcmp(state[0], "rx"));
    advance(drain);
    assert(!strcmp(state[0], "tail") && current[0] == 2);
    advance(drain + 4 * NANOSECONDS_PER_SECOND);
    mode("wifi", "tail", true);
    int64_t expires = timer_expire_time_ns(&radio.tail_timer);
    x2000_radio_packet(true, 64);
    assert(!strcmp(state[0], "tx"));
    advance(now + wifi_remaining());
    assert(!strcmp(state[0], "tail") && timer_expire_time_ns(&radio.tail_timer) == expires);
    advance(expires - 1);
    assert(!strcmp(state[0], "tail"));
    advance(expires);
    assert(!strcmp(state[0], "lps") && !timer_pending(&radio.tail_timer));

    mode("wifi", "tail", true);
    mode("wifi", "auto", true);
    assert(!strcmp(state[0], "off") && !timer_pending(&radio.tail_timer));
    tail_ms = INFINITY;
    mode("wifi", "lps", false);
    assert(!strcmp(state[0], "off"));
    report();
    return 0;
}
'''


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    implementation = ROOT / "hw/mips/x2000" / "radio-power.c"
    source_digest = digest(implementation)
    source = out / "radio-control.c"
    binary = out / "radio-control"
    source.write_text(PREFIX + "\n".join(
        line for line in implementation.read_text().splitlines()
        if not line.startswith("#include ")
    ) + "\n" + MAIN)
    compiled = subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", str(source),
         "-o", str(binary)], capture_output=True, timeout=30,
    )
    (out / "compile.log").write_bytes(compiled.stdout + compiled.stderr)
    compiled.check_returncode()
    result = subprocess.run([str(binary)], capture_output=True, timeout=30)
    (out / "run.log").write_bytes(result.stdout + result.stderr)
    result.check_returncode()
    default, drained, interrupted, saturated, tail = map(
        json.loads, result.stdout.splitlines()
    )
    assert default["wifi_mode"] == default["bt_mode"] == "unmodeled"
    assert default["tx_excluded"] == default["rx_excluded"] == 1
    assert default["tx_bytes"] == 1200 and default["rx_bytes"] == 600
    assert drained["wifi_mode"] == "cam" and drained["bt_mode"] == "a2dp"
    assert drained["tx_modeled"] == drained["rx_modeled"] == 2
    assert drained["pending_ns"] == drained["overflow_frames"] == 0
    assert interrupted["interrupted_ns"] == 700000
    assert interrupted["pending_ns"] == 0 and interrupted["bt_mode"] == "off"
    assert drained["bt_uart_tx_bytes"] == 2
    assert drained["bt_uart_tx_nominal_ns"] == 60000
    assert drained["wl_enable"] == drained["bt_enable"] == 0
    assert drained["wifi_override"] and drained["bt_override"]
    assert not interrupted["bt_override"]
    assert saturated["overflow_frames"] == 1 and saturated["pending_ns"] == 0
    assert tail["wifi_tail_activity_triggers"] == 1
    assert tail["wifi_tail_explicit_triggers"] == 2
    assert tail["wifi_tail_remaining_ns"] == 0
    paced_results = {}
    for role in ('sham', 'rx', 'tx'):
        trial = subprocess.run([str(binary), role], capture_output=True, timeout=10, check=True)
        occupancy, radio = map(json.loads, trial.stdout.splitlines())
        assert radio['overflow_frames'] == radio['interrupted_ns'] == radio['pending_ns'] == 0
        assert sum(occupancy[k] for k in ('lps_ns', 'rx_ns', 'tx_ns', 'tail_ns')) == 25_000_000_000
        assert radio['wifi_tail_explicit_triggers'] == 0
        if role == 'sham':
            assert occupancy['lps_ns'] == 25_000_000_000 and occupancy['tail_expiry_ns'] == -1
        else:
            assert radio[role + '_modeled'] == 40 * 12
            assert radio[role + '_bytes'] == 40 * (16384 + 12 * 54)
            assert radio['wifi_tail_activity_triggers'] and occupancy[role + '_ns'] > 0
        paced_results[role] = dict(exposure=occupancy, final_radio=radio)
    assert paced_results['rx']['exposure']['tail_ns'] == paced_results['tx']['exposure']['tail_ns']
    control = subprocess.run([str(binary), "watchdog-controls"], capture_output=True, timeout=10, check=True)
    assert not control.stdout and not control.stderr
    watchdog_results = {}
    for role in ("prior-small", "watchdog-small", "watchdog-rx", "watchdog-tx"):
        trial = subprocess.run([str(binary), role], capture_output=True, timeout=10, check=True)
        occupancy, radio = map(json.loads, trial.stdout.splitlines())
        assert sum(occupancy[k] for k in ('lps_ns', 'rx_ns', 'tx_ns', 'cam_ns', 'tail_ns')) == 25_000_000_000
        assert radio['pending_ns'] == radio['overflow_frames'] == occupancy['tail_ns'] == 0
        if role == "prior-small":
            assert occupancy["cam_ns"] == 0 and radio["wifi_tail_activity_triggers"] == 0
        else:
            assert radio["tx_excluded"] == radio["rx_excluded"] == 45
            assert radio["tx_modeled"] == radio["rx_modeled"] == 0
            assert radio["wifi_watchdog_cam_entries"] == radio["wifi_watchdog_lps_entries"] == 1
            if role == "watchdog-small":
                assert occupancy["cam_ns"] == 2_000_000_000
            else:
                direction = role.removeprefix("watchdog-")
                assert radio[f"wifi_watchdog_{direction}_frames"] == 480
        watchdog_results[role] = dict(exposure=occupancy, final_radio=radio)
    assert digest(implementation) == source_digest
    evidence = {
        "source_sha256": source_digest,
        "test_source_sha256": digest(source),
        "binary_sha256": digest(binary),
        "log_sha256": digest(out / "run.log"),
        "reports": [default, drained, interrupted, saturated, tail],
        "paced_workload": paced_results,
        "watchdog_workload": watchdog_results,
        "paced_conditions": {"user_payload_bytes_per_active_arm": 655360, "chunks": 40,
                             "chunk_period_ms": 125, "tcp_mss_bytes": 1460,
                             "ethernet_ip_tcp_header_bytes": 54, "ack_or_background_traffic": False,
                             "effective_mbps": 24, "tail_ms": 8650,
                             "trigger_bytes": 32768, "trigger_window_ms": 1000},
        "scope": "actual radio model, synthetic timer and power sink",
    }
    (out / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    run(parser.parse_args().out)
