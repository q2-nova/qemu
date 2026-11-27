/*
 * Optional radio attribution for fixture workloads. USB RNDIS carries
 * observable Ethernet traffic; the Q2's SDIO Wi-Fi and UART HCI controllers
 * are absent. Baseline states are supplied by the scenario driver.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/timer.h"
#include "x2000.h"

#define RADIO_QUEUE 256
#define MAX_TAIL_MS 60000

typedef struct {
    const char *name;
    const char *parameter;
} RadioState;

enum {
    WIFI_UNMODELED,
    WIFI_OFF,
    WIFI_IPS,
    WIFI_LPS,
    WIFI_CAM,
    WIFI_ENABLED,
    WIFI_TX,
    WIFI_RX,
    WIFI_TAIL,
};

static const RadioState wifi_states[] = {
    [WIFI_UNMODELED] = { "unmodeled", NULL },
    [WIFI_OFF] = { "off", "wifi_off_ma" },
    [WIFI_IPS] = { "ips", "wifi_ips_ma" },
    [WIFI_LPS] = { "lps", "wifi_lps_ma" },
    [WIFI_CAM] = { "cam", "wifi_cam_ma" },
    [WIFI_ENABLED] = { "enabled", "wifi_enabled_ma" },
    [WIFI_TX] = { "tx", "wifi_tx_ma" },
    [WIFI_RX] = { "rx", "wifi_rx_ma" },
    [WIFI_TAIL] = { "tail", "wifi_lps_ma" },
};

enum {
    BT_UNMODELED,
    BT_OFF,
    BT_ENABLED,
};

static const RadioState bt_states[] = {
    [BT_UNMODELED] = { "unmodeled", NULL },
    [BT_OFF] = { "off", "bt_off_ma" },
    [BT_ENABLED] = { "enabled", "bt_idle_ma" },
    { "idle", "bt_idle_ma" },
    { "scan", "bt_scan_ma" },
    { "connect", "bt_connect_ma" },
    { "a2dp", "bt_a2dp_ma" },
};

typedef struct {
    int state;
    int64_t ns;
} RadioBurst;

/* ctl and the USB host timer call this under QEMU's big lock. */
static struct {
    int wifi_comp, bt_comp, uart_comp, wifi_state, bt_state;
    bool initialized;
    int wl_enable, bt_enable;
    bool wifi_override, bt_override;
    QEMUTimer wifi_timer, tail_timer, watchdog_timer;
    bool watchdog_awake, watchdog_busy, watchdog_tx_seen;
    unsigned watchdog_rx, watchdog_unicast, watchdog_tx, watchdog_tx_fast;
    unsigned watchdog_transition;
    int64_t watchdog_tx_start;
    uint64_t watchdog_replayed[2], watchdog_ticks;
    uint64_t watchdog_cam_entries, watchdog_lps_entries;
    double tail_activity_bytes;
    int64_t tail_activity_ns;
    uint64_t tail_activity_triggers, tail_explicit_triggers;
    RadioBurst pending[RADIO_QUEUE];
    unsigned head, len;
    int64_t pending_ns;
    uint64_t frames[2], bytes[2], modeled[2], excluded[2];
    uint64_t overflow_frames, interrupted_ns;
    uint64_t bt_uart_tx_bytes, bt_uart_tx_nominal_ns;
} radio = { .wl_enable = -1, .bt_enable = -1 };

static void radio_set(int comp, const RadioState *state)
{
    double ma = state->parameter ? x2000_power_param(state->parameter) : 0;

    x2000_power_set(comp, state->name, ma);
}

static bool wifi_transfers(void)
{
    return radio.wifi_state == WIFI_LPS || radio.wifi_state == WIFI_CAM ||
           radio.wifi_state == WIFI_ENABLED;
}

static int64_t remaining(QEMUTimer *timer)
{
    if (!radio.initialized || !timer_pending(timer)) {
        return 0;
    }
    return MAX(0, timer_expire_time_ns(timer) -
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static int64_t wifi_remaining(void)
{
    return remaining(&radio.wifi_timer);
}

static void wifi_idle(void)
{
    int state = radio.wifi_state;

    if (radio.watchdog_awake) {
        state = WIFI_CAM;
    } else if (remaining(&radio.tail_timer)) {
        state = WIFI_TAIL;
    }

    radio_set(radio.wifi_comp, &wifi_states[state]);
}

static void wifi_tail_done(void *opaque)
{
    (void)opaque;
    if (!timer_pending(&radio.wifi_timer)) {
        wifi_idle();
    }
}

/* V0.136 RTL8733BS settled STA, stock slow transition, wifi_spec=0.
 * The replay counts driver-equivalent observations from the separate
 * command path. Ethernet USB control traffic supplies none of these. */
#define WATCHDOG_NS (2 * NANOSECONDS_PER_SECOND)

static bool wifi_watchdog_enabled(void)
{
    return radio.wifi_state == WIFI_LPS &&
           x2000_power_param("wifi_lps_watchdog") == 1;
}

static void wifi_watchdog_awake(bool awake)
{
    if (radio.watchdog_awake == awake) {
        return;
    }
    radio.watchdog_awake = awake;
    if (awake) {
        radio.watchdog_cam_entries++;
    } else {
        radio.watchdog_lps_entries++;
    }
    if (!timer_pending(&radio.wifi_timer)) {
        wifi_idle();
    }
}

static void wifi_watchdog_tick(void *opaque)
{
    (void)opaque;
    if (!wifi_watchdog_enabled()) {
        return;
    }

    unsigned threshold = radio.watchdog_busy ? 10 : 25;
    radio.watchdog_busy = radio.watchdog_rx > threshold ||
                          radio.watchdog_tx > threshold;
    bool traffic = radio.watchdog_unicast > 2 ||
                   radio.watchdog_unicast + radio.watchdog_tx > 8;
    if (traffic) {
        if (radio.watchdog_busy) {
            radio.watchdog_transition =
                MIN(30, MAX(4, radio.watchdog_transition) + 1);
        }
    } else {
        radio.watchdog_transition =
            MAX(2, radio.watchdog_transition) - 2;
    }
    wifi_watchdog_awake(traffic || radio.watchdog_transition != 0);
    radio.watchdog_rx = 0;
    radio.watchdog_unicast = 0;
    radio.watchdog_tx = 0;
    radio.watchdog_ticks++;
    timer_mod(&radio.watchdog_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              WATCHDOG_NS);
}

static void wifi_watchdog_frame(bool tx, bool unicast)
{
    if (tx) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        radio.watchdog_tx = MIN(1000, radio.watchdog_tx + 1);
        radio.watchdog_tx_fast = MIN(1000, radio.watchdog_tx_fast + 1);
        if (!radio.watchdog_tx_seen) {
            radio.watchdog_tx_seen = true;
            radio.watchdog_tx_start = now;
        } else if (now - radio.watchdog_tx_start > WATCHDOG_NS) {
            if (radio.watchdog_tx_fast > 8) {
                wifi_watchdog_awake(true);
            }
            radio.watchdog_tx_start = now;
            radio.watchdog_tx_fast = 0;
        }
    } else {
        radio.watchdog_rx = MIN(1000, radio.watchdog_rx + 1);
        if (unicast) {
            radio.watchdog_unicast = MIN(1000, radio.watchdog_unicast + 1);
            if (radio.watchdog_unicast > 4) {
                wifi_watchdog_awake(true);
            }
        }
    }
    radio.watchdog_replayed[tx]++;
}

static bool wifi_tail_config(void)
{
    double duration = x2000_power_param("wifi_tail_ms");
    double trigger = x2000_power_param("wifi_tail_trigger_bytes");
    double window = x2000_power_param("wifi_tail_window_ms");

    return duration >= 0 && duration <= MAX_TAIL_MS &&
           (duration == 0 || duration >= 1) &&
           trigger >= 0 && trigger <= INT32_MAX &&
           (trigger == 0 || trigger >= 1) &&
           window >= 1 && window <= MAX_TAIL_MS;
}

static bool wifi_tail_start(void)
{
    double duration = x2000_power_param("wifi_tail_ms");

    if (radio.wifi_state != WIFI_LPS || wifi_watchdog_enabled() ||
        !wifi_tail_config() || !duration) {
        return false;
    }
    /* Start after all already admitted airtime. The timer is independent:
     * unqualified frames can interrupt a tail, but cannot renew it. */
    int64_t deadline = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                       wifi_remaining() + radio.pending_ns + duration * 1000000;

    timer_mod(&radio.tail_timer, deadline);
    if (!timer_pending(&radio.wifi_timer)) {
        wifi_idle();
    }
    return true;
}

static void wifi_tail_activity(size_t bytes)
{
    double threshold = x2000_power_param("wifi_tail_trigger_bytes");

    if (radio.wifi_state != WIFI_LPS || threshold <= 0 ||
        x2000_power_param("wifi_tail_ms") == 0 || !wifi_tail_config()) {
        return;
    }
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double window_ns = x2000_power_param("wifi_tail_window_ms") * 1000000;

    /* Leaky byte credit differentiates a sustained/refill-sized burst from
     * isolated traffic. No protocol or RF claim is inferred from byte count. */
    radio.tail_activity_bytes = MAX(0, radio.tail_activity_bytes -
        (now - radio.tail_activity_ns) * threshold / window_ns) + bytes;
    radio.tail_activity_ns = now;
    if (radio.tail_activity_bytes >= threshold && wifi_tail_start()) {
        radio.tail_activity_bytes = 0;
        radio.tail_activity_triggers++;
    }
}

static void wifi_next(void *opaque)
{
    (void)opaque;
    if (!radio.len) {
        wifi_idle();
        return;
    }

    RadioBurst burst = radio.pending[radio.head];

    radio.head = (radio.head + 1) % RADIO_QUEUE;
    radio.len--;
    radio.pending_ns -= burst.ns;
    radio_set(radio.wifi_comp, &wifi_states[burst.state]);
    timer_mod(&radio.wifi_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              burst.ns);
}

static bool wifi_airtime(bool tx, size_t bytes, bool rndis)
{
    /*
     * Treat each supplied frame as payload at a configured effective rate.
     * This excludes 802.11 header, contention, ACK and retry costs.
     * Serialize TX and RX on one estimated link and expose model overload.
     */
    double mbps = x2000_power_param("wifi_payload_mbps");
    double estimate_ns = bytes * 8000.0 / mbps;
    int64_t ns;
    int state = tx ? WIFI_TX : WIFI_RX;
    unsigned tail = (radio.head + radio.len) % RADIO_QUEUE;
    unsigned prev = (tail + RADIO_QUEUE - 1) % RADIO_QUEUE;
    bool merge = radio.len && radio.pending[prev].state == state;
    bool busy = timer_pending(&radio.wifi_timer);
    int64_t remaining = wifi_remaining();

    if (!(estimate_ns >= 0 && estimate_ns <= NANOSECONDS_PER_SECOND) ||
        (radio.len == RADIO_QUEUE && !merge)) {
        radio.overflow_frames++;
        return false;
    }
    ns = MAX(1, (int64_t)estimate_ns);
    if (ns + radio.pending_ns + remaining > NANOSECONDS_PER_SECOND) {
        radio.overflow_frames++;
        return false;
    }

    if (rndis) {
        radio.modeled[tx]++;
    }
    if (!busy) {
        radio_set(radio.wifi_comp, &wifi_states[state]);
        timer_mod(&radio.wifi_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    } else {
        radio.pending_ns += ns;
        if (merge) {
            radio.pending[prev].ns += ns;
        } else {
            radio.pending[tail] = (RadioBurst) { state, ns };
            radio.len++;
        }
    }
    return true;
}

void x2000_radio_packet(bool tx, size_t bytes)
{
    radio.frames[tx]++;
    radio.bytes[tx] += bytes;
    if (!wifi_transfers() || wifi_watchdog_enabled()) {
        radio.excluded[tx]++;
    } else if (wifi_airtime(tx, bytes, true)) {
        wifi_tail_activity(bytes);
    }
}

static int find_state(const RadioState *states, size_t count, const char *name)
{
    for (size_t i = 0; i < count; i++) {
        if (!strcmp(states[i].name, name)) {
            return i;
        }
    }
    return -1;
}

void x2000_radio_init(void)
{
    radio.wifi_comp = x2000_power_component("wifi", "unmodeled", 0);
    radio.bt_comp = x2000_power_component("bluetooth", "unmodeled", 0);
    radio.uart_comp = x2000_power_component("bt-uart", "idle", 0);
    timer_init_ns(&radio.wifi_timer, QEMU_CLOCK_VIRTUAL, wifi_next, NULL);
    timer_init_ns(&radio.tail_timer, QEMU_CLOCK_VIRTUAL, wifi_tail_done, NULL);
    timer_init_ns(&radio.watchdog_timer, QEMU_CLOCK_VIRTUAL, wifi_watchdog_tick,
                  NULL);
    radio.initialized = true;
}

static void wifi_mode(int state)
{
    radio.wifi_state = state;
    timer_del(&radio.tail_timer);
    radio.tail_activity_bytes = 0;
    timer_del(&radio.watchdog_timer);
    radio.watchdog_awake = false;
    radio.watchdog_busy = false;
    radio.watchdog_tx_seen = false;
    radio.watchdog_rx = radio.watchdog_unicast = radio.watchdog_tx = 0;
    radio.watchdog_tx_fast = radio.watchdog_transition = 0;
    if (wifi_watchdog_enabled()) {
        timer_mod(&radio.watchdog_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  WATCHDOG_NS);
    }
    radio.tail_activity_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (timer_pending(&radio.wifi_timer)) {
        if (wifi_transfers()) {
            return;
        }
        radio.interrupted_ns += radio.pending_ns + wifi_remaining();
        radio.pending_ns = 0;
        radio.len = 0;
        timer_del(&radio.wifi_timer);
    }
    radio_set(radio.wifi_comp, &wifi_states[state]);
}

static void bt_mode(int state)
{
    radio.bt_state = state;
    radio_set(radio.bt_comp, &bt_states[state]);
}

/* A driven enable establishes a powered baseline, without a claim about
 * association, negotiated codec or firmware power-save state. */
static int wifi_pin_mode(void)
{
    return radio.wl_enable < 0 ? WIFI_UNMODELED :
           radio.wl_enable ? WIFI_ENABLED : WIFI_OFF;
}

static int bt_pin_mode(void)
{
    return radio.bt_enable < 0 ? BT_UNMODELED :
           radio.bt_enable ? BT_ENABLED : BT_OFF;
}

void x2000_radio_gpio(int wl_enable, int bt_enable)
{
    if (wl_enable != radio.wl_enable) {
        radio.wl_enable = wl_enable;
        if (!radio.wifi_override) {
            wifi_mode(wifi_pin_mode());
        }
    }
    if (bt_enable != radio.bt_enable) {
        radio.bt_enable = bt_enable;
        if (!radio.bt_override) {
            bt_mode(bt_pin_mode());
        }
    }
}

void x2000_radio_bt_uart_tx(bool active, uint64_t character_ns)
{
    if (character_ns) {
        radio.bt_uart_tx_bytes++;
        radio.bt_uart_tx_nominal_ns += character_ns;
    }
    x2000_power_set(radio.uart_comp, active ? "tx" : "idle",
                    active ? x2000_power_param("bt_uart_tx_ma") : 0);
}

const char *x2000_radio_control(int argc, char **argv, GString *out)
{
    if (!argc) {
        g_string_printf(out, "ok {\"wifi_mode\":\"%s\",\"bt_mode\":\"%s\","
                        "\"wifi_source\":\"%s\","
                        "\"bt_source\":\"uart0-observation+scenario\","
                        "\"wl_enable\":%d,\"bt_enable\":%d,"
                        "\"wifi_override\":%s,\"bt_override\":%s,"
                        "\"bt_uart_tx_bytes\":%" PRIu64 ","
                        "\"bt_uart_tx_nominal_ns\":%" PRIu64 ","
                        "\"tx_frames\":%" PRIu64 ",\"rx_frames\":%" PRIu64 ","
                        "\"tx_bytes\":%" PRIu64 ",\"rx_bytes\":%" PRIu64 ","
                        "\"tx_modeled\":%" PRIu64 ",\"rx_modeled\":%" PRIu64 ","
                        "\"tx_excluded\":%" PRIu64 ",\"rx_excluded\":%" PRIu64 ","
                        "\"pending_ns\":%" PRId64 ",\"overflow_frames\":%" PRIu64 ","
                        "\"interrupted_ns\":%" PRIu64 ","
                        "\"wifi_tail_remaining_ns\":%" PRId64 ","
                        "\"wifi_tail_activity_triggers\":%" PRIu64 ","
                        "\"wifi_tail_explicit_triggers\":%" PRIu64 ","
                        "\"wifi_watchdog_enabled\":%s,\"wifi_watchdog_awake\":%s,"
                        "\"wifi_watchdog_busy\":%s,\"wifi_watchdog_transition\":%u,"
                        "\"wifi_watchdog_ticks\":%" PRIu64 ","
                        "\"wifi_watchdog_rx_frames\":%" PRIu64 ","
                        "\"wifi_watchdog_tx_frames\":%" PRIu64 ","
                        "\"wifi_watchdog_cam_entries\":%" PRIu64 ","
                        "\"wifi_watchdog_lps_entries\":%" PRIu64 ","
                        "\"wifi_watchdog_next_ns\":%" PRId64 "}",
                        wifi_states[radio.wifi_state].name,
                        bt_states[radio.bt_state].name,
                        wifi_watchdog_enabled() ? "rtl8733bs-frame-replay" :
                        "usb-rndis+scenario",
                        radio.wl_enable, radio.bt_enable,
                        radio.wifi_override ? "true" : "false",
                        radio.bt_override ? "true" : "false",
                        radio.bt_uart_tx_bytes, radio.bt_uart_tx_nominal_ns,
                        radio.frames[1], radio.frames[0],
                        radio.bytes[1], radio.bytes[0],
                        radio.modeled[1], radio.modeled[0],
                        radio.excluded[1], radio.excluded[0],
                        radio.pending_ns + wifi_remaining(),
                        radio.overflow_frames, radio.interrupted_ns,
                        remaining(&radio.tail_timer), radio.tail_activity_triggers,
                        radio.tail_explicit_triggers,
                        wifi_watchdog_enabled() ? "true" : "false",
                        radio.watchdog_awake ? "true" : "false",
                        radio.watchdog_busy ? "true" : "false",
                        radio.watchdog_transition, radio.watchdog_ticks,
                        radio.watchdog_replayed[0], radio.watchdog_replayed[1],
                        radio.watchdog_cam_entries, radio.watchdog_lps_entries,
                        remaining(&radio.watchdog_timer));
        return out->str;
    }

    if (argc == 3 && !strcmp(argv[0], "wifi-frame")) {
        bool tx = !strcmp(argv[1], "tx");
        bool unicast = !strcmp(argv[1], "rx-unicast");
        char *end;
        unsigned long bytes = strtoul(argv[2], &end, 10);

        if (!wifi_watchdog_enabled() || (!tx && !unicast &&
            strcmp(argv[1], "rx-other")) || *end ||
            argv[2][0] < '0' || argv[2][0] > '9' || !bytes || bytes > 65535) {
            return "error: wifi-frame requires opted-in LPS, explicit direction and 1..65535 bytes";
        }
        /* Count the admitted frame once. Airtime overlays the single Wi-Fi
         * residency component, so CAM and busy framing cannot overlap. */
        if (!wifi_airtime(tx, bytes, false)) {
            return "error: wifi-frame airtime queue overflow";
        }
        wifi_watchdog_frame(tx, unicast);
        return "ok";
    }

    bool wifi = argc == 2 && !strcmp(argv[0], "wifi");
    bool bt = argc == 2 && !strcmp(argv[0], "bt");
    if (wifi && !strcmp(argv[1], "tail")) {
        if (!wifi_tail_start()) {
            return "error: tail requires wifi lps and an enabled bounded tail profile";
        }
        radio.tail_explicit_triggers++;
        return "ok";
    }
    int state = wifi ? find_state(wifi_states, WIFI_TX, argv[1]) :
                bt ? find_state(bt_states, ARRAY_SIZE(bt_states), argv[1]) : -1;

    bool automatic = (wifi || bt) && !strcmp(argv[1], "auto");

    if (!automatic && (state < 0 || (wifi && state == WIFI_ENABLED) ||
                       (bt && state == BT_ENABLED))) {
        return "error: usage: radio [wifi auto|unmodeled|off|ips|lps|cam|tail"
               " | bt auto|unmodeled|off|idle|scan|connect|a2dp]";
    }
    double watchdog = x2000_power_param("wifi_lps_watchdog");
    if (wifi && state == WIFI_LPS &&
        (watchdog != 0 && (watchdog != 1 ||
         x2000_power_param("wifi_tail_ms") != 0 ||
         x2000_power_param("wifi_tail_trigger_bytes") != 0))) {
        return "error: wifi_lps_watchdog must be 0 or 1 and cannot be combined with a byte tail";
    }
    if (wifi && state == WIFI_LPS && !wifi_tail_config()) {
        return "error: invalid wifi tail profile";
    }
    if (wifi && (state == WIFI_LPS || state == WIFI_CAM)) {
        double rate = x2000_power_param("wifi_payload_mbps");

        if (!isfinite(rate) || rate <= 0) {
            return "error: wifi_payload_mbps must be positive and finite";
        }
    }
    if (wifi) {
        radio.wifi_override = !automatic;
        wifi_mode(automatic ? wifi_pin_mode() : state);
    } else {
        radio.bt_override = !automatic;
        bt_mode(automatic ? bt_pin_mode() : state);
    }
    return "ok";
}
