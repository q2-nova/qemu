/*
 * I2C peripherals on the Q2's hardware I2C buses (bus numbers and addresses
 * from the scripts in /module_driver and the probe messages):
 *
 * - CW2015 fuel gauge, bus 0, 0x62. One-byte register pointer with
 *   auto-increment. 0x00 version, 0x02/0x03 VCELL (14 bits, 305 uV/LSB),
 *   0x04/0x05 SOC (%, 1/256 %), 0x06/0x07 remaining run time, 0x08 config,
 *   0x0A mode, 0x10-0x4F battery profile (CW2015 datasheet).
 * - Four CS43131 control endpoints, bus 5, 0x30..0x33 (stock module).
 *   Three address bytes, then an INCR control byte, then register data.
 *   Cirrus DS1155F2 sections 4.13 and 6; mainline cs43130 regmap pad_bits=8.
 *
 * Codec reset, ready delays and read-only/sticky status are modeled.
 * Analog conversion, supply sequencing and the external INT wire are not.
 * The first access to each register is logged under `-d unimp`.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "qom/object.h"
#include "x2000.h"

/* CW2015 */

OBJECT_DECLARE_SIMPLE_TYPE(X2000Cw2015, X2000_CW2015)

struct X2000Cw2015 {
    I2CSlave parent_obj;
    uint8_t reg[256];
    uint8_t ptr;
    bool have_ptr;
    uint8_t seen[32];
};

static void cw_trace(X2000Cw2015 *s, const char *op, uint8_t r, uint8_t v)
{
    if (!(s->seen[r / 8] & (1 << (r % 8)))) {
        s->seen[r / 8] |= 1 << (r % 8);
        qemu_log_mask(LOG_UNIMP, "cw2015: first %s reg 0x%02x = 0x%02x\n",
                      op, r, v);
    }
}

void x2000_cw2015_set_battery(I2CSlave *dev, unsigned mv, unsigned pct)
{
    X2000Cw2015 *s = X2000_CW2015(dev);
    unsigned vcell = mv * 1000 / 305;

    s->reg[0x02] = (vcell >> 8) & 0x3f;
    s->reg[0x03] = vcell & 0xff;
    s->reg[0x04] = MIN(pct, 100);
    s->reg[0x05] = 0;
}

static void cw_init(Object *obj)
{
    X2000Cw2015 *s = X2000_CW2015(obj);

    s->reg[0x00] = 0x6f;            /* version */
    x2000_cw2015_set_battery(I2C_SLAVE(obj), 3900, 80);
    s->reg[0x06] = 0x10;            /* run time, minutes */
    s->reg[0x08] = 0x02;            /* config: profile update flag */
}

static int cw_event(I2CSlave *i2c, enum i2c_event event)
{
    X2000Cw2015 *s = X2000_CW2015(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static uint8_t cw_recv(I2CSlave *i2c)
{
    X2000Cw2015 *s = X2000_CW2015(i2c);
    uint8_t v = s->reg[s->ptr];

    cw_trace(s, "read", s->ptr, v);
    s->ptr++;
    return v;
}

static int cw_send(I2CSlave *i2c, uint8_t data)
{
    X2000Cw2015 *s = X2000_CW2015(i2c);

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    cw_trace(s, "write", s->ptr, data);
    if (s->ptr != 0 && (s->ptr < 0x02 || s->ptr > 0x05)) {
        s->reg[s->ptr] = data;
    }
    s->ptr++;
    return 0;
}

static void cw_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *isc = I2C_SLAVE_CLASS(oc);

    isc->event = cw_event;
    isc->recv = cw_recv;
    isc->send = cw_send;
}

/* CS43131 */

/* Passive LR-011 observations only: no analog output or device changes.
 * First256 events are retained, overflow counted. Power and mute are distinct.
 */
/* CS_AUDIT_TYPES_BEGIN */
#define CS_AUDIT_LIMIT 256
#define CS_AUDIT_CLOCK 1
#define CS_AUDIT_ASP 2
#define CS_AUDIT_XSP 4
#define CS_AUDIT_POWER 8
#define CS_AUDIT_MUTE 16
#define CS_AUDIT_PLL_PROGRAM 32

typedef struct CsAuditEvent {
    int64_t ns;
    uint32_t reg, kind;
    uint8_t old, value, pdn_before, pdn_after, mute_before, mute_after;
    uint8_t pll_start;
    int board_mute;
} CsAuditEvent;

typedef struct CsAudit {
    uint64_t changed, reconfig, exposed, board_unknown;
    uint64_t asp_powered, xsp_powered, pll_started, dropped, codec_resets;
    unsigned count;
    CsAuditEvent events[CS_AUDIT_LIMIT];
} CsAudit;
/* CS_AUDIT_TYPES_END */

/* CS_TRANSMITTER_TYPES_BEGIN */
#define CS_TRANSMITTER_LIMIT 64
typedef struct CsTransmitterEvent {
    int64_t ns;
    uint32_t old_ccr, new_ccr;
    uint8_t power_down, clock_control;
    bool reset, pdn_pending, hp_down_complete;
} CsTransmitterEvent;
typedef struct CsTransmitterAudit {
    uint64_t falls, hp_up, pdn_pending, reset_held, dropped;
    unsigned count;
    CsTransmitterEvent events[CS_TRANSMITTER_LIMIT];
} CsTransmitterAudit;
/* CS_TRANSMITTER_TYPES_END */

/* CS43130/31 register selectors shared by the stock and mainline drivers. */
#define CS_SETTINGS_RESIDENCY_LIMIT 256
#define CS_REG_PWDN_CTL 0x020000
#define CS_REG_HP_OUT_CTL_1 0x080000
#define CS_REG_PCM_VOL_B 0x090001
#define CS_REG_PCM_VOL_A 0x090002
#define CS_REG_PCM_MUTE 0x090003
#define CS_REG_CLASS_H_CTL 0x0b0000
#define CS_PDN_HP 0x10
#define CS_PDN_PORTS 0xc0
#define CS_OUT_FS 0x30
#define CS_PLUS_1DB 0x01
#define CS_HP_IN_EN 0x08
#define CS_ADPT_PWR 0x1c
#define CS_HV_EN 0x02

typedef enum CsEndpointActivity {
    CS_ENDPOINT_OFF,
    CS_ENDPOINT_RESET,
    CS_ENDPOINT_STANDBY,
    CS_ENDPOINT_DIGITAL,
    CS_ENDPOINT_HELD,
    CS_ENDPOINT_STOPPING,
    CS_ENDPOINT_STREAMING,
} CsEndpointActivity;

typedef struct CsSettings {
    uint8_t activity, hp_out, class_h, left, right, mute;
} CsSettings;

typedef struct CsSettingBucket {
    CsSettings setting;
    uint64_t ns;
} CsSettingBucket;

typedef struct CsSettingsAudit {
    int64_t start_ns, last_ns;
    CsSettings current;
    unsigned count;
    uint64_t overflow_ns;
    CsSettingBucket residency[CS_SETTINGS_RESIDENCY_LIMIT];
} CsSettingsAudit;

OBJECT_DECLARE_SIMPLE_TYPE(X2000Cs43131, X2000_CS43131)

struct X2000Cs43131 {
    I2CSlave parent_obj;
    GHashTable *reg;        /* address -> value */
    GHashTable *seen;
    uint32_t addr;
    int addr_bytes;
    uint8_t control;
    bool reset_high;
    int64_t ready_ns, xtal_ns, pll_ns, pdn_ns;
    bool pdn_complete, pdn_stuck;
    QEMUTimer pdn_power_timer;
    uint64_t pdn_requests, pdn_completions, pdn_cancelled, pdn_cancelled_reset;
    uint64_t port_down_before_hp_done;
    uint8_t ready_bits;
    CsAudit audit;
    CsSettingsAudit settings;
    uint64_t settings_reset_generation;
    CsTransmitterAudit transmitter_audit;
};

static GPtrArray *cs_devices;
static int cs_power_id = -1;
static bool cs_supply, cs_unmuted, cs_streaming;

static uint8_t cs_get(X2000Cs43131 *s, uint32_t a)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->reg, GUINT_TO_POINTER(a)));
}

static CsEndpointActivity cs_endpoint_activity(X2000Cs43131 *s, int64_t now)
{
    uint8_t pdn = cs_get(s, CS_REG_PWDN_CTL);

    if (!cs_supply) {
        return CS_ENDPOINT_OFF;
    }
    if (s->reset_high) {
        return CS_ENDPOINT_RESET;
    }
    if (!(pdn & CS_PDN_HP)) {
        uint8_t mute = cs_get(s, CS_REG_PCM_MUTE) & 3;

        if (cs_streaming && cs_unmuted && mute != 3 &&
            (pdn & CS_PDN_PORTS) != CS_PDN_PORTS) {
            return CS_ENDPOINT_STREAMING;
        }
        return CS_ENDPOINT_HELD;
    }
    if (s->pdn_ns >= 0 && (s->pdn_stuck || now < s->pdn_ns)) {
        return CS_ENDPOINT_STOPPING;
    }
    return (pdn & 0xee) != 0xee ? CS_ENDPOINT_DIGITAL : CS_ENDPOINT_STANDBY;
}

static CsSettings cs_settings_read(X2000Cs43131 *s, int64_t now)
{
    return (CsSettings) {
        .activity = cs_endpoint_activity(s, now),
        .hp_out = cs_get(s, CS_REG_HP_OUT_CTL_1) &
                  (CS_OUT_FS | CS_PLUS_1DB | CS_HP_IN_EN),
        .class_h = cs_get(s, CS_REG_CLASS_H_CTL) & (CS_ADPT_PWR | CS_HV_EN),
        .left = cs_get(s, CS_REG_PCM_VOL_A),
        .right = cs_get(s, CS_REG_PCM_VOL_B),
        .mute = cs_get(s, CS_REG_PCM_MUTE) & 3,
    };
}

static bool cs_settings_equal(CsSettings a, CsSettings b)
{
    return a.activity == b.activity && a.hp_out == b.hp_out &&
           a.class_h == b.class_h && a.left == b.left && a.right == b.right &&
           a.mute == b.mute;
}

static void cs_settings_account(CsSettingsAudit *audit, uint64_t elapsed)
{
    for (unsigned i = 0; i < audit->count; i++) {
        CsSettingBucket *bucket = &audit->residency[i];

        if (cs_settings_equal(bucket->setting, audit->current)) {
            bucket->ns += elapsed;
            return;
        }
    }
    if (audit->count < CS_SETTINGS_RESIDENCY_LIMIT) {
        audit->residency[audit->count++] = (CsSettingBucket) {
            .setting = audit->current,
            .ns = elapsed,
        };
    } else {
        audit->overflow_ns += elapsed;
    }
}

static void cs_settings_observe(X2000Cs43131 *s, int64_t now)
{
    CsSettingsAudit *audit = &s->settings;

    if (now > audit->last_ns) {
        cs_settings_account(audit, now - audit->last_ns);
    }
    audit->last_ns = now;
    audit->current = cs_settings_read(s, now);
}

static void cs_settings_json(GString *out, CsSettings setting)
{
    static const char *const activity[] = {
        [CS_ENDPOINT_OFF] = "off",
        [CS_ENDPOINT_RESET] = "reset",
        [CS_ENDPOINT_STANDBY] = "standby",
        [CS_ENDPOINT_DIGITAL] = "digital",
        [CS_ENDPOINT_HELD] = "held",
        [CS_ENDPOINT_STOPPING] = "stopping",
        [CS_ENDPOINT_STREAMING] = "streaming",
    };
    static const unsigned base_mv[] = { 500, 1000, 1410, 1730 };
    unsigned fs = (setting.hp_out & CS_OUT_FS) >> 4;
    unsigned adpt = (setting.class_h & CS_ADPT_PWR) >> 2;
    bool hv = setting.class_h & CS_HV_EN;
    bool plus = setting.hp_out & CS_PLUS_1DB;
    bool hpin = setting.hp_out & CS_HP_IN_EN;
    bool active = setting.activity == CS_ENDPOINT_HELD ||
                  setting.activity == CS_ENDPOINT_STOPPING ||
                  setting.activity == CS_ENDPOINT_STREAMING;
    const char *class_h = adpt == 7 ? "adapt_signal" : adpt == 2 ? "fixed_vcp" :
                          adpt == 1 ? "fixed_vp_ldo" : "other_code";

    g_string_append_printf(out,
        "\"activity\":\"%s\",\"active\":%s,"
        "\"full_scale_code\":%u,\"full_scale_nominal_mv_rms\":%u,"
        "\"class_h_code\":%u,\"class_h\":\"%s\","
        "\"hv_en\":%s,\"plus_1db_en\":%s,"
        "\"attenuation_left_centidb\":%u,\"attenuation_right_centidb\":%u,"
        "\"pcm_mute_code\":%u,\"hpin_en\":%s",
        activity[setting.activity], active ? "true" : "false",
        fs, fs == 3 && hv && plus ? 2000 : base_mv[fs], adpt, class_h,
        hv ? "true" : "false", plus ? "true" : "false",
        setting.left * 50U, setting.right * 50U, setting.mute,
        hpin ? "true" : "false");
}

static void cs_settings_stats(X2000Cs43131 *s, GString *out, int64_t now)
{
    CsSettingsAudit *audit = &s->settings;

    cs_settings_observe(s, now);
    g_string_append(out, ",\"headphone_settings\":{");
    cs_settings_json(out, audit->current);
    g_string_append_printf(out,
        ",\"residency_start_ns\":%" PRId64 ",\"residency_end_ns\":%" PRId64
        ",\"residency_overflow_ns\":%" PRIu64
        ",\"reset_generation\":%" PRIu64 ",\"residency\":[",
        audit->start_ns, audit->last_ns, audit->overflow_ns,
        s->settings_reset_generation);
    for (unsigned i = 0; i < audit->count; i++) {
        const CsSettingBucket *bucket = &audit->residency[i];

        g_string_append_printf(out, "%s{\"ns\":%" PRIu64 ",", i ? "," : "",
                               bucket->ns);
        cs_settings_json(out, bucket->setting);
        g_string_append_c(out, '}');
    }
    g_string_append(out, "]}");
}

/*
 * Treat the four software endpoints as a single board load. PB1 controls
 * their shared supply. The selected state is the highest activity across
 * endpoints; the current coefficients do not encode a physical DAC count.
 */
static void cs_power_update(void)
{
    bool analog = false, digital = false;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    /* Observe every endpoint even if the board load selects the first
     * streaming one. Residency does not change any power coefficient.
     */
    for (unsigned i = 0; cs_devices && i < cs_devices->len; i++) {
        cs_settings_observe(g_ptr_array_index(cs_devices, i), now);
    }
    if (!cs_supply) {
        x2000_power_set(cs_power_id, "off", 0);
        return;
    }
    for (unsigned i = 0; cs_devices && i < cs_devices->len; i++) {
        X2000Cs43131 *s = g_ptr_array_index(cs_devices, i);
        uint8_t pdn = cs_get(s, 0x020000);
        uint8_t mute = cs_get(s, 0x090003) & 3;
        bool hp_on = !(pdn & 0x10);
        bool hp_stopping = s->pdn_ns >= 0 &&
                           (s->pdn_stuck || now < s->pdn_ns);

        if (s->reset_high) {
            continue;
        }
        if (cs_streaming && cs_unmuted && mute != 3 &&
            hp_on && (pdn & 0xc0) != 0xc0) {
            x2000_power_set(cs_power_id, "streaming",
                            x2000_power_param("dac_ma"));
            return;
        }
        analog |= hp_on || hp_stopping;
        digital |= (pdn & 0xee) != 0xee;
    }
    if (analog) {
        double ma = x2000_power_param("dac_held_ma");

        if (digital) {
            ma += x2000_power_param("dac_digital_ma");
        }
        x2000_power_set(cs_power_id, "held", ma);
    } else if (digital) {
        x2000_power_set(cs_power_id, "digital",
                        x2000_power_param("dac_digital_ma"));
    } else {
        x2000_power_set(cs_power_id, "standby",
                        x2000_power_param("dac_standby_ma"));
    }
}

static void cs_powerdown_deadline(void *opaque)
{
    cs_power_update();
}

void x2000_cs43131_power_init(void)
{
    cs_power_id = x2000_power_component("dac", "off", 0);
}

void x2000_cs43131_board_power(bool supply, bool unmuted)
{
    if (cs_supply != supply || cs_unmuted != unmuted) {
        cs_supply = supply;
        cs_unmuted = unmuted;
        cs_power_update();
    }
}

void x2000_cs43131_streaming(bool active)
{
    if (cs_streaming != active) {
        cs_streaming = active;
        cs_power_update();
    }
}

/* Selectors from the installed cs43130.c/.h; fields are checked before write.
 * Muting does not remove the separate powered-port reconfiguration observation.
 */
/* CS_AUDIT_FUNCTIONS_BEGIN */
static unsigned cs_audit_kind(uint32_t a, uint8_t old, uint8_t value)
{
    unsigned changed = old ^ value;

    if (!changed) {
        return 0;
    }
    switch (a) {
    case 0x010006: /* SYS_CLK_CTL_1 */
    case 0x020052: /* CRYSTAL_SET */
    case 0x030001: /* PLL_START is not parameter programming. */
        return CS_AUDIT_CLOCK;
    case 0x01000b: /* ASP sample rate */
        return CS_AUDIT_ASP;
    case 0x01000c: /* Separate ASP/XSP bit-size fields. */
        return ((changed & 3) ? CS_AUDIT_ASP : 0) |
               ((changed & 12) ? CS_AUDIT_XSP : 0);
    case 0x020000:
        return CS_AUDIT_POWER | ((changed & 0x0c) ? CS_AUDIT_CLOCK : 0);
    case 0x090003:
        return (changed & 3) ? CS_AUDIT_MUTE : 0;
    case 0x030002: case 0x030003: case 0x030004: case 0x030005:
    case 0x030008: case 0x03000a: case 0x03001b:
    case 0x040002: case 0x040003:
        return CS_AUDIT_CLOCK | CS_AUDIT_PLL_PROGRAM;
    case 0x040010 ... 0x040019:
    case 0x050000: case 0x050001: case 0x05000a: case 0x05000b:
        return CS_AUDIT_ASP;
    case 0x040020 ... 0x040029:
    case 0x060000: case 0x060001: case 0x06000a: case 0x06000b:
        return CS_AUDIT_XSP;
    default:
        return 0;
    }
}

static void cs_audit_write(X2000Cs43131 *s, uint32_t a, uint8_t old,
                           uint8_t value)
{
    unsigned kind = cs_audit_kind(a, old, value);
    CsAudit *audit = &s->audit;
    uint8_t pdn = cs_get(s, 0x020000);
    uint8_t mute = cs_get(s, 0x090003) & 3;
    uint8_t pll_start = cs_get(s, 0x030001) & 1;
    int board_mute;

    if (!kind) {
        return;
    }
    board_mute = x2000_gpio_output_level(1, 10);
    audit->changed++;
    if (kind & (CS_AUDIT_CLOCK | CS_AUDIT_ASP | CS_AUDIT_XSP)) {
        audit->reconfig++;
        if (!(pdn & 0x10) && mute != 3 && board_mute == 0) {
            audit->exposed++;
        }
        if (board_mute < 0) {
            audit->board_unknown++;
        }
    }
    if ((kind & CS_AUDIT_ASP) && !(pdn & 0x40)) {
        audit->asp_powered++;
    }
    if ((kind & CS_AUDIT_XSP) && !(pdn & 0x80)) {
        audit->xsp_powered++;
    }
    if ((kind & CS_AUDIT_PLL_PROGRAM) && pll_start) {
        audit->pll_started++;
    }
    if (audit->count == CS_AUDIT_LIMIT) {
        audit->dropped++;
        return;
    }
    audit->events[audit->count++] = (CsAuditEvent) {
        .ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
        .reg = a, .kind = kind, .old = old, .value = value,
        .pdn_before = pdn, .pdn_after = a == 0x020000 ? value : pdn,
        .mute_before = mute, .mute_after = a == 0x090003 ? value & 3 : mute,
        .pll_start = pll_start, .board_mute = board_mute,
    };
}
/* CS_AUDIT_FUNCTIONS_END */

static void cs_audit_stats(X2000Cs43131 *s, GString *out)
{
    CsAudit *a = &s->audit;

    g_string_append_printf(out,
        ",\"reconfiguration_audit\":{\"schema\":1,\"limit\":%u,"
        "\"changed_writes\":%" PRIu64 ",\"reconfig_changes\":%" PRIu64 ","
        "\"hp_powered_pcm_not_fully_muted_board_unmuted\":%" PRIu64 ","
        "\"reconfig_board_unknown\":%" PRIu64 ","
        "\"asp_format_while_powered\":%" PRIu64 ","
        "\"xsp_format_while_powered\":%" PRIu64 ","
        "\"pll_program_while_started\":%" PRIu64 ","
        "\"codec_resets\":%" PRIu64 ",\"events_dropped\":%" PRIu64 ","
        "\"events\":[", CS_AUDIT_LIMIT, a->changed, a->reconfig,
        a->exposed, a->board_unknown, a->asp_powered, a->xsp_powered,
        a->pll_started, a->codec_resets, a->dropped);
    for (unsigned i = 0; i < a->count; i++) {
        CsAuditEvent *e = &a->events[i];

        g_string_append_printf(out,
            "%s{\"ns\":%" PRId64 ",\"reg\":%u,\"kind\":%u,"
            "\"old\":%u,\"value\":%u,\"pdn_before\":%u,\"pdn_after\":%u,"
            "\"pcm_mute_before\":%u,\"pcm_mute_after\":%u,"
            "\"pll_start_before\":%u,\"board_mute\":%d}",
            i ? "," : "", e->ns, e->reg, e->kind, e->old, e->value,
            e->pdn_before, e->pdn_after, e->mute_before, e->mute_after,
            e->pll_start, e->board_mute);
    }
    g_string_append(out, "]}");
}

static void cs_trace(X2000Cs43131 *s, const char *op, uint32_t a, uint8_t v)
{
    if (!g_hash_table_contains(s->seen, GUINT_TO_POINTER(a))) {
        g_hash_table_add(s->seen, GUINT_TO_POINTER(a));
        qemu_log_mask(LOG_UNIMP, "cs43131[%02x]: first %s reg 0x%06x = 0x%02x\n",
                      I2C_SLAVE(s)->address, op, a, v);
    }
}

/* Normal reference-clock fixture. DS1155F2 Tables 3-15/3-16 specify
 * maximum lock/startup times of 1 ms and 6.5 ms under their test conditions.
 * Those bounds are deterministic model delays, not measured Q2 timings.
 * Clock presence/quality and analog PLL parameters are not validated yet.
 */
static void cs_ready_update(X2000Cs43131 *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint8_t bits = 0;

    if (s->xtal_ns >= 0 && now >= s->xtal_ns) {
        bits |= 0x10;
        s->xtal_ns = -1;
    }
    if (s->pll_ns >= 0 && now >= s->pll_ns) {
        bits |= 0x04;
        s->pll_ns = -1;
    }
    if (s->pdn_ns >= 0 && now >= s->pdn_ns && !s->pdn_stuck) {
        bits |= 0x01;
        s->pdn_ns = -1;
        s->pdn_complete = true;
        s->pdn_completions++;
    }
    s->ready_bits |= bits;
    g_hash_table_insert(s->reg, GUINT_TO_POINTER(0x0f0000),
                       GUINT_TO_POINTER(cs_get(s, 0x0f0000) | bits));
}



/* DS1155F2 sections 4.1.9, 4.12, 5.6.1 and 7.6.1: HP must finish
 * powering down before its serial port. Status1 bit0 latches independently of
 * the interrupt mask, and remains asserted while the completed condition holds.
 * No HP power-down maximum is specified there: 1ms is a SYNTHETIC scheduling
 * delay, not silicon timing or an analog ramp. Status is materialized lazily,
 * just like XTAL/PLL readiness. The external INT wire remains unmodeled.
 * -global x2000-cs43131.pdn-stuck=on prevents completion for timeout tests;
 * the host fault persists across codec/machine reset, never a guest register.
 */
static void cs_powerdown_change(X2000Cs43131 *s, uint8_t old, uint8_t pdn,
                                int64_t now)
{
    if (!(pdn & 0x10)) {
        if (s->pdn_ns >= 0) {
            s->pdn_cancelled++;
        }
        s->pdn_ns = -1;
        s->pdn_complete = false;
        s->ready_bits &= ~0x01;
        timer_del(&s->pdn_power_timer);
    } else if (!(old & 0x10)) {
        s->pdn_ns = now + SCALE_MS;
        s->pdn_complete = false;
        s->pdn_requests++;
        if (!s->pdn_stuck) {
            timer_mod(&s->pdn_power_timer, s->pdn_ns);
        }
    }
    if ((pdn & ~old & 0xe0) && !s->pdn_complete) {
        s->port_down_before_hp_done++;
    }
}

static void cs_clock_change(X2000Cs43131 *s, uint32_t addr, uint8_t old)
{
    uint8_t pdn = cs_get(s, 0x020000);
    uint8_t start = cs_get(s, 0x030001);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool was_pll, pll = !(pdn & 4) && (start & 1);

    if (addr == 0x020000) {
        cs_powerdown_change(s, old, pdn, now);
        if ((old & 8) && !(pdn & 8)) {
            s->xtal_ns = now + 6500 * SCALE_US;
        } else if (pdn & 8) {
            s->xtal_ns = -1;
            s->ready_bits &= ~0x10;
        }
        was_pll = !(old & 4) && (start & 1);
    } else if (addr == 0x030001) {
        was_pll = !(pdn & 4) && (old & 1);
    } else {
        return;
    }
    if (pll && !was_pll) {
        s->pll_ns = now + SCALE_MS;
    } else if (!pll) {
        s->pll_ns = -1;
        s->ready_bits &= ~4;
    }
}

/* Register reset values: Cirrus DS1155F2 section 6, cross-checked against
 * Cirrus Logic's Linux cs43130_reg_defaults (Li Xu, 2017).
 */
static void cs_register_reset(X2000Cs43131 *s)
{
    static const struct { uint32_t addr; uint8_t value; } defaults[] = {
        { 0x010000, 0x43 }, { 0x010001, 0x13 }, { 0x010002, 0x10 },
        { 0x010006, 0x06 },
        { 0x01000b, 0x01 },
        { 0x01000c, 0x05 },
        { 0x01000d, 0x03 },
        { 0x020000, 0xfe },
        { 0x020052, 0x04 },
        { 0x030001, 0x00 },
        { 0x030002, 0x00 },
        { 0x030003, 0x00 },
        { 0x030004, 0x00 },
        { 0x030005, 0x40 },
        { 0x030008, 0x10 },
        { 0x03000a, 0x80 },
        { 0x03001b, 0x03 },
        { 0x040002, 0x02 },
        { 0x040003, 0x02 },
        { 0x040004, 0x00 },
        { 0x040010, 0x01 },
        { 0x040011, 0x00 },
        { 0x040012, 0x08 },
        { 0x040013, 0x00 },
        { 0x040014, 0x1f },
        { 0x040015, 0x00 },
        { 0x040016, 0x3f },
        { 0x040017, 0x00 },
        { 0x040018, 0x0c },
        { 0x040019, 0x0a },
        { 0x040020, 0x01 },
        { 0x040021, 0x00 },
        { 0x040022, 0x02 },
        { 0x040023, 0x00 },
        { 0x040024, 0x1f },
        { 0x040025, 0x00 },
        { 0x040026, 0x3f },
        { 0x040027, 0x00 },
        { 0x040028, 0x0c },
        { 0x040029, 0x0a },
        { 0x050000, 0x00 },
        { 0x050001, 0x00 },
        { 0x05000a, 0x06 },
        { 0x05000b, 0x0e },
        { 0x060000, 0x00 },
        { 0x060001, 0x00 },
        { 0x06000a, 0x06 },
        { 0x06000b, 0x0e },
        { 0x070000, 0x78 },
        { 0x070001, 0x78 },
        { 0x070002, 0xa8 },
        { 0x070003, 0x00 },
        { 0x070004, 0x02 },
        { 0x070005, 0x00 },
        { 0x070006, 0x40 },
        { 0x080000, 0x30 },
        { 0x090000, 0x02 },
        { 0x090001, 0x78 },
        { 0x090002, 0x78 },
        { 0x090003, 0xa8 },
        { 0x090004, 0x00 },
        { 0x0b0000, 0x1e },
        { 0x0d0000, 0x04 },
        { 0x0e0000, 0x00 },
        { 0x0e0003, 0x00 },
        { 0x0e0004, 0x00 },
        { 0x0f0010, 0xff },
        { 0x0f0011, 0xff },
        { 0x0f0012, 0xff },
        { 0x0f0013, 0xff },
        { 0x0f0014, 0xff },
    };

    /* Preserve lifetime evidence across a codec GPIO reset. Materialize a
     * deadline already reached; a genuinely pending request is cancellation,
     * never successful completion. Initial reset has no issued request.
     */
    if (s->pdn_requests > s->pdn_completions + s->pdn_cancelled &&
        s->pdn_ns >= 0) {
        cs_ready_update(s);
        if (s->pdn_ns >= 0) {
            s->pdn_cancelled++;
            s->pdn_cancelled_reset++;
        }
    }
    g_hash_table_remove_all(s->reg);
    g_hash_table_remove_all(s->seen);
    for (int i = 0; i < ARRAY_SIZE(defaults); i++) {
        g_hash_table_insert(s->reg, GUINT_TO_POINTER(defaults[i].addr),
                           GUINT_TO_POINTER(defaults[i].value));
    }
    s->addr = 0;
    s->addr_bytes = 0;
    s->control = 0;
    s->xtal_ns = s->pll_ns = s->pdn_ns = -1;
    timer_del(&s->pdn_power_timer);
    s->pdn_complete = true; /* Reset starts powered down; no completion event. */
    s->ready_bits = 0;
}

static void cs_settings_reset(X2000Cs43131 *s)
{
    if (s->settings_reset_generation != UINT64_MAX) {
        s->settings_reset_generation++;
    }
}

static void cs_machine_reset(void *opaque)
{
    X2000Cs43131 *s = opaque;

    /* A machine reset starts a new model lifetime, unlike codec GPIO reset. */
    s->pdn_ns = -1;
    s->pdn_requests = s->pdn_completions = 0;
    s->pdn_cancelled = s->pdn_cancelled_reset = 0;
    s->port_down_before_hp_done = 0;
    cs_register_reset(s);
    memset(&s->audit, 0, sizeof(s->audit));
    memset(&s->transmitter_audit, 0, sizeof(s->transmitter_audit));
    /* Q2 PB14 is high while the board reset is asserted. Stock pulses it
     * 0 -> 1 -> 0, holding each level 20 ms, before register programming.
     * This board-level polarity is distinct from the IC's active-low pin.
     */
    s->reset_high = true;
    s->ready_ns = 0;
    cs_settings_reset(s);
    memset(&s->settings, 0, sizeof(s->settings));
    s->settings.start_ns = s->settings.last_ns =
        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->settings.current = cs_settings_read(s, s->settings.start_ns);
    cs_power_update();
}

void x2000_cs43131_reset(int level)
{
    if (!cs_devices) {
        return;
    }
    for (unsigned i = 0; i < cs_devices->len; i++) {
        X2000Cs43131 *s = g_ptr_array_index(cs_devices, i);

        if (level && !s->reset_high) {
            s->audit.codec_resets++;
            cs_settings_reset(s);
            cs_register_reset(s);
        } else if (!level && s->reset_high) {
            /* DS1155F2 Table 3-22: minimum delay before control access. */
            s->ready_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1500 * SCALE_US;
        }
        s->reset_high = level;
    }
    cs_power_update();
}

/* CS_TRANSMITTER_FUNCTIONS_BEGIN */
/* Passive board-order observation. TEN is transmitter control, not proof of
 * external MCLK presence or analog shutdown causality. Do not alter completion.
 * Keep evidence across codec GPIO reset, like the register reconfiguration audit.
 */
void x2000_cs43131_transmitter_write(uint32_t old_ccr, uint32_t new_ccr)
{
    if (!(old_ccr & 8) || (new_ccr & 8)) {
        return; /* Initial zero writes and other-bit changes are not falling edges. */
    }
    for (unsigned i = 0; cs_devices && i < cs_devices->len; i++) {
        X2000Cs43131 *s = g_ptr_array_index(cs_devices, i);
        CsTransmitterAudit *a = &s->transmitter_audit;

        cs_ready_update(s); /* Materialize existing virtual deadline only. */
        uint8_t pdn = cs_get(s, 0x020000);
        bool pending = s->pdn_ns >= 0;
        a->falls++;
        a->hp_up += !s->reset_high && !(pdn & 0x10);
        a->pdn_pending += !s->reset_high && pending;
        a->reset_held += s->reset_high;
        if (a->count == CS_TRANSMITTER_LIMIT) {
            a->dropped++;
            continue;
        }
        a->events[a->count++] = (CsTransmitterEvent) {
            .ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
            .old_ccr = old_ccr, .new_ccr = new_ccr,
            .power_down = pdn, .clock_control = cs_get(s, 0x010006),
            .reset = s->reset_high, .pdn_pending = pending,
            .hp_down_complete = s->pdn_complete,
        };
    }
}

static void cs_transmitter_stats(X2000Cs43131 *s, GString *out)
{
    CsTransmitterAudit *a = &s->transmitter_audit;
    g_string_append_printf(out,
        ",\"transmitter_audit\":{\"schema\":1,\"limit\":%u,"
        "\"falling_edges\":%" PRIu64 ",\"falling_edges_hp_up\":%" PRIu64
        ",\"falling_edges_pdn_pending\":%" PRIu64 ",\"falling_edges_reset_held\":%" PRIu64
        ",\"events_dropped\":%" PRIu64 ",\"events\":[",
        CS_TRANSMITTER_LIMIT, a->falls, a->hp_up, a->pdn_pending, a->reset_held, a->dropped);
    for (unsigned i = 0; i < a->count; i++) {
        CsTransmitterEvent *e = &a->events[i];
        g_string_append_printf(out,
            "%s{\"ns\":%" PRId64 ",\"old_ccr\":%u,\"new_ccr\":%u,"
            "\"power_down\":%u,\"clock_control\":%u,\"reset\":%s,"
            "\"pdn_pending\":%s,\"hp_down_complete\":%s}",
            i ? "," : "", e->ns, e->old_ccr, e->new_ccr, e->power_down,
            e->clock_control, e->reset ? "true" : "false",
            e->pdn_pending ? "true" : "false", e->hp_down_complete ? "true" : "false");
    }
    g_string_append(out, "]}");
}
/* CS_TRANSMITTER_FUNCTIONS_END */

static void cs_init(Object *obj)
{
    X2000Cs43131 *s = X2000_CS43131(obj);

    s->reg = g_hash_table_new(NULL, NULL);
    s->seen = g_hash_table_new(NULL, NULL);
    if (!cs_devices) {
        cs_devices = g_ptr_array_new();
    }
    g_ptr_array_add(cs_devices, s);
    timer_init_ns(&s->pdn_power_timer, QEMU_CLOCK_VIRTUAL,
                  cs_powerdown_deadline, s);
    qemu_register_reset(cs_machine_reset, s);
    cs_machine_reset(s);
}

static int cs_event(I2CSlave *i2c, enum i2c_event event)
{
    X2000Cs43131 *s = X2000_CS43131(i2c);

    if (event == I2C_START_SEND || event == I2C_START_RECV) {
        if (s->reset_high ||
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->ready_ns) {
            return -1;
        }
    }
    if (event == I2C_START_SEND) {
        s->addr_bytes = 0;
    } else if (event == I2C_START_RECV &&
               s->addr_bytes > 0 && s->addr_bytes < 4) {
        return -1;
    }
    return 0;
}

static uint8_t cs_recv(I2CSlave *i2c)
{
    X2000Cs43131 *s = X2000_CS43131(i2c);
    uint32_t a = s->addr;
    uint8_t v;

    cs_ready_update(s);
    v = cs_get(s, a);
    cs_trace(s, "read", a, v);
    if (a >= 0x0f0000 && a <= 0x0f0004) {
        /* Sticky read-clear, retaining a currently asserted condition. */
        g_hash_table_insert(s->reg, GUINT_TO_POINTER(a),
                           GUINT_TO_POINTER(a == 0x0f0000 ? s->ready_bits : 0));
    }
    if (s->control & 1) {
        s->addr = (s->addr + 1) & 0xffffff;
    }
    return v;
}

static int cs_send(I2CSlave *i2c, uint8_t data)
{
    X2000Cs43131 *s = X2000_CS43131(i2c);

    if (s->addr_bytes < 3) {
        s->addr = (s->addr_bytes ? s->addr << 8 : 0) | data;
        s->addr_bytes++;
        return 0;
    }
    if (s->addr_bytes == 3) {
        /* SIZE[2:1] and [7:3] are reserved; only 8-bit transfers exist. */
        if (data & ~1) {
            return -1;
        }
        s->control = data;
        s->addr_bytes++;
        return 0;
    }
    uint32_t a = s->addr;
    cs_trace(s, "write", a, data);
    if (!((a >= 0x010000 && a <= 0x010005) ||
          (a >= 0x0f0000 && a <= 0x0f0004) || a == 0x0d0001 ||
          a == 0x0e000d || a == 0x0e000e || a == 0x0e0010 ||
          a == 0x0e0011 || a == 0x0e001a)) {
        uint8_t old = cs_get(s, a);

        cs_audit_write(s, a, old, data);
        cs_ready_update(s);
        g_hash_table_insert(s->reg, GUINT_TO_POINTER(a), GUINT_TO_POINTER(data));
        cs_clock_change(s, a, old);
        if (old != data && (a == CS_REG_PWDN_CTL || a == CS_REG_PCM_MUTE)) {
            cs_power_update();
        } else if (old != data &&
                   (a == CS_REG_HP_OUT_CTL_1 || a == CS_REG_CLASS_H_CTL ||
                    a == CS_REG_PCM_VOL_A || a == CS_REG_PCM_VOL_B)) {
            cs_settings_observe(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
    }
    if (s->control & 1) {
        s->addr = (s->addr + 1) & 0xffffff;
    }
    return 0;
}

void x2000_cs43131_settings_json(GString *out, int64_t now)
{
    g_string_append_c(out, '[');
    for (unsigned i = 0; cs_devices && i < cs_devices->len; i++) {
        X2000Cs43131 *s = g_ptr_array_index(cs_devices, i);

        g_string_append_printf(out, "%s{\"address\":%u",
                               i ? "," : "", I2C_SLAVE(s)->address);
        cs_settings_stats(s, out, now);
        g_string_append_c(out, '}');
    }
    g_string_append_c(out, ']');
}

void x2000_cs43131_stats(GString *out)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    g_string_append(out, "[");
    for (unsigned i = 0; cs_devices && i < cs_devices->len; i++) {
        X2000Cs43131 *s = g_ptr_array_index(cs_devices, i);

        cs_ready_update(s);
        g_string_append_printf(out,
            "%s{\"address\":%u,\"reset\":%s,\"power_down\":%u,"
            "\"clock_control\":%u,\"ready\":%u,\"pcm_path\":%u,"
            "\"volume_a\":%u,\"volume_b\":%u",
            i ? "," : "", I2C_SLAVE(s)->address,
            s->reset_high ? "true" : "false", cs_get(s, 0x020000),
            cs_get(s, 0x010006), s->ready_bits, cs_get(s, 0x090004),
            cs_get(s, 0x090002), cs_get(s, 0x090001));
        g_string_append_printf(out,
            ",\"powerdown_model\":{\"synthetic_delay_ns\":1000000,"
            "\"stuck\":%s,\"pending\":%s,\"hp_down_complete\":%s,"
            "\"requests\":%" PRIu64 ",\"completions\":%" PRIu64
            ",\"cancelled\":%" PRIu64 ",\"cancelled_by_reset\":%" PRIu64
            ",\"port_down_before_hp_done\":%" PRIu64 "}",
            s->pdn_stuck ? "true" : "false", s->pdn_ns >= 0 ? "true" : "false",
            s->pdn_complete ? "true" : "false", s->pdn_requests,
            s->pdn_completions, s->pdn_cancelled, s->pdn_cancelled_reset,
            s->port_down_before_hp_done);
        cs_audit_stats(s, out);
        cs_transmitter_stats(s, out);
        cs_settings_stats(s, out, now);
        g_string_append(out, "}");
    }
    g_string_append(out, "]");
}

static const Property cs_properties[] = {
    DEFINE_PROP_BOOL("pdn-stuck", X2000Cs43131, pdn_stuck, false),
};

static void cs_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *isc = I2C_SLAVE_CLASS(oc);

    device_class_set_props(DEVICE_CLASS(oc), cs_properties);
    isc->event = cs_event;
    isc->recv = cs_recv;
    isc->send = cs_send;
}

static const TypeInfo i2cdev_types[] = {
    {
        .name = TYPE_X2000_CW2015,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(X2000Cw2015),
        .instance_init = cw_init,
        .class_init = cw_class_init,
    }, {
        .name = TYPE_X2000_CS43131,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(X2000Cs43131),
        .instance_init = cs_init,
        .class_init = cs_class_init,
    },
};

DEFINE_TYPES(i2cdev_types)
